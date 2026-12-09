"""Local web UI for path-planner evaluation (stdlib HTTP server, no extra dependencies).

    .venv/bin/python ui/server.py            # -> http://127.0.0.1:8765

Tabs:
- Batch results: summaries and per-map tables of run_eval.py outputs in results/*
- Map run: run the TH11 planner closed-loop on one map and step through every frame's evaluation
- Evaluate trajectory: score any planner's trajectory JSON against a map
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import re
import signal
import subprocess
import sys
import threading
import time
import traceback
from functools import lru_cache
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

import numpy as np

ROOT = Path(__file__).resolve().parent.parent
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(Path(__file__).resolve().parent))

from fsg_eval import EvalConfig, evaluate                                   # noqa: E402
from fsg_eval.maps import load_any                                         # noqa: E402
from fsg_eval.models import PRESETS, ConeMap, GroundTruthTrack, Trajectory, _json_safe  # noqa: E402
from planners import base as planners_base                                 # noqa: E402
from sim import core as SIM                                                # noqa: E402

STATIC = Path(__file__).resolve().parent / "static"
LEGALITY_CSV = ROOT / "results/map_legality.csv"

RUN_COLUMNS = ["map", "outcome", "progress", "frames", "frame_pass_rate", "frame_score_mean", "plan_ms_mean",
               "plan_ms_max", "lap_passed", "lap_score", "lap_score_if_passed", "lap_t_lap", "lap_t_ref",
               "lap_failed_gates", "lap_centerline_max_abs_curvature", "lap_max_abs_curvature", "worst_frame",
               "worst_frame_failed", "detail", "sources", "mean_max_abs_curvature", "mean_dkappa_ds_rms",
               "mean_min_cone_distance", "mean_overestimation_p95", "mean_corridor_completeness",
               "mean_jitter_lat_mean"]


# ---------------------------------------------------------------------------------------------- helpers
def arr(a, nd=3):
    """numpy -> nested lists, rounded, NaN/Inf -> None."""
    a = np.asarray(a, dtype=float)
    out = np.round(a, nd).tolist()
    if np.isfinite(a).all():
        return out

    def fix(v):
        if isinstance(v, list):
            return [fix(x) for x in v]
        return v if math.isfinite(v) else None
    return fix(out)


def num(v: str):
    if v in ("", None):
        return None
    if v in ("True", "False"):
        return v == "True"
    try:
        f = float(v)
        return f if math.isfinite(f) else None
    except ValueError:
        return v


def sources() -> list[dict]:
    """Map sources: built datasets (datasets/*) and raw map folders (maps/*/csv)."""
    out = []
    for d in sorted((ROOT / "datasets").glob("*")):
        if (d / "index.csv").is_file():
            out.append({"id": str(d.relative_to(ROOT)), "kind": "dataset",
                        "count": sum(1 for _ in open(d / "index.csv")) - 1})
    for d in sorted((ROOT / "maps").glob("*/csv")):
        out.append({"id": str(d.relative_to(ROOT)), "kind": "raw", "count": sum(1 for _ in d.glob("*.csv"))})
    return out


def _safe_rel(rel: str) -> Path:
    p = (ROOT / rel).resolve()
    if ROOT not in p.parents and p != ROOT:
        raise ValueError("path outside project")
    return p


@lru_cache(maxsize=1)
def legality() -> dict:
    if not LEGALITY_CSV.is_file():
        return {}
    return {r["map"]: r for r in csv.DictReader(open(LEGALITY_CSV))}


@lru_cache(maxsize=8)
def list_maps(source: str) -> list[dict]:
    d = _safe_rel(source)
    leg = legality()
    if (d / "index.csv").is_file():
        rows = list(csv.DictReader(open(d / "index.csv")))
        names = [r["map"] for r in rows]
    else:
        names = sorted(p.stem for p in d.glob("*.csv"))
    out = []
    for n in names:
        r = leg.get(n, {})
        out.append({"map": n, "legal": num(r.get("legal")) if r else None, "violations": r.get("violations", ""),
                    "length": num(r.get("length")), "min_width": num(r.get("min_width")),
                    "min_outer_radius": num(r.get("min_outer_radius"))})
    return out


def map_path(source: str, name: str) -> Path:
    d = _safe_rel(source)
    p = d / name
    if (p / "meta.json").is_file():
        return p
    for ext in (".csv", ".yaml"):
        if (d / (name + ext)).is_file():
            return d / (name + ext)
    raise FileNotFoundError(f"{name} not in {source}")


@lru_cache(maxsize=64)
def load(source: str, name: str):
    return load_any(map_path(source, name))


def locate(name: str) -> str | None:
    for s in sources():
        try:
            map_path(s["id"], name)
            return s["id"]
        except FileNotFoundError:
            continue
    return None


def map_json(tm) -> dict:
    leg = legality().get(tm.name)
    return {"name": tm.name, "cones": arr(tm.cones.xy()), "colors": tm.cones.colors().astype(int).tolist(),
            "left": arr(tm.track.left), "right": arr(tm.track.right), "centerline": arr(tm.track.centerline, 2),
            "start": list(tm.start), "length": tm.length,
            "legality": {k: num(v) for k, v in leg.items()} if leg else None}


def report_json(rep, include_geometry=True) -> dict:
    out = rep.to_dict()
    if include_geometry:
        d = rep.diagnostics
        if "xy" in d:
            out["geom"] = {k: arr(d[k]) for k in ("xy", "p_left", "p_right", "kappa", "s", "w_left", "w_right",
                                                   "w_left_true", "w_right_true", "v_profile") if k in d}
    return out


# ---------------------------------------------------------------------------------------------- runs
def list_runs() -> list[dict]:
    out = []
    for d in sorted((ROOT / "results").glob("*"), key=lambda p: p.stat().st_mtime, reverse=True):
        if (d / "summary.json").is_file() and (d / "per_map.csv").is_file():
            s = json.loads((d / "summary.json").read_text())
            out.append({"id": d.name, "maps": s.get("maps"), "params": Path(s.get("planner_params", "")).name,
                        "planner": s.get("planner") or (s.get("run") or {}).get("planner") or "th11",
                        "mtime": d.stat().st_mtime, "source": (s.get("run") or {}).get("maps_source"),
                        "lap_completion": s.get("lap_completion_rate"), "frame_pass": s.get("frame_pass_rate"),
                        "lap_pass": (s.get("lap") or {}).get("pass_rate"), "wall": s.get("wall_time_s")})
    return out


@lru_cache(maxsize=4)
def load_run(run_id: str, mtime: float) -> dict:
    d = ROOT / "results" / run_id
    summary = json.loads((d / "summary.json").read_text())
    leg = legality()
    rows = []
    gates = []
    for r in csv.DictReader(open(d / "per_map.csv")):
        if not gates:
            gates = [k[5:] for k in r if k.startswith("fail_")]
        row = {k: num(r.get(k)) for k in RUN_COLUMNS}
        row["map"] = r["map"]
        if "sources" not in r and "bs_frames" in r:          # runs made before planners/ existed (TH11 only)
            r["sources"] = f"bs:{r['bs_frames']};it:{r['it_frames']}"
        for k in ("lap_failed_gates", "worst_frame_failed", "detail", "outcome", "sources"):
            row[k] = r.get(k) or ""
        row["fails"] = {g: int(float(r[f"fail_{g}"])) for g in gates if r.get(f"fail_{g}")}
        lg = leg.get(r["map"])
        row["legal"] = num(lg["legal"]) if lg else None
        row["violations"] = lg["violations"] if lg else ""
        rows.append(row)
    return {"id": run_id, "summary": summary, "rows": rows, "gates": gates,
            "plots": sorted(p.stem for p in (d / "plots").glob("*.png")) if (d / "plots").is_dir() else []}


# ---------------------------------------------------------------------------------------------- batch jobs
JOBS: dict[str, dict] = {}
_jlock = threading.Lock()
_PROGRESS = re.compile(r"^\s+(\d+)/(\d+)\s")


PERCEPTION_FLAGS = {"sense_range": "--sense-range", "fov_deg": "--fov", "pos_noise": "--noise",
                    "miss_prob": "--miss", "unknown_color_prob": "--unknown-color"}


def _perception(body: dict) -> dict:
    out = {}
    for k in PERCEPTION_FLAGS:
        v = (body.get("perception") or {}).get(k)
        if v not in (None, ""):
            out[k] = float(v)
    return out


def start_job(body: dict) -> dict:
    name = str(body.get("name") or "").strip() or time.strftime("eval_%Y%m%d_%H%M%S")
    if not re.fullmatch(r"[A-Za-z0-9_.-]{1,80}", name) or name.startswith("."):
        raise ValueError("run name: letters, digits, _ . - only")
    out = ROOT / "results" / name
    if out.exists():
        raise ValueError(f"results/{name} already exists; choose another name")
    src = _safe_rel(body["source"])
    pname = body.get("planner") or "th11"
    cls = planners_base.get_planner_class(pname)
    config = body.get("config") or cls.default_config()
    if config and not Path(config).is_file():
        raise FileNotFoundError(config)
    cmd = [sys.executable, "-u", "-m", "sim.run_eval", "--planner", pname, "--maps", str(src), "--out", str(out),
           "--step", str(float(body.get("step", 1.0))),
           "--workers", str(int(body.get("workers") or max(1, (os.cpu_count() or 2) - 2))),
           "--plots", str(int(body.get("plots", 12)))]
    if config:
        cmd += ["--config", config]
    for k, v in _perception(body).items():
        cmd += [PERCEPTION_FLAGS[k], str(v)]
    if body.get("limit"):
        cmd += ["--limit", str(int(body["limit"])), "--seed", str(int(body.get("seed", 0)))]
    out.mkdir(parents=True)
    log = open(out / "run.log", "w")
    proc = subprocess.Popen(cmd, stdout=log, stderr=subprocess.STDOUT, cwd=str(ROOT), start_new_session=True)
    with _jlock:
        JOBS[name] = {"id": name, "proc": proc, "log": out / "run.log", "started": time.time(), "cmd": cmd,
                      "source": body["source"], "planner": pname, "params": Path(config).name if config else "",
                      "limit": body.get("limit"), "cancelled": False}
    return job_status(name)


def job_status(name: str) -> dict:
    j = JOBS[name]
    rc = j["proc"].poll()
    text = j["log"].read_text(errors="replace") if j["log"].is_file() else ""
    done = total = 0
    for line in text.splitlines():
        m = _PROGRESS.match(line)
        if m:
            done, total = int(m.group(1)), int(m.group(2))
    if not total:
        m = re.search(r"^(\d+) maps,", text, re.M)
        total = int(m.group(1)) if m else 0
    elapsed = (j.get("ended") or time.time()) - j["started"]
    if rc is None:
        state = "plotting" if "plotting " in text else "running"
    else:
        j.setdefault("ended", time.time())
        state = "cancelled" if j["cancelled"] else "done" if rc == 0 else "failed"
    eta = elapsed / done * (total - done) if state == "running" and done else None
    tail = "\n".join(text.splitlines()[-12:]) if state in ("failed", "cancelled") else ""
    return {"id": name, "state": state, "done": done, "total": total, "elapsed": elapsed, "eta": eta,
            "source": j["source"], "planner": j["planner"], "params": j["params"], "limit": j["limit"],
            "returncode": rc, "log_tail": tail}


def cancel_job(name: str) -> dict:
    j = JOBS[name]
    if j["proc"].poll() is None:
        j["cancelled"] = True
        os.killpg(j["proc"].pid, signal.SIGTERM)
    return job_status(name)


# ---------------------------------------------------------------------------------------------- simulation
_planners: dict = {}
_plock = threading.Lock()


def planner_instance(pname: str, config: str | None):
    key = (pname, config or "")
    with _plock:
        proc = getattr(_planners[key][0], "_proc", None) if key in _planners else None
        if proc is not None and proc.poll() is not None:     # its ROS process died: start a fresh one
            del _planners[key]
        if key not in _planners:
            _planners[key] = (planners_base.create(pname, config), threading.Lock())
        return _planners[key]


def planners_json(refresh: bool = False) -> list[dict]:
    if refresh:
        with _plock:
            _planners.clear()
        planners_base.discover(refresh=True)
    reg = planners_base.discover()
    out = [{"name": n, "description": c.description, "configs": [str(p) for p in c.config_files()],
            "default_config": c.default_config(), "error": None} for n, c in sorted(reg.items())]
    out += [{"name": n, "description": "", "configs": [], "default_config": None, "error": e}
            for n, e in sorted(planners_base.planner_errors().items())]
    return out


def simulate(source: str, name: str, pname: str, config: str | None, step: float, perception: dict) -> dict:
    tm = load(source, name)
    pl, lock = planner_instance(pname, config)
    t0 = time.time()
    with lock:
        res = SIM.run_map(tm, pl, SIM.SimConfig(step=step, keep_frames=True, **perception))
    wall = time.time() - t0
    frames = []
    for f in res.frame_log:
        rep = f["report"]
        rj = report_json(rep)
        frames.append({"k": f["k"], "pose": [round(v, 4) for v in f["pose"]], "src": f["src"],
                       "ms": round(f["ms"], 3), "nodes": arr(f["nodes"]), "left": arr(f["left"]),
                       "right": arr(f["right"]), "cones_seen": f["cones_seen"], "info": _json_safe(f["info"] or {}),
                       "passed": rep.passed, "score": round(rep.score, 3),
                       "score_if_passed": round(rep.metrics.get("score_if_passed", 0.0), 3),
                       "gates": rj["gates"], "metrics": rj["metrics"], "breakdown": rj["score_breakdown"],
                       "geom": rj.get("geom", {})})
    lap = None
    if res.lap_report is not None:
        lap = {**_json_safe(res.lap), **report_json(res.lap_report)}
    return {"map": map_json(tm), "outcome": res.outcome, "detail": res.detail, "progress": res.progress,
            "trace": arr(res.trace), "frames": frames, "lap": lap, "wall_s": round(wall, 2),
            "planner": pname, "params": Path(pl.config_path).name if pl.config_path else "", "step": step,
            "stats": {"frames": res.frames, "frame_pass": res.frame_pass, "sources": res.source_counts,
                      "frame_score_mean": res.frame_score_mean,
                      "plan_ms_mean": res.plan_ms_mean, "plan_ms_max": res.plan_ms_max,
                      "gate_fail_counts": res.gate_fail_counts}}


def evaluate_upload(body: dict) -> dict:
    if body.get("source") and body.get("map"):
        tm = load(body["source"], body["map"])
        cones, track, mj = tm.cones, tm.track, map_json(tm)
    else:
        cones = ConeMap.from_dict(body["cones"])
        track = GroundTruthTrack.from_dict(body["track"]) if body.get("track") else None
        mj = {"name": "uploaded", "cones": arr(cones.xy()), "colors": cones.colors().astype(int).tolist(),
              "left": arr(track.left) if track else [], "right": arr(track.right) if track else [],
              "centerline": arr(track.centerline) if track is not None and track.centerline is not None else [],
              "start": None, "length": None, "legality": None}
    traj = Trajectory.from_dict(body["trajectory"])
    if body.get("closed") is not None:
        traj.is_closed_loop = bool(body["closed"])
    prev = Trajectory.from_dict(body["prev"]) if body.get("prev") else None
    cfg = EvalConfig(profile=body.get("profile", "autocross_lap1"), ray_length=float(body.get("ray_length", 10.0)))
    rep = evaluate(traj, cones, cfg, track=track, prev=prev)
    return {"map": mj, "report": report_json(rep)}


# ---------------------------------------------------------------------------------------------- HTTP
class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def _send(self, code: int, body: bytes, ctype: str):
        self.send_response(code)
        self.send_header("Content-Type", ctype)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-store")
        self.end_headers()
        self.wfile.write(body)

    def _json(self, obj, code=200):
        self._send(code, json.dumps(_json_safe(obj), separators=(",", ":")).encode(), "application/json")

    def _guard(self, fn):
        try:
            fn()
        except (FileNotFoundError, ValueError, KeyError) as e:
            self._json({"error": f"{type(e).__name__}: {e}"}, 400)
        except Exception as e:                                  # noqa: BLE001
            traceback.print_exc()
            self._json({"error": f"{type(e).__name__}: {e}"}, 500)

    def do_GET(self):
        u = urlparse(self.path)
        q = {k: v[0] for k, v in parse_qs(u.query).items()}

        def go():
            if u.path in ("/", "/index.html"):
                return self._send(200, (STATIC / "index.html").read_bytes(), "text/html; charset=utf-8")
            if u.path.startswith("/static/"):
                p = (STATIC / u.path[len("/static/"):]).resolve()
                if STATIC not in p.parents or not p.is_file():
                    return self._json({"error": "not found"}, 404)
                ctype = {".js": "text/javascript", ".css": "text/css", ".json": "application/json"}.get(p.suffix, "application/octet-stream")
                return self._send(200, p.read_bytes(), ctype)
            if u.path == "/api/config":
                return self._json({"sources": sources(), "runs": list_runs(), "planners": planners_json(q.get("rescan") == "1"),
                                   "profiles": sorted(PRESETS), "cpus": os.cpu_count()})
            if u.path == "/api/reference":
                import reference
                return self._json(reference.build())
            if u.path == "/api/jobs":
                return self._json([job_status(n) for n in sorted(JOBS, key=lambda n: -JOBS[n]["started"])])
            if u.path == "/api/maps":
                return self._json(list_maps(q["source"]))
            if u.path == "/api/map":
                return self._json(map_json(load(q["source"], q["map"])))
            if u.path == "/api/locate":
                return self._json({"source": locate(q["map"])})
            if u.path == "/api/run":
                d = ROOT / "results" / q["id"]
                return self._json(load_run(q["id"], (d / "per_map.csv").stat().st_mtime))
            if u.path == "/api/plot":
                p = (ROOT / "results" / q["run"] / "plots" / (q["map"] + ".png")).resolve()
                if (ROOT / "results") not in p.parents or not p.is_file():
                    return self._json({"error": "not found"}, 404)
                return self._send(200, p.read_bytes(), "image/png")
            return self._json({"error": "not found"}, 404)
        self._guard(go)

    def do_POST(self):
        u = urlparse(self.path)
        n = int(self.headers.get("Content-Length") or 0)
        body = json.loads(self.rfile.read(n) or b"{}")

        def go():
            if u.path == "/api/simulate":
                return self._json(simulate(body["source"], body["map"], body.get("planner") or "th11",
                                           body.get("config") or None, float(body.get("step", 1.0)), _perception(body)))
            if u.path == "/api/evaluate":
                return self._json(evaluate_upload(body))
            if u.path == "/api/jobs":
                return self._json(start_job(body))
            if u.path == "/api/jobs/cancel":
                return self._json(cancel_job(body["id"]))
            return self._json({"error": "not found"}, 404)
        self._guard(go)


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=8765)
    a = ap.parse_args(argv)
    try:
        srv = ThreadingHTTPServer((a.host, a.port), Handler)
    except OSError as e:
        if e.errno == 98:
            sys.exit(f"Port {a.port} is already in use (is the UI already running? open http://{a.host}:{a.port}), "
                     f"or start on another port: --port {a.port + 1}")
        raise
    print(f"Path evaluator UI on http://{a.host}:{a.port}", flush=True)
    try:
        srv.serve_forever()
    except KeyboardInterrupt:
        pass


if __name__ == "__main__":
    main()
