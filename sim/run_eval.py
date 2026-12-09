"""Batch-evaluate a planner (see planners/) closed-loop over a folder of cone maps.

    .venv/bin/python -m sim.run_eval --planner th11 --out results/th11_full
    .venv/bin/python -m sim.run_eval --planner th11 --limit 200 --seed 0                  # random sample
    .venv/bin/python -m sim.run_eval --planner th11 --config ~/TH11-Driverless/.../path_plan_trackdrive.yaml
    .venv/bin/python -m sim.run_eval --planner th11 --noise 0.1 --miss 0.05               # imperfect perception

Writes per_map.csv, summary.json, summary.md and plots/ (worst maps) into --out.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import os
import random
import sys
import time
from collections import Counter
from multiprocessing import Pool
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from fsg_eval.maps import load_any as load_map  # noqa: E402
from planners import base                      # noqa: E402
from sim import core as S                      # noqa: E402

DEFAULT_MAPS = ROOT / "datasets/fsg_001_legal"
SIM_FIELDS = ("step", "sense_range", "fov_deg", "pos_noise", "miss_prob", "unknown_color_prob")
GATES = ["sanity_monotonicity", "cone_clearance", "boundary_containment", "max_curvature", "heading_continuity",
         "width_plausibility", "cone_intrusion", "normal_folding"]

def _short(path) -> str:
    """Config path for the run summary, with the home directory as ~ (summaries are shared)."""
    if not path:
        return ""
    home = str(Path.home())
    s = str(path)
    return "~" + s[len(home):] if s.startswith(home + "/") else s


_planner = None
_cfg = None


def _init(planner, config, sim_kw):
    global _planner, _cfg
    os.environ.setdefault("OMP_NUM_THREADS", "1")
    _planner = base.create(planner, config)
    _cfg = S.SimConfig(**sim_kw)


def _row(r: S.MapResult) -> dict:
    row = {"map": r.name, "outcome": r.outcome, "progress": round(r.progress, 4), "frames": r.frames,
           "sources": ";".join(f"{k}:{v}" for k, v in sorted(r.source_counts.items())), "frame_pass": r.frame_pass,
           "frame_pass_rate": round(r.frame_pass / r.frames, 4) if r.frames else 0.0,
           "frame_score_mean": round(r.frame_score_mean, 3), "plan_ms_mean": round(r.plan_ms_mean, 3),
           "plan_ms_max": round(r.plan_ms_max, 3), "detail": r.detail}
    for g in GATES:
        row[f"fail_{g}"] = r.gate_fail_counts.get(g, 0)
    for k, v in r.frame_metric_means.items():
        row[f"mean_{k}"] = None if v is None else round(v, 5)
    for k in ("passed", "score", "score_if_passed", "t_lap", "t_ref", "rel_laptime_excess", "max_abs_curvature",
              "dkappa_ds_rms", "min_cone_distance", "centerline_max_abs_curvature"):
        v = r.lap.get(k)
        row[f"lap_{k}"] = round(v, 5) if isinstance(v, float) else v
    row["lap_failed_gates"] = ";".join(r.lap.get("failed_gates", []))
    if r.worst_frame:
        row["worst_frame"] = r.worst_frame["frame"]
        row["worst_frame_failed"] = ";".join(r.worst_frame["failed"])
    return row


def _work(path: str) -> dict:
    try:
        return _row(S.run_map(load_map(path), _planner, _cfg))
    except Exception as e:                  # keep the batch going; report the map
        return {"map": Path(path).stem, "outcome": "error", "detail": f"{type(e).__name__}: {e}"}


# ----------------------------------------------------------------------------------------------
def summarize(rows: list[dict], params: str, step: float, wall: float, planner: str = "") -> dict:
    n = len(rows)
    oc = Counter(r["outcome"] for r in rows)
    ok = [r for r in rows if r["outcome"] != "error"]
    frames = sum(r["frames"] for r in ok)
    gate_frames = {g: sum(r.get(f"fail_{g}", 0) for r in ok) for g in GATES}
    gate_maps = {g: sum(1 for r in ok if r.get(f"fail_{g}", 0) > 0) for g in GATES}
    laps = [r for r in ok if r["outcome"] == "lap_complete" and r.get("lap_passed") is not None]

    def mean(key, rs):
        v = [r[key] for r in rs if r.get(key) is not None and not (isinstance(r[key], float) and math.isnan(r[key]))]
        return float(np.mean(v)) if v else None

    def pct(key, rs, q):
        v = [r[key] for r in rs if r.get(key) is not None]
        return float(np.percentile(v, q)) if v else None

    src = Counter()
    for r in ok:
        for kv in (r.get("sources") or "").split(";"):
            if ":" in kv:
                k, v = kv.rsplit(":", 1)
                src[k] += int(v)
    return {
        "planner": planner, "planner_params": _short(params), "step_m": step, "maps": n, "wall_time_s": round(wall, 1),
        "outcomes": dict(oc),
        "lap_completion_rate": oc.get("lap_complete", 0) / n if n else 0.0,
        "frames": frames,
        "frame_pass_rate": sum(r["frame_pass"] for r in ok) / frames if frames else 0.0,
        "frame_score_mean": mean("frame_score_mean", ok),
        "source_frame_share": {k: v / frames for k, v in src.items()} if frames else {},
        "gate_fail_frame_share": {g: v / frames for g, v in gate_frames.items()} if frames else {},
        "gate_fail_map_share": {g: v / len(ok) for g, v in gate_maps.items()} if ok else {},
        "frame_metric_means": {k[5:]: mean(k, ok) for k in ok[0] if k.startswith("mean_")} if ok else {},
        "plan_ms_mean": mean("plan_ms_mean", ok), "plan_ms_p99_of_map_max": pct("plan_ms_max", ok, 99),
        "lap": {
            "evaluated": len(laps),
            "pass_rate": sum(bool(r["lap_passed"]) for r in laps) / len(laps) if laps else None,
            "score_mean": mean("lap_score", laps),
            "score_if_passed_mean": mean("lap_score_if_passed", laps),
            "rel_laptime_excess_mean": mean("lap_rel_laptime_excess", laps),
            "t_lap_over_t_ref_mean": float(np.mean([r["lap_t_lap"] / r["lap_t_ref"] for r in laps
                                                    if r.get("lap_t_ref")])) if laps else None,
            "failed_gates": dict(Counter(g for r in laps for g in r["lap_failed_gates"].split(";") if g)),
            "maps_centerline_over_kappa_max": sum(1 for r in laps if (r.get("lap_centerline_max_abs_curvature") or 0) > 0.30),
            "curvature_fail_with_centerline_ok": sum(1 for r in laps if "max_curvature" in r["lap_failed_gates"]
                                                     and (r.get("lap_centerline_max_abs_curvature") or 0) <= 0.30),
        },
    }


def summary_md(s: dict, rows: list[dict]) -> str:
    f = lambda v, d=3: "-" if v is None else (f"{v:.{d}f}" if isinstance(v, float) else str(v))
    p = lambda v: "-" if v is None else f"{100 * v:.1f}%"
    L = [f"# Planner `{s.get('planner') or '?'}` — closed-loop evaluation", "",
         f"- Planner config: `{s['planner_params']}`",
         f"- Maps: **{s['maps']}**, step {s['step_m']} m/frame, wall time {s['wall_time_s']} s", "",
         "## Closed-loop lap", "",
         f"| outcome | maps | share |", "|---|---:|---:|"]
    for k, v in sorted(s["outcomes"].items(), key=lambda kv: -kv[1]):
        L.append(f"| {k} | {v} | {p(v / s['maps'])} |")
    lap = s["lap"]
    L += ["", f"Completed laps evaluated: {lap['evaluated']}, lap gate pass rate {p(lap['pass_rate'])}, "
              f"mean lap score {f(lap['score_mean'], 1)} (ignoring gates: {f(lap['score_if_passed_mean'], 1)}), "
              f"mean T_lap/T_ref {f(lap['t_lap_over_t_ref_mean'])}.",
          f"Lap gate failures: {lap['failed_gates'] or 'none'}. Maps whose ground-truth centerline already exceeds "
          f"kappa_max 0.30: {lap['maps_centerline_over_kappa_max']}; lap max_curvature failures on maps whose "
          f"centerline is within it (planner's fault): {lap['curvature_fail_with_centerline_ok']}.", "",
          "## Per-frame trajectories (first lap)", "",
          f"- Frames: {s['frames']}, pass rate **{p(s['frame_pass_rate'])}**, mean frame score "
          f"{f(s['frame_score_mean'], 1)}", "- Path sources: " + (", ".join(f"{k} {p(v)}" for k, v in s.get("source_frame_share", {}).items()) or "-"),
          f"- Planning time: mean {f(s['plan_ms_mean'], 2)} ms, p99 of per-map max {f(s['plan_ms_p99_of_map_max'], 2)} ms",
          "", "| hard gate | frames failing | maps with >=1 failing frame |", "|---|---:|---:|"]
    for g in GATES:
        L.append(f"| {g} | {p(s['gate_fail_frame_share'].get(g))} | {p(s['gate_fail_map_share'].get(g))} |")
    L += ["", "| frame metric (mean over maps of per-map mean) | value |", "|---|---:|"]
    for k, v in s["frame_metric_means"].items():
        L.append(f"| {k} | {f(v)} |")
    bad = [r for r in rows if r["outcome"] not in ("lap_complete",)]
    if bad:
        L += ["", "## Maps without a completed lap (first 30)", "", "| map | outcome | progress | detail |",
              "|---|---|---:|---|"]
        for r in sorted(bad, key=lambda r: r.get("progress", 0))[:30]:
            L.append(f"| {r['map']} | {r['outcome']} | {p(r.get('progress'))} | {r.get('detail', '')} |")
    return "\n".join(L) + "\n"


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--planner", default="th11", help="planner name (python -m sim.check lists them) "
                    "or path/to/file.py:ClassName")
    ap.add_argument("--config", "--params", dest="config", help="planner config file (default: the planner's default)")
    ap.add_argument("--maps", default=str(DEFAULT_MAPS),
                    help="dataset folder (one dir per map, see build_dataset.py) or folder of raw map CSV/YAML files")
    ap.add_argument("--out", help="output folder (default results/<planner>_<time>)")
    ap.add_argument("--limit", type=int, help="evaluate a random sample of this many maps")
    ap.add_argument("--seed", type=int, default=0)
    ap.add_argument("--step", type=float, default=1.0, help="metres driven per planner cycle")
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument("--plots", type=int, default=12, help="plot this many worst maps")
    g = ap.add_argument_group("perception (default: perfect, all cones within the planner's sense range)")
    g.add_argument("--sense-range", type=float, help="m; default the planner's own (or 55)")
    g.add_argument("--fov", type=float, default=360.0, help="field of view in degrees, centred on the heading")
    g.add_argument("--noise", type=float, default=0.0, help="cone position noise std-dev [m]")
    g.add_argument("--miss", type=float, default=0.0, help="probability a cone is missed in a frame")
    g.add_argument("--unknown-color", type=float, default=0.0, help="probability a cone's colour is unknown")
    a = ap.parse_args(argv)
    cls = base.get_planner_class(a.planner)
    config = a.config or cls.default_config()
    a.out = a.out or str(ROOT / "results" / time.strftime(f"{cls.name or 'planner'}_%Y%m%d_%H%M%S"))
    sim_kw = {"step": a.step, "sense_range": a.sense_range, "fov_deg": a.fov, "pos_noise": a.noise,
              "miss_prob": a.miss, "unknown_color_prob": a.unknown_color}
    base.create(a.planner, config)          # fail fast (missing library, bad config) before forking workers

    files = sorted(p for p in Path(a.maps).iterdir()
                   if p.suffix in (".csv", ".yaml", ".yml") or (p / "meta.json").is_file())
    if a.limit and a.limit < len(files):
        files = sorted(random.Random(a.seed).sample(files, a.limit))
    out = Path(a.out)
    out.mkdir(parents=True, exist_ok=True)
    print(f"{len(files)} maps, {a.workers} workers, planner {a.planner} ({config}) -> {out}", flush=True)

    t0 = time.time()
    rows = []
    with Pool(a.workers, initializer=_init, initargs=(a.planner, config, sim_kw)) as pool:
        for i, r in enumerate(pool.imap_unordered(_work, [str(f) for f in files], chunksize=4), 1):
            rows.append(r)
            if i % max(1, min(200, len(files) // 100)) == 0 or i == len(files):
                oc = Counter(x["outcome"] for x in rows)
                print(f"  {i}/{len(files)}  {dict(oc)}  {time.time() - t0:.0f}s", flush=True)
    rows.sort(key=lambda r: r["map"])
    wall = time.time() - t0

    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(out / "per_map.csv", "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    s = summarize(rows, config or "", a.step, wall, planner=a.planner)
    s["run"] = {"maps_source": str(a.maps), "limit": a.limit, "seed": a.seed, "workers": a.workers,
                "planner": a.planner, "config": _short(config), "perception": sim_kw,
                "finished": time.strftime("%Y-%m-%d %H:%M:%S")}
    (out / "summary.json").write_text(json.dumps(s, indent=2))
    (out / "summary.md").write_text(summary_md(s, rows))
    print(summary_md(s, rows), flush=True)
    if a.plots:
        print(f"plotting {a.plots} worst maps...", flush=True)

    if a.plots:
        from sim.plot import plot_map_result
        (out / "plots").mkdir(exist_ok=True)
        ranked = sorted([r for r in rows if r["outcome"] != "error"],
                        key=lambda r: (r["outcome"] == "lap_complete", r.get("progress", 0), r.get("frame_pass_rate", 0)))
        planner = base.create(a.planner, config)
        by_name = {f.stem: f for f in files}
        for r in ranked[:a.plots]:
            tm = load_map(by_name[r["map"]])
            res = S.run_map(tm, planner, S.SimConfig(**sim_kw))
            plot_map_result(tm, res, out / "plots" / f"{r['map']}.png")
        print(f"plots: {out / 'plots'}", flush=True)


if __name__ == "__main__":
    main()
