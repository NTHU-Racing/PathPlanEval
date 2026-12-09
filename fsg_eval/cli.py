"""Command-line entry point.

Examples::

    python -m fsg_eval --trajectory traj.json --cones cones.json --track track.json \
        --profile trackdrive_lap2 --report report.json --plot out.png

    python -m fsg_eval --trajectory traj.csv --closed --cones cones.csv --prev prev.json

Exit status: 0 = all hard gates pass, 1 = at least one hard gate failed, 2 = input/usage error.
"""
from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

from .evaluator import evaluate
from .models import PRESETS, Cone, ConeMap, EvalConfig, EvalReport, GroundTruthTrack, Trajectory


# --------------------------------------------------------------------------------------
# Loaders
# --------------------------------------------------------------------------------------
def _read_csv(path: str) -> list[dict]:
    with open(path, newline="") as f:
        return list(csv.DictReader(f))


def load_trajectory(path: str, ds: float | None = None, closed: bool | None = None) -> Trajectory:
    if path.endswith(".csv"):
        rows = _read_csv(path)
        cols = {k: np.array([float(r[k]) for r in rows]) for k in rows[0].keys() if k}
        if ds is None:
            ds = float(np.median(np.diff(cols["s"])))
        return Trajectory.from_arrays(ds=ds, is_closed_loop=bool(closed), **cols)
    traj = Trajectory.from_dict(json.loads(Path(path).read_text()))
    if ds is not None:
        traj.ds = ds
    if closed is not None:
        traj.is_closed_loop = closed
    return traj


def load_cones(path: str) -> ConeMap:
    if path.endswith(".csv"):
        return ConeMap([Cone(float(r["x"]), float(r["y"]), int(r.get("color") or 0)) for r in _read_csv(path)])
    return ConeMap.from_dict(json.loads(Path(path).read_text()))


def load_track(path: str) -> GroundTruthTrack:
    return GroundTruthTrack.from_dict(json.loads(Path(path).read_text()))


# --------------------------------------------------------------------------------------
# Terminal summary
# --------------------------------------------------------------------------------------
def _fmt(v, nd=3) -> str:
    if v is None:
        return "-"
    if isinstance(v, (float, np.floating)):
        return "-" if not np.isfinite(v) else f"{v:.{nd}f}"
    return str(v)


def format_summary(report: EvalReport, color: bool = True) -> str:
    R, G, D, B, X = ("\033[31m", "\033[32m", "\033[2m", "\033[1m", "\033[0m") if color else ("",) * 5
    lines = [f"{B}Hard gates{X}", f"  {'gate':<22} {'status':<6} {'worst idx':>9} {'worst':>10} {'limit':>8}  detail"]
    for g in report.gates:
        if not g.applicable:
            st, c = "n/a", D
        elif g.passed:
            st, c = "PASS", G
        else:
            st, c = "FAIL", R
        lines.append(f"  {c}{g.name:<22} {st:<6}{X} {_fmt(g.worst_index):>9} {_fmt(g.worst_value):>10} "
                     f"{_fmt(g.limit):>8}  {D}{g.detail}{X}")
    m = report.metrics
    key = [
        ("T_lap [s]", m.get("t_lap")), ("T_ref [s]", m.get("t_ref")),
        ("max |kappa| [1/m]", m.get("max_abs_curvature")), ("RMS dkappa/ds [1/m^2]", m.get("dkappa_ds_rms")),
        ("min clearance [m]", m.get("min_clearance")), ("P95(e+) [m]", m.get("overestimation_p95")),
        ("RMSE(e-) [m]", m.get("underestimation_rmse")), ("RMS dw/ds [-]", m.get("width_rate_rms")),
        ("completeness", m.get("corridor_completeness")), ("jitter mean [m]", m.get("jitter_lat_mean")),
        ("width reference", m.get("width_reference")),
    ]
    lines.append(f"{B}Key metrics{X}")
    lines += [f"  {k:<24} {_fmt(v):>10}" for k, v in key]
    lines.append(f"{B}Score breakdown (penalty points){X}")
    lines += [f"  {k:<24} {v:>10.2f}" for k, v in report.score_breakdown.items()]
    verdict = f"{G}PASS{X}" if report.passed else f"{R}FAIL{X}"
    lines.append(f"{B}Result:{X} {verdict}   {B}score {report.score:.1f}{X} / 100   (profile: {report.profile})")
    return "\n".join(lines)


# --------------------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------------------
def build_parser() -> argparse.ArgumentParser:
    p = argparse.ArgumentParser(prog="fsg_eval", description="FSG Driverless path & implicit-corridor evaluator")
    p.add_argument("--trajectory", "-t", required=True, help="Trajectory JSON or CSV")
    p.add_argument("--cones", "-c", required=True, help="ConeMap JSON or CSV (x,y,color)")
    p.add_argument("--track", help="ground-truth track JSON {left, right, closed, centerline?}")
    p.add_argument("--prev", help="previous-frame trajectory (JSON/CSV) for temporal jitter")
    p.add_argument("--profile", choices=sorted(PRESETS), help="scoring preset (overrides config)")
    p.add_argument("--config", help="EvalConfig JSON/YAML")
    p.add_argument("--ds", type=float, help="override/specify ds (CSV inputs infer it from s)")
    loop = p.add_mutually_exclusive_group()
    loop.add_argument("--closed", dest="closed", action="store_true", default=None, help="treat as closed loop")
    loop.add_argument("--open", dest="closed", action="store_false", help="treat as open path")
    p.add_argument("--t-ref", type=float, help="reference lap time [s]")
    p.add_argument("--report", "-o", help="write JSON report here")
    p.add_argument("--plot", help="write diagnostic PNG here")
    p.add_argument("--no-color", action="store_true")
    p.add_argument("--quiet", "-q", action="store_true", help="no terminal summary")
    return p


def main(argv: list[str] | None = None) -> int:
    args = build_parser().parse_args(argv)
    try:
        cfg = EvalConfig.load(args.config) if args.config else EvalConfig()
        if args.profile:
            cfg.profile = args.profile
        if args.t_ref is not None:
            cfg.t_ref = args.t_ref
        traj = load_trajectory(args.trajectory, args.ds, args.closed)
        cones = load_cones(args.cones)
        track = load_track(args.track) if args.track else None
        prev = load_trajectory(args.prev, args.ds) if args.prev else None
    except (OSError, ValueError, KeyError, TypeError) as e:
        print(f"fsg_eval: input error: {e}", file=sys.stderr)
        return 2

    report = evaluate(traj, cones, cfg, track=track, prev=prev)
    if args.report:
        Path(args.report).write_text(json.dumps(report.to_dict(), indent=2))
    if args.plot:
        from .plotting import plot_report
        plot_report(report, args.plot)
    if not args.quiet:
        print(format_summary(report, color=not args.no_color and sys.stdout.isatty()))
    return 0 if report.passed else 1


if __name__ == "__main__":
    sys.exit(main())
