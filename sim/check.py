"""Quick check of a planner while you develop it: runs a few maps closed-loop and prints the result.

    .venv/bin/python -m sim.check                            # list planners
    .venv/bin/python -m sim.check th11                       # 3 maps from the legal dataset
    .venv/bin/python -m sim.check th11 --config ~/TH11-Driverless/.../path_plan_trackdrive.yaml --maps 10
    .venv/bin/python -m sim.check path/to/file.py:MyNode
"""
from __future__ import annotations

import argparse
import random
import sys
import time
import traceback
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

from fsg_eval.maps import load_any                       # noqa: E402
from planners import base                                # noqa: E402
from sim.core import SimConfig, run_map                  # noqa: E402

DATASET = ROOT / "datasets/fsg_001_legal"


def list_planners():
    reg = base.discover()
    print("Planners:")
    for name, cls in sorted(reg.items()):
        cfgs = ", ".join(p.name for p in cls.config_files()) or "(no config files)"
        print(f"  {name:16s} {cls.description}\n  {'':16s} configs: {cfgs}")
    for name, err in base.planner_errors().items():
        print(f"  {name:16s} FAILED TO IMPORT: {err}")


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("planner", nargs="?")
    ap.add_argument("--config")
    ap.add_argument("--maps", type=int, default=3)
    ap.add_argument("--source", default=str(DATASET))
    ap.add_argument("--seed", type=int, default=1)
    a = ap.parse_args(argv)
    if not a.planner:
        list_planners()
        return 0
    try:
        p = base.create(a.planner, a.config)
    except Exception:
        traceback.print_exc()
        print(f"\n✗ could not create planner {a.planner!r}")
        return 1
    print(f"planner {p.name} · config {p.config_path or '(none)'}")
    src = Path(a.source)
    maps = sorted(x for x in src.iterdir() if x.suffix in (".csv", ".yaml") or (x / "meta.json").is_file())
    maps = random.Random(a.seed).sample(maps, min(a.maps, len(maps)))
    ok = True
    for m in maps:
        tm = load_any(m)
        t0 = time.time()
        r = run_map(tm, p, SimConfig())
        lap = r.lap
        print(f"  {tm.name}: {r.outcome:13s} progress {100 * r.progress:5.1f}%  frames pass {r.frame_pass}/{r.frames}"
              f"  lap {'-' if not lap else ('PASS' if lap['passed'] else 'FAIL')} {lap.get('score', 0):5.1f}"
              f"  sources {r.source_counts}  plan {r.plan_ms_mean:.1f} ms  ({time.time() - t0:.1f}s)")
        if r.detail:
            print(f"      {r.detail}")
        ok &= r.outcome == "lap_complete"
    print("✓ all laps completed" if ok else "✗ some maps did not complete a lap; open them in the UI (Inspect a map)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
