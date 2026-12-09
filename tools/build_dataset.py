"""Build the evaluation dataset: FS-legal maps from a raw map folder, converted to the evaluator's
input protocol (one directory per map with cones.json / track.json / meta.json).

    .venv/bin/python tools/build_dataset.py --maps maps/001.Maps/csv --out datasets/fsg_001_legal

Also writes index.csv (all accepted maps with their legality metrics), rejected.csv (illegal maps
and the rules they break) and README.md into --out. The raw maps are not modified.
"""
from __future__ import annotations

import argparse
import csv
import os
import sys
from collections import Counter
from multiprocessing import Pool
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from fsg_eval.maps import load_map, save_dataset_map    # noqa: E402
from fsg_eval.track_rules import check_track            # noqa: E402

README = """# {name}

Evaluation dataset built by `tools/build_dataset.py` from `{src}`:
{n_ok} FS-legal maps out of {n_all} ({n_bad} rejected, see `rejected.csv`).

One directory per map, in the `fsg_eval` input protocol (REP-103, SI units, CCW-positive yaw):

- `cones.json`: ConeMap `{{"cones": [{{"x", "y", "color"}}]}}` with color BLUE=1, YELLOW=2,
  ORANGE_SMALL=3, ORANGE_BIG=4.
- `track.json`: GroundTruthTrack `{{"left", "right", "closed", "centerline"}}`. Left is blue and right
  is yellow, both ordered in the driving direction. The centerline starts at the start line.
- `meta.json`: `name`, `start` pose `{{x, y, yaw}}` (centre of the orange cones, heading along the
  centerline), `length` [m], `source` (raw file) and the legality metrics.

Legality rules (`fsg_eval/track_rules.py`):
- boundaries are simple and do not cross each other
- width >= 3 m
- hairpin outer radius >= 4.5 m
- cone spacing <= 5 m (the orange cones close the gap at the start line)
- length 200-500 m
- cones of two different track sections are at least 1 m apart

Load a map with `fsg_eval.maps.load_dataset_map(dir)`, or pass `cones.json` / `track.json` to
`python -m fsg_eval --cones ... --track ...`.
"""

META_KEYS = ["min_width", "min_outer_radius", "max_cone_spacing", "min_section_gap"]


def _rel(path) -> str:
    """Path relative to the repo when inside it (datasets are shared; no machine-specific paths)."""
    p = Path(path).resolve()
    try:
        return str(p.relative_to(HERE.parent))
    except ValueError:
        return str(p)


def _one(args) -> dict:
    path, out = args
    try:
        tm = load_map(path)
        leg = check_track(tm.track.left, tm.track.right, tm.track.centerline,
                          tm.cones.xy()[tm.cones.colors() >= 3])
    except Exception as e:
        return {"map": Path(path).stem, "legal": False, "violations": f"load_error:{e}", "source": _rel(path)}
    row = {"map": tm.name, **leg.to_dict(), "source": _rel(path)}
    if leg.legal:
        meta = {"source": _rel(path),
                "legality": {k: (None if row[k] == float("inf") else round(row[k], 4)) for k in META_KEYS}}
        save_dataset_map(tm, out, meta)
    return row


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--maps", default=str(HERE.parent / "maps/001.Maps/csv"))
    ap.add_argument("--out", default=str(HERE.parent / "datasets/fsg_001_legal"))
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    a = ap.parse_args(argv)
    out = Path(a.out)
    if out.exists() and any(out.iterdir()):
        sys.exit(f"{out} is not empty; remove it or choose another --out")
    out.mkdir(parents=True, exist_ok=True)
    files = sorted(str(p) for p in Path(a.maps).iterdir() if p.suffix in (".csv", ".yaml", ".yml"))
    with Pool(a.workers) as pool:
        rows = sorted(pool.map(_one, [(f, str(out)) for f in files], chunksize=16), key=lambda r: r["map"])

    ok = [r for r in rows if r["legal"]]
    bad = [r for r in rows if not r["legal"]]
    for name, rs in (("index.csv", ok), ("rejected.csv", bad)):
        keys = list(dict.fromkeys(k for r in rows for k in r))
        with open(out / name, "w", newline="") as fh:
            w = csv.DictWriter(fh, fieldnames=keys)
            w.writeheader()
            w.writerows(rs)
    (out / "README.md").write_text(README.format(name=out.name, src=_rel(a.maps), n_ok=len(ok), n_all=len(rows),
                                                 n_bad=len(bad)))
    print(f"{len(ok)}/{len(rows)} legal maps -> {out}")
    print("rejected:", Counter(v for r in bad for v in str(r["violations"]).split(";") if v).most_common())


if __name__ == "__main__":
    main()
