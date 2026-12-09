"""Check every map in a folder against the FS track rules (fsg_eval.track_rules) and write a CSV.

    .venv/bin/python tools/check_maps.py --maps maps/001.Maps/csv --out results/map_legality.csv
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

from fsg_eval.maps import load_map              # noqa: E402
from fsg_eval.track_rules import check_track    # noqa: E402


def _one(path: str) -> dict:
    try:
        tm = load_map(path)
        return {"map": tm.name, **check_track(tm.track.left, tm.track.right, tm.track.centerline,
                                                 tm.cones.xy()[tm.cones.colors() >= 3]).to_dict()}
    except Exception as e:
        return {"map": Path(path).stem, "legal": False, "violations": f"load_error:{e}"}


def main(argv=None):
    ap = argparse.ArgumentParser()
    ap.add_argument("--maps", default=str(HERE.parent / "maps/001.Maps/csv"))
    ap.add_argument("--out", default=str(HERE.parent / "results/map_legality.csv"))
    ap.add_argument("--workers", type=int, default=max(1, (os.cpu_count() or 2) - 2))
    a = ap.parse_args(argv)
    files = sorted(str(p) for p in Path(a.maps).iterdir() if p.suffix in (".csv", ".yaml", ".yml"))
    with Pool(a.workers) as pool:
        rows = sorted(pool.map(_one, files, chunksize=16), key=lambda r: r["map"])
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    keys = list(dict.fromkeys(k for r in rows for k in r))
    with open(a.out, "w", newline="") as fh:
        w = csv.DictWriter(fh, fieldnames=keys)
        w.writeheader()
        w.writerows(rows)
    n_legal = sum(bool(r["legal"]) for r in rows)
    print(f"{len(rows)} maps, legal {n_legal} ({100 * n_legal / len(rows):.1f}%)")
    print(Counter(v for r in rows for v in str(r["violations"]).split(";") if v).most_common())
    print(f"-> {a.out}")


if __name__ == "__main__":
    main()
