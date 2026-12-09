"""Loader for the cone-map dataset in ``maps/<set>/{csv,yaml,png}`` (``x,y,color`` with color in
{blue, yellow, orange}; blue and yellow cones listed in track order, 4 big orange cones at start/finish).

Produces the evaluator's ConeMap, a closed GroundTruthTrack (left = blue, right = yellow, oriented so
blue is on the left of the driving direction), a reference centerline starting at the start line, and
the start pose."""
from __future__ import annotations

import csv
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from .geometry import project_points, resample_polyline
from .models import Cone, ConeColor, ConeMap, GroundTruthTrack

_COLOR = {"blue": ConeColor.BLUE, "yellow": ConeColor.YELLOW, "orange": ConeColor.ORANGE_BIG,
          "orange_big": ConeColor.ORANGE_BIG, "orange_small": ConeColor.ORANGE_SMALL, "big_orange": ConeColor.ORANGE_BIG,
          "small_orange": ConeColor.ORANGE_SMALL}


@dataclass
class TrackMap:
    name: str
    cones: ConeMap
    track: GroundTruthTrack          # closed; centerline starts at the start line, in driving order
    start: tuple[float, float, float]  # x, y, yaw
    length: float                    # centerline length [m]


def _round(a, nd=4):
    return [[round(float(x), nd), round(float(y), nd)] for x, y in np.asarray(a)]


def save_dataset_map(tm: TrackMap, out_dir: str | Path, meta: dict | None = None) -> Path:
    """Write one map in the evaluator's input protocol: ``cones.json`` (ConeMap), ``track.json``
    (GroundTruthTrack: blue=left, yellow=right, oriented in driving direction, centerline from the start
    line) and ``meta.json`` (start pose, length and any extra metadata)."""
    import json
    d = Path(out_dir) / tm.name
    d.mkdir(parents=True, exist_ok=True)
    cones = {"cones": [{"x": round(c.x, 4), "y": round(c.y, 4), "color": int(c.color)} for c in tm.cones.cones]}
    track = {"left": _round(tm.track.left), "right": _round(tm.track.right), "closed": True,
             "centerline": _round(tm.track.centerline)}
    m = {"name": tm.name, "start": {"x": round(tm.start[0], 4), "y": round(tm.start[1], 4), "yaw": round(tm.start[2], 6)},
         "length": round(tm.length, 3), **(meta or {})}
    (d / "cones.json").write_text(json.dumps(cones, separators=(",", ":")))
    (d / "track.json").write_text(json.dumps(track, separators=(",", ":")))
    (d / "meta.json").write_text(json.dumps(m, indent=1))
    return d


def load_dataset_map(map_dir: str | Path) -> TrackMap:
    """Inverse of :func:`save_dataset_map`."""
    import json
    d = Path(map_dir)
    m = json.loads((d / "meta.json").read_text())
    cones = ConeMap.from_dict(json.loads((d / "cones.json").read_text()))
    track = GroundTruthTrack.from_dict(json.loads((d / "track.json").read_text()))
    st = m["start"]
    return TrackMap(m.get("name", d.name), cones, track, (st["x"], st["y"], st["yaw"]), float(m["length"]))


def load_any(path: str | Path) -> TrackMap:
    """A raw map file (csv/yaml) or a dataset map directory."""
    p = Path(path)
    return load_dataset_map(p) if p.is_dir() else load_map(p)


def _read(path: Path) -> list[tuple[float, float, str]]:
    if path.suffix in (".yaml", ".yml"):
        import yaml
        d = yaml.safe_load(path.read_text())
        return [(float(c["x"]), float(c["y"]), str(c["color"]).lower()) for c in d["cones"]]
    with open(path, newline="") as f:
        return [(float(r["x"]), float(r["y"]), r["color"].strip().lower()) for r in csv.DictReader(f)]


def _centerline(left: np.ndarray, right: np.ndarray, ds: float = 0.5) -> np.ndarray:
    """Midpoints between the dense left boundary and its nearest point on the right boundary."""
    L = resample_polyline(left, ds, closed=True)
    R = resample_polyline(right, 0.25, closed=True)
    proj = project_points(L, R, closed=True)
    Rc = np.vstack([R, R[:1]])
    foot = Rc[proj.seg] + proj.t[:, None] * (Rc[proj.seg + 1] - Rc[proj.seg])
    return resample_polyline(0.5 * (L + foot), ds, closed=True)


def load_map(path: str | Path) -> TrackMap:
    path = Path(path)
    rows = _read(path)
    cones = ConeMap([Cone(x, y, _COLOR.get(c, ConeColor.UNKNOWN)) for x, y, c in rows])
    blue = np.array([(x, y) for x, y, c in rows if c == "blue"])
    yellow = np.array([(x, y) for x, y, c in rows if c == "yellow"])
    orange = np.array([(x, y) for x, y, c in rows if c.startswith("orange") or c.endswith("orange")])
    if len(blue) < 3 or len(yellow) < 3:
        raise ValueError(f"{path.name}: need >= 3 blue and yellow cones")

    cl = _centerline(blue, yellow)
    # Orientation: drive so that blue cones lie left of the centerline direction.
    if np.median(project_points(blue, cl, closed=True).lateral) < 0:
        blue, yellow, cl = blue[::-1], yellow[::-1], cl[::-1]

    if len(orange):
        sx, sy = orange.mean(0)
    else:                                                # no start cones: use first blue/yellow pair
        sx, sy = 0.5 * (blue[0] + yellow[np.argmin(np.linalg.norm(yellow - blue[0], axis=1))])
    i0 = int(np.argmin(np.linalg.norm(cl - [sx, sy], axis=1)))
    cl = np.roll(cl, -i0, axis=0)
    d = cl[1] - cl[0]
    yaw = float(np.arctan2(d[1], d[0]))
    length = float(np.linalg.norm(np.diff(np.vstack([cl, cl[:1]]), axis=0), axis=1).sum())
    track = GroundTruthTrack(left=blue, right=yellow, closed=True, centerline=cl)
    return TrackMap(path.stem, cones, track, (float(sx), float(sy), yaw), length)
