# fsg_001_legal

Evaluation dataset built by `tools/build_dataset.py` from `maps/001.Maps/csv`:
9510 FS-legal maps out of 10060 (550 rejected, see `rejected.csv`).

One directory per map, in the `fsg_eval` input protocol (REP-103, SI units, CCW-positive yaw):

- `cones.json`: ConeMap `{"cones": [{"x", "y", "color"}]}` with color BLUE=1, YELLOW=2,
  ORANGE_SMALL=3, ORANGE_BIG=4.
- `track.json`: GroundTruthTrack `{"left", "right", "closed", "centerline"}`. Left is blue and right
  is yellow, both ordered in the driving direction. The centerline starts at the start line.
- `meta.json`: `name`, `start` pose `{x, y, yaw}` (centre of the orange cones, heading along the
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
