# PathPlan: closed-loop evaluation of FSG driverless path planners

Drives a path planner (a ROS 2 node, run as built) around thousands of Formula Student cone maps under
simulated time, and scores every planning cycle and the driven lap with `fsg_eval`
(spec: [docs/fsg_path_evaluator_spec.md](docs/fsg_path_evaluator_spec.md)).

**New here? Read the [user manual](docs/user_manual.md)**: setup, the web UI (also from another computer),
the develop-and-evaluate workflow, adding a planner, reading results and troubleshooting.

```
fsg_eval/      evaluator library: 9 hard gates, soft metrics, score, profiles; map loading, FS track legality
sim/           closed-loop simulator and runners
  core.py        perception -> planner -> trajectory -> score -> drive, then score the lap
  run_eval.py    batch runner            python -m sim.run_eval --planner th11 ...
  check.py       quick check (3 maps)    python -m sim.check th11
  plot.py        diagnostic plot of one map run
planners/      planners under test: ROS 2 node adapter + TH11 (see planners/README.md)
ui/            web UI: run, analyze, inspect, evaluate, rules & metrics (see ui/README.md)
tools/         dataset tools: check_maps.py (legality), build_dataset.py
tests/         pytest suite
examples/      evaluator demo inputs (make_examples.py)
docs/          user manual, evaluator specification
maps/          raw maps (001.Maps/csv)
datasets/      evaluation datasets: fsg_001_legal/<map>/{cones,track,meta}.json (legal maps only)
results/       runs: <run>/{per_map.csv, summary.json, summary.md, plots/}; map_legality.csv
```

## Setup

```bash
python3 -m venv .venv && .venv/bin/pip install -e '.[test,yaml]'
.venv/bin/python -m pytest
```

Planners also need ROS 2 Humble and their built workspace (TH11: `~/TH11-Driverless/install`). The
`.venv` does not need ROS: the adapter starts the ROS side in its own sourced process.

## Use

```bash
.venv/bin/python ui/server.py                                        # web UI at http://127.0.0.1:8765
.venv/bin/python -m sim.check th11                                   # quick check, 3 maps
.venv/bin/python -m sim.run_eval --planner th11 --limit 500 --seed 0 --out results/th11_s500
.venv/bin/python -m sim.run_eval --planner th11 --config ~/TH11-Driverless/src/3_drive/path_plan/config/path_plan_trackdrive.yaml
.venv/bin/python -m sim.run_eval --planner th11 --noise 0.1 --miss 0.05                  # imperfect perception
```

`results/autox_full` is the reference run of TH11 `path_plan_autox.yaml` on all maps
(`summary_legal.md`: legal maps only).

### Dataset

```bash
.venv/bin/python tools/check_maps.py        # maps/001.Maps/csv -> results/map_legality.csv
.venv/bin/python tools/build_dataset.py     # legal maps -> datasets/fsg_001_legal
```

Legality follows the FS track rules (`fsg_eval/track_rules.py`):
- boundaries simple and not crossing each other
- width ≥ 3 m
- hairpin outer radius ≥ 4.5 m
- cone spacing ≤ 5 m (orange start cones close the gap at the start line)
- length 200–500 m
- sections of the track at least 1 m apart (our threshold, not a written rule)

9510 of the 10060 maps are legal.

## What is simulated

- **Map**: blue and yellow cones in track order are the ground-truth boundaries. The start pose is the
  centre of the orange cones, heading along the centerline.
- **Perception**: perfect by default: every cone within the planner's sense range (TH11: 55 m).
  Optionally a limited field of view, position noise, missed cones and unknown colours.
- **Path → trajectory**: path points ahead of the car (outside 1.2 rad behind, ≥ 2 m away, like the TH11
  profiler) are joined to the car with a cubic spline clamped to its heading, then resampled every 0.5 m.
  No smoothing is applied, so this measures the planner's raw output. Widths are rays to the boundaries
  the planner published (−1 where it gave none).
- **Vehicle**: an ideal tracker moves 1 m along the trajectory per cycle (10 Hz → 10 m/s).
- **Scores**: each cycle with `autocross_lap1` (jitter against the previous cycle). The lap trace from
  20 m to 20 m + track length is closed with a periodic spline and scored with `trackdrive_lap2`; T_ref is
  the same pipeline on the true centerline, with the TH11 profiler "stable" limits (v_max 15, a_lat 8,
  a_acc 12, a_brake 4).
- **Outcomes**: `lap_complete`, `off_track`, `no_path`, `error`, `timeout` (no lap after 2 track lengths).
- Caveat: many legal hairpins are tighter than the evaluator's κ_max (0.30 1/m). A lap curvature failure
  on such a map is the track's, not the planner's; the summary reports both counts.

## Evaluator CLI (single trajectory)

```bash
.venv/bin/python examples/make_examples.py
.venv/bin/python -m fsg_eval -t examples/data/oval_traj.json -c examples/data/oval_cones.json \
    --track examples/data/oval_track.json --profile trackdrive_lap2 -o report.json --plot out.png
```

Exit code: `0` all gates pass, `1` a gate failed, `2` input error. CSV inputs: trajectory columns
`s,x,y,yaw,curvature,w_left,w_right,v,a` (`--closed`/`--open`, `ds` inferred from `s` unless `--ds`),
cones `x,y,color`. Ground truth is JSON `{left: [[x,y]...], right: [...], closed: bool, centerline?: [...]}`.
Config (JSON/YAML) accepts any `EvalConfig` field, plus `vehicle: {...}` and partial `weights: {...}`
overrides on top of the chosen profile.

### Interpretation choices (where the spec is open)

- **Cone intrusion depth**: cone projected onto the path polyline; claimed widths interpolated at the foot
  point; depth = `min(w_left - l, w_right + l)`. Cones beyond the ends of an open path are outside.
- **Online w\* fallback**: nearest cone on each side within ±`online_window` (3 m) longitudinally.
- **Lap time**: segment time `2·ds/(v_i + v_{i+1})` (avoids 1/0 at standstill); open paths start at
  `vehicle.v_start`.
- **T_ref**: `--t-ref`/config, else profiled GT centerline; if neither, the lap-time term is 0.
  Being faster than T_ref is not rewarded (term clamped at 0); score clipped to [0, 100].
- **MarginPenalty** = fraction of points with `min(w_l, w_r) < W_car/2 + m_safety + 0.20` plus the worst
  point's deficit below that band edge, normalised by 0.20 m.
- **Width validity**: a side is invalid iff it equals `-1.0`; invalid sides are skipped by gates/metrics
  and count against completeness.
- Metrics with no data (e.g. no jitter frame) contribute 0 penalty and serialise as `null`.
- **Seam heading** is checked net of the expected turn `mean(kappa_0, kappa_-1) * seam_distance`, so loops
  whose start line sits in a curve are not penalised (identical to the spec on straights).
- A NaN/Inf input fails `sanity_monotonicity` and aborts the remaining gates/metrics.
