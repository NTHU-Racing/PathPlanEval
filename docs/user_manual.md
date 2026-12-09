# PathPlan user manual

How to evaluate a path-planning ROS 2 node on thousands of Formula Student maps, read the results, and
use them to improve the planner.

**Contents**
1. [What it does](#1-what-it-does)
2. [Setup](#2-setup)
3. [Opening the web UI](#3-opening-the-web-ui)
4. [Workflow: develop and evaluate a planner](#4-workflow-develop-and-evaluate-a-planner)
5. [Adding a new planner](#5-adding-a-new-planner)
6. [Web UI guide](#6-web-ui-guide)
7. [Command line reference](#7-command-line-reference)
8. [Reading the results](#8-reading-the-results)
9. [Troubleshooting](#9-troubleshooting)

---

## 1. What it does

PathPlan runs your planner node, the real binary from your ROS workspace with its parameter YAML,
in closed loop on each map:

1. **Perception:** the cones within sensing range are published on the node's cone topic, and the car
   pose is sent as TF.
2. **Planning:** simulated time is advanced by one timer period, so the node plans exactly once.
3. **Scoring:** the returned path becomes a trajectory, which `fsg_eval` scores against 9 hard gates
   and the soft metrics. This is a *frame*.
4. **Driving:** the car moves 1 m along the trajectory, and the loop repeats until the lap is done,
   the car leaves the track, or the planner returns no path.
5. **Lap scoring:** the driven lap is scored as a whole.

Each map gets an **outcome** (did it drive the lap), a **lap score** (how good the driven line was)
and a **frame pass rate** (how many single planning cycles were valid). Because of the lockstep
timing, results do not depend on machine load: the same input gives the same result.

The dataset `datasets/fsg_001_legal` has 9510 maps that follow the FS track rules. The reference run
of TH11 on them is in `results/autox_full`.

## 2. Setup

Requirements on the evaluation machine (Linux):
- Python ≥ 3.10.
- ROS 2 Humble at `/opt/ros/humble`.
- The planner's workspace, built, e.g. `~/TH11-Driverless/install`.

```bash
git clone https://github.com/NTHU-Racing/PathPlanEval.git PathPlan
cd PathPlan
python3 -m venv .venv && .venv/bin/pip install -e '.[test,yaml]'
.venv/bin/python -m pytest                     # should end with "passed"
.venv/bin/python -m sim.check th11             # 3 maps with the real TH11 node
```

The `.venv` does not need ROS. PathPlan starts the ROS side in its own process with the workspace
sourced.

Build your planner workspace in **Release**. Without a build type, colcon compiles with no
optimisation, which makes planning (and the evaluation) about 1.5× slower and does not match the car:

```bash
colcon build --cmake-args -DCMAKE_BUILD_TYPE=Release
```

## 3. Opening the web UI

Start the server on the evaluation machine:

```bash
.venv/bin/python ui/server.py --port 8766
```

Then open http://127.0.0.1:8766 on that machine. Stop the server with Ctrl+C.

To keep it running after you close the terminal:

```bash
setsid nohup .venv/bin/python ui/server.py --port 8766 > results/ui_server.log 2>&1 < /dev/null &
pkill -f "ui/server.py --port 8766"            # to stop it later
```

### From another computer (e.g. a Mac)

The server only listens on the evaluation machine itself, so connect through an SSH tunnel. On your
own computer:

```bash
ssh -N -L 8766:localhost:8766 <user>@<evaluation-machine>
```

Keep this running and open http://localhost:8766 in your browser.

If the tunnel prints `channel 2: open failed: connect failed: Connection refused`, the tunnel works but
the UI server is not running on the evaluation machine. Start it as shown above.

Restart the server after you change Python code (`ui/`, `fsg_eval/`, `sim/`, `planners/`). A C++
change to the planner only needs a colcon build: every run starts the node fresh.

## 4. Workflow: develop and evaluate a planner

```
edit C++ / YAML ──► colcon build ──► sim.check (3 maps) ──► sample run (500 maps)
      ▲                                                            │
      └──── inspect failing maps in the UI ◄── Analyze results ◄───┘
                                     … when it looks good: full run (9510 maps)
```

1. **Change the planner.** Edit the node in your workspace and run `colcon build`. A YAML parameter
   change needs no rebuild.
2. **Quick check.**
   ```bash
   .venv/bin/python -m sim.check th11
   ```
   This prints the outcome of 3 maps in about a minute. If it fails here, look at the log it names
   (see [Troubleshooting](#9-troubleshooting)).
3. **Sample run.** Always use the same `--limit` and `--seed`, so runs compare the same maps:
   ```bash
   .venv/bin/python -m sim.run_eval --planner th11 --limit 500 --seed 0 --out results/th11_myidea
   ```
   You can also start this from the UI page **Run evaluation**.
4. **Analyze.** In **Analyze results**, choose your run and *Compare with* the previous one (or
   `autox_full`). Look at the three questions, the findings and the gate-failure bars.
5. **Inspect.** Click a failing map in the table. **Inspect a map** replays it frame by frame and
   shows which gate fails where. Fix, rebuild, repeat.
6. **Full run.** Once the sample looks good, evaluate all maps:
   ```bash
   .venv/bin/python -m sim.run_eval --planner th11 --out results/th11_full
   ```
   This takes about 1.5–2.5 h on 26 workers (≈ 2.8 M planning cycles).

To compare parameter sets, run the same planner with different `--config` files and compare the runs.

## 5. Adding a new planner

A planner is any ROS 2 node that meets these requirements:

| | Requirement |
|---|---|
| Input | Cones: `fsd_common_msgs/ConeArray` (types YELLOW 0, BLUE 1, ORANGE 2, ORANGE_BIG 3). Car pose: TF `map → car_base` |
| Output | Path: `fsd_common_msgs/PathNodeArray`, in driving order. Optional boundary: `ConeArray`, blue = left, yellow = right (enables the corridor gates) |
| Timer | Plans on a timer on the **node clock**: `rclcpp::create_timer(this, get_clock(), period, cb)`. A wall-clock timer will not follow simulated time |
| Parameters | A YAML file; its top-level key is the node name |

Then add one adapter file to PathPlan. Copy `planners/th11.py` to `planners/my_node.py` and change:

```python
class MyNode(Ros2NodePlanner):
    name = "my_node"                                   # the name you use in the CLI and UI
    description = "My planner"
    setup = ["/opt/ros/humble/setup.bash", "~/my_ws/install/setup.bash"]
    package, executable = "my_pkg", "my_planner_node"
    config_dir = Path("~/my_ws/src/my_pkg/config").expanduser()
    config_glob = "*.yaml"
    topics = {"cones": "/global_map", "path": "/planning/trajectory",
              "boundary": "/planning/boundary",        # optional
              "cycle_done": "/finish",                 # optional: published at the start of each cycle
              "reset": "/reset"}                       # optional: std_msgs/Empty, sent before every map
    sense_range = 55.0
```

Remove TH11's `classify` / `expects_boundary` / `uses_boundary` methods unless your node needs
them. [planners/README.md](../planners/README.md) explains these hooks.

Check it:

```bash
.venv/bin/python -m sim.check                  # my_node should be listed
.venv/bin/python -m sim.check my_node
```

In the UI, click **Reload planners** on the Run evaluation page; no server restart is needed.

## 6. Web UI guide

The sidebar follows the workflow. Hover any gate, metric or column name for a short explanation;
every ⓘ links to **Rules & metrics**.

### 1 · Run evaluation
Starts `sim.run_eval` in the background.
- **Planner** and **Config:** the node and its parameter YAML.
- **Maps:** a dataset or a raw folder; all maps, or a random sample (size and seed).
- **Step** (m per cycle), **workers**, **perception** (range, field of view, noise, missed cones,
  unknown colours), and the number of diagnostic plots.

The page estimates the run time. Running jobs show progress, ETA and **Cancel**. Each job writes
`results/<name>/` including `run.log`.

### 2 · Analyze results
One run, optionally compared with another (only maps both runs evaluated are compared).
- **Three questions:** *Can it drive the track?* (lap completion), *Is the driven lap good?* (lap
  gates, lap score, T_lap/T_ref), *Is every planning cycle valid?* (frame pass rate, frame score,
  planning time).
- **Findings** in plain language, e.g. curvature failures caused by the track itself rather than the
  planner.
- **Gate-failure bars:** click a bar to filter the map table to maps failing that gate.
- **Map table:** sortable and filterable (legality, outcome, lap result, gate, name). Click a row to
  open the map in Inspect.

### 3 · Inspect a map
Runs a planner live on one map and replays it.
1. Pick a map from the list (filter by name), then choose the planner, config, step and perception.
2. Click **Run planner** (about 5–20 s).
3. Step through the frames:
   - The planned path is green where it passes and red where a gate fails.
   - The map also shows the corridor the planner claims, its nodes, its boundary chains and the car.
   - Click a gate in the report to circle its failing points.
   - **Lap** shows the whole driven lap and its score.

Keys: ←/→ frame, space play/pause, N next failing frame, F fit view.

### 4 · Evaluate trajectory
Scores a single `trajectory.json` (from any source) against a dataset map, or against uploaded
`cones.json` / `track.json`. The file formats are shown on the page.

### Rules & metrics
Reference for every gate, metric, penalty, profile, track-legality rule and simulation setting. The
numbers shown are the live values from the code.

## 7. Command line reference

All commands are run from the repository root.

### `python -m sim.check [planner]`
Quick check on a few maps. Without a planner, it lists the available planners and their configs.

| Option | Meaning |
|---|---|
| `--config FILE` | parameter YAML (default: the planner's default) |
| `--maps N` | number of maps (default 3) |
| `--source DIR` | maps folder (default: the legal dataset) |
| `--seed N` | which maps are picked |

### `python -m sim.run_eval`
Batch evaluation.

| Option | Default | Meaning |
|---|---|---|
| `--planner NAME` | `th11` | planner name, or `path/to/file.py:ClassName` |
| `--config FILE` | planner default | parameter YAML (alias `--params`) |
| `--maps DIR` | legal dataset | dataset folder or folder of raw map CSVs |
| `--out DIR` | `results/<planner>_<time>` | output folder |
| `--limit N` | all | random sample of N maps |
| `--seed N` | 0 | sample seed |
| `--step M` | 1.0 | metres driven per planning cycle (higher = faster run, less realistic) |
| `--workers N` | CPUs − 2 | parallel workers, each with its own node |
| `--plots N` | 12 | diagnostic plots of the worst maps |
| `--sense-range M` | planner's (55) | perception range |
| `--fov DEG` | 360 | field of view centred on the heading |
| `--noise M` | 0 | cone position noise (std-dev) |
| `--miss P` | 0 | probability a cone is missed in a frame |
| `--unknown-color P` | 0 | probability a cone's colour is unknown |

Examples:
```bash
.venv/bin/python -m sim.run_eval --planner th11 --limit 500 --seed 0 --out results/th11_s500
.venv/bin/python -m sim.run_eval --planner th11 --config ~/TH11-Driverless/src/3_drive/path_plan/config/path_plan_trackdrive.yaml
.venv/bin/python -m sim.run_eval --planner th11 --noise 0.1 --miss 0.05 --fov 120
```

### `python -m fsg_eval`
Scores one trajectory file without a simulation. See the main [README](../README.md#evaluator-cli-single-trajectory).
Exit code 0 means all gates pass, 1 a gate failed, 2 an input error.

### Dataset tools
```bash
.venv/bin/python tools/check_maps.py        # maps/001.Maps/csv -> results/map_legality.csv
.venv/bin/python tools/build_dataset.py     # legal maps -> datasets/fsg_001_legal
```

## 8. Reading the results

Each run folder `results/<run>/` contains:

| File | Content |
|---|---|
| `summary.md` | human-readable summary (start here) |
| `summary.json` | the same, machine-readable, with the run settings |
| `per_map.csv` | one row per map (columns below) |
| `plots/` | diagnostic plots of the worst maps |
| `run.log` | progress log (runs started from the UI) |

Main `per_map.csv` columns:
- `outcome`:
  - `lap_complete`: the car finished the lap;
  - `off_track`: the car left the track;
  - `no_path`: the planner returned no path;
  - `timeout`: no lap after 2 track lengths;
  - `error`: the planner crashed or did not answer.
- `frames`, `frame_pass`, `frame_pass_rate`, `frame_score_mean`: per-cycle results.
- `fail_<gate>`: the number of frames failing each hard gate.
- `plan_ms_mean`, `plan_ms_max`: planning round-trip time.
- `lap_passed`, `lap_score`, `lap_t_lap`, `lap_t_ref`, `lap_failed_gates`: results for the driven lap.
- `worst_frame`, `worst_frame_failed`: where to look first in Inspect.

What the numbers mean:
- **Frame scores are strict.** Each frame is scored as if the car would drive that path. A frame
  fails if any hard gate fails (curvature limit, cone clearance, corridor plausibility, …), and its
  score is then 0. TH11's reference passes about 50 % of frames, mostly failing `max_curvature`.
- **Track curvature vs planner curvature.** Many legal hairpins are tighter than the evaluator's
  κ_max of 0.30 1/m. A lap `max_curvature` failure on such a map is the track's fault, not the
  planner's. `summary.md` reports both counts.
- **T_lap/T_ref < 1** means the driven line is faster than the profiled centerline. Being faster is
  not rewarded beyond the reference.

## 9. Troubleshooting

| Symptom | Cause and fix |
|---|---|
| SSH tunnel: `connect failed: Connection refused` | The UI server is not running on the evaluation machine. Start it (section 3). |
| **Run planner** does nothing | Pick a map from the list first. Planner errors show under the button. |
| `ROS bridge exited` / planner `error` outcome | Read the log named in the message, in `results/ros2_logs/<planner>_<pid>.log`. It contains the node's own output. |
| Node not found | The workspace is not built, or `setup` / `package` / `executable` in the adapter are wrong. Check `ros2 run <package> <executable>` works in a sourced shell. |
| Every frame is `no_path` | The node timer is on wall time, or the topic names in `topics` do not match the node. |
| Corridor gates never fire | The node publishes no boundary, or `topics["boundary"]` is missing. |
| Changes have no effect | Python code: restart the UI server. C++: `colcon build` (Release). YAML: nothing to do, but check the UI uses the right config. |
| Evaluation too slow | Build the planner in Release; use `--limit` while iterating; `--step 2` halves the cycles (but drives faster than the default). |
| Does it disturb the car or other ROS nodes? | No. Each worker uses a private ROS domain (101 and up) with `ROS_LOCALHOST_ONLY=1`. |
