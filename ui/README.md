# Evaluation UI

A local web UI for the whole evaluation workflow. It uses only the Python standard library plus the
project's `.venv`, with no extra installs and no internet access.

```bash
.venv/bin/python ui/server.py            # open http://127.0.0.1:8765   (--port to change)
```

Restart the server after you change Python code (`ui/*.py`, `fsg_eval`, `sim`, `planners`). A planner
C++ change only needs a colcon build of its ROS workspace, then **Reload planners** (each run starts the
node fresh). Frontend files are re-read on every page load.

## Pages

1. **Run evaluation**: start `sim/run_eval.py` from the page for any planner in `planners/`
   (see [planners/README.md](../planners/README.md)).
   - Choose the planner and its config file, the maps (a legal dataset or a raw folder), all maps or
     a seeded random sample, step size, workers, perception (range, field of view, noise, missed
     cones) and how many diagnostic plots to make. The page estimates how long the run will take.
   - **Reload planners** picks up new or edited planner files without restarting the server.
   - Jobs run as background processes, with progress, ETA and Cancel. Each writes to
     `results/<name>/` (including `run.log`). Finished runs are listed with headline numbers.
2. **Analyze results**: one run, optionally compared with another.
   - Three questions: *Can it drive the track?* (lap completion), *Is the driven lap good?* (lap gates,
     lap score, T_lap/T_ref) and *Is every planning cycle valid?* (frame pass, frame score, planning
     time).
   - Key findings in plain language. For example, curvature failures caused by the track itself are
     separated from those caused by the planner.
   - Gate-failure bars: click one to filter the map table to maps failing that gate.
   - Histograms of per-map results.
   - A sortable map table. Click a row to replay that map.
   - Comparisons use only the maps both runs evaluated.
   - Filters: legality, outcome, lap result, gate, name.
3. **Inspect a map**: closed-loop replay of one map with any planner, config and perception setting,
   planning cycle by planning cycle.
   - The planned path is green where it passes and red where a gate fails. The map also shows the
     corridor the planner claims, its nodes and boundary chains, and the car.
   - Click a gate to circle its failing points.
   - A score strip, curvature and width charts, and a Lap view for the whole driven lap.
   - Keys: ←/→ frame, space play, N next failing frame, F fit.
4. **Evaluate trajectory**: score any planner's `trajectory.json` against a dataset map, or against
   uploaded `cones.json` / `track.json`. File formats are shown on the page.

**Rules & metrics**: what every gate, metric, penalty, profile, legality rule and simulation setting
means. Limits and weights come from the live `EvalConfig` / `PRESETS` / `track_rules` values. Every ⓘ
in the UI links into this page, and hovering a gate, metric or column shows a short explanation.

## Code

- `server.py`: HTTP server and JSON API.
  - Read: `/api/config`, `/api/reference`, `/api/maps`, `/api/map`, `/api/run`, `/api/plot`,
    `/api/locate`.
  - Actions: `/api/simulate`, `/api/evaluate`.
  - Jobs: `/api/jobs` (GET to list, POST to start), `/api/jobs/cancel`.
- `reference.py`: the structured explanations behind the Rules & metrics page.
- `static/`: `index.html`, `app.js`, `style.css`.
