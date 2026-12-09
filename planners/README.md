# Planners: ROS 2 nodes under test

Every planner is a ROS 2 node, tested as built: the real binary from its workspace's `install/`, with its
parameter YAML, topics and TF. Nothing is recompiled or wrapped.

```
planners/
  base.py              planner interface (Observation -> PlanResult) and registry (finds planners/*.py)
  ros2_node.py         Ros2NodePlanner: adapter for any ROS 2 planner node
  ros2/bridge.py       its rclpy side, runs under the ROS Python with the workspace sourced
  ros2/fastdds_lockstep.xml   Fast DDS profile for fast delivery acks (used by the bridge only)
  th11.py              TH11 path_plan_autox_node (~/TH11-Driverless)
```

Run them with the simulator in `sim/` (CLI) or the web UI:

```bash
.venv/bin/python -m sim.check                    # list planners and their config files
.venv/bin/python -m sim.check th11               # 3 maps, prints the outcome of each
```

## Add a node

Copy `th11.py` to `planners/my_node.py` and set:

```python
class MyNode(Ros2NodePlanner):
    name = "my_node"
    description = "..."
    setup = ["/opt/ros/humble/setup.bash", "~/my_ws/install/setup.bash"]   # sourced before starting
    package, executable = "my_pkg", "my_planner_node"
    config_dir = Path("~/my_ws/src/my_pkg/config").expanduser()          # YAMLs offered as configs
    config_glob = "*.yaml"
    topics = {"cones": "/global_map",              # fsd_common_msgs/ConeArray in
              "path": "/planning/trajectory",      # fsd_common_msgs/PathNodeArray out
              "boundary": "/planning/boundary",    # optional ConeArray (blue = left, yellow = right)
              "cycle_done": "/finish",             # optional topic published at the start of every cycle
              "reset": "/reset"}                   # optional std_msgs/Empty, sent before every map
    sense_range = 55.0                             # cones within this distance are published
```

The config chosen in the UI or with `--config` is passed to the node as `--params-file`; its top-level key
sets the node name. After a C++ change, `colcon build` the workspace; YAML changes need no rebuild.

Optional hooks, where the node's outputs need interpreting (see `th11.py`):
- `classify(rep, cones)` returns the label of the mode used in a cycle (TH11: `bs` / `it`).
- `uses_boundary(source)` says whether the published boundary is a real corridor for that mode.
- `expects_boundary(cones)` says whether the node always publishes a boundary for these cones (then the
  bridge waits for it).

Requirements on the node:
- It plans on a timer that runs on the node clock (`rclcpp::create_timer(this, get_clock(), ...)`), so it
  follows `/clock`. A wall-clock timer would not.
- It reads the car pose from TF (`map` → `car_base`, configurable with `map_frame` / `car_frame`).
- Other message types need changes to `make_cones()` / `parse_path()` / `parse_boundary()` in
  `ros2/bridge.py`.

## How a node is run

- Each worker process starts its own node with `use_sim_time:=true`.
  - It runs in a private ROS domain (101 and up, `ROS_LOCALHOST_ONLY=1`), so a car stack on domain 0
    neither sees it nor is disturbed by it.
  - Node and bridge output goes to `results/ros2_logs/`.
- Each cycle is lockstep, so results don't depend on machine load:
  1. Publish the car TF and the cones.
  2. Wait until the node has processed them: a reliable ack, then a `get_parameters` service call as a
     barrier (rclcpp runs pending subscriptions before services).
  3. Advance `/clock` by one timer period (`period`, 0.1 s), so the node's planning timer fires exactly once.
  4. Read the path stamped with that time (and the boundary, if any).
- A cycle takes ~35 ms, mostly DDS round trips; the reported planning time `ms` is that round trip.
- Verified: the TH11 node reproduces, map for map, the full reference run in `results/autox_full`
  (`tests/test_planners.py` checks one map).

## Planner interface

`Ros2NodePlanner` implements the generic interface in `base.py`, which the simulator calls:
- `reset(map_name)` before every map.
- `plan(obs)` every cycle. `obs` has the car pose (`x, y, yaw`), the visible cones (`cones (N,2)`,
  `colors (N,)`: 1 blue, 2 yellow, 3 small orange, 4 big orange, 0 unknown), `t`, `frame`, `speed`.
- It returns a `PlanResult`:
  - `path (M,2)`: points to follow, in driving order.
  - `left`, `right (K,2)`: the boundaries the node believes in. These enable the corridor gates (width
    plausibility, cone intrusion, normal folding, corridor accuracy).
  - `source`: the mode label, counted in the results.
  - `ms` and `info`: shown per frame in the UI.
