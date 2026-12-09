"""Adapter that tests an unmodified ROS 2 planner node: the real binary, its parameter YAML, its topics.

The node runs under simulated time in a private ROS domain (one per worker process, never domain 0, localhost
only), so it cannot see or disturb a running car stack. planners/ros2/bridge.py (run with the workspace sourced)
publishes cones and the car TF each cycle, advances /clock by one timer period and waits for the node's path.
Everything is lockstep, so results do not depend on machine load.

Register a node with a few lines in planners/<name>.py (see planners/th11.py):

    from planners.ros2_node import Ros2NodePlanner

    class MyNode(Ros2NodePlanner):
        name = "my_node"
        setup = ["/opt/ros/humble/setup.bash", "~/my_ws/install/setup.bash"]
        package, executable = "my_pkg", "my_planner_node"
        topics = {"cones": "/global_map", "path": "/planning/trajectory", "boundary": "/planning/boundary"}

The config file chosen in the UI / --config is passed to the node as --params-file.
"""
from __future__ import annotations

import fcntl
import json
import os
import shlex
import subprocess
import tempfile
import threading
from pathlib import Path

import numpy as np

from .base import ROOT, Observation, PlannerBase, PlanResult

BRIDGE = Path(__file__).resolve().parent / "ros2" / "bridge.py"
LOG_DIR = ROOT / "results" / "ros2_logs"
DOMAIN_RANGE = range(101, 233)                 # private domains; 0 is the car's

# observation colour (UNKNOWN=0, BLUE=1, YELLOW=2, ORANGE_SMALL=3, ORANGE_BIG=4) -> fsd_common_msgs/Cone type
FSD_CONE_TYPE = np.array([2, 1, 0, 2, 3], dtype=int)
FSD_BLUE, FSD_YELLOW = 1, 0

_lock_files = []


def _claim_domain() -> int:
    """Hold an exclusive lock on one domain id for the lifetime of this process."""
    d = Path(tempfile.gettempdir()) / "pp_eval_ros_domains"
    d.mkdir(exist_ok=True)
    for dom in DOMAIN_RANGE:
        f = open(d / f"{dom}.lock", "w")
        try:
            fcntl.flock(f, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except OSError:
            f.close()
            continue
        _lock_files.append(f)
        return dom
    raise RuntimeError("no free ROS domain id (too many parallel workers?)")


class Ros2NodePlanner(PlannerBase):
    """Base for ROS 2 node planners. Subclasses set name, setup, package/executable and topics."""
    setup: list[str] = ["/opt/ros/humble/setup.bash"]       # scripts sourced before starting the bridge
    package: str = ""
    executable: str = ""
    executable_path: str = ""                               # alternative to package/executable
    node_name: str = ""                                     # remap if the YAML uses another node name
    topics: dict = {}                                       # cones, path, boundary, markers, cycle_done, reset
    map_frame, car_frame = "map", "car_base"
    period = 0.1                                            # the node's planning timer period [s]
    params: dict = {}                                       # extra -p overrides
    env: dict = {"RMW_IMPLEMENTATION": "rmw_fastrtps_cpp",
                 "FASTRTPS_DEFAULT_PROFILES_FILE": str(BRIDGE.parent / "fastdds_lockstep.xml")}
    timeout = 3.0
    settle = 0.003
    cone_type = FSD_CONE_TYPE
    left_type, right_type = FSD_BLUE, FSD_YELLOW

    def __init__(self, config_path=None):
        if not config_path:
            config_path = self.default_config()
        super().__init__(None)                              # the config is the node's ROS YAML, not ours
        self.config_path = config_path
        self.domain = _claim_domain()
        LOG_DIR.mkdir(parents=True, exist_ok=True)
        self.log_file = str(LOG_DIR / f"{self.name}_{os.getpid()}.log")
        cfg = {"package": self.package, "executable": self.executable, "executable_path": self.executable_path,
               "node_name": self.node_name, "params_file": str(Path(config_path).expanduser()) if config_path else "",
               "params": self.params, "topics": self.topics, "map_frame": self.map_frame,
               "car_frame": self.car_frame, "period": self.period, "timeout": self.timeout,
               "settle": self.settle, "log_file": self.log_file}
        src = " && ".join(f"source {shlex.quote(str(Path(s).expanduser()))}" for s in self.setup)
        env = {k: v for k, v in os.environ.items()
               if not k.startswith(("PYTHON", "VIRTUAL_ENV", "AMENT_", "COLCON_", "ROS_", "RMW_", "FASTRTPS_"))}
        env["PATH"] = ":".join(p for p in env.get("PATH", "").split(":") if ".venv" not in p)
        script = (f"{src} && export ROS_DOMAIN_ID={self.domain} ROS_LOCALHOST_ONLY=1 "
                  + " ".join(f"{k}={shlex.quote(str(v))}" for k, v in self.env.items())
                  + f" && exec python3 {shlex.quote(str(BRIDGE))} {shlex.quote(json.dumps(cfg))}")
        self._err = open(self.log_file, "a")
        self._proc = subprocess.Popen(["bash", "-c", script], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                      stderr=self._err, text=True, bufsize=1, env=env)
        self._io = threading.Lock()
        first = self._read()
        if not first.get("ok"):
            self.close()
            raise RuntimeError(f"{self.name}: {first.get('error')} (log: {self.log_file})")

    @classmethod
    def default_config(cls):
        return super().default_config()

    def _read(self) -> dict:
        line = self._proc.stdout.readline()
        if not line:
            raise RuntimeError(f"ROS bridge exited (code {self._proc.poll()}); see {self.log_file}")
        return json.loads(line)

    def _call(self, **req) -> dict:
        with self._io:
            self._proc.stdin.write(json.dumps(req) + "\n")
            self._proc.stdin.flush()
            rep = self._read()
        if not rep.get("ok"):
            raise RuntimeError(f"{self.name}: {rep.get('error')} (log: {self.log_file})")
        return rep

    def reset(self, map_name: str) -> None:
        self._call(op="reset", map=map_name)

    def plan(self, obs: Observation) -> PlanResult:
        types = self.cone_type[np.clip(obs.colors, 0, len(self.cone_type) - 1)]
        cones = [[float(c[0]), float(c[1]), int(t)] for c, t in zip(obs.cones, types)]
        rep = self._call(op="plan", x=obs.x, y=obs.y, yaw=obs.yaw, cones=cones,
                         expect_boundary=self.expects_boundary(cones))
        if not rep.get("path"):
            return PlanResult.empty("none", ms=rep["ms"], cycle_ran=rep.get("cycle_ran"))
        path = np.asarray(rep["path"], float)
        left = right = None
        b = rep.get("boundary")
        src = self.classify(rep, cones)
        if b and self.uses_boundary(src):
            b = np.asarray(b, float)
            left, right = b[b[:, 2] == self.left_type, :2], b[b[:, 2] == self.right_type, :2]
            left, right = (left if len(left) >= 2 else None), (right if len(right) >= 2 else None)
        return PlanResult(path=path, left=left, right=right, source=src, ms=rep["ms"],
                          info={"nodes": len(path), "domain": self.domain})

    # hooks for node-specific behaviour
    def expects_boundary(self, cones: list):
        """True if the node always publishes a boundary for these cones (the bridge then waits for it), False if
        never, None if unknown (short grace period)."""
        return None if self.topics.get("boundary") else False

    def classify(self, rep: dict, cones: list) -> str:
        return "main"

    def uses_boundary(self, source: str) -> bool:
        return True

    def close(self):
        p = getattr(self, "_proc", None)
        if p and p.poll() is None:
            try:
                p.stdin.write(json.dumps({"op": "quit"}) + "\n")
                p.stdin.flush()
                p.wait(5)
            except Exception:
                p.kill()

    def __del__(self):
        try:
            self.close()
        except Exception:
            pass
