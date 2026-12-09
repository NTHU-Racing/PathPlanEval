"""TH11 path_plan_autox_node, the real ROS 2 binary (~/TH11-Driverless/install/path_plan/lib/path_plan/).

Nothing is recompiled or wrapped: this runs exactly what the car runs, with its parameter YAML, through its
topics and TF, under simulated time. Rebuild the TH11 workspace (colcon) after C++ changes.
"""
from __future__ import annotations

from pathlib import Path

import numpy as np

from .ros2_node import FSD_BLUE, FSD_YELLOW, Ros2NodePlanner

TH11 = Path.home() / "TH11-Driverless"


class TH11Autox(Ros2NodePlanner):
    name = "th11"
    description = "TH11 path_plan_autox_node, the real ROS 2 binary (sim time, private domain)"
    config_dir = TH11 / "src/3_drive/path_plan/config"
    config_glob = "path_plan_*.yaml"
    setup = ["/opt/ros/humble/setup.bash", str(TH11 / "install/setup.bash")]
    package, executable = "path_plan", "path_plan_autox_node"
    node_name = "path_plan_autox_node"              # overridden by the YAML's top-level key
    topics = {"cones": "/global_map", "path": "/planning/trajectory", "boundary": "/planning/boundary",
              "markers": "/planning/boundary_left_markers", "cycle_done": "/finish", "reset": "/reset"}
    sense_range = 55.0                              # the node filters cones itself (max_cone_distance_m)

    @classmethod
    def default_config(cls):
        return str(cls.config_dir / "path_plan_autox.yaml")

    def __init__(self, config_path=None):
        config_path = config_path or self.default_config()
        # the YAML's top-level key is the node name it configures; run the node under that name
        try:
            import yaml
            keys = [k for k, v in (yaml.safe_load(open(config_path)) or {}).items()
                    if isinstance(v, dict) and "ros__parameters" in v]
            if keys and keys[0] != "/**":
                self.node_name = keys[0].lstrip("/")
            d = yaml.safe_load(open(config_path))[keys[0]]["ros__parameters"]
            self.sense_range = float(d.get("max_cone_distance_m", self.sense_range))
        except Exception:
            pass
        super().__init__(config_path)

    def expects_boundary(self, cones):
        # bs publishes its chains (a >= 5 m midline needs them), the IT fallback all blue/yellow cones
        return any(c[2] in (FSD_BLUE, FSD_YELLOW) for c in cones)

    def classify(self, rep, cones):
        """Beam search (bs) publishes its boundary chains and their markers; the IT fallback republishes all
        blue/yellow cones as the 'boundary' and no markers."""
        if rep.get("markers"):
            return "bs"
        b = rep.get("boundary")
        if b is None:
            return "bs"                             # bs with empty chains publishes nothing
        allc = [c for c in cones if c[2] == FSD_BLUE] + [c for c in cones if c[2] == FSD_YELLOW]
        same = len(b) == len(allc) and np.allclose(np.asarray(b, float)[:, :2],
                                                   np.asarray(allc, float)[:, :2]) if allc else not b
        return "it" if same else "bs"

    def uses_boundary(self, source):
        return source == "bs"
