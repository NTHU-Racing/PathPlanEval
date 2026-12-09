"""Planner plug-in interface: registry, simulator and the bundled planners."""
from pathlib import Path

import numpy as np
import pytest

from fsg_eval import synthetic as syn
from fsg_eval.maps import TrackMap
from fsg_eval.models import GroundTruthTrack
from planners import base
from planners.base import Observation, PlannerBase, PlanResult
from sim.core import SimConfig, build_trajectory, observe, run_map

ROOT = Path(__file__).resolve().parents[1]


def oval_map() -> TrackMap:
    """Oval track (cones every ~3 m) as a TrackMap, start on the bottom straight heading +x."""
    _, cones, track = syn.oval(half_width=1.75)          # starts mid-straight at the origin, heading +x
    cl = track.centerline[::5]                              # 0.5 m spacing
    length = float(np.linalg.norm(np.diff(np.vstack([cl, cl[:1]]), axis=0), axis=1).sum())
    tr = GroundTruthTrack(left=track.left, right=track.right, closed=True, centerline=cl)
    return TrackMap("oval", cones, tr, (float(cl[0, 0]), float(cl[0, 1]), 0.0), length)


class FollowCenterline(PlannerBase):
    """Test planner: returns the ground-truth centerline ahead (an 'oracle')."""
    name = "_oracle"

    def __init__(self, tm):
        super().__init__(None)
        self.cl = tm.track.centerline

    def plan(self, obs):
        i = int(np.argmin(np.hypot(self.cl[:, 0] - obs.x, self.cl[:, 1] - obs.y)))
        idx = (i + np.arange(0, 40, 2)) % len(self.cl)
        return PlanResult(path=self.cl[idx], w_left=np.full(len(idx), 1.75), w_right=np.full(len(idx), 1.75))


def test_registry_lists_planners_not_framework_modules():
    reg = base.discover()
    assert "th11" in reg or "th11" in base.planner_errors()
    assert not {"base", "ros2_node"} & set(reg)


def test_oracle_completes_lap_and_passes():
    tm = oval_map()
    r = run_map(tm, FollowCenterline(tm), SimConfig())
    assert r.outcome == "lap_complete"
    assert r.lap and r.lap["passed"]
    assert r.frame_pass / r.frames > 0.9


def test_per_point_widths_are_used():
    tm = oval_map()
    p = FollowCenterline(tm)
    x, y, yaw = tm.start
    traj = build_trajectory(p.plan(Observation(x, y, yaw, np.zeros((0, 2)), np.zeros(0, int))), x, y, yaw, SimConfig())
    assert np.allclose(traj.array("w_left")[1:], 1.75, atol=1e-6)


def test_perception_range_fov_and_noise():
    tm = oval_map()
    x, y, yaw = tm.start
    rng = np.random.default_rng(0)
    full = observe(tm, (x, y, yaw), SimConfig(), 1e9, rng, 0)
    near = observe(tm, (x, y, yaw), SimConfig(), 10.0, rng, 0)
    front = observe(tm, (x, y, yaw), SimConfig(fov_deg=90), 1e9, rng, 0)
    noisy = observe(tm, (x, y, yaw), SimConfig(pos_noise=0.2), 1e9, rng, 0)
    assert len(near.cones) < len(full.cones) and len(front.cones) < len(full.cones)
    assert np.all(np.hypot(near.cones[:, 0] - x, near.cones[:, 1] - y) <= 10.0)
    assert not np.allclose(noisy.cones, full.cones)


def test_crashing_planner_is_reported_not_raised():
    class Boom(PlannerBase):
        name = "_boom"

        def plan(self, obs):
            raise ValueError("bug")
    r = run_map(oval_map(), Boom(), SimConfig())
    assert r.outcome == "error" and "bug" in r.detail


TH11_NODE = Path.home() / "TH11-Driverless/install/path_plan/lib/path_plan/path_plan_autox_node"


@pytest.mark.skipif(not (Path("/opt/ros/humble/setup.bash").is_file() and TH11_NODE.is_file()),
                    reason="ROS 2 / TH11 workspace not available")
def test_th11_node_reproduces_reference_run():
    """The real ROS 2 node, driven in lockstep, reproduces the recorded full run (results/autox_full) exactly."""
    import csv
    from fsg_eval.maps import load_any
    ref_csv = ROOT / "results/autox_full/per_map.csv"
    maps = sorted((ROOT / "datasets/fsg_001_legal").glob("track_*"))
    if not (maps and ref_csv.is_file()):
        pytest.skip("dataset or reference run missing")
    ref = {r["map"]: r for r in csv.DictReader(open(ref_csv))}
    tm = load_any(maps[0])
    p = base.create("th11")
    try:
        r = run_map(tm, p, SimConfig())
    finally:
        p.close()
    want = ref[tm.name]
    assert r.outcome == want["outcome"]
    assert r.frames == int(want["frames"]) and r.frame_pass == int(want["frame_pass"])
