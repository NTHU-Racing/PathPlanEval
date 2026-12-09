import json

import numpy as np
import pytest

from fsg_eval import EvalConfig, VehicleLimits, evaluate, profile_velocity
from fsg_eval import synthetic as syn
from fsg_eval.cli import main as cli_main
from fsg_eval.models import Cone, ConeMap, GroundTruthTrack, Trajectory


def gate(report, name):
    return next(g for g in report.gates if g.name == name)


def failed(report):
    return {g.name for g in report.gates if not g.passed}


# ---------------------------------------------------------------------------------- 1. clean oval
class TestCleanOval:
    def test_passes_all_gates(self):
        traj, cones, track = syn.oval()
        r = evaluate(traj, cones, EvalConfig(), track=track)
        assert failed(r) == set(), [g for g in r.gates if not g.passed]
        assert r.passed and 90.0 < r.score <= 100.0
        assert gate(r, "closed_loop_seam").applicable
        assert gate(r, "boundary_containment").applicable
        # ground-truth widths are recovered almost exactly
        assert r.metrics["width_reference"] == "ground_truth"
        assert r.metrics["overestimation_max"] < 0.02
        assert r.metrics["underestimation_rmse"] < 0.02
        assert r.metrics["corridor_completeness"] == 1.0
        assert r.metrics["t_ref_source"] == "centerline"
        assert abs(r.metrics["t_lap"] - r.metrics["t_ref"]) / r.metrics["t_ref"] < 0.02

    def test_velocity_profiler_seam_continuity(self):
        traj, _, _ = syn.oval()
        lim = VehicleLimits()
        k = traj.array("curvature")
        prof = profile_velocity(k, traj.ds, lim, closed=True)
        v0, vN = prof.v[0], prof.v[-1]
        # the seam segment (N-1 -> 0) respects both acceleration and braking limits
        assert v0 ** 2 <= vN ** 2 + 2 * lim.a_accel * traj.ds + 1e-9
        assert vN ** 2 <= v0 ** 2 + 2 * lim.a_brake * traj.ds + 1e-9
        # start is mid-straight: car is at speed, not restarting from 0
        assert v0 > 0.5 * prof.v.max()
        # rotating the start point just rotates the profile (no seam artefact)
        shift = 57
        prof2 = profile_velocity(np.roll(k, -shift), traj.ds, lim, closed=True)
        np.testing.assert_allclose(prof2.v, np.roll(prof.v, -shift), atol=1e-9)
        assert prof2.lap_time == pytest.approx(prof.lap_time, rel=1e-12)

    def test_profiler_respects_limits(self):
        traj, _, _ = syn.oval()
        lim = VehicleLimits()
        prof = profile_velocity(traj.array("curvature"), traj.ds, lim, closed=True)
        assert np.all(prof.v <= prof.v_lat + 1e-9)
        dv2 = np.diff(np.append(prof.v, prof.v[0]) ** 2)
        assert dv2.max() <= 2 * lim.a_accel * traj.ds + 1e-9
        assert -dv2.min() <= 2 * lim.a_brake * traj.ds + 1e-9
        # corner speed equals the lateral limit sqrt(a_y / kappa)
        assert prof.v.min() == pytest.approx(np.sqrt(lim.a_lat_max * 10.0), rel=1e-6)


# ---------------------------------------------------------------------------------- 2. hairpin
class TestHairpin:
    def test_reasonable_widths_pass(self):
        traj, cones = syn.hairpin(radius=4.5, w_inner=1.75, w_outer=1.75)
        r = evaluate(traj, cones)
        assert failed(r) == set(), [g for g in r.gates if not g.passed]

    def test_normal_folding_when_inner_width_too_large(self):
        # kappa * w_inner = 3.9 / 4.5 = 0.867 > 0.85
        traj, cones = syn.hairpin(radius=4.5, w_inner=3.9, w_outer=1.5)
        r = evaluate(traj, cones)
        g = gate(r, "normal_folding")
        assert not g.passed
        assert g.worst_value == pytest.approx(3.9 / 4.5, rel=1e-6)
        assert "max_curvature" not in failed(r)          # R = 4.5 m is above R_min
        assert not r.passed and r.score == 0.0

    def test_max_curvature_below_rmin(self):
        traj, cones = syn.hairpin(radius=3.0, w_inner=1.5, w_outer=1.75)
        r = evaluate(traj, cones)
        g = gate(r, "max_curvature")
        assert not g.passed
        assert g.worst_value == pytest.approx(1 / 3.0)
        assert r.score == 0.0


# ---------------------------------------------------------------------------------- 3. cone intrusion
class TestConeIntrusion:
    def _shift_cone(self, cones, shift):
        # move the 6th blue (left, y=+1.75) cone towards the path centre
        blues = [i for i, c in enumerate(cones.cones) if c.color == 1]
        i = blues[5]
        c = cones.cones[i]
        new = ConeMap(list(cones.cones))
        new.cones[i] = Cone(c.x, c.y - shift, c.color)
        return new, i

    def test_baseline_passes(self):
        traj, cones = syn.straight()
        r = evaluate(traj, cones)
        assert r.passed
        assert r.metrics["width_reference"] == "online_cones"

    def test_intruding_cone_fails_and_raises_p95(self):
        traj, cones = syn.straight()
        base = evaluate(traj, cones)
        bad_cones, ci = self._shift_cone(cones, 0.25)
        r = evaluate(traj, bad_cones)
        g = gate(r, "cone_intrusion")
        assert not g.passed
        assert g.worst_index == ci
        assert g.worst_value == pytest.approx(0.25, abs=1e-6)
        assert r.metrics["overestimation_p95"] > base.metrics["overestimation_p95"] + 0.1
        assert r.metrics["overestimation_max"] == pytest.approx(0.25, abs=1e-6)
        assert r.score == 0.0

    def test_small_intrusion_within_tolerance(self):
        traj, cones = syn.straight()
        bad_cones, _ = self._shift_cone(cones, 0.10)
        assert gate(evaluate(traj, bad_cones), "cone_intrusion").passed

    def test_intrusion_with_ground_truth_raises_p95(self):
        traj, cones, track = syn.oval()
        # claim 0.25 m more on the left than the true boundary
        for p in traj.points:
            p.w_left += 0.25
        r = evaluate(traj, cones, track=track)
        assert not gate(r, "cone_intrusion").passed
        assert r.metrics["overestimation_p95"] == pytest.approx(0.25, abs=0.02)


# ---------------------------------------------------------------------------------- 4. seam glitch
def test_seam_glitch_fails_closed_loop_seam():
    traj, cones, track = syn.oval()
    traj.points[-1].yaw += 0.2
    r = evaluate(traj, cones, track=track)
    g = gate(r, "closed_loop_seam")
    assert not g.passed
    assert g.worst_value == pytest.approx(0.2, abs=1e-6)
    assert "heading jump" in g.detail
    assert r.score == 0.0


def test_seam_distance_gap_fails():
    traj, cones, track = syn.oval()
    traj.points.pop()                       # gap of 2*ds at the seam
    r = evaluate(traj, cones, track=track)
    assert not gate(r, "closed_loop_seam").passed


# ---------------------------------------------------------------------------------- 5. temporal jitter
def test_temporal_jitter_lateral_shift():
    prev = syn.arc_local(lateral_shift=0.0)
    curr = syn.arc_local(lateral_shift=0.3)
    traj, cones = syn.straight()            # cones are irrelevant for jitter
    r = evaluate(curr, ConeMap(), prev=prev)
    assert r.metrics["jitter_lat_mean"] == pytest.approx(0.3, abs=0.01)
    assert r.metrics["jitter_lat_max"] == pytest.approx(0.3, abs=0.01)
    assert r.metrics["jitter_samples"] > 20


def test_no_jitter_for_identical_frames():
    prev = syn.arc_local()
    r = evaluate(syn.arc_local(), ConeMap(), prev=prev)
    assert r.metrics["jitter_lat_mean"] == pytest.approx(0.0, abs=1e-9)


# ---------------------------------------------------------------------------------- other gates
def test_nan_fails_sanity():
    traj, cones = syn.straight()
    traj.points[7].x = float("nan")
    r = evaluate(traj, cones)
    g = gate(r, "sanity_monotonicity")
    assert not g.passed and g.failing_indices == [7]


def test_ds_inconsistency_fails_sanity():
    traj, cones = syn.straight()
    for p in traj.points[10:]:
        p.s += 0.1
    g = gate(evaluate(traj, cones), "sanity_monotonicity")
    assert not g.passed and g.worst_index == 9


def test_cone_clearance():
    traj, cones = syn.straight()
    cones.cones.append(Cone(10.0, 0.5, 2))
    g = gate(evaluate(traj, cones), "cone_clearance")
    assert not g.passed and g.worst_value == pytest.approx(0.5)


def test_width_plausibility_and_invalid_sentinel():
    traj, cones = syn.straight(half_width=1.25)  # W = 2.5 m < 3.0 m
    assert not gate(evaluate(traj, cones), "width_plausibility").passed
    traj, cones = syn.straight()
    for p in traj.points[:5]:
        p.w_left = p.w_right = -1.0              # unknown widths are skipped, not failed
    r = evaluate(traj, cones)
    assert gate(r, "width_plausibility").passed
    assert r.metrics["corridor_completeness"] == pytest.approx(1 - 5 / len(traj))


def test_boundary_containment():
    traj, cones, track = syn.oval()
    traj.points[40].y += 3.0                     # push one point outside the track
    r = evaluate(traj, cones, track=track)
    assert not gate(r, "boundary_containment").passed


def test_report_json_roundtrip(tmp_path):
    traj, cones, track = syn.oval()
    r = evaluate(traj, cones, track=track)
    d = r.to_dict()
    s = json.dumps(d, allow_nan=False)          # strictly valid JSON
    assert json.loads(s)["passed"] is True
    t2 = Trajectory.from_dict(traj.to_dict())
    assert evaluate(t2, cones, track=GroundTruthTrack.from_dict(track.to_dict())).score == pytest.approx(r.score)


def test_profiles_differ():
    traj, cones, track = syn.oval(half_width=2.0)
    for p in traj.points:
        p.w_left = 1.0                         # conservative left width (W = 3.0 m) -> low margin
    a = evaluate(traj, cones, EvalConfig(profile="autocross_lap1"), track=track)
    b = evaluate(traj, cones, EvalConfig(profile="trackdrive_lap2"), track=track)
    assert a.passed and b.passed
    assert a.score_breakdown["margin"] > b.score_breakdown["margin"] > 0


def test_cli_end_to_end(tmp_path):
    traj, cones, track = syn.oval()
    (tmp_path / "t.json").write_text(json.dumps(traj.to_dict()))
    (tmp_path / "c.json").write_text(json.dumps(cones.to_dict()))
    (tmp_path / "g.json").write_text(json.dumps(track.to_dict()))
    rc = cli_main(["-t", str(tmp_path / "t.json"), "-c", str(tmp_path / "c.json"), "--track",
                   str(tmp_path / "g.json"), "-o", str(tmp_path / "r.json"), "--plot", str(tmp_path / "p.png"),
                   "-q"])
    assert rc == 0
    assert json.loads((tmp_path / "r.json").read_text())["passed"] is True
    assert (tmp_path / "p.png").stat().st_size > 10_000
