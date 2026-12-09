"""Closed-loop simulation of any planner (planners.base.PlannerBase) on a cone map.

Per frame (one planning cycle, 10 Hz):
  1. perception: the planner gets the map cones within ``sense_range`` (optionally limited field of
     view, position noise, missed detections, unknown colours) as an Observation,
  2. its PlanResult is turned into an evaluator Trajectory: path points ahead of the car (outside
     ``behind_angle`` and at least ``min_dist`` away, like the TH11 profiler's split_path_by_car) ->
     cubic spline from the car pose, clamped to the car heading -> resampled every ``ds`` with
     yaw/curvature; widths from the planner's boundaries (rays) or per-point widths, else -1,
  3. the frame is scored by ``fsg_eval.evaluate`` against the ground-truth track (+ jitter vs. the
     previous frame),
  4. an ideal tracker moves the car ``step`` metres along that trajectory.
The run ends after one lap (+ ``lap_window_offset``), when the car leaves the track, or when the planner
stops giving a usable path. The driven trace is then evaluated as a closed lap.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Optional

import numpy as np
from scipy.interpolate import CubicSpline, splev, splprep

from fsg_eval import EvalConfig, VehicleLimits, evaluate
from fsg_eval import geometry as geo
from fsg_eval.maps import TrackMap
from fsg_eval.models import GroundTruthTrack, INVALID_WIDTH, Trajectory

from planners.base import Observation, PlannerBase, PlanResult, Timer


# ------------------------------------------------------------------------------------------------ config
@dataclass
class SimConfig:
    step: float = 1.0                   # m per planner cycle (10 Hz -> 10 m/s)
    dt: float = 0.1                     # s per planner cycle
    ds: float = 0.5
    frame_profile: str = "autocross_lap1"
    lap_profile: str = "trackdrive_lap2"
    max_lap_factor: float = 2.0         # abort after max_lap_factor * track length of driving
    lap_window_offset: float = 20.0     # score the lap from this progress on (both seam ends planner-driven)
    vehicle: VehicleLimits = field(default_factory=lambda: VehicleLimits(
        v_max=15.0, a_accel=12.0, a_brake=4.0, a_lat_max=8.0))   # TH11 profiler_autox "stable" limits
    keep_frames: bool = False           # keep per-frame planner output, trajectory and report (UI / plotting)
    # perception
    sense_range: Optional[float] = None  # None -> planner.sense_range or 55 m
    fov_deg: float = 360.0              # full field of view, centred on the heading
    pos_noise: float = 0.0              # std-dev of cone position noise [m] (fresh each frame)
    miss_prob: float = 0.0              # probability a cone is not detected in a frame
    unknown_color_prob: float = 0.0     # probability a detected cone's colour is UNKNOWN
    seed: int = 0
    # path -> trajectory
    behind_angle: float = 1.2           # rad; path points further off the heading are "behind"
    min_dist: float = 2.0               # m; path points closer to the car are dropped
    ray_length: float = 10.0            # m; widths from the planner's boundaries


DEFAULT_SENSE_RANGE = 55.0


@dataclass
class MapResult:
    name: str
    outcome: str                        # lap_complete | off_track | no_path | timeout | error
    progress: float                     # fraction of lap driven
    frames: int
    source_counts: dict                 # {PlanResult.source: frames}
    frame_pass: int
    gate_fail_counts: dict
    frame_metric_means: dict
    frame_score_mean: float
    plan_ms_mean: float
    plan_ms_max: float
    lap: dict                           # lap-level report (dict) or {}
    detail: str = ""
    trace: np.ndarray | None = None
    frame_log: list | None = None       # keep_frames: [{k, pose, src, nodes, left, right, ms, info, traj, report}]
    worst_frame: dict | None = None
    lap_traj: Trajectory | None = None
    lap_report: object | None = None    # EvalReport of the lap


FRAME_METRICS = ["max_abs_curvature", "dkappa_ds_rms", "min_cone_distance", "min_clearance", "overestimation_max",
                 "overestimation_p95", "underestimation_rmse", "width_rate_rms", "corridor_completeness",
                 "jitter_lat_mean", "jitter_lat_max"]


# ------------------------------------------------------------------------------------------------ perception
def observe(tm: TrackMap, pose, cfg: SimConfig, sense_range: float, rng: np.random.Generator, k: int) -> Observation:
    x, y, yaw = pose
    xy, col = tm.cones.xy(), tm.cones.colors().astype(int)
    d = np.hypot(xy[:, 0] - x, xy[:, 1] - y)
    m = d <= sense_range
    if cfg.fov_deg < 360:
        ang = np.abs(np.remainder(np.arctan2(xy[:, 1] - y, xy[:, 0] - x) - yaw + np.pi, 2 * np.pi) - np.pi)
        m &= ang <= math.radians(cfg.fov_deg) / 2
    if cfg.miss_prob > 0:
        m &= rng.random(len(xy)) >= cfg.miss_prob
    cones, colors = xy[m].copy(), col[m].copy()
    if cfg.pos_noise > 0:
        cones += rng.normal(0.0, cfg.pos_noise, cones.shape)
    if cfg.unknown_color_prob > 0:
        colors[rng.random(len(colors)) < cfg.unknown_color_prob] = 0
    return Observation(x=x, y=y, yaw=yaw, cones=cones, colors=colors, t=k * cfg.dt, frame=k, speed=cfg.step / cfg.dt)


# ------------------------------------------------------------------------------------------------ path -> trajectory
def split_ahead(nodes: np.ndarray, x, y, yaw, behind_angle=1.2, min_dist=2.0) -> int:
    """Index of the first node ahead of the car (fsd_util::split_path_by_car with the profiler's
    thresholds); len(nodes) if none."""
    for i, (nx, ny) in enumerate(nodes):
        ang = abs(math.remainder(math.atan2(ny - y, nx - x) - yaw, 2 * math.pi))
        if ang <= behind_angle and math.hypot(nx - x, ny - y) >= min_dist:
            return i
    return len(nodes)


def build_trajectory(res: PlanResult, x, y, yaw, cfg: SimConfig, timestamp=0.0, version=0) -> Trajectory | None:
    nodes = np.asarray(res.path, float).reshape(-1, 2)
    i0 = split_ahead(nodes, x, y, yaw, cfg.behind_angle, cfg.min_dist)
    ahead = nodes[i0:]
    pts = np.vstack([[x, y], ahead]) if len(ahead) else np.zeros((0, 2))
    keep = np.r_[True, np.linalg.norm(np.diff(pts, axis=0), axis=1) > 1e-3] if len(pts) >= 2 else np.ones(len(pts), bool)
    pts = pts[keep]
    if len(pts) < 2:
        return None
    ds = cfg.ds
    u = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(pts, axis=0), axis=1))]
    if u[-1] < 2 * ds:
        return None
    # Clamp the start tangent to the car heading (as the TH11 profiler does); natural end.
    bc_x, bc_y = ((1, math.cos(yaw)), (2, 0.0)), ((1, math.sin(yaw)), (2, 0.0))
    if len(pts) == 2:
        bc_x = bc_y = "not-a-knot"
    sx, sy = CubicSpline(u, pts[:, 0], bc_type=bc_x), CubicSpline(u, pts[:, 1], bc_type=bc_y)
    uu = np.linspace(0, u[-1], max(int(u[-1] / 0.05), 10))
    arc = np.r_[0.0, np.cumsum(np.hypot(np.diff(sx(uu)), np.diff(sy(uu))))]
    s = np.arange(0.0, arc[-1] + 1e-9, ds)
    ui = np.interp(s, arc, uu)
    X, Y = sx(ui), sy(ui)
    dx, dy, ddx, ddy = sx(ui, 1), sy(ui, 1), sx(ui, 2), sy(ui, 2)
    yaw_s = np.arctan2(dy, dx)
    kappa = (dx * ddy - dy * ddx) / np.maximum((dx ** 2 + dy ** 2) ** 1.5, 1e-9)
    xy = np.column_stack([X, Y])

    wl = wr = np.full(len(s), INVALID_WIDTH)
    left = None if res.left is None else np.asarray(res.left, float).reshape(-1, 2)
    right = None if res.right is None else np.asarray(res.right, float).reshape(-1, 2)
    if left is not None and right is not None and len(left) >= 2 and len(right) >= 2:
        wl, wr = geo.ground_truth_widths(xy, yaw_s, GroundTruthTrack(left=left, right=right, closed=False), cfg.ray_length)
        wl = np.where(np.isfinite(wl), wl, INVALID_WIDTH)
        wr = np.where(np.isfinite(wr), wr, INVALID_WIDTH)
    elif res.w_left is not None and res.w_right is not None and len(res.w_left) == len(nodes):
        wn = np.column_stack([res.w_left, res.w_right]).astype(float)[i0:]
        wn = np.vstack([wn[:1], wn])[keep]                       # car point takes the first width
        pr = geo.project_points(xy, pts, closed=False)
        a, b = wn[np.clip(pr.seg, 0, len(wn) - 1)], wn[np.clip(pr.seg + 1, 0, len(wn) - 1)]
        w = (1 - pr.t[:, None]) * a + pr.t[:, None] * b
        wl, wr = w[:, 0], w[:, 1]
    return Trajectory.from_arrays(ds=ds, is_closed_loop=False, timestamp=timestamp, version=version, s=s, x=X, y=Y,
                                  yaw=yaw_s, curvature=kappa, w_left=wl, w_right=wr)


def advance(traj: Trajectory, step: float):
    """Ideal tracking: pose ``step`` metres along the trajectory; None if it is shorter than that."""
    s = traj.array("s")
    if s[-1] < step:
        return None
    x = np.interp(step, s, traj.array("x"))
    y = np.interp(step, s, traj.array("y"))
    yaw = np.unwrap(traj.array("yaw"))
    return float(x), float(y), float(math.remainder(np.interp(step, s, yaw), 2 * math.pi))


def lap_trajectory(trace: np.ndarray, ds=0.5) -> Trajectory | None:
    """Closed-loop trajectory from the driven trace (periodic smoothing spline)."""
    P = trace[np.r_[True, np.linalg.norm(np.diff(trace, axis=0), axis=1) > 1e-3]]
    if len(P) > 3 and np.linalg.norm(P[-1] - P[0]) < 1e-3:
        P = P[:-1]
    if len(P) < 8:
        return None
    try:
        tck, _ = splprep([P[:, 0], P[:, 1]], s=len(P) * 0.02 ** 2, per=True)
    except Exception:
        return None
    uu = np.linspace(0, 1, 20 * len(P), endpoint=False)
    xs, ys = splev(uu, tck)
    arc = np.r_[0.0, np.cumsum(np.hypot(np.diff(np.r_[xs, xs[0]]), np.diff(np.r_[ys, ys[0]])))]
    L = arc[-1]
    n = int(round(L / ds))
    ds = L / n
    ui = np.interp(np.arange(n) * ds, arc, np.r_[uu, 1.0])
    x, y = splev(ui, tck)
    dx, dy = splev(ui, tck, der=1)
    ddx, ddy = splev(ui, tck, der=2)
    kappa = (dx * ddy - dy * ddx) / np.maximum((dx ** 2 + dy ** 2) ** 1.5, 1e-9)
    s = np.arange(n) * ds
    return Trajectory.from_arrays(ds=ds, is_closed_loop=True, s=s, x=x, y=y, yaw=np.arctan2(dy, dx), curvature=kappa,
                                  w_left=np.full(n, INVALID_WIDTH), w_right=np.full(n, INVALID_WIDTH))


def reference_lap(tm: TrackMap, cfg: SimConfig):
    """(T_ref, max |kappa|) of the ground-truth centerline, with the same smoothing + velocity profiler."""
    ref = lap_trajectory(tm.track.centerline, cfg.ds)
    if ref is None:
        return None, None
    from fsg_eval import profile_velocity
    k = ref.array("curvature")
    return profile_velocity(k, ref.ds, cfg.vehicle, closed=True).lap_time, float(np.abs(k).max())


# ------------------------------------------------------------------------------------------------ run
def run_map(tm: TrackMap, planner: PlannerBase, cfg: SimConfig) -> MapResult:
    frame_cfg = EvalConfig(profile=cfg.frame_profile, vehicle=cfg.vehicle, ray_length=cfg.ray_length)
    poly = geo.track_polygon(tm.track)
    from shapely import prepared
    from shapely.geometry import Point
    inside = prepared.prep(poly)
    cl, L = tm.track.centerline, tm.length
    sense = cfg.sense_range or getattr(planner, "sense_range", None) or DEFAULT_SENSE_RANGE
    rng = np.random.default_rng(cfg.seed)
    planner.reset(tm.name)

    x, y, yaw = tm.start
    progress, s_prev = 0.0, 0.0
    trace, trace_prog = [(x, y)], [0.0]
    prev = None
    gate_fails: dict[str, int] = {}
    sources: dict[str, int] = {}
    sums: dict[str, list] = {k: [] for k in FRAME_METRICS}
    scores, ms_list = [], []
    n_pass = frames = 0
    outcome, detail = "timeout", ""
    frame_log = [] if cfg.keep_frames else None
    worst = None
    max_frames = int(cfg.max_lap_factor * L / cfg.step) + 10
    lap_done = False

    def move(traj):
        nonlocal x, y, yaw, progress, s_prev
        nxt = advance(traj, cfg.step)
        if nxt is None:
            return "short"
        x, y, yaw = nxt
        trace.append((x, y))
        if not inside.contains(Point(x, y)):
            return "off"
        s_now = float(geo.project_points(np.array([[x, y]]), cl, closed=True).s[0])
        progress += (s_now - s_prev + L / 2) % L - L / 2
        s_prev = s_now
        trace_prog.append(progress)
        return "ok"

    for k in range(max_frames):
        obs = observe(tm, (x, y, yaw), cfg, sense, rng, k)
        try:
            with Timer() as tmr:
                res = planner.plan(obs)
        except Exception as e:                       # a crashing planner ends the run, not the batch
            if lap_done:
                break
            outcome, detail = "error", f"frame {k}: planner raised {type(e).__name__}: {e}"
            break
        ms = res.ms if res is not None and res.ms is not None else tmr.ms
        ms_list.append(ms)
        traj = build_trajectory(res, x, y, yaw, cfg, timestamp=k * cfg.dt, version=k) if res is not None else None
        if traj is None:
            if lap_done:
                break
            n = 0 if res is None else len(res.path)
            outcome, detail = "no_path", f"frame {k}: no usable path (source={getattr(res, 'source', None)}, {n} points)"
            break
        if lap_done:                                 # extra driving for the lap window; not scored per frame
            st = move(traj)
            if st != "ok" or progress >= L + cfg.lap_window_offset:
                break
            continue

        frames += 1
        sources[res.source] = sources.get(res.source, 0) + 1
        rep = evaluate(traj, tm.cones, frame_cfg, track=tm.track, prev=prev)
        n_pass += rep.passed
        scores.append(rep.score)
        for g in rep.gates:
            if not g.passed:
                gate_fails[g.name] = gate_fails.get(g.name, 0) + 1
        for m in FRAME_METRICS:
            v = rep.metrics.get(m)
            if v is not None and np.isfinite(v):
                sums[m].append(v)
        nfail = sum(not g.passed for g in rep.gates)
        if not rep.passed and (worst is None or nfail > worst["n_failed"]):
            worst = {"frame": k, "n_failed": nfail, "pose": (x, y, yaw), "src": res.source,
                     "failed": [g.name for g in rep.gates if not g.passed], "traj": traj}
        if frame_log is not None:
            frame_log.append({"k": k, "pose": (x, y, yaw), "src": res.source, "nodes": np.asarray(res.path, float).reshape(-1, 2),
                              "left": np.zeros((0, 2)) if res.left is None else np.asarray(res.left, float).reshape(-1, 2),
                              "right": np.zeros((0, 2)) if res.right is None else np.asarray(res.right, float).reshape(-1, 2),
                              "cones_seen": len(obs.cones), "ms": ms, "info": res.info, "traj": traj, "report": rep})
        prev = traj

        st = move(traj)
        if st == "short":
            outcome, detail = "no_path", f"frame {k}: trajectory shorter than step ({traj.array('s')[-1]:.2f} m)"
            break
        if st == "off":
            outcome, detail = "off_track", f"frame {k}: car left the track at ({x:.1f}, {y:.1f})"
            break
        if progress >= L:
            outcome, lap_done = "lap_complete", True

    trace = np.array(trace)
    lap, lt, lr = {}, None, None
    if outcome == "lap_complete":
        # exactly one lap of planner-driven trace: [w, w + L) if driven far enough, else [0, L)
        prog = np.array(trace_prog)
        w = cfg.lap_window_offset if prog[-1] >= L + cfg.lap_window_offset else 0.0
        lt = lap_trajectory(trace[(prog >= w) & (prog < w + L)], cfg.ds)
        if lt is not None:
            t_ref, k_ref = reference_lap(tm, cfg)
            lap_cfg = EvalConfig(profile=cfg.lap_profile, vehicle=cfg.vehicle, t_ref=t_ref)
            lr = evaluate(lt, tm.cones, lap_cfg, track=tm.track)
            lap = {"centerline_max_abs_curvature": k_ref, "passed": lr.passed, "score": lr.score,
                   "score_if_passed": lr.metrics["score_if_passed"], "failed_gates": [g.name for g in lr.gates if not g.passed],
                   **{k: lr.metrics.get(k) for k in ("t_lap", "t_ref", "rel_laptime_excess", "max_abs_curvature",
                                                     "dkappa_ds_rms", "bending_energy", "min_cone_distance")}}

    return MapResult(
        name=tm.name, outcome=outcome, progress=min(progress / L, 1.0), frames=frames, source_counts=sources,
        frame_pass=n_pass, gate_fail_counts=gate_fails,
        frame_metric_means={k: (float(np.mean(v)) if v else None) for k, v in sums.items()},
        frame_score_mean=float(np.mean(scores)) if scores else 0.0,
        plan_ms_mean=float(np.mean(ms_list)) if ms_list else 0.0, plan_ms_max=float(np.max(ms_list)) if ms_list else 0.0,
        lap=lap, detail=detail, trace=trace, frame_log=frame_log, worst_frame=worst, lap_traj=lt, lap_report=lr)
