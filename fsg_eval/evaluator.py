"""Tier-1 hard gates, Tier-2 soft metrics, temporal jitter and composite scoring."""
from __future__ import annotations

from typing import Optional

import numpy as np
from scipy.spatial import cKDTree

from . import geometry as geo
from .models import (ConeMap, EvalConfig, EvalReport, GateResult, GroundTruthTrack, Trajectory)
from .velocity_profiler import profile_velocity

MAX_LISTED_INDICES = 200


def _gate(name: str, bad_idx, values: Optional[np.ndarray], limit: Optional[float], *, worst: str = "max",
          detail: str = "", applicable: bool = True) -> GateResult:
    """Build a GateResult from failing indices; ``values`` (full-length) gives violation magnitudes."""
    bad_idx = np.asarray(bad_idx, dtype=int)
    passed = len(bad_idx) == 0
    wi = wv = None
    if values is not None and len(values):
        vals = np.asarray(values, float)
        pool = bad_idx if not passed else np.arange(len(vals))
        pool = pool[np.isfinite(vals[pool])] if len(pool) else pool
        if len(pool):
            k = pool[np.argmax(vals[pool])] if worst == "max" else pool[np.argmin(vals[pool])]
            wi, wv = int(k), float(vals[k])
    if not passed:
        detail = (detail + "; " if detail else "") + f"{len(bad_idx)} violation(s)"
    return GateResult(name=name, passed=passed, applicable=applicable, worst_index=wi, worst_value=wv,
                      limit=limit, failing_indices=bad_idx[:MAX_LISTED_INDICES].tolist(), detail=detail)


def _na(name: str, why: str) -> GateResult:
    return GateResult(name=name, passed=True, applicable=False, detail=why)


def _stats(x: np.ndarray, kind: str) -> float:
    x = x[np.isfinite(x)]
    if len(x) == 0:
        return float("nan")
    return {"max": lambda: float(x.max()), "p95": lambda: float(np.percentile(x, 95)),
            "mean": lambda: float(x.mean()), "rms": lambda: float(np.sqrt(np.mean(x ** 2)))}[kind]()


def _nz(x: float) -> float:
    """NaN -> 0 for score terms whose inputs are unavailable."""
    return 0.0 if (x is None or not np.isfinite(x)) else float(x)


def evaluate(traj: Trajectory, cones: ConeMap, config: EvalConfig | None = None,
             track: GroundTruthTrack | None = None, prev: Trajectory | None = None) -> EvalReport:
    cfg = config or EvalConfig()
    weights = cfg.resolved_weights()
    N, ds, closed = len(traj), float(traj.ds), bool(traj.is_closed_loop)
    gates: list[GateResult] = []
    metrics: dict = {"n_points": N, "ds": ds, "is_closed_loop": closed}

    # ------------------------------------------------------------------ 1. sanity & monotonicity
    names = ["s", "x", "y", "yaw", "curvature", "w_left", "w_right", "v", "a"]
    A = {k: traj.array(k) for k in names} if N else {k: np.zeros(0) for k in names}
    nonfinite = np.zeros(N, bool)
    for k in names:
        nonfinite |= ~np.isfinite(A[k])
    if N < 2 or not np.isfinite(ds) or ds <= 0:
        g = GateResult("sanity_monotonicity", False, detail=f"need >=2 points and ds>0 (N={N}, ds={ds})")
        return EvalReport(False, 0.0, cfg.profile, [g], metrics, {})
    if nonfinite.any():
        g = _gate("sanity_monotonicity", np.where(nonfinite)[0], None, None,
                  detail="NaN/Inf in trajectory fields; remaining gates and metrics not evaluated")
        return EvalReport(False, 0.0, cfg.profile, [g], metrics, {})
    ds_err = np.abs(np.diff(A["s"]) - ds)
    gates.append(_gate("sanity_monotonicity", np.where(ds_err > cfg.ds_tolerance * ds)[0], ds_err,
                       cfg.ds_tolerance * ds, detail="|(s[i+1]-s[i]) - ds|"))

    xy = np.column_stack([A["x"], A["y"]])
    yaw, kappa, wl, wr = A["yaw"], A["curvature"], A["w_left"], A["w_right"]
    cones_xy = cones.xy()

    # ------------------------------------------------------------------ 2. cone clearance
    req = cfg.required_clearance
    if len(cones_xy):
        d_cone, _ = cKDTree(cones_xy).query(xy)
        gates.append(_gate("cone_clearance", np.where(d_cone < req)[0], d_cone, req, worst="min",
                           detail="min distance path point -> nearest cone"))
        metrics["min_cone_distance"] = float(d_cone.min())
    else:
        d_cone = np.full(N, np.inf)
        gates.append(_na("cone_clearance", "no cones"))
        metrics["min_cone_distance"] = None

    # ------------------------------------------------------------------ 3. boundary containment
    if track is not None:
        poly = geo.track_polygon(track)
        outside, crossing = geo.containment_violations(xy, poly, closed_path=closed)
        bad = sorted(set(outside) | set(crossing))
        g = _gate("boundary_containment", bad, None, 0.0,
                  detail=f"{len(outside)} point(s) outside, {len(crossing)} segment crossing(s)")
        if bad:
            g.worst_index = bad[0]
            g.worst_value = float(poly.boundary.distance(geo.Point(xy[bad[0]])))
        gates.append(g)
    else:
        gates.append(_na("boundary_containment", "no ground-truth track"))

    # ------------------------------------------------------------------ 4. max curvature
    abs_k = np.abs(kappa)
    gates.append(_gate("max_curvature", np.where(abs_k > cfg.kappa_max)[0], abs_k, cfg.kappa_max))

    # ------------------------------------------------------------------ 5. heading continuity
    dpsi = np.abs(geo.wrap_angle(np.diff(yaw)))
    lim = cfg.kappa_max * ds + cfg.heading_slack
    gates.append(_gate("heading_continuity", np.where(dpsi > lim)[0], dpsi, lim,
                       detail="|wrap(psi[i+1]-psi[i])|, index i = segment start"))

    # ------------------------------------------------------------------ 6. closed-loop seam
    if closed:
        seam_d = float(np.linalg.norm(xy[-1] - xy[0]))
        # Heading jump net of the turn the path legitimately makes over the seam segment (start lines
        # can sit in a curve); on a straight this is exactly the spec's |wrap(psi_0 - psi_-1)|.
        seam_psi = float(abs(geo.wrap_angle(yaw[0] - yaw[-1] - 0.5 * (kappa[0] + kappa[-1]) * seam_d)))
        seam_k = float(abs(kappa[0] - kappa[-1]))
        problems = []
        if not (0.5 * ds <= seam_d <= 1.5 * ds):
            problems.append(f"distance {seam_d:.3f} m not in [{0.5 * ds:.3f}, {1.5 * ds:.3f}]")
        if not seam_psi < cfg.seam_heading_tol:
            problems.append(f"heading jump {seam_psi:.3f} rad >= {cfg.seam_heading_tol}")
        if not seam_k < cfg.seam_kappa_tol:
            problems.append(f"curvature jump {seam_k:.3f} 1/m >= {cfg.seam_kappa_tol}")
        gates.append(GateResult("closed_loop_seam", not problems, worst_index=N - 1 if problems else None,
                                worst_value=seam_psi, limit=cfg.seam_heading_tol,
                                failing_indices=[N - 1] if problems else [],
                                detail="; ".join(problems) or
                                f"distance {seam_d:.3f} m, dpsi {seam_psi:.4f} rad, dkappa {seam_k:.4f} 1/m"))
        metrics.update(seam_distance=seam_d, seam_heading_jump=seam_psi, seam_curvature_jump=seam_k)
    else:
        gates.append(_na("closed_loop_seam", "open trajectory"))

    # ------------------------------------------------------------------ 7. valid & plausible width
    vl, vr = geo.valid_width_mask(wl), geo.valid_width_mask(wr)
    both = vl & vr
    W = wl + wr
    bad_w = (vl & (wl <= 0)) | (vr & (wr <= 0)) | (both & ((W < cfg.width_min) | (W > cfg.width_max)))
    W_dev = np.where(both, np.maximum(cfg.width_min - W, W - cfg.width_max), np.nan)
    W_dev = np.where(bad_w & ~np.isfinite(W_dev), np.inf, W_dev)
    if both.any() or vl.any() or vr.any():
        gates.append(_gate("width_plausibility", np.where(bad_w)[0], W_dev, None,
                           detail=f"w>0 and W in [{cfg.width_min}, {cfg.width_max}] m"))
    else:
        gates.append(_na("width_plausibility", "no valid corridor widths"))

    # ------------------------------------------------------------------ 8. zero cone intrusion
    if len(cones_xy) and both.any():
        depth, near = geo.cone_intrusion_depths(xy, wl, wr, cones_xy, closed=closed)
        bad_c = np.where(depth > cfg.max_cone_intrusion)[0]
        g = _gate("cone_intrusion", bad_c, depth, cfg.max_cone_intrusion,
                  detail="indices are cone indices; worst_value = depth inside claimed corridor [m]")
        if len(bad_c):
            g.detail += f"; nearest path index of worst cone: {int(near[g.worst_index])}"
        gates.append(g)
        metrics["max_cone_intrusion"] = float(depth.max())
    else:
        depth = np.zeros(len(cones_xy))
        gates.append(_na("cone_intrusion", "no cones or no valid widths"))
        metrics["max_cone_intrusion"] = None

    # ------------------------------------------------------------------ 9. no normal folding
    fold_l = np.where(vl, kappa * wl, -np.inf)
    fold_r = np.where(vr, -kappa * wr, -np.inf)
    fold = np.maximum(fold_l, fold_r)
    gates.append(_gate("normal_folding", np.where(fold > cfg.fold_limit)[0], fold, cfg.fold_limit,
                       detail="max(kappa*w_left, -kappa*w_right)"))

    # =================================================================== soft metrics
    # A. smoothness
    dk = (np.diff(np.append(kappa, kappa[0])) if closed else np.diff(kappa)) / ds
    metrics.update(
        max_abs_curvature=float(abs_k.max()),
        bending_energy=float(np.sum(kappa ** 2) * ds),
        dkappa_ds_max=float(np.abs(dk).max()),
        dkappa_ds_rms=float(np.sqrt(np.mean(dk ** 2))),
    )

    # B. speed & lap time
    prof = profile_velocity(kappa, ds, cfg.vehicle, closed=closed)
    t_lap = prof.lap_time
    t_ref, t_ref_src = cfg.t_ref, "config" if cfg.t_ref is not None else None
    if t_ref is None and track is not None and track.centerline is not None:
        cl = geo.resample_polyline(track.centerline, ds, closed=track.closed)
        _, k_ref = geo.heading_curvature(cl, closed=track.closed)
        t_ref, t_ref_src = profile_velocity(k_ref, ds, cfg.vehicle, closed=track.closed).lap_time, "centerline"
    metrics.update(t_lap=t_lap, t_ref=t_ref, t_ref_source=t_ref_src,
                   v_profile_min=float(prof.v.min()), v_profile_max=float(prof.v.max()),
                   v_profile_mean=float(prof.v.mean()))
    if closed:
        metrics["v_profile_seam_delta"] = float(abs(prof.v[0] - prof.v[-1]))

    # C. geometric margin
    clear = np.where(both, np.minimum(wl, wr), np.nan)
    finite_clear = clear[np.isfinite(clear)]
    min_clear = float(finite_clear.min()) if len(finite_clear) else float("nan")
    near_margin = float(np.mean(finite_clear < req + cfg.margin_band)) if len(finite_clear) else float("nan")
    metrics.update(
        min_clearance=min_clear,
        pct_near_margin=100.0 * near_margin if np.isfinite(near_margin) else near_margin,
        mean_centerline_deviation=_stats(np.abs(wl - wr)[both], "mean"),
    )
    # MarginPenalty: fraction of points in the band + normalised deficit of the worst point vs. the band edge.
    deficit = max(0.0, (req + cfg.margin_band) - min_clear) / cfg.margin_band if np.isfinite(min_clear) else 0.0
    margin_penalty = _nz(near_margin) + deficit

    # D. implicit-corridor accuracy
    if track is not None:
        wl_t, wr_t = geo.ground_truth_widths(xy, yaw, track, cfg.ray_length)
        w_src = "ground_truth"
    elif len(cones_xy):
        wl_t, wr_t = geo.online_widths(xy, yaw, cones_xy, cfg.online_window, cfg.online_max_lateral)
        w_src = "online_cones"
    else:
        wl_t = wr_t = np.full(N, np.nan)
        w_src = "none"
    e = np.concatenate([np.where(vl, wl - wl_t, np.nan), np.where(vr, wr - wr_t, np.nan)])
    e = e[np.isfinite(e)]
    e_pos, e_neg = np.maximum(e, 0.0), np.maximum(-e, 0.0)
    wpair = lambda w, v: (np.diff(np.append(w, w[0])), v & np.roll(v, -1)) if closed else (np.diff(w), v[:-1] & v[1:])
    dwl, ml = wpair(wl, vl)
    dwr, mr = wpair(wr, vr)
    dw = np.concatenate([dwl[ml], dwr[mr]]) / ds
    metrics.update(
        width_reference=w_src,
        width_error_samples=int(len(e)),
        overestimation_max=_stats(e_pos, "max"),
        overestimation_p95=_stats(e_pos, "p95"),
        underestimation_mean=_stats(e_neg, "mean"),
        underestimation_rmse=_stats(e_neg, "rms"),
        width_rate_rms=_stats(dw, "rms"),
        corridor_completeness=float(np.mean((wl > 0) & (wr > 0) & both)),
    )

    # E. temporal stability
    if prev is not None and len(prev) >= 2:
        jm, jx, jidx = geo.lateral_jitter(xy, A["s"], prev.xy(), cfg.jitter_range, prev.is_closed_loop)
        metrics.update(jitter_lat_mean=jm, jitter_lat_max=jx, jitter_samples=int(len(jidx)))
    else:
        metrics.update(jitter_lat_mean=None, jitter_lat_max=None, jitter_samples=0)

    # =================================================================== composite score
    boundary_penalty = (weights.alpha * _nz(metrics["overestimation_p95"])
                        + weights.beta * _nz(metrics["underestimation_rmse"])
                        + weights.gamma * _nz(metrics["width_rate_rms"]))
    rel_lap = max(0.0, (t_lap - t_ref) / t_ref) if t_ref else 0.0
    breakdown = {
        "laptime": weights.w1_laptime * rel_lap,
        "dkappa": weights.w2_dkappa * metrics["dkappa_ds_rms"],
        "jitter": weights.w3_jitter * _nz(metrics["jitter_lat_mean"]),
        "margin": weights.w4_margin * margin_penalty,
        "boundary": weights.w5_boundary * boundary_penalty,
    }
    metrics.update(margin_penalty=margin_penalty, boundary_penalty=boundary_penalty, rel_laptime_excess=rel_lap)
    passed = all(g.passed for g in gates)
    raw = float(min(100.0, max(0.0, 100.0 - sum(breakdown.values()))))
    metrics["score_if_passed"] = raw
    score = raw if passed else 0.0

    pL, pR = geo.corridor_boundaries(xy, yaw, wl, wr)
    diagnostics = dict(xy=xy, s=A["s"], kappa=kappa, yaw=yaw, w_left=wl, w_right=wr, w_left_true=wl_t,
                       w_right_true=wr_t, v_profile=prof.v, v_lat=prof.v_lat, v_planned=A["v"], p_left=pL,
                       p_right=pR, cones=cones_xy, cone_colors=cones.colors(), cone_depth=depth, track=track,
                       closed=closed)
    return EvalReport(passed=passed, score=score, profile=cfg.profile, gates=gates, metrics=metrics,
                      score_breakdown=breakdown, diagnostics=diagnostics)
