"""Structured explanation of everything the UI reports: pipeline, hard gates, soft metrics, score,
profiles, track legality rules and simulation settings. Limits and weights are read from the live code
(EvalConfig defaults, PRESETS, track_rules, SimConfig), so the page always matches what is evaluated."""
from __future__ import annotations

from dataclasses import asdict, fields

from fsg_eval import track_rules as TR
from fsg_eval.models import PRESETS, EvalConfig


def _sim_defaults() -> dict:
    try:
        from sim.core import SimConfig
        c = SimConfig()
        return {"step": c.step, "ds": c.ds, "frame_profile": c.frame_profile, "lap_profile": c.lap_profile,
                "max_lap_factor": c.max_lap_factor, "lap_window_offset": c.lap_window_offset,
                "vehicle": asdict(c.vehicle)}
    except Exception:                                   # planner library not built
        return {}


def build() -> dict:
    c = EvalConfig()
    req = c.required_clearance
    gates = [
        dict(id="sanity_monotonicity", title="Sanity & monotonicity",
             checks="The trajectory is numerically valid and evenly sampled.",
             rule=f"No NaN/Inf in any field, and every step |(s[i+1] − s[i]) − ds| ≤ {c.ds_tolerance:g}·ds.",
             limit=f"{c.ds_tolerance:.0%} of ds", why="Every later check assumes uniform arc-length sampling.",
             cause="Broken resampling, duplicated points, or NaN from a degenerate spline.",
             marks="segment start points"),
        dict(id="cone_clearance", title="Cone clearance",
             checks="The path keeps the car body away from every cone.",
             rule=f"For every path point, distance to the nearest cone ≥ car_width/2 + safety_margin "
                  f"= {c.car_width:g}/2 + {c.safety_margin:g} = {req:g} m.",
             limit=f"≥ {req:g} m", why="Hitting a cone costs a penalty; the path is the car's centre.",
             cause="Path cutting an apex, or a midline pulled toward a misplaced/extra cone.",
             marks="path points too close to a cone"),
        dict(id="boundary_containment", title="Boundary containment",
             checks="The path stays inside the real track (needs the ground-truth track).",
             rule="Every path point lies strictly inside the track polygon (area between blue and yellow "
                  "boundaries) and no path segment crosses a boundary.",
             limit="0 violations", why="Leaving the track = DNF / off-course.",
             cause="Planner following the wrong cones, e.g. jumping to a neighbouring track section.",
             marks="points outside / crossing segments"),
        dict(id="max_curvature", title="Max curvature",
             checks="No turn is tighter than the car can drive.",
             rule=f"max |κ| ≤ κ_max = {c.kappa_max:g} 1/m (minimum radius {1 / c.kappa_max:.2f} m).",
             limit=f"≤ {c.kappa_max:g} 1/m",
             why="Tighter than the steering limit is not trackable.",
             cause="Zig-zag midline nodes (curvature spikes between nodes), or a hairpin tighter than "
                   "κ_max on the track itself (check the centerline curvature).",
             marks="points with |κ| above the limit"),
        dict(id="heading_continuity", title="Heading continuity",
             checks="The heading does not jump between neighbouring points.",
             rule=f"|wrap(ψ[i+1] − ψ[i])| ≤ κ_max·ds + slack = {c.kappa_max:g}·ds + {c.heading_slack:g} rad.",
             limit=f"κ_max·ds + {c.heading_slack:g} rad",
             why="A kink means the controller gets an impossible reference.",
             cause="Kinks where the spline passes through badly ordered or zig-zag nodes.",
             marks="segment start of each kink"),
        dict(id="closed_loop_seam", title="Closed-loop seam",
             checks="A closed lap joins up smoothly at the start line (closed trajectories only).",
             rule=f"Last→first point distance in [0.5·ds, 1.5·ds]; heading jump (net of the turn over that "
                  f"gap) < {c.seam_heading_tol:g} rad; curvature jump < {c.seam_kappa_tol:g} 1/m.",
             limit=f"Δψ < {c.seam_heading_tol:g} rad, Δκ < {c.seam_kappa_tol:g} 1/m",
             why="A discontinuity at the seam repeats every lap.",
             cause="Lap stitched from a trace whose start and end do not line up.",
             marks="last point"),
        dict(id="width_plausibility", title="Width plausibility",
             checks="The corridor the planner claims (w_left, w_right) is physically plausible.",
             rule=f"Where widths are given (−1 = unknown): w_left > 0, w_right > 0 and total width "
                  f"W = w_left + w_right in [{c.width_min:g}, {c.width_max:g}] m.",
             limit=f"W in [{c.width_min:g}, {c.width_max:g}] m",
             why="FS tracks are at least 3 m wide; widths outside this range mean the boundary "
                 "estimate is wrong.",
             cause="Boundary chain missing on one side, or rays hitting a far-away chain.",
             marks="points with implausible width"),
        dict(id="cone_intrusion", title="Cone intrusion",
             checks="No cone sits inside the corridor the planner claims is free.",
             rule=f"Each cone is projected onto the path; with lateral offset l and the claimed widths at that "
                  f"station, depth = min(w_left − l, w_right + l) (how far the cone is inside the corridor). "
                  f"Every depth ≤ {c.max_cone_intrusion:g} m.",
             limit=f"≤ {c.max_cone_intrusion:g} m",
             why="A downstream optimiser trusting this corridor would drive through the cone.",
             cause="The boundary estimate skipped a cone and cut the corner behind it.",
             marks="the intruding cones"),
        dict(id="normal_folding", title="Normal folding",
             checks="The corridor does not fold over itself on the inside of a turn.",
             rule=f"max(κ·w_left, −κ·w_right) ≤ {c.fold_limit:g}. At 1.0 the inner boundary would reach "
                  f"the turn centre and the corridor's normals would cross.",
             limit=f"≤ {c.fold_limit:g}",
             why="A folded corridor has no valid inner boundary; optimisers misbehave there.",
             cause="High curvature spikes combined with a wide inner-side width.",
             marks="points where the corridor folds"),
    ]
    metrics = [
        dict(group="A. Smoothness", items=[
            dict(id="max_abs_curvature", unit="1/m", better="lower", text="Largest |κ| on the path."),
            dict(id="dkappa_ds_rms", unit="1/m²", better="lower", score="dkappa",
                 text="RMS of curvature change per metre (dκ/ds). Measures how 'nervous' the steering is."),
            dict(id="dkappa_ds_max", unit="1/m²", better="lower", text="Largest |dκ/ds|."),
            dict(id="bending_energy", unit="1/m", better="lower", text="Σ κ²·ds; overall amount of turning."),
        ]),
        dict(group="B. Speed & lap time", items=[
            dict(id="t_lap", unit="s", better="lower",
                 text="Time to drive this path with a forward/backward velocity profiler (v_max, lateral and "
                      "longitudinal acceleration limits)."),
            dict(id="t_ref", unit="s", better="–",
                 text="Reference time: same profiler on the ground-truth centerline (or set in config)."),
            dict(id="rel_laptime_excess", unit="–", better="lower", score="laptime",
                 text="max(0, (t_lap − t_ref)/t_ref). Only meaningful for full laps; for short local frames "
                      "t_lap ≪ t_ref so it is 0."),
        ]),
        dict(group="C. Safety margin", items=[
            dict(id="min_cone_distance", unit="m", better="higher", text="Closest any path point gets to a cone."),
            dict(id="min_clearance", unit="m", better="higher",
                 text="Smallest min(w_left, w_right) — closest the path gets to its own claimed boundary."),
            dict(id="pct_near_margin", unit="%", better="lower",
                 text=f"Share of points whose clearance is within {c.margin_band:g} m of the required "
                      f"{req:g} m."),
            dict(id="margin_penalty", unit="–", better="lower", score="margin",
                 text="Near-margin fraction + how far the worst point is below the band edge (normalised by "
                      "the band)."),
        ]),
        dict(group="D. Corridor accuracy (vs ground truth)", items=[
            dict(id="overestimation_max", unit="m", better="lower",
                 text="Largest amount the planner's width exceeds the true width (claims free space that is "
                      "not there). The dangerous direction."),
            dict(id="overestimation_p95", unit="m", better="lower", score="boundary (α)",
                 text="95th percentile of over-estimation."),
            dict(id="underestimation_rmse", unit="m", better="lower", score="boundary (β)",
                 text="RMS of under-estimation (planner is too conservative)."),
            dict(id="width_rate_rms", unit="–", better="lower", score="boundary (γ)",
                 text="RMS of dw/ds: how much the claimed width wobbles along the path."),
            dict(id="corridor_completeness", unit="0–1", better="higher",
                 text="Share of points with a valid width on both sides."),
        ]),
        dict(group="E. Temporal stability", items=[
            dict(id="jitter_lat_mean", unit="m", better="lower", score="jitter",
                 text=f"Mean lateral distance between this frame's path and the previous frame's path, over "
                      f"{c.jitter_range[0]:g}–{c.jitter_range[1]:g} m ahead. Planner flicker."),
            dict(id="jitter_lat_max", unit="m", better="lower", text="Largest such lateral jump."),
        ]),
    ]
    score_terms = [
        dict(id="laptime", weight="w1_laptime", formula="w1 · rel_laptime_excess"),
        dict(id="dkappa", weight="w2_dkappa", formula="w2 · dkappa_ds_rms"),
        dict(id="jitter", weight="w3_jitter", formula="w3 · jitter_lat_mean"),
        dict(id="margin", weight="w4_margin", formula="w4 · margin_penalty"),
        dict(id="boundary", weight="w5_boundary",
             formula="w5 · (α·overestimation_p95 + β·underestimation_rmse + γ·width_rate_rms)"),
    ]
    profiles = {k: asdict(v) for k, v in PRESETS.items()}
    profile_text = {
        "autocross_lap1": "First lap on an unknown track: safety first. Heavy weight on margin, corridor "
                          "accuracy and jitter, little on lap time. Used for every planner frame.",
        "trackdrive_lap2": "Known map, racing line: lap time and smoothness dominate. Used for the "
                           "whole driven lap.",
    }
    legality = [
        dict(id="self_intersecting_boundary", text="A boundary (blue or yellow chain) crosses itself, e.g. a "
                                                     "figure-8 layout."),
        dict(id="boundaries_cross", text="The blue and yellow boundaries cross each other."),
        dict(id="width<3m", text=f"Track narrower than {TR.MIN_WIDTH:g} m somewhere (cone to opposite boundary)."),
        dict(id="hairpin_outer_r<4.5m", text=f"Outer-boundary radius below {TR.MIN_OUTER_RADIUS:g} m "
                                             f"(hairpin outer diameter < 9 m)."),
        dict(id="cone_spacing>5m", text=f"Two consecutive cones on a boundary more than "
                                        f"{TR.MAX_CONE_SPACING:g} m apart (start-line orange cones fill their gap)."),
        dict(id="length_out_of_200-500m", text=f"Track length outside {TR.LENGTH_RANGE[0]:g}–"
                                               f"{TR.LENGTH_RANGE[1]:g} m."),
        dict(id="sections_overlap", text="Cones of two different parts of the track (more than 15 m apart "
                                         "along it) are closer than 1 m — the sections touch. Our threshold, "
                                         "not a written rule."),
    ]
    outcomes = [
        dict(id="lap_complete", text="The car drove a full lap (plus 20 m) on the planner's paths."),
        dict(id="off_track", text="The car, following the planner's path, ended up outside the track polygon."),
        dict(id="no_path", text="The planner returned no path, or one shorter than one step."),
        dict(id="error", text="The planner raised an exception (see detail) — fix the planner code."),
        dict(id="timeout", text="No full lap after driving 2× the track length (e.g. going in circles)."),
    ]
    return {"config": {f.name: getattr(c, f.name) for f in fields(c) if f.name not in ("vehicle", "weights")},
            "vehicle_default": asdict(c.vehicle), "sim": _sim_defaults(), "gates": gates, "metrics": metrics,
            "score_terms": score_terms, "profiles": profiles, "profile_text": profile_text,
            "legality": legality, "outcomes": outcomes}
