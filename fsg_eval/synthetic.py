"""Synthetic tracks / trajectories for tests and demos.

Centerlines are built analytically from piecewise-constant curvature segments so headings and
curvatures are exact.
"""
from __future__ import annotations

import numpy as np

from .geometry import left_normals
from .models import Cone, ConeColor, ConeMap, GroundTruthTrack, Trajectory


def integrate_curvature(segments: list[tuple[float, float]], ds: float, x0=0.0, y0=0.0, yaw0=0.0,
                        closed: bool = False):
    """Sample a centerline made of (length, curvature) segments every ``ds``.

    Returns s, x, y, yaw, kappa (N points). For closed loops the last sample is one ``ds`` before the start.
    """
    bounds = np.cumsum([0.0] + [L for L, _ in segments])
    total = bounds[-1]
    n = int(round(total / ds)) if closed else int(np.floor(total / ds + 1e-9)) + 1
    s = np.arange(n) * ds
    x, y, yaw, kap = (np.empty(n) for _ in range(4))
    # state at the start of each segment
    states = [(x0, y0, yaw0)]
    for L, k in segments:
        states.append(_advance(*states[-1], k, L))
    for i, si in enumerate(s):
        j = min(np.searchsorted(bounds, si, side="right") - 1, len(segments) - 1)
        L, k = segments[j]
        x[i], y[i], yaw[i] = _advance(*states[j], k, si - bounds[j])
        kap[i] = k
    return s, x, y, (yaw + np.pi) % (2 * np.pi) - np.pi, kap


def _advance(x, y, yaw, k, d):
    if abs(k) < 1e-12:
        return x + d * np.cos(yaw), y + d * np.sin(yaw), yaw
    r = 1.0 / k
    return x + r * (np.sin(yaw + k * d) - np.sin(yaw)), y - r * (np.cos(yaw + k * d) - np.cos(yaw)), yaw + k * d


def make_trajectory(s, x, y, yaw, kappa, ds, w_left, w_right, closed=False, v=None) -> Trajectory:
    n = len(s)
    wl = np.broadcast_to(np.asarray(w_left, float), (n,))
    wr = np.broadcast_to(np.asarray(w_right, float), (n,))
    v = np.zeros(n) if v is None else v
    return Trajectory.from_arrays(ds=ds, is_closed_loop=closed, s=s, x=x, y=y, yaw=yaw, curvature=kappa,
                                  w_left=wl, w_right=wr, v=v, a=np.zeros(n))


def offset_line(x, y, yaw, offset):
    n = left_normals(yaw)
    return np.column_stack([x, y]) + offset * n


def cones_along(x, y, yaw, half_width: float, spacing_pts: int) -> ConeMap:
    """Blue cones on the left, yellow on the right, every ``spacing_pts`` samples."""
    L = offset_line(x, y, yaw, +half_width)[::spacing_pts]
    R = offset_line(x, y, yaw, -half_width)[::spacing_pts]
    return ConeMap([Cone(px, py, ConeColor.BLUE) for px, py in L] +
                   [Cone(px, py, ConeColor.YELLOW) for px, py in R])


# --------------------------------------------------------------------------------------
# Scenarios
# --------------------------------------------------------------------------------------
def oval(straight=30.0, radius=10.0, half_width=1.75, ds=0.5, cone_spacing=3.0):
    """CCW stadium oval starting mid-straight. Returns (trajectory, cones, ground-truth track)."""
    total = 2 * straight + 2 * np.pi * radius
    ds = total / round(total / ds)                       # make the loop an integer number of steps
    segs = [(straight / 2, 0.0), (np.pi * radius, 1 / radius), (straight, 0.0), (np.pi * radius, 1 / radius),
            (straight / 2, 0.0)]
    s, x, y, yaw, k = integrate_curvature(segs, ds, closed=True)
    traj = make_trajectory(s, x, y, yaw, k, ds, half_width, half_width, closed=True)
    cones = cones_along(x, y, yaw, half_width, max(1, int(round(cone_spacing / ds))))
    # dense ground truth
    sd, xd, yd, yawd, _ = integrate_curvature(segs, 0.1, closed=True)
    track = GroundTruthTrack(left=offset_line(xd, yd, yawd, half_width), right=offset_line(xd, yd, yawd, -half_width),
                             closed=True, centerline=np.column_stack([xd, yd]))
    return traj, cones, track


def hairpin(radius=4.5, w_inner=1.75, w_outer=1.75, straight=10.0, ds=0.25, cone_spacing=2.0,
            track_half_width=None):
    """Open path: straight, 180 deg left hairpin of ``radius``, straight. Inner side = left."""
    segs = [(straight, 0.0), (np.pi * radius, 1 / radius), (straight, 0.0)]
    s, x, y, yaw, k = integrate_curvature(segs, ds)
    traj = make_trajectory(s, x, y, yaw, k, ds, w_inner, w_outer)
    hw_l = w_inner if track_half_width is None else track_half_width
    hw_r = w_outer if track_half_width is None else track_half_width
    sp = max(1, int(round(cone_spacing / ds)))
    cones = ConeMap([Cone(*p, ConeColor.BLUE) for p in offset_line(x, y, yaw, hw_l)[::sp]] +
                    [Cone(*p, ConeColor.YELLOW) for p in offset_line(x, y, yaw, -hw_r)[::sp]])
    return traj, cones


def straight(length=30.0, half_width=1.75, ds=0.5, cone_spacing=2.5):
    s, x, y, yaw, k = integrate_curvature([(length, 0.0)], ds)
    traj = make_trajectory(s, x, y, yaw, k, ds, half_width, half_width)
    cones = cones_along(x, y, yaw, half_width, max(1, int(round(cone_spacing / ds))))
    return traj, cones


def arc_local(length=25.0, radius=20.0, half_width=1.75, ds=0.5, lateral_shift=0.0):
    """Local (open) planning horizon on a gentle left arc, optionally shifted laterally along the normals."""
    s, x, y, yaw, k = integrate_curvature([(length, 1.0 / radius)], ds)
    xy = offset_line(x, y, yaw, lateral_shift)
    # a left shift moves the path towards the arc centre -> its curvature becomes 1/(R - shift)
    k_shift = np.full_like(k, 1.0 / (radius - lateral_shift))
    return make_trajectory(s, xy[:, 0], xy[:, 1], yaw, k_shift, ds, half_width - lateral_shift,
                           half_width + lateral_shift)
