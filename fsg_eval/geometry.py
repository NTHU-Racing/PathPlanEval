"""Geometry helpers: implicit corridor reconstruction, ray casting for ground-truth widths,
cone-based online width estimation, polyline projection, and arc-length resampling."""
from __future__ import annotations

from dataclasses import dataclass
import numpy as np
from shapely.geometry import LineString, Point, Polygon
from shapely import prepared

from .models import INVALID_WIDTH, GroundTruthTrack


def wrap_angle(a):
    """Wrap angle(s) to [-pi, pi)."""
    return (np.asarray(a) + np.pi) % (2.0 * np.pi) - np.pi


def left_normals(yaw: np.ndarray) -> np.ndarray:
    """Unit left normals n_i = (-sin psi, cos psi)."""
    return np.column_stack([-np.sin(yaw), np.cos(yaw)])


def tangents(yaw: np.ndarray) -> np.ndarray:
    return np.column_stack([np.cos(yaw), np.sin(yaw)])


def valid_width_mask(w: np.ndarray) -> np.ndarray:
    """A width is 'valid' if it is not the -1.0 sentinel."""
    return ~np.isclose(w, INVALID_WIDTH)


def corridor_boundaries(xy: np.ndarray, yaw: np.ndarray, w_left: np.ndarray, w_right: np.ndarray):
    """p_L = p + w_left n, p_R = p - w_right n. Invalid widths give NaN rows."""
    n = left_normals(yaw)
    wl = np.where(valid_width_mask(w_left), w_left, np.nan)
    wr = np.where(valid_width_mask(w_right), w_right, np.nan)
    return xy + wl[:, None] * n, xy - wr[:, None] * n


# --------------------------------------------------------------------------------------
# Polyline projection
# --------------------------------------------------------------------------------------
@dataclass
class Projection:
    distance: np.ndarray      # (K,) unsigned distance to polyline
    lateral: np.ndarray       # (K,) signed offset, + = left of polyline direction
    seg: np.ndarray           # (K,) segment index
    t: np.ndarray             # (K,) clamped segment parameter in [0, 1]
    t_raw: np.ndarray         # (K,) unclamped parameter (to detect beyond-end projections)
    s: np.ndarray             # (K,) arc length of the foot point along the polyline


def project_points(points: np.ndarray, polyline: np.ndarray, closed: bool = False) -> Projection:
    """Project points onto a polyline (vectorised; O(K * M))."""
    pts = np.atleast_2d(np.asarray(points, float))
    P = np.asarray(polyline, float)
    if closed:
        P = np.vstack([P, P[:1]])
    a, b = P[:-1], P[1:]
    d = b - a
    seg_len2 = np.maximum((d ** 2).sum(1), 1e-12)
    rel = pts[:, None, :] - a[None, :, :]                       # (K, M, 2)
    t_raw = (rel * d[None]).sum(2) / seg_len2[None]
    t = np.clip(t_raw, 0.0, 1.0)
    foot = a[None] + t[..., None] * d[None]
    dist2 = ((pts[:, None, :] - foot) ** 2).sum(2)
    j = np.argmin(dist2, axis=1)
    k = np.arange(len(pts))
    dj = d[j]
    cross = dj[:, 0] * rel[k, j, 1] - dj[:, 1] * rel[k, j, 0]
    seg_len = np.sqrt(seg_len2)
    cum = np.concatenate([[0.0], np.cumsum(seg_len)])
    return Projection(distance=np.sqrt(dist2[k, j]), lateral=cross / seg_len[j], seg=j, t=t[k, j],
                      t_raw=t_raw[k, j], s=cum[j] + t[k, j] * seg_len[j])


# --------------------------------------------------------------------------------------
# Arc-length resampling / curvature
# --------------------------------------------------------------------------------------
def resample_polyline(P: np.ndarray, ds: float, closed: bool = False) -> np.ndarray:
    P = np.asarray(P, float)
    if closed:
        P = np.vstack([P, P[:1]])
    seg = np.linalg.norm(np.diff(P, axis=0), axis=1)
    s = np.concatenate([[0.0], np.cumsum(seg)])
    n = max(int(np.floor(s[-1] / ds)), 1)
    s_new = np.arange(n) * ds if closed else np.linspace(0.0, s[-1], n + 1)
    return np.column_stack([np.interp(s_new, s, P[:, 0]), np.interp(s_new, s, P[:, 1])])


def heading_curvature(P: np.ndarray, closed: bool = False):
    """Heading and curvature of an (approximately uniformly sampled) polyline via central differences."""
    P = np.asarray(P, float)
    if closed:
        dx = (np.roll(P[:, 0], -1) - np.roll(P[:, 0], 1)) / 2.0
        dy = (np.roll(P[:, 1], -1) - np.roll(P[:, 1], 1)) / 2.0
        ddx = np.roll(P[:, 0], -1) - 2 * P[:, 0] + np.roll(P[:, 0], 1)
        ddy = np.roll(P[:, 1], -1) - 2 * P[:, 1] + np.roll(P[:, 1], 1)
    else:
        dx, dy = np.gradient(P[:, 0]), np.gradient(P[:, 1])
        ddx, ddy = np.gradient(dx), np.gradient(dy)
    yaw = np.arctan2(dy, dx)
    kappa = (dx * ddy - dy * ddx) / np.maximum((dx ** 2 + dy ** 2) ** 1.5, 1e-12)
    return yaw, kappa


# --------------------------------------------------------------------------------------
# Ground truth
# --------------------------------------------------------------------------------------
def _boundary_line(P: np.ndarray, closed: bool) -> LineString:
    P = np.asarray(P, float)
    return LineString(np.vstack([P, P[:1]]) if closed else P)


def track_polygon(track: GroundTruthTrack) -> Polygon:
    """Drivable-area polygon. Closed tracks -> annulus (outer ring with inner hole)."""
    if track.closed:
        pl, pr = Polygon(track.left), Polygon(track.right)
        outer, inner = (pl, pr) if pl.area >= pr.area else (pr, pl)
        return Polygon(outer.exterior.coords, [inner.exterior.coords])
    return Polygon(np.vstack([track.left, track.right[::-1]]))


def _ray_hit_distance(origin: np.ndarray, direction: np.ndarray, line, length: float) -> float:
    ray = LineString([origin, origin + length * direction])
    hit = ray.intersection(line)
    if hit.is_empty:
        return np.nan
    o = Point(origin)
    if hasattr(hit, "geoms"):
        return min(o.distance(g) for g in hit.geoms)
    return o.distance(hit)


def ground_truth_widths(xy: np.ndarray, yaw: np.ndarray, track: GroundTruthTrack, ray_length: float = 30.0):
    """True widths w*_left, w*_right by casting rays along +n (to left boundary) and -n (to right)."""
    n = left_normals(yaw)
    left = _boundary_line(track.left, track.closed)
    right = _boundary_line(track.right, track.closed)
    wl = np.array([_ray_hit_distance(p, ni, left, ray_length) for p, ni in zip(xy, n)])
    wr = np.array([_ray_hit_distance(p, -ni, right, ray_length) for p, ni in zip(xy, n)])
    return wl, wr


def online_widths(xy: np.ndarray, yaw: np.ndarray, cones_xy: np.ndarray, window: float = 3.0,
                  max_lateral: float = 8.0):
    """Online fallback: project cones within a +-window longitudinal band onto +-n; the nearest cone on
    each side gives w*. NaN where no cone is observed on that side."""
    N = len(xy)
    wl, wr = np.full(N, np.nan), np.full(N, np.nan)
    if len(cones_xy) == 0 or N == 0:
        return wl, wr
    rel = cones_xy[None, :, :] - xy[:, None, :]                  # (N, C, 2)
    t, n = tangents(yaw), left_normals(yaw)
    lon = (rel * t[:, None, :]).sum(2)
    lat = (rel * n[:, None, :]).sum(2)
    in_win = (np.abs(lon) <= window) & (np.abs(lat) <= max_lateral)
    left_lat = np.where(in_win & (lat > 0), lat, np.inf).min(1)
    right_lat = np.where(in_win & (lat < 0), -lat, np.inf).min(1)
    wl[np.isfinite(left_lat)] = left_lat[np.isfinite(left_lat)]
    wr[np.isfinite(right_lat)] = right_lat[np.isfinite(right_lat)]
    return wl, wr


# --------------------------------------------------------------------------------------
# Cone intrusion into the claimed corridor
# --------------------------------------------------------------------------------------
def cone_intrusion_depths(xy: np.ndarray, w_left: np.ndarray, w_right: np.ndarray, cones_xy: np.ndarray,
                          closed: bool = False):
    """Depth by which each cone lies inside the claimed corridor (0 if outside).

    Each cone is projected onto the path polyline; the claimed widths are linearly interpolated at the
    foot point, and the depth is ``min(w_left - l, w_right + l)`` for lateral offset ``l`` (positive
    when the cone is strictly between the implied boundaries). Cones projecting beyond the ends of an
    open path, or onto stations with invalid widths, are treated as outside.

    Returns (depths, nearest_path_index).
    """
    C = len(cones_xy)
    if C == 0 or len(xy) < 2:
        return np.zeros(C), np.zeros(C, dtype=int)
    proj = project_points(cones_xy, xy, closed=closed)
    N = len(xy)
    i0 = proj.seg % N
    i1 = (proj.seg + 1) % N
    t = proj.t
    v0 = valid_width_mask(w_left[i0]) & valid_width_mask(w_right[i0])
    v1 = valid_width_mask(w_left[i1]) & valid_width_mask(w_right[i1])
    wl = (1 - t) * w_left[i0] + t * w_left[i1]
    wr = (1 - t) * w_right[i0] + t * w_right[i1]
    depth = np.minimum(wl - proj.lateral, wr + proj.lateral)
    outside = ~(v0 & v1)
    if not closed:
        last = len(xy) - 2
        outside |= ((proj.seg == 0) & (proj.t_raw < 0)) | ((proj.seg == last) & (proj.t_raw > 1))
    depth = np.where(outside, 0.0, np.maximum(depth, 0.0))
    nearest = np.where(t < 0.5, i0, i1)
    return depth, nearest


# --------------------------------------------------------------------------------------
# Containment
# --------------------------------------------------------------------------------------
def containment_violations(xy: np.ndarray, polygon: Polygon, closed_path: bool = False):
    """Indices of path points not strictly inside ``polygon`` and indices of segments crossing its boundary."""
    prep = prepared.prep(polygon)
    outside = [i for i, p in enumerate(xy) if not prep.contains(Point(p))]
    boundary = polygon.boundary
    P = np.vstack([xy, xy[:1]]) if closed_path else xy
    crossing = [i for i in range(len(P) - 1) if LineString(P[i:i + 2]).intersects(boundary)]
    return outside, crossing


def arc_length(xy: np.ndarray) -> np.ndarray:
    return np.concatenate([[0.0], np.cumsum(np.linalg.norm(np.diff(xy, axis=0), axis=1))])


def lateral_jitter(curr_xy: np.ndarray, curr_s: np.ndarray, prev_xy: np.ndarray,
                   s_range=(2.0, 15.0), prev_closed: bool = False):
    """Lateral displacement of P(t) against P(t-1) over the overlapping range s in [s0+lo, s0+hi]
    ahead of the vehicle (s0 = first station of P(t)). Points of P(t) whose projection falls off the
    ends of an open P(t-1) are excluded from the overlap.

    Returns (mean, max, indices_used)."""
    s_rel = curr_s - curr_s[0]
    idx = np.where((s_rel >= s_range[0]) & (s_rel <= s_range[1]))[0]
    if len(idx) == 0 or len(prev_xy) < 2:
        return np.nan, np.nan, idx
    proj = project_points(curr_xy[idx], prev_xy, closed=prev_closed)
    if not prev_closed:
        last = len(prev_xy) - 2
        keep = ~(((proj.seg == 0) & (proj.t_raw < 0)) | ((proj.seg == last) & (proj.t_raw > 1)))
        idx, d = idx[keep], proj.distance[keep]
    else:
        d = proj.distance
    if len(idx) == 0:
        return np.nan, np.nan, idx
    return float(d.mean()), float(d.max()), idx
