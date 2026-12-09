"""Track-layout legality checks for cone maps against the FS(G) driverless track rules
(FS Rules D8 / FSG DV Handbook, as read here):

- boundaries are simple, closed and do not cross each other (no figure-8 / overlapping sections)
- minimum track width 3 m
- hairpin minimum outer diameter 9 m  (outer-boundary radius >= 4.5 m)
- maximum cone spacing in driving direction 5 m
- trackdrive length 200-500 m (reported; autocross may be longer)

Cone positions are noisy, so radius is measured on the circle through cones roughly `span` metres apart
rather than through neighbouring cones, and thresholds have a small tolerance.
"""
from __future__ import annotations

from dataclasses import asdict, dataclass

import numpy as np
from scipy.spatial import cKDTree
from shapely.geometry import LinearRing, Point

MIN_WIDTH = 3.0
MIN_OUTER_RADIUS = 4.5
MAX_CONE_SPACING = 5.0
LENGTH_RANGE = (200.0, 500.0)


@dataclass
class TrackLegality:
    simple_boundaries: bool
    boundaries_disjoint: bool
    min_width: float
    min_outer_radius: float
    max_cone_spacing: float
    length: float
    min_section_gap: float           # closest cones of two parts of the track > 15 m apart along it
    violations: list[str]

    @property
    def legal(self) -> bool:
        return not self.violations

    def to_dict(self) -> dict:
        d = asdict(self)
        d["legal"] = self.legal
        d["violations"] = ";".join(self.violations)
        return d


def _signed_menger(p: np.ndarray, span: float) -> np.ndarray:
    """Signed curvature at each cone of a closed polyline, from the circle through the cones about
    `span` metres before and after it (+ = left turn)."""
    n = len(p)
    seg = np.linalg.norm(np.roll(p, -1, 0) - p, axis=1)
    s = np.concatenate([[0], np.cumsum(seg)])
    L = s[-1]
    ext = np.concatenate([s[:-1] - L, s[:-1], s[:-1] + L])
    k = np.empty(n)
    for i in range(n):
        a = np.searchsorted(ext, s[i] - span + L, side="right") - 1
        b = np.searchsorted(ext, s[i] + span + L, side="left")
        A, B, C = p[a % n], p[i], p[b % n]
        ab, bc, ca = np.linalg.norm(B - A), np.linalg.norm(C - B), np.linalg.norm(A - C)
        cross = (B - A)[0] * (C - A)[1] - (B - A)[1] * (C - A)[0]
        k[i] = 2 * cross / (ab * bc * ca) if ab * bc * ca > 1e-9 else 0.0
    return k


def check_track(left: np.ndarray, right: np.ndarray, centerline: np.ndarray, orange: np.ndarray | None = None, *,
                span: float = 3.0, tol: float = 0.1, min_gap: float = 1.0) -> TrackLegality:
    """`left`/`right`: ordered boundaries of a closed track, oriented so left is on the left. `orange`:
    start/finish cones, which close the blue/yellow gaps at the start line for the spacing check.
    `min_gap`: cones of two different track sections closer than this count as overlapping sections
    (not a written rule; such a layout is not buildable as two separate lanes)."""
    rl, rr = LinearRing(left), LinearRing(right)
    simple = bool(rl.is_simple and rr.is_simple)
    disjoint = not rl.intersects(rr)

    w = min(min(rr.distance(Point(q)) for q in left), min(rl.distance(Point(q)) for q in right))

    kl, kr = _signed_menger(left, span), _signed_menger(right, span)
    outer = np.concatenate([-kl[kl < 0], kr[kr > 0]])      # left is outer in right turns and vice versa
    r_out = float(1.0 / outer.max()) if outer.size and outer.max() > 0 else float("inf")

    spacing = 0.0
    for b in (left, right):
        nxt = np.roll(b, -1, 0)
        d = np.linalg.norm(nxt - b, axis=1)
        if orange is not None and len(orange):     # a start cone inside the gap splits it
            mid = 0.5 * (b + nxt)
            near = np.linalg.norm(mid[:, None] - orange[None], axis=2).min(1) < 0.5 * d + 1.0
            d = np.where(near, d / 2, d)
        spacing = max(spacing, float(d.max()))
    length = float(np.linalg.norm(np.roll(centerline, -1, 0) - centerline, axis=1).sum())

    # Section gap: cones from parts of the track at least 15 m apart along the centerline.
    cones = np.vstack([left, right])
    s_cl = np.concatenate([[0], np.cumsum(np.linalg.norm(np.diff(centerline, axis=0), axis=1))])
    _, idx = cKDTree(centerline).query(cones)
    s_c = s_cl[idx]
    gap = float("inf")
    for i, j in cKDTree(cones).query_pairs(8.0):
        ds = abs(s_c[i] - s_c[j])
        if min(ds, length - ds) > 15.0:
            gap = min(gap, float(np.linalg.norm(cones[i] - cones[j])))

    v = []
    if not simple:
        v.append("self_intersecting_boundary")
    if not disjoint:
        v.append("boundaries_cross")
    if w < MIN_WIDTH - tol:
        v.append("width<3m")
    if r_out < MIN_OUTER_RADIUS - tol:
        v.append("hairpin_outer_r<4.5m")
    if spacing > MAX_CONE_SPACING + tol:
        v.append("cone_spacing>5m")
    if gap < min_gap:
        v.append("sections_overlap")
    if not LENGTH_RANGE[0] <= length <= LENGTH_RANGE[1]:
        v.append("length_out_of_200-500m")
    return TrackLegality(simple, disjoint, float(w), r_out, float(spacing), length, gap, v)
