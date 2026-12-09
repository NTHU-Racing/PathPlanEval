"""Data models mirroring ``fsd_msgs`` plus evaluator configuration and report types.

Conventions (fsd_interface_protocol.md): REP-103, SI units, CCW-positive ``yaw``
and ``curvature``. A width of ``-1.0`` marks an invalid / unknown corridor width.
"""
from __future__ import annotations

import json
from dataclasses import asdict, dataclass, field, fields, replace
from enum import IntEnum
from pathlib import Path
from typing import Any, Optional

import numpy as np

INVALID_WIDTH = -1.0


class ConeColor(IntEnum):
    UNKNOWN = 0
    BLUE = 1
    YELLOW = 2
    ORANGE_SMALL = 3
    ORANGE_BIG = 4


@dataclass
class Cone:
    x: float
    y: float
    color: int = ConeColor.UNKNOWN


@dataclass
class ConeMap:
    cones: list[Cone] = field(default_factory=list)

    def xy(self) -> np.ndarray:
        if not self.cones:
            return np.zeros((0, 2))
        return np.array([[c.x, c.y] for c in self.cones], dtype=float)

    def colors(self) -> np.ndarray:
        return np.array([int(c.color) for c in self.cones], dtype=int)

    @classmethod
    def from_dict(cls, d: dict) -> "ConeMap":
        return cls(cones=[Cone(float(c["x"]), float(c["y"]), int(c.get("color", 0))) for c in d.get("cones", [])])

    def to_dict(self) -> dict:
        return {"cones": [{"x": c.x, "y": c.y, "color": int(c.color)} for c in self.cones]}


@dataclass
class PathPoint:
    s: float
    x: float
    y: float
    yaw: float
    curvature: float
    w_left: float = INVALID_WIDTH
    w_right: float = INVALID_WIDTH
    v: float = 0.0
    a: float = 0.0


_PP_FIELDS = [f.name for f in fields(PathPoint)]


@dataclass
class Trajectory:
    points: list[PathPoint]
    ds: float
    is_closed_loop: bool = False
    version: int = 0
    timestamp: float = 0.0

    def __len__(self) -> int:
        return len(self.points)

    def array(self, name: str) -> np.ndarray:
        return np.array([getattr(p, name) for p in self.points], dtype=float)

    def xy(self) -> np.ndarray:
        return np.column_stack([self.array("x"), self.array("y")]) if self.points else np.zeros((0, 2))

    @classmethod
    def from_arrays(cls, ds: float, is_closed_loop: bool = False, version: int = 0, timestamp: float = 0.0,
                    **cols: np.ndarray) -> "Trajectory":
        """Build from column arrays; ``s, x, y, yaw, curvature`` required, the rest default."""
        n = len(cols["x"])
        pts = [PathPoint(**{k: float(cols[k][i]) for k in _PP_FIELDS if k in cols}) for i in range(n)]
        return cls(points=pts, ds=float(ds), is_closed_loop=is_closed_loop, version=version, timestamp=timestamp)

    @classmethod
    def from_dict(cls, d: dict) -> "Trajectory":
        pts = [PathPoint(**{k: float(p[k]) for k in _PP_FIELDS if k in p}) for p in d["points"]]
        return cls(points=pts, ds=float(d["ds"]), is_closed_loop=bool(d.get("is_closed_loop", False)),
                   version=int(d.get("version", 0)), timestamp=float(d.get("timestamp", 0.0)))

    def to_dict(self) -> dict:
        return {"is_closed_loop": self.is_closed_loop, "ds": self.ds, "version": self.version,
                "timestamp": self.timestamp, "points": [asdict(p) for p in self.points]}


@dataclass
class GroundTruthTrack:
    """Ordered left (blue) / right (yellow) boundaries; optional reference centerline for T_ref."""
    left: np.ndarray            # (N, 2)
    right: np.ndarray           # (M, 2)
    closed: bool = True
    centerline: Optional[np.ndarray] = None   # (K, 2)

    @classmethod
    def from_dict(cls, d: dict) -> "GroundTruthTrack":
        cl = d.get("centerline")
        return cls(left=np.asarray(d["left"], float), right=np.asarray(d["right"], float),
                   closed=bool(d.get("closed", True)), centerline=None if cl is None else np.asarray(cl, float))

    def to_dict(self) -> dict:
        out = {"left": self.left.tolist(), "right": self.right.tolist(), "closed": self.closed}
        if self.centerline is not None:
            out["centerline"] = self.centerline.tolist()
        return out


# --------------------------------------------------------------------------------------
# Configuration
# --------------------------------------------------------------------------------------
@dataclass
class VehicleLimits:
    v_max: float = 20.0          # m/s
    a_accel: float = 8.0         # m/s^2, longitudinal acceleration limit
    a_brake: float = 12.0        # m/s^2, longitudinal braking limit (magnitude)
    a_lat_max: float = 12.0      # m/s^2
    v_start: float = 0.0         # m/s, initial speed for open paths (None-like: <0 -> use points[0].v)


@dataclass
class ScoreWeights:
    w1_laptime: float = 50.0     # per unit relative lap-time excess
    w2_dkappa: float = 10.0      # per (1/m^2) RMS dkappa/ds
    w3_jitter: float = 20.0      # per metre of mean lateral jitter
    w4_margin: float = 20.0      # per unit MarginPenalty
    w5_boundary: float = 10.0    # per unit BoundaryPenalty
    alpha: float = 5.0           # P95(e+)
    beta: float = 1.0            # RMSE(e-)
    gamma: float = 1.0           # RMS(dw/ds)


PRESETS: dict[str, ScoreWeights] = {
    # Lap 1 / exploration: safety-oriented
    "autocross_lap1": ScoreWeights(w1_laptime=15.0, w2_dkappa=5.0, w3_jitter=40.0, w4_margin=40.0,
                                   w5_boundary=20.0, alpha=5.0, beta=1.0, gamma=1.0),
    # Lap 2+ / known map: speed- and smoothness-oriented
    "trackdrive_lap2": ScoreWeights(w1_laptime=100.0, w2_dkappa=30.0, w3_jitter=5.0, w4_margin=10.0,
                                    w5_boundary=20.0, alpha=5.0, beta=1.5, gamma=1.0),
}


@dataclass
class EvalConfig:
    profile: str = "autocross_lap1"
    car_width: float = 1.4
    safety_margin: float = 0.2              # => required cone clearance 0.9 m
    ds_tolerance: float = 0.05              # relative
    kappa_max: float = 0.30
    heading_slack: float = 0.05             # rad
    seam_heading_tol: float = 0.05          # rad
    seam_kappa_tol: float = 0.05            # 1/m
    width_min: float = 3.0
    width_max: float = 6.0
    max_cone_intrusion: float = 0.15
    fold_limit: float = 0.85
    margin_band: float = 0.20               # "near minimum safety margin" band
    online_window: float = 3.0              # longitudinal half-window for cone-based w* fallback
    online_max_lateral: float = 8.0         # ignore cones farther than this laterally
    jitter_range: tuple[float, float] = (2.0, 15.0)
    ray_length: float = 30.0
    t_ref: Optional[float] = None           # overrides reference lap time if set
    vehicle: VehicleLimits = field(default_factory=VehicleLimits)
    weights: Optional[ScoreWeights] = None  # None -> take from profile preset

    @property
    def required_clearance(self) -> float:
        return self.car_width / 2.0 + self.safety_margin

    def resolved_weights(self) -> ScoreWeights:
        if self.weights is not None:
            return self.weights
        if self.profile not in PRESETS:
            raise ValueError(f"unknown profile {self.profile!r}; choose from {sorted(PRESETS)}")
        return PRESETS[self.profile]

    @classmethod
    def from_dict(cls, d: dict) -> "EvalConfig":
        d = dict(d)
        veh = VehicleLimits(**d.pop("vehicle", {}))
        w = d.pop("weights", None)
        if "jitter_range" in d:
            d["jitter_range"] = tuple(d["jitter_range"])
        cfg = cls(vehicle=veh, **d)
        if w is not None:
            base = PRESETS.get(cfg.profile, ScoreWeights())
            cfg = replace(cfg, weights=replace(base, **w))
        return cfg

    @classmethod
    def load(cls, path: str | Path) -> "EvalConfig":
        text = Path(path).read_text()
        if str(path).endswith((".yaml", ".yml")):
            import yaml
            return cls.from_dict(yaml.safe_load(text) or {})
        return cls.from_dict(json.loads(text))


# --------------------------------------------------------------------------------------
# Report
# --------------------------------------------------------------------------------------
@dataclass
class GateResult:
    name: str
    passed: bool
    applicable: bool = True
    worst_index: Optional[int] = None
    worst_value: Optional[float] = None
    limit: Optional[float] = None
    failing_indices: list[int] = field(default_factory=list)
    detail: str = ""


@dataclass
class EvalReport:
    passed: bool
    score: float
    profile: str
    gates: list[GateResult]
    metrics: dict[str, Any]
    score_breakdown: dict[str, float]
    # Diagnostic arrays (not part of the JSON report by default)
    diagnostics: dict[str, Any] = field(default_factory=dict, repr=False)

    def failed_gates(self) -> list[GateResult]:
        return [g for g in self.gates if not g.passed]

    def to_dict(self) -> dict:
        """JSON-safe dict (NaN/Inf -> null, numpy scalars -> Python)."""
        return _json_safe({
            "passed": self.passed,
            "score": self.score,
            "profile": self.profile,
            "gates": [asdict(g) for g in self.gates],
            "metrics": self.metrics,
            "score_breakdown": self.score_breakdown,
        })


def _json_safe(o: Any) -> Any:
    if isinstance(o, dict):
        return {k: _json_safe(v) for k, v in o.items()}
    if isinstance(o, (list, tuple)):
        return [_json_safe(v) for v in o]
    if isinstance(o, (np.bool_, bool)):
        return bool(o)
    if isinstance(o, (np.integer,)):
        return int(o)
    if isinstance(o, (float, np.floating)):
        return float(o) if np.isfinite(o) else None
    return o
