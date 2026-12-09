"""Deterministic forward-backward longitudinal velocity profiler (quasi-steady-state, decoupled
longitudinal/lateral limits)."""
from __future__ import annotations

from dataclasses import dataclass

import numpy as np

from .models import VehicleLimits


@dataclass
class VelocityProfile:
    v: np.ndarray          # (N,) speed at each station
    v_lat: np.ndarray      # (N,) curvature speed limit
    lap_time: float        # s, along the profile (closed: full lap incl. seam segment)


def _segment_time(v_a: np.ndarray, v_b: np.ndarray, ds: float) -> np.ndarray:
    # Constant-acceleration segment time: 2 ds / (v_a + v_b). Avoids the 1/0 of ds/v_i at standstill.
    return 2.0 * ds / np.maximum(v_a + v_b, 1e-6)


def profile_velocity(kappa: np.ndarray, ds: float, limits: VehicleLimits, closed: bool = False,
                     v_start: float | None = None) -> VelocityProfile:
    """Forward-backward velocity profile.

    1. v_lat_i = min(v_max, sqrt(a_y,max / max(|kappa_i|, 1e-6)))
    2. forward:  v_i = min(v_lat_i, sqrt(v_{i-1}^2 + 2 a_accel ds))
    3. backward: v_i = min(v_i,     sqrt(v_{i+1}^2 + 2 a_brake ds))
    4. closed loops: each pass runs two laps (starting at the slowest corner) so the seam is consistent.
    """
    kappa = np.asarray(kappa, float)
    N = len(kappa)
    if N == 0:
        return VelocityProfile(np.zeros(0), np.zeros(0), 0.0)
    v_lat = np.minimum(limits.v_max, np.sqrt(limits.a_lat_max / np.maximum(np.abs(kappa), 1e-6)))
    acc2, brk2 = 2.0 * limits.a_accel * ds, 2.0 * limits.a_brake * ds
    v = v_lat.copy()

    if closed:
        start = int(np.argmin(v_lat))
        for k in range(1, 2 * N + 1):                         # forward, two laps
            i, j = (start + k) % N, (start + k - 1) % N
            v[i] = min(v[i], np.sqrt(v[j] ** 2 + acc2))
        for k in range(1, 2 * N + 1):                         # backward, two laps
            i, j = (start - k) % N, (start - k + 1) % N
            v[i] = min(v[i], np.sqrt(v[j] ** 2 + brk2))
        t = _segment_time(v, np.roll(v, -1), ds).sum()
    else:
        v0 = limits.v_start if v_start is None else v_start
        v[0] = min(v_lat[0], max(v0, 0.0))
        for i in range(1, N):
            v[i] = min(v[i], np.sqrt(v[i - 1] ** 2 + acc2))
        for i in range(N - 2, -1, -1):
            v[i] = min(v[i], np.sqrt(v[i + 1] ** 2 + brk2))
        t = _segment_time(v[:-1], v[1:], ds).sum() if N > 1 else 0.0

    return VelocityProfile(v=v, v_lat=v_lat, lap_time=float(t))
