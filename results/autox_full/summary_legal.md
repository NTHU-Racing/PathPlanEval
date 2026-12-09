# TH11 autox path planner — offline evaluation (FS-legal maps only)

- Planner params: `autox.yaml (legal maps only)`
- Maps: **9510**, step 1.0 m/frame, wall time 0 s

## Closed-loop lap

| outcome | maps | share |
|---|---:|---:|
| lap_complete | 9510 | 100.0% |

Completed laps evaluated: 9510, lap gate pass rate 83.8%, mean lap score 83.0 (ignoring gates: 99.0), mean T_lap/T_ref 0.960.
Lap gate failures: {'max_curvature': 1459, 'closed_loop_seam': 116, 'heading_continuity': 37, 'cone_clearance': 2}. Maps whose ground-truth centerline already exceeds kappa_max 0.30: 6275; lap max_curvature failures on maps whose centerline is within it (planner's fault): 181.

## Per-frame trajectories (first lap)

- Frames: 2809687, pass rate **49.8%**, mean frame score 48.6
- IT-fallback share: 0.0%
- Planning time: mean 19.10 ms, p99 of per-map max 65.08 ms

| hard gate | frames failing | maps with >=1 failing frame |
|---|---:|---:|
| sanity_monotonicity | 0.0% | 0.0% |
| cone_clearance | 0.0% | 4.6% |
| boundary_containment | 0.0% | 2.6% |
| max_curvature | 44.4% | 99.9% |
| heading_continuity | 11.4% | 85.9% |
| width_plausibility | 0.4% | 12.2% |
| cone_intrusion | 10.2% | 58.8% |
| normal_folding | 10.3% | 83.1% |

| frame metric (mean over maps of per-map mean) | value |
|---|---:|
| max_abs_curvature | 0.302 |
| dkappa_ds_rms | 0.101 |
| min_cone_distance | 1.665 |
| min_clearance | 1.622 |
| overestimation_max | 0.060 |
| overestimation_p95 | 0.004 |
| underestimation_rmse | 0.016 |
| width_rate_rms | 0.070 |
| corridor_completeness | 0.950 |
| jitter_lat_mean | 0.006 |
| jitter_lat_max | 0.031 |
