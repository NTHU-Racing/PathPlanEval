# TH11 autox path planner — offline evaluation

- Planner params: `/home/th12-dv/TH11-Driverless/src/3_drive/path_plan/config/path_plan_autox.yaml`
- Maps: **10060**, step 1.0 m/frame, wall time 8445.6 s

## Closed-loop lap

| outcome | maps | share |
|---|---:|---:|
| lap_complete | 9998 | 99.4% |
| off_track | 55 | 0.5% |
| no_path | 7 | 0.1% |

Completed laps evaluated: 9998, lap gate pass rate 83.0%, mean lap score 82.2 (ignoring gates: 99.0), mean T_lap/T_ref 0.960.
Lap gate failures: {'max_curvature': 1575, 'cone_clearance': 70, 'closed_loop_seam': 120, 'heading_continuity': 43}. Maps whose ground-truth centerline already exceeds kappa_max 0.30: 6620; lap max_curvature failures on maps whose centerline is within it (planner's fault): 197.

## Per-frame trajectories (first lap)

- Frames: 2975956, pass rate **49.4%**, mean frame score 48.0
- IT-fallback share: 0.0%
- Planning time: mean 19.27 ms, p99 of per-map max 65.35 ms

| hard gate | frames failing | maps with >=1 failing frame |
|---|---:|---:|
| sanity_monotonicity | 0.0% | 0.0% |
| cone_clearance | 0.2% | 6.0% |
| boundary_containment | 0.1% | 3.7% |
| max_curvature | 44.6% | 99.9% |
| heading_continuity | 11.6% | 86.2% |
| width_plausibility | 1.1% | 14.5% |
| cone_intrusion | 10.3% | 59.6% |
| normal_folding | 10.5% | 83.5% |

| frame metric (mean over maps of per-map mean) | value |
|---|---:|
| max_abs_curvature | 0.304 |
| dkappa_ds_rms | 0.102 |
| min_cone_distance | 1.657 |
| min_clearance | 1.615 |
| overestimation_max | 0.067 |
| overestimation_p95 | 0.004 |
| underestimation_rmse | 0.018 |
| width_rate_rms | 0.071 |
| corridor_completeness | 0.950 |
| jitter_lat_mean | 0.007 |
| jitter_lat_max | 0.032 |

## Maps without a completed lap (first 30)

| map | outcome | progress | detail |
|---|---|---:|---|
| track_10029_20261111_140018_059 | off_track | 0.0% | frame 0: car left the track at (6.5, -21.9) |
| track_3648_20261111_060853_333 | off_track | 0.0% | frame 0: car left the track at (-17.6, 15.1) |
| track_4379_20261111_070236_280 | off_track | 0.0% | frame 0: car left the track at (9.2, -11.1) |
| track_4719_20261111_072752_863 | off_track | 0.0% | frame 0: car left the track at (-5.0, 36.6) |
| track_6432_20261111_093712_617 | off_track | 0.0% | frame 0: car left the track at (1.8, 21.0) |
| track_6620_20261111_095141_802 | off_track | 0.0% | frame 0: car left the track at (-10.5, -11.6) |
| track_8751_20261111_122711_036 | off_track | 0.7% | frame 2: car left the track at (10.6, 5.6) |
| track_3397_20261111_055057_455 | off_track | 1.8% | frame 5: car left the track at (4.8, -17.4) |
| track_7217_20261111_103657_557 | off_track | 1.9% | frame 6: car left the track at (5.5, -13.1) |
| track_4537_20261111_071415_689 | no_path | 1.9% | frame 7: planner source=bs, 31 nodes |
| track_8921_20261111_123840_009 | off_track | 2.5% | frame 7: car left the track at (15.3, 0.9) |
| track_3838_20261111_062313_068 | off_track | 3.2% | frame 8: car left the track at (-11.7, 8.3) |
| track_3729_20261111_061515_706 | off_track | 3.9% | frame 13: car left the track at (-23.0, -22.8) |
| track_8162_20261111_114538_312 | off_track | 4.2% | frame 13: car left the track at (-10.8, -13.3) |
| track_6202_20261111_092108_983 | no_path | 4.7% | frame 21: planner source=bs, 31 nodes |
| track_7325_20261111_104306_057 | off_track | 5.6% | frame 16: car left the track at (0.8, 3.2) |
| track_7535_20261111_105929_737 | off_track | 5.9% | frame 27: car left the track at (-27.5, 12.2) |
| track_3828_20261111_062224_555 | off_track | 6.2% | frame 21: car left the track at (-24.9, -2.8) |
| track_3350_20261111_054632_764 | off_track | 6.9% | frame 28: car left the track at (10.2, 33.0) |
| track_4132_20261111_064558_963 | off_track | 7.5% | frame 28: car left the track at (15.2, -15.5) |
| track_3879_20261111_062658_842 | off_track | 9.9% | frame 29: car left the track at (2.7, 6.7) |
| track_5922_20261111_090013_410 | off_track | 9.9% | frame 39: car left the track at (-12.8, 32.7) |
| track_496_20261111_021320_978 | off_track | 10.1% | frame 42: car left the track at (0.4, 4.9) |
| track_7602_20261111_110311_893 | off_track | 10.1% | frame 35: car left the track at (-12.8, 3.3) |
| track_9327_20261111_130859_242 | off_track | 10.4% | frame 37: car left the track at (12.2, -1.9) |
| track_5359_20261111_081545_416 | off_track | 10.6% | frame 31: car left the track at (-7.1, 8.1) |
| track_2297_20261111_043022_658 | off_track | 11.8% | frame 43: car left the track at (9.9, -2.1) |
| track_1058_20261111_025344_440 | off_track | 13.8% | frame 52: car left the track at (4.9, 11.9) |
| track_6955_20261111_101849_305 | no_path | 14.7% | frame 48: planner source=bs, 31 nodes |
| track_7257_20261111_103920_827 | no_path | 15.1% | frame 47: planner source=bs, 31 nodes |
