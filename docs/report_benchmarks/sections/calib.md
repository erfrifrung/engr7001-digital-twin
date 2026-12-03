## 1. Hand-eye self-calibration: pixel noise vs pose error

Solver: `self_calib_core.solve_hand_eye_se3` (corner-reprojection residual, Huber + MAD outlier pass), 8 gate poses (`CALIB_POSES_RAD`), 44 mm tag, f = 615 px 640x480, camera 0.7 m in front of the pose cloud, encoder noise σ = 0.0001 rad, true tag mount perturbed from CAD by σ = 2 mm / 1°. "Table-point error" maps a 5x5 grid of table points (x 0.20-0.60 m, y ±0.20 m) through the estimated vs true camera pose. "Accepted" = solve succeeded, fit RMS ≤ 1.5 mm and ≥ 5 inliers (the `calib_store` fit gates; the held-out leave-one-out gate is not re-run here to keep 1,000 trials tractable).

| σ (px) | n | cam err p50 (mm) | p95 (mm) | rot p50 (°) | rot p95 (°) | table err p50 (mm) | p95 (mm) | diverged (>50 mm) | accepted (95% CI) | accepted: table err p95 / worst (mm) | diverged but accepted |
|---|---|---|---|---|---|---|---|---|---|---|---|
| 0.1 | 1000 | 0.364 | 0.689 | 0.0286 | 0.0523 | 0.245 | 0.495 | 0.0% | 100.0% (99.6%-100.0%) | 0.50 / 0.86 | 0 |
| 0.25 | 1000 | 0.768 | 1.47 | 0.0568 | 0.108 | 0.468 | 1.04 | 0.0% | 100.0% (99.6%-100.0%) | 1.04 / 1.89 | 0 |
| 0.5 | 1000 | 1.41 | 2.81 | 0.105 | 0.202 | 0.893 | 1.91 | 0.4% | 99.6% (99.0%-99.8%) | 1.88 / 3.68 | 0 |
| 1 | 1000 | 2.9 | 5.34 | 0.215 | 0.392 | 1.76 | 3.64 | 0.7% | 61.2% (58.1%-64.2%) | 3.41 / 5.41 | 0 |
| 2 | 1000 | 5.91 | 11.5 | 0.434 | 0.836 | 3.59 | 8.37 | 0.6% | 0.0% (0.0%-0.4%) | nan / nan | 0 |

Medians / percentiles of error include every solve that returned (diverged ones too); the "accepted" columns are what would reach the robot after the `calib_store` fit gate.

![calibration noise](fig/calib_noise_vs_error.png)

### Pose-count ablation (σ = 0.5 px, random subset of the gate poses)

| poses | n | solver refused | diverged (>50 mm) | table err p50 (mm) | accepted | accepted: table err p95 / worst (mm) | diverged but accepted |
|---|---|---|---|---|---|---|---|
| 4 | 1000 | 2.8% | 7.5% | 4.03 | 0.0% | nan / nan | 0 |
| 5 | 1000 | 1.0% | 5.1% | 1.71 | 93.9% | 4.66 / 13.69 | 0 |
| 6 | 1000 | 0.0% | 1.7% | 1.26 | 98.1% | 2.82 / 7.52 | 0 |
| 7 | 1000 | 0.0% | 0.7% | 1 | 99.3% | 2.12 / 4.60 | 0 |
| 8 | 1000 | 0.0% | 0.3% | 0.901 | 99.7% | 1.84 / 3.53 | 0 |

![pose count](fig/calib_pose_count.png)
