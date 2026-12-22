# CLAUDE.md

## What this is

MATLAB simulation code of "A Right Invariant Extended Kalman Filter for Object Based SLAM" (Song, Zhang, Wu,
Wang, Zhao, Huang, RA-L 2022, arXiv 2109.05297). Three filters estimate the pose of a robot and of 6 objects
from noisy odometry and relative object poses: RI-EKF (the paper's method), Std-EKF and Ideal-EKF (Jacobians
at the ground truth). The code of the YCB-Video experiments (Table II) is not in the repository.

## Layout

- `Simulation/main.m` - entry point: loads `data.mat`, sets the noise (0.1 rad, 0.1 m), calls `stattest` with
  50 trials, saves RMSE and NEES figures. Run it from the repository root with `Simulation` on the path.
- `Simulation/stattest.m` - Monte-Carlo loop: adds noise, runs the three filters, sums MSE and NEES.
- `Simulation/posefeature_{RIEKF,StdEKF,idealEKF}.m` - the filters. State: 3 x (4N+4) matrix
  (R, R_1..R_N, x, p_1..p_N); covariance order is all rotations, then all positions.
- `Simulation/Augmentation*.m` - adds new objects to the state; `poseState_*`, `posestate_*` - group operations.
- `Simulation/data.mat` - ground truth, noise-free odometry `U` and observations (2000 steps, 6 objects). Its
  own `ODOM_noise`, `OBSV_noise` and `P0` are overwritten by `main.m`.
- `Math/` - SO(3)/SE(3) functions. `PBA_Jacobian.m` and the test scripts are not used by the simulation.

`FeatureRotation` and `FeaturePosition` MSE are sums over the 6 objects, not averages.

## Run (upstream)

MATLAB with the Statistics Toolbox (`mvnrnd`): `addpath Simulation; main` from the repository root.

## Docker (replication)

- `Dockerfile` - `gnuoctave/octave:9.4.0`, CPU only, non-root user. Usage in its header.
- `docker/run_demo.sh` - 50 trials in 3 processes, comparison with Table I, then the authors' `main.m` for the
  figures; prints `[demo] RESULT: PASS|FAIL`. Variables: `FIRST`, `LAST`, `JOBS`, `OUT_DIR`, `FIGURES`.
- `docker/run_trials.m` - one call of the authors' `stattest.m` per trial; trial k uses `randn` seed k.
- `docker/merge_trials.m` - averages the trials and applies the checks.
- `docker/octave_stubs/mvnrnd.m` - replaces the Statistics Toolbox function.
- `docker/cached/stattest.m` - gives the averages to `main.m`, so the figures need no second run.

No upstream file is changed.
