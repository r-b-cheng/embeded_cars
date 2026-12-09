# Manual sonar mapping | P0–P4 experimental offline module

**Boundary:** do not change `patrol/`, `map_nav/`, `fusion/` or board firmware. This module has no motor/network I/O. It is not autonomous navigation or a safety-qualified map.

## Run

From repository root, Python 3.10+:

```sh
python3 -m venv .venv
source .venv/bin/activate  # Windows PowerShell: .venv\Scripts\Activate.ps1
python -m pip install -r sonar_mapping/requirements.txt
cd sonar_mapping
python -m unittest -v test_mapping
python experiment.py --backend analytic --seeds 5 --first-seed 100 --modes ABCDEFG --out results
python report_figures.py --results results --out figures
```

Use the original project simulator (optional integration adapter; not executed in the delivery container):

```sh
# From repository root, with the same venv active
python -m pip install -e envs
cd sonar_mapping
python experiment.py --backend gym --scene staggered --seeds 1 --modes CG --out gym_smoke
```

The analytic backend uses five repository scene geometries (01–05) and one staggered-wall scene, with constant-twist kinematics, quantized 20-pulse wheels, assumed gyro error, slip, range noise/dropout. These assumptions are not independent hardware error distributions. It is not the original Gym runtime or a 3-D acoustic model. The scripted operator trajectory is independent of estimator outputs. All algorithms see the same sensor frames. Ground truth is only used to score and simulate the independently surveyed endpoint in F/G. The fixed grid origin is a survey-area configuration supplied to all groups. One stressed T route collided (seed 102); excluded from all groups and recorded in skipped.json. No data was hidden from the aggregate. The first seed in each scene/profile is stored as NPZ and replay JSON; the other seeds are reproducibly regenerated. Signed simulated counts are idealized; actual LM393 directions depend on commands.

## A–G

A: pencil ray + encoder yaw; B: cone + encoder yaw; C: cone + signed wheel translation and gyro yaw; D: C plus repeated-clear arc-carving heuristic; E: D plus covariance-aware map insertion and gated local cone-range matching; F: E plus surveyed endpoint SE(2) chain optimization and historical map rebuild; G: C plus surveyed endpoint optimization and rebuild. F/G use approximate fixed relative-edge noise and a user-surveyed endpoint; no independent wall factors or global automatic loop detector. G is the recommended option only when a measured endpoint exists. Default real replay C. D/E/F are disabled by default; kept for experiments. EKF and uncertainty-aware insertion were bundled in E, so their individual effects are not isolated. Map threshold .65 occupied/.35 free; unconfirmed cells remain unknown for output. Tolerant wall F1 uses 10 cm matching, not exact pixel IoU. Raw occupancy is not a navigability map.

## Real data (no new firmware)

1. Confirm existing firmware has dual-wheel and signed-pivot odometry (fusion v0.2). Verify wheel direction, IMU, probe mount and stop protection. Keep full sonar automatic protection. No firmware flashing in this module.
2. Mark axle midpoint and heading. Use the existing app to drive manually. Stop for at least 4–6 seconds per viewpoint (15–25 cm or 20–30 degrees), then move. Ensure clear surroundings, maintain supervision and no blind reverse. Export the original TSV after finishing. Crop to a single continuous session starting with IMU ready, before motion; preserve exact columns. W/H/I/P/K telemetry is supported, P heading in millidegrees, K inherits integer-degree I heading. This adapter uses existing MCU fused x/y/yaw; it does not integrate sparse raw gyro a second time or claim a real A/B comparison. Ordinary auto scans contain three nominal directions, unlike the seven-angle simulation.
3. Replay C first:

```sh
python field_replay.py /path/to/session.tsv --mode C --out field_c
```

4. If the final accepted stationary scan was physically surveyed, use G. For instance if board coordinates of the marked start are (0,0,0) and vehicle has physically returned to it, command:

```sh
python field_replay.py /path/to/session.tsv --mode G --anchor 0 0 0 --out field_g
```

Anchor units are metres, metres, degrees in board coordinates; do not supply (0,0,0) unless independently established. Compare `map.png`, `occupancy.csv` (-1 unknown, 0 free, 100 occupied), `map.npz`, and `replay.json`. No automatic navigation export (P5 excluded). Stop/reacquire if communication fails, IMU is not ready, board resets, or a log gap appears. The parser is checked with synthetic protocol fixtures only, not real exported logs; logs can vary by app/firmware revision. Do not bypass protection to obtain a measurement. Real test quality needs measured wall positions and actual x/y/yaw truth.

## Reproduction provenance

Base main: `962cd511ce397d6755ac9133e2899c4c30e4f783`. Hardware constants from `patrol/firmware/calibration.h`, `chassis_cal/data/measured`, and `beam_cal/data/measured` (beam response contaminated by clutter; yaw residual is internal). The reported A–F plus G evaluation includes 59 identical-input trajectories, 413 estimator evaluations and 7 unit checks. `metrics_summary.csv` records per-group means; complete per-trial metrics and representative maps are in the supplied experiment archive. No actual TM4C timing test: mapping runs offline on the computer, not MCU.
