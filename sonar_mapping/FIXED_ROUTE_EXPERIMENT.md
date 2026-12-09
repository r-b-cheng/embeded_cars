# Fixed route re-evaluation (supersedes the two-stop performance comparison)

The original P0–P4 experiment defines six geometries and its complete stop-and-scan route in `sonar_mapping/experiment.py`. This benchmark imports those definitions unchanged; all groups follow every original geometric stop, including turn keyframes. Three checkpoints are predeclared at the nearest translation keyframe to 25%, 50%, and 75% of the original route's linear travel. At each checkpoint the hybrid group runs production HybridSonar (V6) against continuous synthetic telemetry, preserving the single mapping session. The manually operated plant tracks the prescribed physical waypoints with feedback from the simulator's truth; no true poses are passed into the estimator or autonomous planner. A simulated human checks the existing 40 cm initial clearance requirement. When needed, the operator physically re-joins the marked waypoint without resetting odometry, and the correction's time and length are recorded separately. No synthetic return anchor is applied.

Three groups, for each seed/profile/scene:
- Manual: entire route, no supplementary scan.
- Active: same route plus local active mapping at the predefined stations.
- Stationary: same route, with rotation-only supplementary scans targeting the active group's accepted extra keyframe count per station (maximum 23 additional azimuths); shortfalls are recorded rather than hidden.

Both production-like 3-bearing manual telemetry (live3) and original 7-bearing manual keyframe model (legacy7) are evaluated. The latter inserts filtered beams directly into the same Mode C engine and is not an app protocol test. Supplementary scans always use the actual three-bearing collector. Java RNG and feedback-tracking manual controller differ from the original Python open-loop analytic simulator; the original exact Mode C replay is independently reproduced as a reference, never pooled into the paired contrast. Noise, slip, quantization, cone geometry and map metrics use the original model assumptions. The fixed-route benchmark is not original Gym, C firmware or hardware validation.

Map scoring uses the original full survey ROI and 10 cm wall matching tolerance; app grid is projected onto the original grid, outside-coverage cells are unknown. Route completeness, physical return error, collisions, handoff assistance, distance, time, false-free cells, ghosts, and per-trial results are retained including failures. Stationary and active supplementary counts/time may differ; report actual differences. Ground truth is only used by the human waypoint tracker, physical plant and evaluator, and to simulate the operator's pre-start clearance confirmation.

Reproduce from repository root:
```sh
python -m pip install -r sonar_mapping/requirements.txt
python sonar_mapping/java/fixed_route_bench.py --out sonar_mapping/hybrid-build/fixed-route --seeds 5 --first-seed 100 --reference
```
JDK 17 or newer required. No changes to Android app, MCU firmware, or production controller in this test.

## Executed result (supersedes the short-prefix performance claim)

[11-page report](reports/fixed_route_algorithm_report.pdf) · [360 route results](reports/fixed_route_metrics.csv) · [720 local-task records](reports/fixed_route_tasks.csv).

The original Python Mode C run reproduced 59 valid trajectories and mean wall F1 0.503712 (one original stress-T collision retained as an exclusion in the original reference only). The new experiment retains every partial or failed route in all 360 outcomes. Source f6a55cd, [benchmark CI](https://github.com/r-b-cheng/embeded_cars/actions/runs/48192953644), [NPZ/grid/route/reference evidence](https://github.com/r-b-cheng/embeded_cars/actions/runs/48192953644/artifacts/16233505272), [report CI](https://github.com/r-b-cheng/embeded_cars/actions/runs/48193753254).

| Manual scan model | Noise | Manual F1 | Stationary F1 | Active F1 |
|---|---|---:|---:|---:|
| 3 bearings | nominal | .465859 | .506610 | .491898 |
| 3 bearings | stress | .391781 | .410787 | .404822 |
| 7 bearings | nominal | .519318 | .547273 | .502425 |
| 7 bearings | stress | .443926 | .451073 | .385185 |

All comparisons include 30 route trials per profile/protocol/group. Active is inferior to stationary in all four aggregate cells; with seven bearings it also regresses versus manual. In three-bearing data, 60/180 active tasks meet true 30 mm / 3 deg return, versus 107/180 estimated successes. 10/180 exceed the 0.50 m true radius (maximum .5616 m). Seven-bearing: 53/180 true returns; 106/180 estimated; 24/180 exceed .50 m, max .534 m; one stress T trial contacts geometry and only completes 59/83 stops. Human physically rejoins the marked route on non-return without resetting odometry; therefore full route completion is not autonomous-return success. Active added keyframes and stationary matched counts have equal means per condition; individual accepted count shortfalls are retained. The last report's comparison to the historical reference uses completed routes for context only, whereas all primary paired comparisons include failures.

These are simulated outcomes, not field validation. The evidence does not support broad deployment of V6. First investigate return-path feasibility and longitudinal/global odometry drift; benchmark changes do not alter any production motor, App or protection behavior.
