# Fixed-route experiment — independent result audit

This supplement recomputes the committed fixed-route data without rerunning or altering the simulator, production controller, Android App, or MCU firmware. It retains every route, including the incomplete legacy7 stress T route. It uses the original seed range 100–104 and both noise profiles. The prior 11-page [report](fixed_route_algorithm_report.pdf) contains route diagrams and representative maps. The [benchmark CI](https://github.com/r-b-cheng/embeded_cars/actions/runs/48192953644) and [report CI](https://github.com/r-b-cheng/embeded_cars/actions/runs/48193753254) completed successfully.

## Integrity and fairness checks

- 360 unique route rows, 720 unique station rows, 120 complete three-group comparisons. Planned stops, completion labels, checkpoint indices and route/task counts agree.
- Active vs stationary accepted supplementary frame counts match on 120/120 routes and 360/360 stations. Three-bearing and seven-bearing manual protocols are analyzed separately.
- The comparison matches accepted supplementary keyframes, not raw echo count, manual keyframe acceptance, distance or time. The manual tracker uses simulator truth to follow marked stops, and simulated operator rejoin preserves odometry.

## Paired final map F1

| Protocol | Noise | N | Active − manual | W/T/L | Active − stationary | W/T/L |
|---|---|---:|---:|---:|---:|---:|
| live3 | all | 60 | +0.020 | 39/0/21 | -0.010 | 32/0/28 |
| live3 | nominal | 30 | +0.026 | 21/0/9 | -0.015 | 17/0/13 |
| live3 | stress | 30 | +0.013 | 18/0/12 | -0.006 | 15/0/15 |
| legacy7 | all | 60 | -0.038 | 18/0/42 | -0.055 | 17/0/43 |
| legacy7 | nominal | 30 | -0.017 | 11/0/19 | -0.045 | 7/0/23 |
| legacy7 | stress | 30 | -0.059 | 7/0/23 | -0.066 | 10/0/20 |

## Per-scene results (both noise profiles, ten trials per group)

| Protocol | Scene | Manual F1 | Stationary F1 | Active F1 | Active − stationary | Active true return / 30 |
|---|---|---:|---:|---:|---:|---:|
| live3 | room | 0.529 | 0.532 | 0.492 | -0.040 | 9/30 |
| live3 | box | 0.498 | 0.507 | 0.536 | +0.029 | 8/30 |
| live3 | L | 0.352 | 0.382 | 0.406 | +0.024 | 9/30 |
| live3 | T | 0.447 | 0.479 | 0.496 | +0.016 | 13/30 |
| live3 | slant | 0.351 | 0.394 | 0.347 | -0.048 | 13/30 |
| live3 | staggered | 0.394 | 0.458 | 0.413 | -0.044 | 8/30 |
| legacy7 | room | 0.577 | 0.579 | 0.535 | -0.044 | 7/30 |
| legacy7 | box | 0.545 | 0.560 | 0.516 | -0.045 | 10/30 |
| legacy7 | L | 0.405 | 0.413 | 0.395 | -0.018 | 13/30 |
| legacy7 | T | 0.494 | 0.521 | 0.438 | -0.083 | 6/30 |
| legacy7 | slant | 0.395 | 0.438 | 0.357 | -0.081 | 6/30 |
| legacy7 | staggered | 0.475 | 0.484 | 0.422 | -0.062 | 11/30 |

## Quality, localization and cost per route

| Protocol | Group | Mean F1 | Known % | Precision | Recall | Ghost cells | False-free wall cells | Position RMSE cm | Yaw RMSE deg | Extra frames | Extra s incl. rejoin | Extra m excl. rejoin | Rejoin m | Completed | Contacts |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| live3 | manual | 0.429 | 39.3 | 0.755 | 0.303 | 60.7 | 53.7 | 12.2 | 3.6 | 0.0 | 0.0 | 0.00 | 0.00 | 60/60 | 0 |
| live3 | stationary | 0.459 | 43.3 | 0.745 | 0.334 | 75.8 | 71.1 | 14.6 | 3.7 | 29.1 | 157.5 | 0.31 | 0.11 | 60/60 | 0 |
| live3 | active | 0.448 | 44.6 | 0.704 | 0.335 | 84.8 | 88.6 | 25.2 | 6.6 | 29.1 | 187.4 | 4.27 | 0.75 | 60/60 | 0 |
| legacy7 | manual | 0.482 | 48.1 | 0.721 | 0.366 | 108.2 | 60.4 | 12.2 | 3.6 | 0.0 | 0.0 | 0.00 | 0.00 | 60/60 | 0 |
| legacy7 | stationary | 0.499 | 49.9 | 0.724 | 0.385 | 113.0 | 68.0 | 13.7 | 3.9 | 27.4 | 149.0 | 0.29 | 0.10 | 60/60 | 0 |
| legacy7 | active | 0.444 | 49.5 | 0.648 | 0.344 | 137.6 | 111.9 | 30.6 | 8.7 | 27.4 | 187.2 | 4.41 | 0.86 | 59/60 | 1 |

Position and yaw RMSE here are means of per-route RMSE at manual stops, not pooled all-motion RMSE. Known cells count confident free/occupied predictions in the original ROI; more known cells can coexist with incorrect walls.

## Local return diagnostic (started tasks only)

True return = no contact, within 30 mm and 3° of physical starting pose. Estimated success for active is the production controller's returned flag. Stationary uses estimated pose tolerance. Compare the flag with the simulated truth:

| Protocol | Group | Started | Both pass | Estimated pass, truth fail | Estimated fail, truth pass | Both fail | True return % | Mean true error mm | Mean true yaw error deg | True radius > 0.5 m |
|---|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|
| live3 | active | 180 | 57 | 50 | 3 | 70 | 33.3 | 168.2 | 38.6 | 10 |
| live3 | stationary | 177 | 80 | 10 | 6 | 81 | 48.6 | 16.4 | 3.7 | 0 |
| legacy7 | active | 180 | 52 | 54 | 1 | 73 | 29.4 | 197.5 | 38.7 | 24 |
| legacy7 | stationary | 179 | 84 | 15 | 8 | 72 | 51.4 | 14.7 | 3.5 | 0 |

### Active task terminal outcomes

| Protocol | Terminal status | Count | True returns | Position >30 mm | Yaw >3° |
|---|---|---:|---:|---:|---:|
| live3 | 局部补图结束 · 估计已回位 | 107 | 57 | 50 | 2 |
| live3 | 转向空间不足 · 地图保留 | 51 | 3 | 48 | 48 |
| live3 | 返程扫掠空间不足，请人工接管 · 地图保留 | 3 | 0 | 3 | 2 |
| live3 | 返程通道不可用，请人工接管 · 地图保留 | 19 | 0 | 19 | 18 |
| legacy7 | 局部补图结束 · 估计已回位 | 106 | 52 | 53 | 5 |
| legacy7 | 车端已停车 · 障碍停车 · 地图保留 | 1 | 0 | 1 | 1 |
| legacy7 | 转向空间不足 · 地图保留 | 54 | 1 | 53 | 52 |
| legacy7 | 返程通道不可用，请人工接管 · 地图保留 | 19 | 0 | 19 | 19 |

### Return errors by checkpoint (active only)

| Protocol | Checkpoint | Started | True return | Estimated return | Mean extra frames | Mean local time s | Mean rejoin time s |
|---|---:|---:|---:|---:|---:|---:|---:|
| live3 | 1 | 60 | 22 | 34 | 9.8 | 57.8 | 3.9 |
| live3 | 2 | 60 | 21 | 38 | 10.0 | 61.8 | 3.9 |
| live3 | 3 | 60 | 17 | 35 | 9.3 | 56.5 | 3.5 |
| legacy7 | 1 | 60 | 17 | 33 | 9.3 | 57.0 | 4.4 |
| legacy7 | 2 | 60 | 18 | 35 | 8.0 | 52.7 | 4.6 |
| legacy7 | 3 | 60 | 18 | 38 | 10.2 | 64.5 | 4.0 |

## Interpretation and next controlled experiment

The production-like live3 comparison shows a modest average benefit over pure manual scanning but lower mean F1 than matched-count stationary scanning. Active can win individual routes and particular geometries; it should not be described as universally worse. Legacy7 exhibits a larger regression. In live3 the active group increases confident-cell coverage while reducing precision and increasing wall cells incorrectly classified as free. The active position RMSE and return errors are substantially larger. These associations motivate investigating localization error and return feasibility; they do not establish that either caused the entire F1 regression.

Next isolate mechanisms on the same six routes, with new predeclared seeds held out from these 100–104 results: (1) baseline V6; (2) diagnostic map-only oracle pose using the exact recorded scan measurements and physical poses, leaving the actual controller trajectory unchanged; (3) diagnostic planner/odometry oracle with ordinary mapping; (4) compare any improved controller against the existing matched stationary group and a time-budget-matched stationary group. Log pose at each accepted frame, per-checkpoint map scores, return flags, contacts and cost; retain all failures. Oracle conditions are simulation diagnostics, not deployable localization. Do not change production echo-timeout behavior, add stop conditions, or reset odometry when a human rejoins. No causal claim or hardware deployment is justified until these controlled tests and physical validation are performed.

## Reproduce this audit

From the repository root (Node.js 18+, no dependencies):

```sh
node sonar_mapping/fixed_route_audit.mjs > /tmp/fixed_route_audit.md
```

