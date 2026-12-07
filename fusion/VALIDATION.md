# v0.2 validation results and release boundary

Production sources and ARM workloads passed full CI at `f9fb16d318bd934c5a2661c328dd7fa11f0d69c8`:
https://github.com/r-b-cheng/embeded_cars/actions/runs/47813066240
Artifact: https://github.com/r-b-cheng/embeded_cars/actions/runs/47813066240/artifacts/16055603389
The following documentation/statistics/sanitizer additions do not change production code.

## Paired estimator replay

Five scenes x ten held-out seeds100–109 x nominal/stress x three estimators =300 evaluations /100 input trajectories. Development seeds0–1 excluded. Same input observations and commanded trajectories for all estimators. Means below are across50 scene/seed cases per profile. Hardware-measured quantities and simulated assumptions are separated in README/profile.json.

| Profile / metric | Old pivot freeze | Signed odometry | Signed + phone fusion |
|---|---:|---:|---:|
| Nominal position RMSE, mm |10.495|7.264|6.947|
| Nominal final estimation error, mm |11.845|6.684|6.177|
| Nominal wall F1 |0.540133|0.539197|0.543576|
| Stress position RMSE, mm |31.667|29.112|28.407|
| Stress final estimation error, mm |39.813|39.342|38.237|
| Stress wall F1 |0.492711|0.488730|0.489249|

Normal-profile position RMSE improves33.8%, primarily due to signed odometry. Added matching gives a smaller incremental benefit. Wall quality is NOT universally improved; stress F1 regresses. Maximum stress final estimation error is57.81mm. These are simulator estimates, not physical return measurements.

Seed-cluster bootstrap: average five scene differences per seed, resample10,000 times, RNG830. For fusion minus old, nominal position-RMSE difference95% interval is[-5.547,-1.717]mm; stress[-6.775,+0.578]mm. Nominal F1 interval[-0.000180,+0.007353]; stress[-0.008965,+0.001404]. Correlated scene cases must not be treated as50 independent noise samples. `tools/summarize.py` reproduces these intervals.

## Separate Java/C full-protocol smoke tests

All five nominal closed-loop missions terminate parked, return within30mm/3degrees in the model, and have zero simulated contacts. Maximum actual motion radius74–84mm;50cm is a limit, not demonstrated exploration. Durations27.6,28.2,28.2,32.7,39.9s for room/staggered/corner/corridor/oblique. Maximum true return distance8.06mm, heading1.97degrees. All five accepted zero sonar corrections because innovations stayed under conservative gates; these tests do not demonstrate matching benefit.

C motion/ESP regressions, legacy Android navigation/logging and24 active-mapping kinematic missions pass. Fusion units cover signed pivots, reversal, timestamp wrap/duplicates/staleness, NaN, fine yaw, old-reference isolation, scalar gates and Joseph covariance update. ASan/UBSan are also run on C control and pose kernel cases.

## Cortex-M4F resource experiment

Real compiled C instructions executed in Unicorn with256KiB flash /32KiB SRAM mappings. Each of five geometry-dependent traces has4,660 ticks and310 serial sonar returns at150ms cadence. A separate simultaneous3-return workload stresses burst handling. UART/I2C/interrupt timing are not emulated. The harness drives selected control paths from replay and is separate from the Java/C full-motion smoke tests.

| Workload |Max instructions/tick|4CPI estimate incl.4.8ms I/O reserve|10CPI estimate incl.reserve|
|---|---:|---:|---:|
| Room |44,803|7.040ms|10.400ms|
| Staggered |44,803|7.040ms|10.400ms|
| Corner |45,234|7.062ms|10.454ms|
| Corridor |44,810|7.041ms|10.401ms|
| Oblique |48,098|7.205ms|10.812ms|
| Triple burst |70,813|8.341ms|13.652ms|

Timing = instructions*CPI/80,000 +4.8ms. CPI and I/O reserve are assumptions, not measurements. The conservative model exceeds10ms even with serial sonar. Therefore no100Hz worst-case guarantee is claimed. Measure DWT cycles, ISR latency and I/O on the car before raising performance claims.

Full AP firmware BIN49,184bytes; `.data`104 + `.bss`6,852 + `.ram_vectors`620 =7,576bytes, SRAM address span7,788bytes including alignment. Linker also reserves at least4KiB stack. Emulated core observed stack392bytes is NOT full-firmware interrupt stack usage. Host JVM timing is not Android ARM timing.

## Field acceptance and builds

Update BOTH MCU and app. AP image must not silently replace a personalized hotspot firmware. Follow AGENTS.md power-off confirmation before any flashing. All motion keeps sonar bypass disabled. Supervise tests, mark physical axle midpoint and heading, retain ruler/camera ground truth, repeat on different charge levels. Target3cm/3degrees has not been physically verified. Current beamwidth/process-noise/mount assumptions remain provisional; clean sonar beam calibration and external slip/XY measurements are outstanding.

PR: https://github.com/r-b-cheng/embeded_cars/pull/3
