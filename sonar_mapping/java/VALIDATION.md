# P5.1 validation record

Core implementation: ca6ead6af3d22b948c1a2421b609db432232f48f
Reference implementation: 078a1d46192f22543e2d4bd1ac28e44db7e42cf5

## Executed locally

- JDK 21 compilation with javac --release 8 (Java 8 APIs and bytecode).
- MappingTest: PASS. No-echo, occlusion, motion, angle wrapping, echo filtering,
  all modes, streaming/batch equivalence, endpoint gate and invalid motion checks.
- Two additional synthetic room trajectories, seven modes each: 14/14 paired
  comparisons passed.
- Original analytical simulator functions and Python mapping functions reproduced
  locally from the reference branch; six geometries (room, box, L, T, slant,
  staggered), normal and stress profiles, seed 100, modes A-G.
  All 84 paired runs passed the parity.py thresholds. No collision exclusions
  in this seed. The local test harness used the same comparison gates and
  reference metrics; the repository parity.py entry point is provided for reproduction.

| Maximum absolute difference across 84 pairs | Value |
|---|---:|
| Position, any keyframe | 0.000131455 m |
| Yaw, any keyframe | 0.00203713 deg |
| Mean absolute grid probability difference per replay | 0.0000642035 |
| Single-cell absolute probability difference | 0.371680 |
| Grid label disagreement (all 25600 cells) | 0.0002734375 (7 cells) |
| Seen mask disagreement | 0.0000390625 (1 cell) |
| Tolerant wall F1 | 0.000850918 |
| Wall precision | 0.000829618 |
| Wall recall | 0.00126263 |
| Ghost cells | 1 |
| False-free cells | 0 |
| Position RMSE | 0.000053509 m |
| Yaw RMSE | 0.00126913 deg |
| Coverage | 0.000283447 |
| Match count | 0 |
| Closure flag | 0 |

A-E matched to floating-point tolerance with identical grid labels and seen masks.
All 84 pairs had matching local-match counts and closure decisions; 20 runs
accepted an endpoint closure. F/G use a different numerical solver, so
hard occupancy/insertion boundaries can cause appreciable individual-cell
probability differences even when trajectories are extremely close.

Reproduce using:
```sh
python sonar_mapping/java/parity.py --first-seed 100 --seeds 1 --out /tmp/java-parity.csv
```

## Limits

The full five-seed, 413-pair sweep was not executed in this validation.
No actual robot, Android runtime, or MCU timing was tested. Raw Patrol TSV
preprocessing is still the original Python adapter; Java consumes filtered
stopped keyframes. No raw live protocol parser or Android wiring is included.
The results measure implementation parity, not absolute mapping accuracy.
