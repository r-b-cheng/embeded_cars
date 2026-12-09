# P5.1 — Java 8 manual sonar mapping

Independent host-side port of P0–P4 from commit 078a1d46192f22543e2d4bd1ac28e44db7e42cf5.
The Java algorithm uses only the Java standard library. No Android APIs, robot I/O, firmware or motor changes.
The existing Python implementation remains the reference.

## Build and smoke test

From the repository root (JDK 8 or newer):

```sh
mkdir -p /tmp/sonar-java
javac -source 8 -target 8 -d /tmp/sonar-java sonar_mapping/java/Mapping.java sonar_mapping/java/MappingTest.java
java -cp /tmp/sonar-java org.embeddedcars.sonarmapping.MappingTest
```

## Integration API

Use `org.embeddedcars.sonarmapping.Mapping`. `Session(start, origin)` defaults to C; the
explicit constructor also supports all seven modes A–G. Call `accept(Frame)` once per stopped
scan, with all motion increments since the previous keyframe. A motion triple is
`[left_distance_m, right_distance_m, gyro_delta_rad]`; a Beam contains bearing in radians
relative to the vehicle, distance in metres (NaN for no echo), and quality.
`Beam.fromEchoes` applies the simulation median/spread filter. The caller is responsible for
stopping, grouping fresh sensor samples, and pose/telemetry continuity checks.
`accept` returns the estimated pose, `covariance()` returns a defensive copy of the local
covariance, and `snapshot()` returns trajectory and the current 160×160 grid (5 cm cells;
index y*160+x). The grid origin is the lower left cell corner, x/y in the same frame as start.
Call `finish(anchor)` with an independently measured endpoint in F/G to optimize and
rebuild the map. It does not mutate the live session; missing/out-of-gate anchors are rejected
without closure. Never invent the anchor or use ground truth as input to other modes.
Session is single-thread confined. No Android app wiring is included.

A pencil ray/encoder yaw; B cone/encoder yaw; C cone/wheel translation and gyro yaw;
D C plus independent repeated-clear evidence; E D plus covariance and gated matching;
F E plus endpoint optimization; G C plus endpoint optimization.
Occupancy thresholds and conservative no-echo/occlusion behavior are unchanged.
For wall matching, a 3×3 symmetric eigendecomposition of JᵀJ replaces SciPy's SVD.
For closure, the same soft-L1 objective and noise scales use an analytic-Jacobian,
banded damped Gauss-Newton solver rather than SciPy's sparse trust-region solver.
Small numerical differences near hard grid boundaries are expected in F/G.
F/G reuse local covariance for rebuilding; no graph posterior covariance or autonomous loop detector.

## Replay

Install the original Python requirements for optional adapters and validation:

```sh
python -m pip install -r sonar_mapping/requirements.txt
python sonar_mapping/java/replay.py /path/to/room_0_replay.json --mode C --classes /tmp/sonar-java --out /tmp/java-map
python sonar_mapping/java/replay.py /path/to/session.tsv --mode C --classes /tmp/sonar-java --out /tmp/java-field
```

JSON follows the existing experiment schema, including start, origin, frames and optional
anchor in radians. `--anchor X_M Y_M YAW_DEG` overrides the anchor. TSV preprocessing uses the
unchanged Python `field_replay.py` for log continuity, stop detection and fresh echo grouping.
TSV A/B are prohibited because the MCU already fused yaw. The Java engine accepts the exact
same filtered keyframes. Raw live protocol parsing, App UI and MCU integration are deferred.

The pure Java CLI is also usable without Python:
`java -cp /tmp/sonar-java org.embeddedcars.sonarmapping.Mapping C < frames.txt`.
Its whitespace-separated format is documented in Mapping.main: start, origin, anchor flag
and optional pose; each frame has motion count, beam count, then motion and beam triples.
The output is trajectory length, match count and closure flag, followed by poses and
row-major probability/seen pairs. Empty and malformed motion data are rejected.

## Paired regression

```sh
python sonar_mapping/java/parity.py --classes /tmp/sonar-java --out /tmp/java-parity.csv
python sonar_mapping/java/parity.py --seeds 5 --classes /tmp/sonar-java --out /tmp/java-parity-full.csv
```

The first command compares the six original analytical geometries with one seed per
normal/stress profile (up to 84 pairs); the second reproduces the full five-seed sweep.
Each pair receives the same Python-generated frames and endpoint and uses the original
metrics function (wall F1, precision/recall, ghosts, false free, coverage, pose RMSE).
CSV includes both results and numeric deltas. Parity gates are exact decision agreement
and near-float agreement in A–E; F/G additionally permit 5 mm, 0.2 degrees, mean
probability difference 0.005 and 0.5% cell-label disagreement for independent solvers.
The script exits nonzero on failures and explicitly prints simulator collision exclusions.
These are proposed regression tolerances, not hardware accuracy requirements.

This module is experimental. It is not a safety-qualified navigation map.
