# Sonar fusion v0.2 — phone mapping / TM4C control

Experimental implementation on top of `1dff8256f2018f795680c0c907f7f4ec82c99a60`.
This changes MCU odometry as well as the Android app. Install both matching
versions for field acceptance; the older binary does not contain signed pivot
translation. Do not flash automatically. Follow repository `AGENTS.md`: external
actuator/sensor power off and explicit operator confirmation before programming.

## Architecture and scope

- MCU / 100 Hz: retain current gyro heading and motor control, integrate signed
  wheel increments with a constant-twist SE(2) displacement kernel. Preserve the
  unsigned distance-task counter separately. Reject the first ambiguous powered
  reversal interval and unknown-direction unpowered pulses. Single-channel
  encoders infer direction from commands; pushing/slip remains unobservable.
- Phone / telemetry ~10 Hz: `(x,y,yaw)` covariance prediction from MCU odometry.
  The raw gyro is NOT fused a second time. `P` telemetry retains millidegree yaw.
  Timestamp wrap, stale data, duplicate frames and jumps are checked.
- Stopped scans: fit one planar wall to all three raw cone ranges; reject mixed
  reflectors, underconstrained normals and large residuals. Match only to walls
  frozen before this observation position. Gate innovations, inflate correlated
  map noise, use Joseph covariance update and cap each correction.
- Mapping: insert corrected readings in the existing 5 cm sector grid / arc
  carving layer. The map and filter are local; this is not globally consistent
  full-SLAM or an external absolute-position solution.
- Motion: initial headings 0/90/180/270 degrees, servo front/left35/right35;
  later scan headings -45/0/45 about a selected direction. Linear PWM limit55,
  turn limit70, always `bypass=0`. Maximum3 observation positions, estimated
  radius500mm, nominal candidate radius<=420mm, task budget90s. Uncertainty
  expands swept clearance, and the outbound candidate must retain a conservative
  return route. No blind reverse. Abort on faults/lease failure/uncertainty.

### Measurement provenance

`chassis_cal/data/measured/summary.csv` supplies wheel travel asymmetry and the
internally measured gyro turn scale. Wheel pitch =204.2*1.021/20=10.42441mm.
The measured0.41-degree gyro/command residual is INTERNAL consistency, not an
independent true-angle noise measurement. Using it as simulated turn noise is
an explicitly labelled assumption. No physical XY drift distribution is available.
The 30-degree cone,10mm range noise,5% dropout,60mm sensor mount and process noise
coefficients are design assumptions; existing cluttered `beam_cal` sweeps do not
justify a clean beam calibration. Stress tests add1degree/turn,8mm lateral
caster motion and5% long echoes. Do not describe these as measured hardware noise.

## Reproduce

Requirements: C11 compiler, JDK17+, Python3.12, NumPy/Shapely and the pinned
Unicorn/Capstone/pyelftools versions in `requirements-test.txt`. For ARM replay:
`gcc-arm-none-eabi` + `libnewlib-arm-none-eabi`.

```sh
python3 -m pip install -r fusion/requirements-test.txt
bash fusion/tools/validate.sh
```

A full Git clone is needed for the pinned old `control.c`; archive users may place
that exact file in `fusion/build/legacy_control.c`. Its SHA256 is verified.
`fusion/results/` contains CSV metrics, profiles, compressed input replay, grid
snapshots, native protocol results, ARM instruction counts and source hashes.
The CI artifact also includes APK and ELF/BIN builds. Generated results and build
files are not source-controlled; the workflow reproduces them.

## Evidence and limitations

The held-out comparison uses five scenes (room, staggered walls, corner, corridor,
oblique wall/box), ten seeds100–109, nominal/stress profiles and three algorithms
(old pivot-freeze / signed odometry / signed plus gated matching). These are300
estimator evaluations of100 identical-input trajectories. Development seeds0–1
were used for design, not the reported test set. Scene runs sharing one seed also
share motion noise; uncertainty intervals must cluster by seed.

A separate five-scene test sends actual Java K/P commands through production C
control/protocol and checks independent simulator ground truth, swept contacts,
bounds and terminal state. It is a nominal closed-loop smoke test, not a field
success-rate estimate. Most safe movements are only75–85mm because of conservative
unknown-space rejection.500mm is a bound, not a demonstrated exploration distance.

Unicorn runs real Cortex-M4F instructions with32KiB SRAM /256KiB flash mappings.
80MHz timing derived using4/10 cycles per instruction plus4.8ms peripheral reserve
is a sensitivity estimate, not measured WCET. UART/I2C/timers/interrupt latency,
Flash wait states, actual DWT cycles and Android ARM performance require hardware
measurement. MCU benchmark exercises `car_feedback` and `car_tick`; phone mapping
is not forced into MCU RAM. No assertion of universal map-quality improvement:
report nominal and stress results and all regressions.

## Install and supervised acceptance

Use the CI package `org.embeddedcars.patrol.fusion` (label `融合建图测试`). It is
separate from the existing app; close the other app to release TCP7071. CI debug
signatures are per build; export test logs before uninstalling an older test APK.
The built `patrol-fusion-ap.bin` uses the repository's default AP configuration;
it must not replace a personalized hotspot image without rebuilding for that
configuration. Board sensor wiring/calibration and safe power order remain as
specified in `patrol/WIRING.md` and `AGENTS.md`.

Confirm physical sensor mounting, wheel direction and IMU before driving. Use a
flat enclosed floor; mark axle-midpoint origin and heading; confirm a40cm radius
initial clearance (including rear and low objects), keep a supervisor and SW1
within reach. Restore complete automatic sonar protection in the app, then start
`建图`. Test cancellation and link failure separately before autonomous motion.
The app displays estimated return error and uncertainty; record ruler/camera
truth too. Target3cm/3degrees requires field verification. On blocked return,
fault, timeout or uncertain localization, stop and retrieve manually.

## Sources

- TI TM4C123GH6PM official product/datasheet: https://www.ti.com/product/TM4C123GH6PM
- Silver et al., Arc Carving (ICRA2004): https://publications.ri.cmu.edu/arc-carving-obtaining-accurate-low-latency-maps-from-ultrasonic-range-sensors
- robot_localization duplicate-information warning: https://github.com/cra-ros-pkg/robot_localization/blob/rolling-devel/doc/configuring_robot_localization.rst
- Unicorn: https://www.unicorn-engine.org/docs/tutorial
- Instruction-counting is not cycle-accurate: https://www.qemu.org/docs/master/devel/tcg-icount.html
