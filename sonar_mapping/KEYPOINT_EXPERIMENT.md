# Geometry-informed keypoint experiment (predeclared design)

## Question
Does selecting human-triggered autonomous rescan points for geometric visibility improve the final map relative to equally spaced rescan points, with the same manual route and controller?

The original fixed-route benchmark already preserved every P0–P4 manual stop, but selected the 25%, 50%, and 75% translation marks mechanically. This follow-up changes only the station labels in the route file. It reuses the original Java synthetic plant, noise, physical operator rejoin, V6 controller and matched-count stationary control. It does not change Android, MCU, echo-timeout handling or safety behavior.

Two schedules (uniform and geometry), each with manual, stationary, and active groups. Primary protocol live3, secondary legacy7 for comparison to the original seven-bearing manual scans. Six unchanged scenes, seeds 100–104, nominal and stress. 720 route trials including duplicate manual controls; the two manual groups must reproduce identical metrics. This is a paired follow-up on existing development seeds, not independent hardware or held-out validation.

## Fixed station rationale
The geometry points are selected offline from the original scene layout and snapped to existing translation keyframes on a specified route leg. Each requires at least 0.40 m nominal wall clearance, preserving the existing operator prerequisite. The exact coordinates and feature anchors are generated in routes.json and frozen in the source; no selection by results. The controller receives only normal simulated telemetry, not ground-truth scene features.

| Scene | Station 1 | Station 2 | Station 3 |
|---|---|---|---|
| room | straight wall | far corner approach | opposite corner approach |
| box | lower-left obstacle corner | upper-right obstacle corner | upper-left obstacle corner |
| L | horizontal inner wall | inner elbow | vertical inner wall |
| T | junction entry | left arm end | right junction edge |
| slant | central obstacle tip | right slanted wall endpoint | left slanted wall endpoint |
| staggered | near wall end | far wall right end | back wall beyond front edge |

## Measurements
- Final whole-route wall F1, precision, recall, known coverage, ghosts and false-free cells with the original 10 cm tolerance.
- Final F1 and false-free/ghost cells in the **same** three 0.75 m feature-centred discs (union) for both schedules, and in each individual disc. Feature discs are selected before running and may overlap; union counts each cell once. They are evaluation regions only.
- Map snapshots immediately before and after each rescan, including manual controls; the controller's ordinary map is scored, without real-pose correction. For uniform, the same feature region associated with each station ordinal is scored even if the station is far from it. A station never reached is explicitly marked, and pre/post deltas are undefined; final maps remain in the analysis.
- Record return, elapsed time (including rejoin), extra frames, physical travel, contact and partial routes. Matched count, not matched time; stationary matching shortfall is retained. Real-pose return is measured at 30 mm/3 degrees, no teleport.
- Compare active geometry vs active uniform (station placement), geometry active vs geometry stationary (benefit of moving), geometry active vs manual (total benefit). Also compare feature ROI outcomes, not merely global F1.

## Reproduction
```sh
python -m pip install -r sonar_mapping/requirements.txt
python sonar_mapping/java/keypoint_bench.py --schedule geometry --protocol live3 --out /tmp/keypoint-design --design-only
python sonar_mapping/java/keypoint_bench.py --schedule geometry --protocol live3 --out /tmp/keypoint-geometry-live3 --seeds 5
# Repeat with uniform and legacy7 for paired comparison.
```
JDK 17+, Python 3.12. Synthetic nearest-reflector geometry and motion model; no real acoustic multipath or hardware validation. Station count fixed at three, not tuned on results. The design can test station-placement effects, but cannot prove that placement alone explains the V6 regression.
