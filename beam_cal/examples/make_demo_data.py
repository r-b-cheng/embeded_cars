"""Generate synthetic raw sweeps so the whole pipeline runs without hardware.

    python examples/make_demo_data.py
    python tools/fit_beam.py data/demo_d*.csv --out-dir data --prefix demo_model --plot
    python tools/build_fan_grid.py --model data/demo_model.json --demo \
        --out-prefix data/demo_fan

The shape is a plausible HC-SR04 lobe, not a measurement. It only proves the
tooling; replace it with real `collect.py` output for the actual experiment.
"""
from __future__ import annotations

import csv
import math
import random
import sys
from pathlib import Path

DISTANCES_CM = (20, 50, 100, 150, 200)
ANGLES_DEG = range(-45, 46, 2)
SAMPLES = 20
PEAK = {20: 0.95, 50: 0.98, 100: 0.95, 150: 0.88, 200: 0.75}
SIGMA_DEG = {20: 20.0, 50: 22.0, 100: 20.0, 150: 18.0, 200: 15.0}

HEADER = ["sweep", "target_cm", "sample", "angle_deg",
          "status", "echo_us", "distance_mm"]


def main() -> int:
    out_dir = Path(__file__).resolve().parent.parent / "data"
    out_dir.mkdir(parents=True, exist_ok=True)
    rng = random.Random(20261207)

    for target_cm in DISTANCES_CM:
        path = out_dir / f"demo_d{target_cm:03d}.csv"
        rows = []
        sample_index = 0
        for angle in ANGLES_DEG:
            p = PEAK[target_cm] * math.exp(
                -0.5 * (abs(angle) / SIGMA_DEG[target_cm]) ** 2)
            for _ in range(SAMPLES):
                if rng.random() < p:
                    mm = int(round(target_cm * 10 + rng.gauss(0, 5)))
                    status, echo_us, distance_mm = 1, int(mm * 2 / 0.343), mm
                elif rng.random() < 0.15:
                    # valid echo but wrong range: multipath / another reflector
                    mm = rng.randint(200, 1200)
                    status, echo_us, distance_mm = 1, int(mm * 2 / 0.343), mm
                else:
                    status, echo_us, distance_mm = 0, 0, -1
                rows.append([1, target_cm, sample_index, angle,
                             status, echo_us, distance_mm])
                sample_index += 1
        with open(path, "w", encoding="utf-8", newline="") as fh:
            writer = csv.writer(fh)
            writer.writerow(HEADER)
            writer.writerows(rows)
        print(f"wrote {path} ({len(rows)} rows)", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
