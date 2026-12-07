"""Turn one real firmware sweep into (a) a scan CSV and (b) a simple
angle-only reliability model.

This is for a real scene scan where each bearing sees whatever is there.
It is NOT the controlled P_detect(d, theta) experiment: the model has one
distance row and its weights are the measured valid-echo rate per bearing.
Use fit_beam.py on controlled fixed-distance sweeps for the real beam model.
"""
from __future__ import annotations

import argparse
import csv
import statistics
import sys

from beam_model import DetectionModel
from collect import parse_firmware_line


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--input", required=True, help="firmware log text")
    parser.add_argument("--scan-out", default="data/scan.csv")
    parser.add_argument("--model-out", default="data/scan_model.json")
    parser.add_argument("--min-valid", type=int, default=10,
                        help="per-bearing valid echoes needed for hit=1")
    parser.add_argument("--model-distance-cm", type=float, default=None,
                        help="distance label for the one-row model; "
                             "default: median of centre-bearing echoes")
    args = parser.parse_args(argv)

    groups: dict[float, list[int]] = {}
    counts: dict[float, int] = {}
    with open(args.input, "r", encoding="utf-8", errors="replace") as fh:
        for raw in fh:
            event = parse_firmware_line(raw)
            if event is None or event["kind"] != "sample":
                continue
            angle = event["angle_mdeg"] / 1000.0
            counts[angle] = counts.get(angle, 0) + 1
            if event["valid"] == 1 and event["distance_mm"] > 0:
                groups.setdefault(angle, []).append(event["distance_mm"])

    angles = sorted(counts)
    if not angles:
        print("[scan] no samples found", file=sys.stderr)
        return 2

    centre = sorted(groups.get(0.0, []))
    if args.model_distance_cm is not None:
        model_distance = args.model_distance_cm
    elif centre:
        model_distance = statistics.median(centre) / 10.0
    else:
        all_valid = [d for ds in groups.values() for d in ds]
        model_distance = statistics.median(all_valid) / 10.0 if all_valid else 100.0

    scan_rows = []
    prob_row = []
    for angle in angles:
        valid = groups.get(angle, [])
        prob_row.append(len(valid) / counts[angle] if counts[angle] else 0.0)
        hit = len(valid) >= args.min_valid
        distance = int(round(statistics.median(valid))) if hit else 0
        scan_rows.append((angle, distance, 1 if hit else 0))

    with open(args.scan_out, "w", encoding="utf-8", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(["bearing_deg", "distance_mm", "hit"])
        for row in scan_rows:
            writer.writerow([f"{row[0]:g}", row[1], row[2]])

    model = DetectionModel([model_distance], angles, [prob_row])
    model.save_json(args.model_out)

    hits = sum(1 for r in scan_rows if r[2])
    print(f"[scan] {sum(counts.values())} samples, {len(angles)} bearings, "
          f"hits={hits}")
    print(f"[scan] centre median={statistics.median(centre) if centre else 'n/a'} mm"
          f"  model_distance={model_distance:g} cm")
    print(f"[scan] wrote {args.scan_out} and {args.model_out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
