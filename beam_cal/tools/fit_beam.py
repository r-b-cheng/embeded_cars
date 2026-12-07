"""Build P_detect(d, theta) from raw beam-calibration CSV files.

Example:
    python fit_beam.py ../data/d020.csv ../data/d050.csv \
        ../data/d100.csv ../data/d150.csv ../data/d200.csv \
        --out-dir ../data --prefix beam_model

Writes:
    <prefix>_table.csv      per-(distance, angle) counts and probabilities
    <prefix>_pivot.csv      distance x angle matrix of p_detect
    <prefix>.json           loadable DetectionModel
    <prefix>_gaussian.csv   optional compact Gaussian summary
"""
from __future__ import annotations

import argparse
import csv
import os
import sys

from beam_model import (DetectionModel, build_table, fit_gaussian_by_distance,
                        read_many, write_pivot_csv, write_table_csv)


def write_gaussian_csv(summary: list[dict], path: str) -> None:
    if not summary:
        return
    with open(path, "w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=list(summary[0].keys()))
        writer.writeheader()
        writer.writerows(summary)


def maybe_plot(rows, model: DetectionModel, path: str) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("[fit] matplotlib not installed; skipping plot", file=sys.stderr)
        return

    distances = model.distances_cm
    angles = model.angles_deg
    grid = [[model.p_detect(d, a) for a in angles] for d in distances]

    fig, axes = plt.subplots(1, 2, figsize=(11, 4.2))
    image = axes[0].imshow(grid, aspect="auto", origin="lower",
                           extent=[angles[0], angles[-1], distances[0], distances[-1]],
                           vmin=0.0, vmax=1.0, cmap="viridis")
    axes[0].set_xlabel("angle (deg)")
    axes[0].set_ylabel("target distance (cm)")
    axes[0].set_title("P_detect(d, theta)")
    fig.colorbar(image, ax=axes[0], label="probability")

    for d in distances:
        axes[1].plot(angles, [model.p_detect(d, a) for a in angles], marker=".",
                     label=f"{d:g} cm")
    axes[1].set_xlabel("angle (deg)")
    axes[1].set_ylabel("P_detect")
    axes[1].set_ylim(-0.02, 1.02)
    axes[1].grid(True, alpha=0.3)
    axes[1].legend(fontsize=7)
    axes[1].set_title("angular response per distance")
    fig.tight_layout()
    fig.savefig(path, dpi=130)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("inputs", nargs="+", help="raw CSV files from collect.py")
    parser.add_argument("--out-dir", default="data")
    parser.add_argument("--prefix", default="beam_model")
    parser.add_argument("--tol-abs-mm", type=float, default=30.0,
                        help="absolute distance tolerance for a correct echo")
    parser.add_argument("--tol-rel", type=float, default=0.05,
                        help="relative distance tolerance (fraction of target)")
    parser.add_argument("--distance-cm", type=float, default=None,
                        help="override target distance in every input")
    parser.add_argument("--plot", action="store_true")
    args = parser.parse_args(argv)

    samples = read_many(args.inputs, args.distance_cm)
    if not samples:
        print("[fit] no samples found", file=sys.stderr)
        return 2
    rows = build_table(samples, args.tol_abs_mm, args.tol_rel)
    model = DetectionModel.from_rows(rows)

    os.makedirs(args.out_dir, exist_ok=True)
    base = os.path.join(args.out_dir, args.prefix)
    write_table_csv(rows, base + "_table.csv")
    write_pivot_csv(rows, base + "_pivot.csv")
    model.save_json(base + ".json")
    summary = fit_gaussian_by_distance(rows)
    write_gaussian_csv(summary, base + "_gaussian.csv")
    if args.plot:
        maybe_plot(rows, model, base + ".png")

    print(f"[fit] {len(samples)} samples, {len(rows)} (distance, angle) cells")
    print(f"[fit] distances: {', '.join(f'{d:g}' for d in model.distances_cm)} cm")
    print(f"[fit] angles: {model.angles_deg[0]:g}..{model.angles_deg[-1]:g} deg, "
          f"{len(model.angles_deg)} columns")
    for d in model.distances_cm:
        half50 = model.effective_half_angle_deg(d, 0.5)
        half10 = model.effective_half_angle_deg(d, 0.1)
        print(f"[fit] d={d:>5g} cm  peak={model.peak(d):.3f}  "
              f"half-angle@50%={half50:.1f} deg  @10%={half10:.1f} deg")
    for item in summary:
        print(f"[fit] gaussian d={item['distance_cm']:g} cm "
              f"peak={item['peak']:.3f} sigma={item['sigma_deg']:.1f} deg "
              f"p={item['exponent']:g} rmse={item['rmse']:.3f}")
    print(f"[fit] wrote {base}.json and {base}_table.csv")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
