"""Build an angular-weighted fan probability grid from a scan and a model.

Two ways to provide the scan:

  * `--demo` ray-casts a rectangular room and uses the measured model to
    decide what the sonar sees. Nothing about a uniform fan is assumed.
  * `--scan scan.csv` reads `bearing_deg,distance_mm,hit` rows.

Outputs PGM (0=occupied, 205=unknown, 254=free) and a probability CSV.
"""
from __future__ import annotations

import argparse
import csv
import math
import sys

from beam_model import DetectionModel
from fan_grid import FanGrid, FanGridConfig


def ray_box(x: float, y: float, angle: float, walls) -> float | None:
    """Distance from (x, y) along `angle` to the inside of an axis box."""
    xmin, xmax, ymin, ymax = walls
    dx, dy = math.cos(angle), math.sin(angle)
    t_near, t_far = 0.0, float("inf")
    for origin, direction, lo, hi in ((x, dx, xmin, xmax), (y, dy, ymin, ymax)):
        if abs(direction) < 1e-12:
            if origin < lo or origin > hi:
                return None
            continue
        t1 = (lo - origin) / direction
        t2 = (hi - origin) / direction
        if t1 > t2:
            t1, t2 = t2, t1
        t_near = max(t_near, t1)
        t_far = min(t_far, t2)
        if t_near > t_far:
            return None
    if t_far <= 0.0:
        return None
    return t_near if t_near > 0.0 else t_far


def demo_scan(pose, walls, step_deg: float, max_range_mm: float):
    x, y, yaw = pose
    scan = []
    bearing = -45.0
    while bearing <= 45.0 + 1e-9:
        d = ray_box(x, y, yaw + math.radians(bearing), walls)
        hit = d is not None and d <= max_range_mm
        scan.append((bearing, min(d, max_range_mm) if hit else max_range_mm, hit))
        bearing += step_deg
    return scan


def read_scan(path: str):
    scan = []
    with open(path, "r", encoding="utf-8-sig", newline="") as fh:
        for row in csv.DictReader(fh):
            scan.append((float(row["bearing_deg"]), float(row["distance_mm"]),
                         int(float(row["hit"])) != 0))
    return scan


def plot_grid(grid, scan, pose, path: str) -> None:
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("[fan] matplotlib not installed; skipping plot", file=sys.stderr)
        return
    c = grid.config
    x, y, yaw = pose
    fig, ax = plt.subplots(figsize=(8, 5))
    ax.imshow(grid.probability(), origin="lower",
              extent=[c.x_min_mm, c.x_min_mm + c.width_mm,
                      c.y_min_mm, c.y_min_mm + c.height_mm],
              cmap="gray_r", vmin=0.0, vmax=1.0)
    for bearing, distance, hit in scan:
        angle = yaw + math.radians(bearing)
        ax.plot([x, x + distance * math.cos(angle)],
                [y, y + distance * math.sin(angle)],
                color=("tab:red" if hit else "tab:blue"), lw=0.6, alpha=0.7)
    ax.plot([x], [y], marker="o", color="tab:green", markersize=6)
    ax.set_xlabel("x (mm)")
    ax.set_ylabel("y (mm)")
    ax.set_title("angle-weighted fan grid, p_occupied")
    fig.tight_layout()
    fig.savefig(path, dpi=140)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--model", required=True, help="beam_model.json")
    parser.add_argument("--out-prefix", default="data/fan_grid")
    parser.add_argument("--cell-mm", type=float, default=50.0)
    parser.add_argument("--width-mm", type=float, default=4000.0)
    parser.add_argument("--height-mm", type=float, default=2500.0)
    parser.add_argument("--pose", default="500,1250,0",
                        help="x_mm,y_mm,yaw_deg (default 500,1250,0)")
    parser.add_argument("--max-range-mm", type=float, default=2000.0)
    parser.add_argument("--sample-step-deg", type=float, default=2.0)
    parser.add_argument("--demo", action="store_true")
    parser.add_argument("--scan", help="CSV with bearing_deg,distance_mm,hit")
    parser.add_argument("--plot", action="store_true")
    args = parser.parse_args(argv)

    model = DetectionModel.load_json(args.model)
    x, y, yaw_deg = (float(v) for v in args.pose.split(","))
    pose = (x, y, math.radians(yaw_deg))

    walls = (0.0, args.width_mm, 0.0, args.height_mm)
    if args.scan:
        scan = read_scan(args.scan)
    else:
        scan = demo_scan(pose, walls, args.sample_step_deg, args.max_range_mm)

    config = FanGridConfig(
        x_min_mm=0.0, y_min_mm=0.0,
        cell_mm=args.cell_mm,
        nx=int(math.ceil(args.width_mm / args.cell_mm)),
        ny=int(math.ceil(args.height_mm / args.cell_mm)),
    )
    grid = FanGrid(config)
    grid.update_scan(pose, scan, model, max_range_mm=args.max_range_mm)

    grid.to_pgm(args.out_prefix + ".pgm")
    grid.to_csv(args.out_prefix + ".csv")
    if args.plot:
        plot_grid(grid, scan, pose, args.out_prefix + ".png")
    hits = sum(1 for m in scan if m[2])
    print(f"[fan] pose=({x:g},{y:g},{yaw_deg:g} deg) rays={len(scan)} hits={hits}")
    print(f"[fan] grid {config.nx}x{config.ny} @ {args.cell_mm:g} mm")
    print(f"[fan] wrote {args.out_prefix}.pgm and {args.out_prefix}.csv")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
