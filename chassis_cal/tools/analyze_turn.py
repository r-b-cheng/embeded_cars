"""Analyze a turn_test.py CSV: gyro angle, encoder angle, heading, ICR estimate.

Definitions:
  * gyro_angle     = integral of (gz - static bias) / 131 LSB/(deg/s)
  * encoder_angle  = (s_right - s_left) / TRACK_MM, from cumulative wheel mm
  * heading_delta  = firmware heading (integer degrees) end - start
  * ICR offset     = kinematic estimate (b/2)(sL+sR)/(sR-sL), b=135 mm.
                     Positive means the ICR is to the left of the geometric
                     centre for a left turn. This assumes no wheel slip and
                     wheels on the axle; it is NOT a ground-truth measurement.

The gyro is also what the patrol controller uses, so gyro_angle is not fully
independent. encoder_angle is independent of the gyro but uses wheel
calibration/slip. Use both as cross-checks; paper+pen or a camera is still the
only true external reference.
"""
from __future__ import annotations

import argparse
import csv
import math
from collections import defaultdict
from pathlib import Path

import numpy as np

TRACK_MM = 135.0
GYRO_LSB_PER_DEG_S = 131.0


def fnum(value, default=0.0):
    try:
        return float(value)
    except (TypeError, ValueError):
        return default


def load_rows(path: Path):
    with open(path, "r", encoding="utf-8", newline="") as fh:
        rows = list(csv.DictReader(fh))
    numeric = {
        "pc_time": float, "seq": int, "board_ms": int, "state": int,
        "heading": int, "x": int, "y": int, "sonar_front_mm": int,
        "sonar_left_mm": int, "sonar_right_mm": int, "ax": int, "ay": int,
        "az": int, "gx": int, "gy": int, "gz": int, "left_pulses": int,
        "right_pulses": int, "wheel_left_mm": float, "wheel_right_mm": float,
        "center_mm": int, "pwm_left": int, "pwm_right": int, "target": int,
        "imu_stamp": int, "imu_ready": int, "fault": int, "event_code": int,
    }
    for row in rows:
        for key, caster in numeric.items():
            row[key] = caster(row[key])
    return rows


def median(values):
    values = [v for v in values if v is not None]
    return float(np.median(values)) if values else 0.0


def analyze(rows):
    groups = defaultdict(lambda: {"pre": [], "turn": [], "post": []})
    phase_key = {"pre_settle": "pre", "turn": "turn", "post_settle": "post"}
    for row in rows:
        key = phase_key.get(row.get("phase", ""))
        if key is None:
            continue
        tid = row.get("turn_id", "")
        groups[tid][key].append(row)

    results = []
    for tid, group in groups.items():
        turn_rows = group["turn"]
        if not turn_rows:
            continue
        cmd_text = turn_rows[0].get("cmd_angle", "")
        if cmd_text in ("", None):
            continue
        cmd = float(cmd_text)
        settle_rows = group["pre"] + group["post"]
        if not settle_rows:
            continue
        bias = median([r["gz"] for r in settle_rows])

        # The telemetry repeats the same IMU frame while the request is faster
        # than the 10 ms sensor poll. Keep one row per imu_stamp.
        by_stamp = {}
        for row in turn_rows:
            by_stamp[row["imu_stamp"]] = row
        stamps = sorted(by_stamp)
        if len(stamps) < 2:
            continue
        t = np.array([(s - stamps[0]) / 1000.0 for s in stamps], dtype=float)
        gz = np.array([by_stamp[s]["gz"] for s in stamps], dtype=float)
        rate = (gz - bias) / GYRO_LSB_PER_DEG_S
        try:
            gyro_angle = float(np.trapezoid(rate, t))
        except AttributeError:  # numpy < 2.0
            gyro_angle = float(np.trapz(rate, t))

        h0, h1 = turn_rows[0]["heading"], turn_rows[-1]["heading"]
        heading_delta = float(h1 - h0)
        s_l = float(turn_rows[-1]["wheel_left_mm"] - turn_rows[0]["wheel_left_mm"])
        s_r = float(turn_rows[-1]["wheel_right_mm"] - turn_rows[0]["wheel_right_mm"])
        encoder_angle = (s_r - s_l) / TRACK_MM * 180.0 / math.pi
        if abs(s_r - s_l) >= 2.0:
            icr = (TRACK_MM / 2.0) * (s_l + s_r) / (s_r - s_l)
        else:
            icr = float("nan")

        # The raw gyro sign depends on the IMU mounting. Use the firmware
        # heading, then the encoder, to resolve a reversed axis.
        # Resolve the raw-gyro axis with the firmware heading (the same fused
        # yaw used by the controller). Do NOT use the encoder here: it has only
        # 20 pulses/rev and its left/right labels can differ from the wiring.
        sign_flipped = False
        reference = heading_delta if heading_delta != 0.0 else cmd
        if reference != 0.0 and gyro_angle * reference < 0.0:
            gyro_angle = -gyro_angle
            sign_flipped = True

        x0, y0 = turn_rows[0]["x"], turn_rows[0]["y"]
        x1, y1 = turn_rows[-1]["x"], turn_rows[-1]["y"]
        pos_delta = math.hypot(x1 - x0, y1 - y0)
        pwm_peak = max(abs(turn_rows[i]["pwm_left"]) for i in range(len(turn_rows)))
        pwm_peak = max(pwm_peak, max(abs(turn_rows[i]["pwm_right"]) for i in range(len(turn_rows))))
        duration = float(t[-1] - t[0])
        results.append({
            "turn_id": tid, "cmd_angle": cmd,
            "gyro_angle": gyro_angle,
            "encoder_angle": encoder_angle,
            "heading_delta": heading_delta,
            "err_gyro": gyro_angle - cmd,
            "err_encoder": encoder_angle - cmd,
            "err_heading": heading_delta - cmd,
            "icr_kinematic_mm": icr,
            "wheel_left_mm": s_l, "wheel_right_mm": s_r,
            "pos_odom_delta_mm": pos_delta,
            "pwm_peak": pwm_peak,
            "duration_s": duration,
            "gyro_bias_lsb": bias,
            "sign_flipped": sign_flipped,
            "state_end": turn_rows[-1]["state"],
            "fault_end": turn_rows[-1]["fault"],
        })
    return results


def print_table(results):
    if not results:
        print("no turn segments found")
        return
    header = ("turn cmd   gyro   enc  head | err_gyro err_enc err_head | "
              "ICR(mm) pos(mm) dur(s)")
    print(header)
    for r in results:
        icr = "nan" if math.isnan(r["icr_kinematic_mm"]) else f"{r['icr_kinematic_mm']:.1f}"
        flip = "*" if r["sign_flipped"] else " "
        print(f"{r['turn_id']:>4} {r['cmd_angle']:+4.0f} "
              f"{r['gyro_angle']:+7.2f} {r['encoder_angle']:+6.2f} "
              f"{r['heading_delta']:+5.0f}{flip} | "
              f"{r['err_gyro']:+8.2f} {r['err_encoder']:+7.2f} "
              f"{r['err_heading']:+8.2f} | {icr:>7} "
              f"{r['pos_odom_delta_mm']:6.1f} {r['duration_s']:5.2f}")

    by_cmd = defaultdict(list)
    for r in results:
        by_cmd[r["cmd_angle"]].append(r)
    print("\nper commanded angle:")
    print("cmd   n  gyro_bias  gyro_std  enc_bias  enc_std  head_bias  head_std  ICR_mean")
    for cmd in sorted(by_cmd):
        group = by_cmd[cmd]
        eg = np.array([r["err_gyro"] for r in group])
        ee = np.array([r["err_encoder"] for r in group])
        eh = np.array([r["err_heading"] for r in group])
        icr = [r["icr_kinematic_mm"] for r in group if not math.isnan(r["icr_kinematic_mm"])]
        icr_mean = float(np.mean(icr)) if icr else float("nan")
        print(f"{cmd:+4.0f} {len(group):3d} "
              f"{eg.mean():+9.2f} {eg.std():8.2f} "
              f"{ee.mean():+9.2f} {ee.std():8.2f} "
              f"{eh.mean():+9.2f} {eh.std():8.2f} "
              f"{icr_mean:8.1f}")

    totals = [r for r in results if r["cmd_angle"] not in (0.0,)]
    if totals:
        eg = np.array([r["err_gyro"] for r in totals])
        ee = np.array([r["err_encoder"] for r in totals])
        eh = np.array([r["err_heading"] for r in totals])
        print(f"\nall: gyro RMSE={np.sqrt(np.mean(eg**2)):.2f} deg, "
              f"encoder RMSE={np.sqrt(np.mean(ee**2)):.2f} deg, "
              f"heading RMSE={np.sqrt(np.mean(eh**2)):.2f} deg")
    for r in results:
        if abs(r["cmd_angle"]) >= 359.5:
            print(f"360 turn {r['turn_id']}: heading_err={r['err_heading']:+.1f} deg, "
                  f"gyro_err={r['err_gyro']:+.2f} deg, "
                  f"encoder_err={r['err_encoder']:+.2f} deg, "
                  f"odom_pos_delta={r['pos_odom_delta_mm']:.1f} mm "
                  f"(odometry, not ground truth)")


def save_summary(results, path: Path):
    if not results:
        return
    keys = list(results[0].keys())
    with open(path, "w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=keys)
        writer.writeheader()
        writer.writerows(results)


def plot(results, out_dir: Path):
    try:
        import matplotlib
        matplotlib.use("Agg")
        import matplotlib.pyplot as plt
    except ImportError:
        print("matplotlib not installed; skipping plots")
        return

    if results:
        n = len(results)
        cols = 2
        rows = (n + cols - 1) // cols
        fig, axes = plt.subplots(rows, cols, figsize=(10, 2.6 * rows), squeeze=False)
        for index, r in enumerate(results):
            ax = axes[index // cols][index % cols]
            ax.bar([0, 1, 2],
                   [r["err_gyro"], r["err_encoder"], r["err_heading"]],
                   color=["tab:blue", "tab:orange", "tab:green"])
            ax.set_xticks([0, 1, 2])
            ax.set_xticklabels(["gyro", "encoder", "heading"])
            ax.axhline(0, color="black", lw=0.6)
            ax.set_title(f"{r['cmd_angle']:+.0f} deg (turn {r['turn_id']})")
            ax.set_ylabel("error (deg)")
        for index in range(n, rows * cols):
            axes[index // cols][index % cols].axis("off")
        fig.tight_layout()
        fig.savefig(out_dir / "errors.png", dpi=130)
        plt.close(fig)

        cmds = [r["cmd_angle"] for r in results]
        vals = [r["icr_kinematic_mm"] for r in results]
        fig, ax = plt.subplots(figsize=(7, 3.5))
        ax.plot(range(len(vals)), vals, marker="o")
        ax.set_xticks(range(len(cmds)))
        ax.set_xticklabels([f"{c:+.0f}" for c in cmds])
        ax.set_xlabel("commanded angle (deg)")
        ax.set_ylabel("kinematic ICR offset (mm)")
        ax.grid(True, alpha=0.3)
        fig.tight_layout()
        fig.savefig(out_dir / "icr.png", dpi=130)
        plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", help="CSV from turn_test.py")
    parser.add_argument("--out-dir", default=None)
    args = parser.parse_args(argv)

    path = Path(args.input)
    out_dir = Path(args.out_dir) if args.out_dir else path.parent
    out_dir.mkdir(parents=True, exist_ok=True)
    rows = load_rows(path)
    results = analyze(rows)
    print_table(results)
    if results:
        save_summary(results, out_dir / "summary.csv")
        plot(results, out_dir)
        print(f"\nwrote {out_dir / 'summary.csv'}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
