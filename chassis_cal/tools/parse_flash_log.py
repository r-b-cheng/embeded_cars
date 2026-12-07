"""Parse the chassis_test Flash log into the CSV consumed by analyze_turn.py.

Read the 0x30000..0x3F7FF region with CCS, e.g.:

    session.memory.saveBinary(0x30000n, 0x3E00, "flash_log.bin")

The log header is six 32-bit words at offset 0; records start at 0x400.
Record (16 bytes, little-endian):
    uint32 t_ms; int16 gz; int16 yaw_ddeg; int16 left_mm10;
    int16 right_mm10; int16 target; uint8 turn_id; uint8 phase
phase: 0 pre, 1 turn, 2 post.
"""
from __future__ import annotations

import argparse
import csv
import struct
from pathlib import Path

from turn_test import HEADER

MAGIC = 0x4348534C
RECORD_SIZE = 16
RECORD_OFFSET = 0x400


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("input", help="flash_log.bin saved from 0x30000")
    parser.add_argument("output", help="CSV path")
    args = parser.parse_args(argv)

    data = Path(args.input).read_bytes()
    if len(data) < RECORD_OFFSET:
        print("log file too short")
        return 2
    magic, version, rec_size, count, turns, _reserved = struct.unpack_from("<6I", data, 0)
    print(f"magic=0x{magic:08x} version={version} rec_size={rec_size} "
          f"count={count} turns={turns}")
    if magic != MAGIC or rec_size != RECORD_SIZE:
        print("no valid chassis log")
        return 2
    max_count = (len(data) - RECORD_OFFSET) // RECORD_SIZE
    if count > max_count:
        print(f"clamping count {count} -> {max_count}")
        count = max_count

    phases = {0: "pre_settle", 1: "turn", 2: "post_settle"}
    out = Path(args.output)
    out.parent.mkdir(parents=True, exist_ok=True)
    with open(out, "w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=HEADER)
        writer.writeheader()
        for i in range(count):
            (t, gz, yaw_ddeg, left_mm10, right_mm10, target,
             turn_id, phase) = struct.unpack_from("<Ihhh hhBB", data,
                                                  RECORD_OFFSET + i * RECORD_SIZE)
            writer.writerow({
                "pc_time": f"{t / 1000.0:.3f}",
                "phase": phases.get(phase, "turn"),
                "turn_id": turn_id,
                "cmd_angle": target,
                "seq": 0,
                "board_ms": t,
                "state": 1 if phase == 1 else 0,
                "heading": int(yaw_ddeg / 10),
                "x": 0,
                "y": 0,
                "sonar_front_mm": 0,
                "sonar_left_mm": 0,
                "sonar_right_mm": 0,
                "ax": 0, "ay": 0, "az": 0, "gx": 0, "gy": 0,
                "gz": gz,
                "left_pulses": 0,
                "right_pulses": 0,
                "wheel_left_mm": f"{left_mm10 / 10.0:.1f}",
                "wheel_right_mm": f"{right_mm10 / 10.0:.1f}",
                "center_mm": 0,
                "pwm_left": 0,
                "pwm_right": 0,
                "command": "A",
                "target": target,
                "imu_stamp": t,
                "imu_ready": 1,
                "fault": 0,
                "event_code": 0,
                "request": "",
            })
    print(f"wrote {count} rows to {out}")
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
