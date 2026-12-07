"""Drive the patrol car through a turn sequence and log raw IMU/encoder data.

The car must already run the patrol firmware and expose its WiFi AP
(Patrol-Car, 192.168.4.1:7070). This script sends `W A` turn tasks, renews the
650 ms lease, and writes every telemetry frame to CSV.

Safety: before each turn it checks the three sonar distances. A pure in-place
turn is blocked by the firmware when a side is inside its 200 mm clearance
radius, so the script refuses to start unless front/left/right are all above
--min-clearance-mm (default 400 mm). Use --force to override.

Example:
    python turn_test.py
    python turn_test.py --angles 45,-45,90,-90
    python turn_test.py --angles 360,-360 --settle 2.0

360 degrees winds the USB cable. Use a USB power bank or run 180 degrees twice.
"""
from __future__ import annotations

import argparse
import csv
import os
import socket
import sys
import time
from datetime import datetime
from pathlib import Path

FIELD_COUNT = 64
F_STATE = 2
F_X, F_Y, F_HEADING = 3, 4, 5
F_FRONT, F_LEFT, F_RIGHT = 7, 12, 17
F_BOARD_MS = 21
F_LEFT_PULSES, F_LEFT_MM = 22, 23
F_IMU_READY, F_TASK = 25, 26
F_AX, F_AY, F_AZ, F_GX, F_GY, F_GZ = 27, 28, 29, 30, 31, 32
F_EVENT_CODE = 35
F_RIGHT_PULSES, F_RIGHT_MM = 37, 38
F_CENTER_MM = 43
F_PWM_LEFT, F_PWM_RIGHT = 44, 45
F_COMMAND, F_TARGET = 46, 47
F_IMU_STAMP = 48
F_FAULT = 53

STATE_NAMES = {
    0: "IDLE", 1: "DRIVING", 2: "BLOCKED", 3: "NO_RANGE", 4: "LINK_LOST",
    5: "BUTTON", 6: "DONE", 7: "FEEDBACK_FAULT", 8: "OUTPUT_FAULT",
}

HEADER = [
    "pc_time", "phase", "turn_id", "cmd_angle", "seq", "board_ms", "state",
    "heading", "x", "y", "sonar_front_mm", "sonar_left_mm", "sonar_right_mm",
    "ax", "ay", "az", "gx", "gy", "gz",
    "left_pulses", "right_pulses", "wheel_left_mm", "wheel_right_mm",
    "center_mm", "pwm_left", "pwm_right", "command", "target",
    "imu_stamp", "imu_ready", "fault", "event_code", "request",
]


class Link:
    def __init__(self, host: str, port: int, timeout: float = 3.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.settimeout(timeout)
        self.buf = b""
        self.seq = 0
        self.start = time.monotonic()

    def close(self) -> None:
        try:
            self.sock.close()
        except OSError:
            pass

    def next_seq(self) -> int:
        self.seq = self.seq % 65535 + 1
        return self.seq

    def request(self, body: str):
        seq = self.next_seq()
        req = f"{seq} {body}"
        self.sock.sendall(req.encode("ascii") + b"\n")
        while b"\n" not in self.buf:
            chunk = self.sock.recv(8192)
            if not chunk:
                raise ConnectionError("telemetry connection closed")
            self.buf += chunk
        raw, self.buf = self.buf.split(b"\n", 1)
        text = raw.decode("ascii", "replace").strip()
        fields = text.split()
        if len(fields) < FIELD_COUNT or fields[0] != "T":
            raise ValueError(f"bad telemetry ({len(fields)} fields): {text[:120]}")
        return seq, req, text, fields


def row_from(link: Link, phase: str, turn_id: str, cmd_angle: str,
             seq: int, req: str, f: list[str]) -> dict:
    return {
        "pc_time": f"{time.monotonic() - link.start:.4f}",
        "phase": phase,
        "turn_id": turn_id,
        "cmd_angle": cmd_angle,
        "seq": seq,
        "board_ms": int(f[F_BOARD_MS]),
        "state": int(f[F_STATE]),
        "heading": int(f[F_HEADING]),
        "x": int(f[F_X]),
        "y": int(f[F_Y]),
        "sonar_front_mm": int(f[F_FRONT]),
        "sonar_left_mm": int(f[F_LEFT]),
        "sonar_right_mm": int(f[F_RIGHT]),
        "ax": int(f[F_AX]), "ay": int(f[F_AY]), "az": int(f[F_AZ]),
        "gx": int(f[F_GX]), "gy": int(f[F_GY]), "gz": int(f[F_GZ]),
        "left_pulses": int(f[F_LEFT_PULSES]),
        "right_pulses": int(f[F_RIGHT_PULSES]),
        "wheel_left_mm": int(f[F_LEFT_MM]),
        "wheel_right_mm": int(f[F_RIGHT_MM]),
        "center_mm": int(f[F_CENTER_MM]),
        "pwm_left": int(f[F_PWM_LEFT]),
        "pwm_right": int(f[F_PWM_RIGHT]),
        "command": f[F_COMMAND],
        "target": int(f[F_TARGET]),
        "imu_stamp": int(f[F_IMU_STAMP]),
        "imu_ready": int(f[F_IMU_READY]),
        "fault": int(f[F_FAULT]),
        "event_code": int(f[F_EVENT_CODE]),
        "request": req,
    }


def write_row(writer: csv.DictWriter, row: dict) -> None:
    writer.writerow(row)


def settle(link: Link, writer: csv.DictWriter, phase: str, turn_id: str,
           cmd_angle: str, seconds: float, interval: float, prefix: str):
    last = None
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        seq, req, _text, f = link.request(f"{prefix} S")
        write_row(writer, row_from(link, phase, turn_id, cmd_angle, seq, req, f))
        last = f
        time.sleep(interval)
    return last


def check_clearance(f, minimum: float):
    front, left, right = int(f[F_FRONT]), int(f[F_LEFT]), int(f[F_RIGHT])
    ok = all(v >= minimum for v in (front, left, right))
    return ok, front, left, right


def run_turn(link: Link, writer: csv.DictWriter, task: int, angle: int,
             interval: float, timeout: float, prefix: str, pwm: int):
    body = f"{prefix} A {task} {angle}" + (f" {pwm} 0" if pwm else "")
    seq, req, _text, f = link.request(body)
    write_row(writer, row_from(link, "turn", str(task), str(angle), seq, req, f))
    state = int(f[F_STATE])
    if state in (6,):
        return True, f
    if state in (2, 3, 4, 7, 8):
        return False, f
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        time.sleep(interval)
        seq, req, _text, f = link.request(body)
        write_row(writer, row_from(link, "turn", str(task), str(angle), seq, req, f))
        state = int(f[F_STATE])
        if state == 6:
            return True, f
        if state in (2, 3, 4, 7, 8):
            return False, f
    return False, f


def parse_angles(text: str) -> list[int]:
    values = []
    for part in text.split(","):
        part = part.strip()
        if not part:
            continue
        value = int(part)
        if value == 0 or abs(value) > 360:
            raise argparse.ArgumentTypeError("angle must be in [-360,360] and nonzero")
        values.append(value)
    if not values:
        raise argparse.ArgumentTypeError("no angles")
    return values


def main(argv: list[str] | None = None) -> int:
    default_out = Path(__file__).resolve().parent.parent / "data" / (
        "turn_" + datetime.now().strftime("%Y%m%d_%H%M%S") + ".csv")
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--host", default="192.168.4.1")
    parser.add_argument("--port", type=int, default=7070)
    parser.add_argument("--angles", default="45,-45,90,-90,180,-180",
                        help="comma-separated degrees; +left, -right")
    parser.add_argument("--interval", type=float, default=0.10,
                        help="renewal period in seconds")
    parser.add_argument("--settle", type=float, default=1.2,
                        help="post-turn settle seconds")
    parser.add_argument("--pre-settle", type=float, default=1.0)
    parser.add_argument("--min-clearance-mm", type=float, default=400.0)
    parser.add_argument("--pwm", type=int, default=55,
                        help="turn PWM profile (1..100); 0 uses the firmware "
                             "default, which is 40% and stalls on the floor")
    parser.add_argument("--force", action="store_true")
    parser.add_argument("--out", default=str(default_out))
    args = parser.parse_args(argv)

    if not 0 <= args.pwm <= 100:
        parser.error("--pwm must be 0..100")
    prefix = "U" if args.pwm > 0 else "W"
    try:
        angles = parse_angles(args.angles)
    except argparse.ArgumentTypeError as exc:
        parser.error(str(exc))

    out_path = Path(args.out)
    out_path.parent.mkdir(parents=True, exist_ok=True)

    link = Link(args.host, args.port)
    writer = None
    fh = None
    try:
        fh = open(out_path, "w", encoding="utf-8", newline="")
        writer = csv.DictWriter(fh, fieldnames=HEADER)
        writer.writeheader()

        seq, req, _text, f = link.request(f"{prefix} S")
        write_row(writer, row_from(link, "handshake", "0", "", seq, req, f))
        print(f"[turn] connected, state={STATE_NAMES.get(int(f[F_STATE]), f[F_STATE])} "
              f"imu_ready={f[F_IMU_READY]} heading={f[F_HEADING]}")
        ok, front, left, right = check_clearance(f, args.min_clearance_mm)
        print(f"[turn] sonar front={front} left={left} right={right} mm")
        if not ok and not args.force:
            print(f"[turn] clearance < {args.min_clearance_mm:g} mm; move the car "
                  "to an open area or pass --force", file=sys.stderr)
            return 2

        task = 0
        for angle in angles:
            task += 1
            print(f"[turn] task {task}: {angle:+d} deg")
            pre = settle(link, writer, "pre_settle", str(task), str(angle),
                         args.pre_settle, args.interval, prefix)
            if pre is not None:
                ok, front, left, right = check_clearance(pre, args.min_clearance_mm)
                print(f"[turn]   pre sonar {front}/{left}/{right} mm")
                if not ok and not args.force:
                    print("[turn]   still blocked by clearance; abort", file=sys.stderr)
                    return 3
            timeout = max(10.0, abs(angle) / 8.0 + 8.0)
            done, last = run_turn(link, writer, task, angle, args.interval, timeout,
                                  prefix, args.pwm)
            state = int(last[F_STATE])
            print(f"[turn]   state={STATE_NAMES.get(state, state)} "
                  f"heading={last[F_HEADING]} fault={last[F_FAULT]} "
                  f"pulses={last[F_LEFT_PULSES]},{last[F_RIGHT_PULSES]}")
            settle(link, writer, "post_settle", str(task), str(angle),
                   args.settle, args.interval, prefix)
            if not done:
                print(f"[turn] task {task} did not finish; stopping", file=sys.stderr)
                link.request(f"{prefix} S")
                return 4

        link.request(f"{prefix} S")
        print(f"[turn] wrote {out_path}")
        return 0
    except KeyboardInterrupt:
        try:
            link.request(f"{prefix} S")
        except Exception:
            pass
        print("\n[turn] interrupted; sent stop", file=sys.stderr)
        return 130
    finally:
        if writer is not None:
            fh.flush()
            fh.close()
        link.close()


if __name__ == "__main__":
    raise SystemExit(main())
