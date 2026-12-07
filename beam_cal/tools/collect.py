"""Collect raw beam-calibration samples from the board over USB serial.

The firmware prints one line per HC-SR04 trigger:

    S <sweep> <sample> <angle_mdeg> <valid> <echo_us> <distance_mm>

and wraps each sweep in `#START ...` / `#END ...` markers. This tool sends
`s` once per sweep (waiting for `#END` each time) and writes a CSV that
beam_model.py / fit_beam.py consume.

No hardware? Capture the serial text to a file and run:

    python collect.py --input captured.log --distance-cm 100 --out data/d100.csv
"""
from __future__ import annotations

import argparse
import csv
import sys
import time
from typing import Iterable


def parse_firmware_line(line: str):
    """Return a dict describing one firmware line, or None for noise."""
    text = line.strip()
    if not text:
        return None
    if text.startswith("#START"):
        parts = text.split()
        if len(parts) >= 3:
            return {"kind": "start", "sweep": int(parts[1]), "ms": int(parts[2])}
        return None
    if text.startswith("#END"):
        parts = text.split()
        if len(parts) >= 4:
            return {"kind": "end", "sweep": int(parts[1]),
                    "ms": int(parts[2]), "count": int(parts[3])}
        return None
    if text.startswith("#READY"):
        return {"kind": "ready"}
    if text.startswith("S "):
        parts = text.split()
        if len(parts) != 7:
            return None
        try:
            return {
                "kind": "sample",
                "sweep": int(parts[1]),
                "sample": int(parts[2]),
                "angle_mdeg": int(parts[3]),
                "valid": int(parts[4]),
                "echo_us": int(parts[5]),
                "distance_mm": int(parts[6]),
            }
        except ValueError:
            return None
    return None


def parse_capture(lines: Iterable[str], target_cm: float) -> list[dict]:
    """Turn firmware text lines into raw CSV row dicts."""
    rows: list[dict] = []
    for raw in lines:
        event = parse_firmware_line(raw)
        if event is None or event["kind"] != "sample":
            continue
        rows.append({
            "sweep": event["sweep"],
            "target_cm": f"{target_cm:g}",
            "sample": event["sample"],
            "angle_deg": f"{event['angle_mdeg'] / 1000.0:g}",
            "status": event["valid"],
            "echo_us": event["echo_us"],
            "distance_mm": event["distance_mm"],
        })
    return rows


HEADER = ["sweep", "target_cm", "sample", "angle_deg",
          "status", "echo_us", "distance_mm"]


def write_rows(rows: list[dict], path: str) -> None:
    with open(path, "w", encoding="utf-8", newline="") as fh:
        writer = csv.DictWriter(fh, fieldnames=HEADER)
        writer.writeheader()
        writer.writerows(rows)


def collect_serial(port: str, baud: int, target_cm: float, sweeps: int,
                   timeout_s: float, start_char: str) -> list[dict]:
    try:
        import serial  # type: ignore
    except ImportError as exc:  # pragma: no cover - depends on host
        raise SystemExit(
            "pyserial is required for live capture: python -m pip install pyserial"
        ) from exc

    rows: list[dict] = []
    with serial.Serial(port, baudrate=baud, timeout=0.2) as ser:
        ser.reset_input_buffer()
        for index in range(sweeps):
            print(f"[collect] sweep {index + 1}/{sweeps} on {port}", file=sys.stderr)
            ser.write((start_char + "\n").encode("ascii"))
            ser.flush()
            deadline = time.monotonic() + timeout_s
            finished = False
            while time.monotonic() < deadline:
                raw = ser.readline()
                if not raw:
                    continue
                line = raw.decode("ascii", errors="replace")
                event = parse_firmware_line(line)
                if event is None:
                    continue
                if event["kind"] == "sample":
                    rows.append({
                        "sweep": event["sweep"],
                        "target_cm": f"{target_cm:g}",
                        "sample": event["sample"],
                        "angle_deg": f"{event['angle_mdeg'] / 1000.0:g}",
                        "status": event["valid"],
                        "echo_us": event["echo_us"],
                        "distance_mm": event["distance_mm"],
                    })
                elif event["kind"] == "end":
                    print(f"[collect] sweep {event['sweep']} done, "
                          f"{event['count']} samples", file=sys.stderr)
                    finished = True
                    break
            if not finished:
                raise TimeoutError(
                    f"sweep {index + 1} did not finish within {timeout_s:.0f}s"
                )
    return rows


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="serial port, e.g. COM5 or /dev/ttyACM0")
    parser.add_argument("--baud", type=int, default=115200)
    parser.add_argument("--distance-cm", type=float, required=True,
                        help="known target distance for this run")
    parser.add_argument("--sweeps", type=int, default=1,
                        help="number of full sweeps to collect (default 1)")
    parser.add_argument("--out", default="data/sweep.csv")
    parser.add_argument("--timeout", type=float, default=180.0,
                        help="seconds to wait per sweep")
    parser.add_argument("--start-char", default="s")
    parser.add_argument("--input", help="replay a saved firmware log instead of serial")
    args = parser.parse_args(argv)

    if args.input:
        with open(args.input, "r", encoding="utf-8", errors="replace") as fh:
            rows = parse_capture(fh, args.distance_cm)
    else:
        if not args.port:
            parser.error("--port is required unless --input is used")
        rows = collect_serial(args.port, args.baud, args.distance_cm,
                              args.sweeps, args.timeout, args.start_char)

    write_rows(rows, args.out)
    print(f"[collect] wrote {len(rows)} samples to {args.out}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
