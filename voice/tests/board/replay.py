"""Replay two held-out WAV crops on the ICDI COM port and save every DWT observation."""
import argparse
import csv
from pathlib import Path
import struct
import sys
import time
import zlib

import serial

TESTS = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(TESTS))
from renode import read_clip


def ipd(payload):
    return f"+IPD,0,{len(payload)}:".encode() + payload


def read_line(port, prefix):
    line = port.readline().rstrip(b"\r\n")
    if not line.startswith(prefix):
        raise RuntimeError(f"Expected {prefix!r}, received {line!r}")
    return line


def response(port, prefix):
    line = read_line(port, b"AT+CIPSEND=0,")
    size = int(line.split(b",")[-1])
    port.write(b">")
    reply = port.read(size)
    if len(reply) != size or not reply.startswith(prefix):
        raise RuntimeError(f"Unexpected controller response: {reply!r}")
    port.write(b"SEND OK\r\n")
    return reply


def setup(port):
    port.reset_input_buffer()
    port.write(b"ready\r\n")
    # An unsolicited retry AT+RST can already be in flight when we attach.
    while True:
        line = read_line(port, b"AT")
        if line == b"AT+RST":
            continue
        port.write(b"OK\r\n")
        if line == b"AT+CIPSERVER=1,7070":
            break
    port.write(b"0,CONNECT\r\n" + ipd(b"0 S\n"))
    response(port, b"T 0 ")


def measure(port, audio, expected):
    port.write(ipd(b"!K1\n"))
    start = time.monotonic()
    for pos in range(0, len(audio), 160):
        block = audio[pos:pos + 160]
        packet = bytes([len(block)]) + block
        if pos + len(block) == len(audio):
            packet += b"\0" + struct.pack("<I", zlib.crc32(audio))
        time.sleep(max(0., start + pos / 8000 - time.monotonic()))
        port.write(ipd(packet))
    response(port, expected)
    fields = read_line(port, b"#RESULT ").decode().split()[1:]
    hz, label, action, accepted, errors, audio_end, crc_end, dispatch, count = fields
    cycles = [int(x) for x in read_line(port, b"#FRAMES ").split()[1:]]
    if (int(hz) != 80000000 or int(errors) or action != accepted or
            len(cycles) != int(count) or len(cycles) != (len(audio) + 127) // 128 or
            not all(cycles) or not (int(audio_end) >= int(crc_end) > 0 and int(dispatch) >= int(crc_end))):
        raise RuntimeError(f"Invalid timing record: {fields}")
    return [hz, label, action, errors, audio_end, crc_end, dispatch], cycles


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("port")
    parser.add_argument("out", type=Path)
    parser.add_argument("--repeats", type=int, default=12)
    args = parser.parse_args()
    clips = [(name, read_clip(TESTS.parent / "build/clips/test" / (name + ".wav")), expected)
             for name, expected in (("go_straight_04", b"K STRAIGHT F "),
                                    ("reversing_10", b"K REVERSE B "))]
    args.out.mkdir(parents=True, exist_ok=True)
    with serial.Serial(args.port, 115200, timeout=3) as port, \
            (args.out / "requests.csv").open("x") as rf, (args.out / "frames.csv").open("x") as ff:
        requests, frames = csv.writer(rf, lineterminator="\n"), csv.writer(ff, lineterminator="\n")
        requests.writerow(["repeat", "clip", "pcm_samples", "clock_hz", "label", "action", "uart_errors",
                           "last_audio_to_class_cycles", "tail_to_class_cycles", "tail_to_control_cycles"])
        frames.writerow(["repeat", "clip", "frame", "cycles"])
        setup(port)
        for repeat in range(1, args.repeats + 1):
            for name, audio, expected in clips:
                fields, cycles = measure(port, audio, expected)
                requests.writerow([repeat, name, len(audio), *fields])
                frames.writerows([repeat, name, i, val] for i, val in enumerate(cycles, 1))
                rf.flush()
                ff.flush()


if __name__ == "__main__":
    main()
