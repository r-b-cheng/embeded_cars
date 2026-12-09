"""Replay teacher and assistant recordings over the firmware's emulated ESP UART."""

import argparse
import re
import subprocess
import sys
import tempfile
import wave
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import send_audio

REPO = ROOT.parent
ELF = ROOT / "build/renode-patrol-teacher.elf"


def recording(path):
    with wave.open(str(path)) as f:
        assert (f.getframerate(), f.getnchannels(), f.getsampwidth()) == (8000, 1, 2)
        return send_audio.encode_pcm(f.readframes(f.getnframes()))


def ipd(payload, owner=0):
    parts = [payload[i : i + 317] for i in range(0, len(payload), 317)]
    return b"".join(f"+IPD,{owner},{len(p)}:".encode() + p for p in parts)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--teacher", type=Path, required=True)
    parser.add_argument("--assistant", type=Path, required=True)
    args = parser.parse_args()
    teacher = recording(args.teacher)
    assistant = recording(args.assistant)
    cases = [
        ("BEST_TEACHER", teacher, False),
        ("BEST_TEACHING_ASSISTANT", assistant, False),
        ("UNKNOWN", teacher, True),
        ("UNKNOWN", bytes([255]) * 1600, False),
    ]

    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        uart = folder / "uart.log"
        commands = [
            f"include @{REPO}/voice/tests/VoiceFeeder.cs",
            "mach create",
            f"machine LoadPlatformDescription @{REPO}/patrol/tests/renode/patrol.repl",
            'machine LoadPlatformDescriptionFromString "feed: Mocks.VoiceFeeder @ sysbus 0x50000000 { uart: uart1 }"',
            "cpu PerformanceInMips 80",
            'emulation SetGlobalQuantum "0.0001"',
            "sysbus WriteDoubleWord 0x400fe000 0x10050000",
            f"sysbus LoadELF @{ELF}",
            f"uart1 CreateFileBackend @{uart} true",
            'emulation RunFor "1.1"',
        ]

        def send(data, settle=0.035):
            frame = folder / f"{len(commands)}.dat"
            frame.write_bytes(data)
            commands.extend(
                [
                    f'feed Send "{frame}"',
                    f'emulation RunFor "{0.0001 * len(data) + settle:.4f}"',
                ]
            )

        def ack():
            send(b"> ")
            send(b"SEND OK\r\n")

        send(b"ready\r\n" + b"OK\r\n" * 7 + b"0,CONNECT\r\n")
        send(ipd(b"0 U S\n"))
        ack()
        send(ipd(send_audio.HEADER, owner=1))
        send(ipd(b"!K2\n"))
        send(ipd(b"!K1\n"))
        send(ipd(b"1 U F 55 0\n"))
        # First T1 request arrives after telemetry but before the ESP's SEND OK.
        send(b"> ")
        send(ipd(send_audio.HEADER))
        send(b"SEND OK\r\n")
        for seq, (label, audio, corrupt) in enumerate(cases, 2):
            if seq != 2:
                send(ipd(send_audio.HEADER))
            send(b"> ")
            delayed = seq == 5
            if not delayed:
                send(b"SEND OK\r\n")
            tail = bytearray(send_audio.trailer(audio))
            if corrupt:
                tail[-1] ^= 1
            send(ipd(b"".join(send_audio.blocks(audio)) + tail))
            if delayed:
                send(b"SEND OK\r\n")
            ack()
            send(ipd(f"{seq} I Q\n".encode()))
            ack()
        send(ipd(send_audio.HEADER))
        ack()
        send(ipd(b"\x04\xff\xff"))
        commands.extend(['emulation RunFor "1.85"', "quit"])
        script = folder / "teacher.resc"
        script.write_text("\n".join(commands) + "\n")
        p = subprocess.run(
            ["renode", "--disable-gui", "--plain", "--console", script],
            capture_output=True,
            text=True,
            timeout=120,
        )
        wire = uart.read_text() if uart.exists() else ""
        (ROOT / "build/teacher-radio.log").write_text(wire)
        assert p.returncode == 0 and wire.rstrip().endswith("AT+RST"), (
            wire[-500:],
            p.stdout[-500:],
        )
        expected = []
        for label, _, _ in cases:
            expected.extend(["T1 READY", "T1 " + label])
        expected.append("T1 READY")
        assert re.findall(r"^T1 .+$", wire, re.M) == expected, wire
        assert not re.search(r"^K2? ", wire, re.M), wire
        frames = [s.split() for s in wire.splitlines() if s.startswith("T ")]
        assert [int(f[1]) for f in frames] == list(range(6)), frames
        assert frames[1][46] == "F", frames[1]
        assert all(f[46] == "S" and int(f[54]) == 0 for f in frames[2:]), frames[2:]
    print(
        "Teacher firmware UART replay passed: both labels, corrupt/short/truncated input, deferred replies and stopped car."
    )


if __name__ == "__main__":
    main()
