"""Replay held-out phone bytes at UART1; compare the Cortex-M4 to exported C results."""

import csv
import json
import hashlib
import re
import struct
import subprocess
import sys
import tempfile
import wave
import zlib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ELF = ROOT / "build/renode-voice.elf"
LABELS = ["UNKNOWN", "STRAIGHT", "LEFT90", "RIGHT90", "REVERSE", "STOP"]


def encode(sample):
    v = min(abs(sample), 32635) + 132
    exp = v.bit_length() - 8
    return ~(int(sample < 0) * 128 | exp << 4 | ((v >> (exp + 3)) & 15)) & 255


def read_clip(path):
    with wave.open(str(path)) as f:
        assert (f.getframerate(), f.getsampwidth(), f.getnchannels()) == (8000, 2, 1)
        return bytes(
            encode(x[0]) for x in struct.iter_unpack("<h", f.readframes(f.getnframes()))
        )


def record(audio, corrupt=False):
    blocks = [
        bytes([len(audio[i : i + 160])]) + audio[i : i + 160]
        for i in range(0, len(audio), 160)
    ]
    return (
        b"!K1\n"
        + b"".join(blocks)
        + b"\0"
        + struct.pack("<I", zlib.crc32(audio) ^ corrupt)
    )


def ipd(payload, owner=0):
    # TCP boundaries deliberately differ from the handset's codec blocks.
    out = bytearray()
    for pos in range(0, len(payload), 317):
        part = payload[pos : pos + 317]
        out += f"+IPD,{owner},{len(part)}:".encode() + part
    return bytes(out)


def symbols(path):
    return {
        name: int(addr, 16)
        for addr, kind, name in (
            line.split()
            for line in subprocess.check_output(
                ["arm-none-eabi-nm", "--defined-only", path], text=True
            ).splitlines()
        )
    }


def main():
    sym = symbols(ELF)
    rows = [
        r
        for r in csv.DictReader((ROOT / "results/predictions.csv").open())
        if r["split"] == "test" and r["example"].startswith("clips/")
    ]
    if "--quick" in sys.argv:
        rows = rows[:1]
    samples = [
        (
            r["example"],
            read_clip(ROOT / "build" / r["example"]),
            int(r["truth"]),
            int(r["prediction"]),
            False,
        )
        for r in rows
    ]
    checks = [
        r
        for r in csv.DictReader((ROOT / "results/predictions.csv").open())
        if r["split"] == "confirmed_noise_regression"
    ]
    assert len(checks) == 2 and all(r["prediction"] == "0" for r in checks), checks
    samples.extend(
        (r["example"], read_clip(ROOT / "build" / r["example"]), 0, 0, False)
        for r in checks
    )
    with (ROOT / "results/pauses.csv").open() as f:
        pauses = list(csv.DictReader(f))
    samples.extend(
        (r["clip"], read_clip(ROOT / "build" / r["clip"]), 0, 0, False) for r in pauses
    )
    with (ROOT / "results/environment_windows.csv").open() as f:
        held = [r for r in csv.DictReader(f) if r["split"] == "test"]
    field_cases = [r for r in held if r["reference"] == "1"]
    # Also exercise a different failure window for each v2/v3 false label.
    extras = []
    for version in ("v2", "v3"):
        seen = set()
        for r in held:
            k = int(r[version])
            if k and k not in seen and r["reference"] == "0":
                seen.add(k)
                if r not in extras:
                    extras.append(r)
    field_cases += extras
    field_pcm = {}
    with wave.open(str(ROOT / "build/environment/negative.wav")) as recording:
        assert (
            recording.getframerate(),
            recording.getnchannels(),
            recording.getsampwidth(),
        ) == (8000, 1, 2)
        all_pcm = recording.readframes(recording.getnframes())
    field_report = json.loads((ROOT / "results/field_evaluation.json").read_text())
    assert hashlib.sha256(all_pcm).hexdigest() == field_report["pcm_sha256"]
    for r in field_cases:
        a, b = int(r["start_sample"]), int(r["end_sample"])
        name = f"environment/{a}-{b}"
        raw = all_pcm[2 * a : 2 * b]
        field_pcm[name] = raw
        audio = bytes(encode(x[0]) for x in struct.iter_unpack("<h", raw))
        samples.append((name, audio, 0, int(r["v3"]), False))
    samples.extend(
        [
            ("silence", b"\xff" * 3000, 0, 0, False),
            ("bad_crc", samples[0][1], 0, 0, True),
            ("too_short", bytes(range(128)), 0, 0, False),
        ]
    )
    with tempfile.TemporaryDirectory() as tmp:
        tmp = Path(tmp)
        uart = tmp / "uart.log"
        stack = tmp / "stack.bin"
        raw_frames = {}
        subprocess.run(
            [
                "javac",
                "-d",
                tmp,
                ROOT / "android/AudioRequest.java",
                ROOT / "tests/PhoneReplay.java",
            ],
            check=True,
        )
        args = []
        for name, audio, _, _, _ in samples:
            if not name.startswith(("clips/", "pauses/", "environment/")):
                continue
            stem = name.replace("/", "_")
            raw = tmp / (stem + ".pcm")
            frame = tmp / (stem + ".frame")
            if name in field_pcm:
                raw.write_bytes(field_pcm[name])
            else:
                with wave.open(str(ROOT / "build" / name)) as f:
                    raw.write_bytes(f.readframes(f.getnframes()))
            args.extend([raw, frame])
            raw_frames[name] = frame
        subprocess.run(
            ["java", "-cp", tmp, "org.embeddedcars.voice.PhoneReplay", *args],
            check=True,
        )
        origin = sym["_voice_heap_end"]
        count = sym["_stack_top"] - origin
        stack.write_bytes(b"\xa5" * count)
        cmds = [
            f"include @{ROOT}/tests/VoiceFeeder.cs",
            "mach create",
            f"machine LoadPlatformDescription @{ROOT.parent}/patrol/tests/renode/patrol.repl",
            'machine LoadPlatformDescriptionFromString "feed: Mocks.VoiceFeeder @ sysbus 0x50000000 { uart: uart1 }"',
            "cpu PerformanceInMips 80",
            'emulation SetGlobalQuantum "0.0001"',
            "sysbus WriteDoubleWord 0x400fe000 0x10050000",
            f"sysbus LoadELF @{ELF}",
            f"sysbus LoadBinary @{stack} {origin}",
            f"uart1 CreateFileBackend @{uart} true",
        ]

        def run(t):
            cmds.append(f'emulation RunFor "{t:.4f}"')

        serial = 0

        def send(data, settle=0.035):
            nonlocal serial
            serial += 1
            path = tmp / str(serial)
            path.write_bytes(data)
            cmds.append(f'feed Send "{path}"')
            run(len(data) * 0.0001 + settle)

        run(1.1)
        send(b"ready\r\n" + b"OK\r\n" * 7 + b"0,CONNECT\r\n")
        send(ipd(b"0 U S\n"))
        send(b"> ")
        send(b"SEND OK\r\n")
        for i, (name, audio, truth, expected, corrupt) in enumerate(samples, 1):
            payload = (
                raw_frames[name].read_bytes()
                if name in raw_frames
                else record(audio, corrupt)
            )
            assert payload == record(audio, corrupt), name
            send(ipd(payload), 0.09)
            send(b"> ")
            send(b"SEND OK\r\n")
            # Read applied_action and target through the regular U telemetry request.
            send(ipd(f"{i} I Q\n".encode()))
            send(b"> ")
            send(b"SEND OK\r\n")
        send(ipd(b"!K1\n\x04\xff\xff"))
        run(1.85)  # truncated clip times out without a motion reply
        fields = [
            "finish_peak_us",
            "frame_peak_us",
            "finish_calls",
            "max_interval",
            "dispatch_peak_us",
            "voice_heap_high_water",
        ]
        cmds.extend(f"sysbus ReadDoubleWord {sym[k]}" for k in fields)
        cmds.extend([f'dump_file {origin} {count} "{stack}"', "quit"])
        resc = tmp / "voice.resc"
        resc.write_text("\n".join(cmds) + "\n")
        proc = subprocess.run(
            ["renode", "--disable-gui", "--plain", "--console", resc],
            capture_output=True,
            text=True,
            timeout=240,
        )
        output = proc.stdout + proc.stderr
        wire = uart.read_text() if uart.exists() else ""
        (ROOT / "build/renode-console.log").write_text(output)
        (ROOT / "build/renode-uart.log").write_text(wire)
        values = [
            int(v, 16) for v in re.findall(r"^0x([0-9a-fA-F]+)\s*$", output, re.M)
        ]
        assert proc.returncode == 0 and len(values) == len(fields), output[-2500:]
        replies = re.findall(r"^K (\w+) ([^\n]+)", wire, re.M)
        tel = [s.split() for s in wire.splitlines() if s.startswith("T ")]
        assert len(tel) == len(samples) + 1 and len(replies) == len(samples), (
            wire[-1600:],
            values,
            len(tel),
            len(replies),
        )
        results = []
        for i, ((name, _, truth, expect, _), (label, motion), frame) in enumerate(
            zip(samples, replies, tel[1:]), 1
        ):
            assert label == LABELS[expect], (name, label, expect)
            action = {
                "STRAIGHT": "F",
                "LEFT90": "A",
                "RIGHT90": "A",
                "REVERSE": "B",
            }.get(label, "S")
            target = 90 if label == "LEFT90" else -90 if label == "RIGHT90" else None
            assert motion[0] == action and int(frame[1]) == i and frame[46] == action, (
                name,
                frame,
                motion,
            )
            if target is not None:
                assert int(frame[47]) == target and int(motion.split()[2]) == target
            assert int(frame[54]) == 0, (name, "UART error", frame[54])
            results.append(
                dict(clip=name, truth=LABELS[truth], recognized=label, command=motion)
            )
        # A truncated packet stops motion, enters retry, and never produces a K reply.
        assert (
            wire.rstrip().endswith("AT+RST")
            and values[2]
            == len(rows) + len(checks) + len(pauses) + len(field_cases) + 1
        ), values
        used = len(stack.read_bytes().lstrip(b"\xa5"))  # painted exception/main stack
        report = {
            **dict(zip(fields, values)),
            "stack_high_water_bytes": used,
            "cpu_mips": 80,
            "test_commands": len(rows),
            "recorded_pause_controls": len(pauses),
            "field_reference_cases": len(field_cases) - len(extras),
            "field_extra_cases": len(extras),
            "cases": results,
        }
        if "--quick" not in sys.argv:
            (ROOT / "results/renode.json").write_text(
                json.dumps(report, indent=2) + "\n"
            )
        print(json.dumps({k: v for k, v in report.items() if k != "cases"}), flush=True)


if __name__ == "__main__":
    main()
