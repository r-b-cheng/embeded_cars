"""Replay held-out audio through the exported Cortex-M4F inference code."""

import argparse
import json
import re
import subprocess
import sys
import tempfile
from pathlib import Path
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "tools"))
import train as tr


def main():
    p = argparse.ArgumentParser()
    p.add_argument("--other-clips", type=Path, required=True)
    args = p.parse_args()
    build = ROOT / "build"
    elf = build / "teacher-test.elf"
    subprocess.run(["make", "-s", "build/teacher-test.elf"], cwd=ROOT, check=True)
    symbols = {
        r[2]: int(r[0], 16)
        for l in subprocess.check_output(
            ["arm-none-eabi-nm", "--defined-only", elf], text=True
        ).splitlines()
        if len(r := l.split()) == 3
    }
    pred = {
        r["example"]: int(r["prediction"])
        for r in tr.read_rows(ROOT / "results/predictions.csv")
        if r["split"] == "test"
    }
    lib = tr.native(True)
    cases = []
    tts_count = 0
    for key, kind, y, x in tr.samples(
        "test", build / "environment.wav", args.other_clips
    ):
        include = (
            kind
            in (
                "natural_full",
                "prefix",
                "missing_world",
                "equal_duration",
                "mixed_8dB",
                "role_swap",
            )
            or "_ending_school_" in key
            or (kind == "tts_near" and tts_count < 8)
        )
        if kind == "field":
            _, start, n = key.split("_")
            include = int(start) % 24000 == 8000 and int(n) == 24000
        if include:
            if kind == "tts_near":
                tts_count += 1
            cases.append((key, tr.encode(x), pred[key]))
    for r in tr.read_rows(args.other_clips / "segments.csv"):
        if r["split"] == "test":
            cases.append(
                (r["clip"], tr.encode(tr.read_audio(args.other_clips / r["clip"])), 0)
            )
    for n in (15999, 16000, 16001, 39999, 40000, 40001):
        cases.append((f"silence_{n}", np.full(n, 255, np.uint8), 0))
    with tempfile.TemporaryDirectory() as tmp:
        folder = Path(tmp)
        paint = folder / "stack.bin"
        paint.write_bytes(b"\xa5" * 4096)
        cmds = [
            "mach create",
            f"machine LoadPlatformDescription @{ROOT}/tests/tm4c123.repl",
            "cpu PerformanceInMips 80",
            f"sysbus LoadELF @{elf}",
            f"sysbus LoadBinary @{paint} {symbols['_stack_top'] - 4096}",
            'emulation RunFor "0.005"',
        ]
        for i, (name, wire, expected) in enumerate(cases, 1):
            assert lib.recognize(wire.ctypes.data, len(wire)) == expected, name
            path = folder / f"{i}.bin"
            path.write_bytes(wire.tobytes())
            cmds.extend(
                [
                    f"sysbus LoadBinary @{path} 0x30000",
                    f"sysbus WriteDoubleWord {symbols['length']} {len(wire)}",
                    f"sysbus WriteDoubleWord {symbols['command_id']} {i}",
                    'emulation RunFor "0.33"',
                ]
            )
            cmds.extend(
                f"sysbus ReadDoubleWord {symbols[key]}"
                for key in ("completed", "result_label", "tail_ticks")
            )
        cmds.extend(
            [f'dump_file {symbols["_stack_top"] - 4096} 4096 "{paint}"', "quit"]
        )
        resc = folder / "test.resc"
        resc.write_text("\n".join(cmds) + "\n")
        r = subprocess.run(
            ["renode", "--disable-gui", "--plain", "--console", resc],
            capture_output=True,
            text=True,
            timeout=360,
        )
        out = r.stdout + r.stderr
        (build / "renode.log").write_text(out)
        vals = [int(v, 16) for v in re.findall(r"^0x([0-9a-fA-F]+)\s*$", out, re.M)]
        assert r.returncode == 0 and len(vals) == 3 * len(cases), (
            r.returncode,
            len(vals),
            out[-600:],
        )
        rows = []
        for i, (key, wire, expected) in enumerate(cases, 1):
            done, label, ticks = vals[3 * i - 3 : 3 * i]
            assert (done, label) == (i, expected), (key, done, label, expected)
            rows.append(
                dict(case=key, samples=len(wire), label=label, finish_us=ticks / 80)
            )
        high = len(paint.read_bytes().lstrip(b"\xa5"))
    report = dict(
        cases=len(cases),
        host_arm_matches=len(rows),
        mips=80,
        tail_max_us=max(r["finish_us"] for r in rows),
        harness_static_ram=symbols["_bss_end"] - 0x20000000,
        harness_stack_high_water=high,
        rows=rows,
    )
    (ROOT / "results/renode.json").write_text(json.dumps(report, indent=2) + "\n")
    print({k: v for k, v in report.items() if k != "rows"})


if __name__ == "__main__":
    main()
