"""Check firmware selection without an ARM toolchain, a board or hotspot credentials."""
import os
from pathlib import Path
import subprocess

PATROL = Path(__file__).resolve().parents[1]
PUBLIC = "dist/patrol.bin"
VOICE = "../voice/dist/patrol-voice.bin"


def check(args, image, voice):
    # Exercise an inherited VOICE=1 even when the caller runs make test with other flags.
    env = dict(os.environ, VOICE="1", PERSONAL="", MAKEFLAGS="", GNUMAKEFLAGS="", MFLAGS="")
    plan = subprocess.check_output(
        ["make", "--no-print-directory", "-Bn", "-o", "build/personal/hotspot.h", *args],
        cwd=PATROL, env=env, text=True,
    )
    images = [line.split()[-1] for line in plan.splitlines() if "objcopy -O binary " in line]
    assert images == [image], (args, images)
    for marker in ("-DPATROL_VOICE", "../voice/firmware/network.c", "pack_weights.py"):
        assert (marker in plan) == voice, (args, marker)


if __name__ == "__main__":
    check([], PUBLIC, False)
    check(["VOICE=0"], PUBLIC, False)
    check(["VOICE=1"], VOICE, True)
    check(["voice"], VOICE, True)
    check(["PERSONAL=1"], "build/personal/patrol.bin", False)
    check(["VOICE=1", "PERSONAL=1"], "build/personal/patrol-voice.bin", True)
    print("Stock and opt-in voice builds select separate firmware images.")
