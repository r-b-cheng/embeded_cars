"""Decode one recording with FFmpeg and print the recognized phrase or UNKNOWN."""

import argparse
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]


def main():
    p = argparse.ArgumentParser()
    p.add_argument("audio", type=Path)
    a = p.parse_args()
    predictor = ROOT / "build/predict-linux"
    if not predictor.is_file():
        subprocess.run(["make", "preview"], cwd=ROOT, check=True)
    # No predictions are emitted if audio decoding fails.
    audio = subprocess.check_output(
        [
            "ffmpeg",
            "-nostdin",
            "-v",
            "error",
            "-i",
            a.audio,
            "-ar",
            "8000",
            "-ac",
            "1",
            "-f",
            "s16le",
            "-",
        ]
    )
    subprocess.run([predictor], input=audio, check=True)


if __name__ == "__main__":
    main()
