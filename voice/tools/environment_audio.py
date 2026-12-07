"""Replay variable-length push-to-talk requests from one negative recording."""

import hashlib
import subprocess

import numpy as np
from scipy.io import wavfile

RATE = 8000
STEP = RATE // 4
LENGTHS = (STEP, RATE // 2, RATE, RATE * 3 // 2, RATE * 2)
# Fixed before inspecting any model predictions. Each minute has three disjoint
# sets, separated by at least two seconds of unused training/evaluation audio.
REGIONS = ((0, 32, "train"), (34, 44, "val"), (46, 58, "test"))


def prepare(source, build):
    pcm = np.frombuffer(
        subprocess.check_output(
            [
                "ffmpeg",
                "-v",
                "error",
                "-i",
                source,
                "-ac",
                "1",
                "-ar",
                "8000",
                "-f",
                "s16le",
                "-",
            ]
        ),
        "<i2",
    )
    path = build / "environment"
    path.mkdir(parents=True, exist_ok=True)
    wavfile.write(path / "negative.wav", RATE, pcm)
    return hashlib.sha256(source.read_bytes()).hexdigest(), len(pcm)


def windows(n):
    """(start, end, fold, one-second nonoverlapping reference) in decoded samples."""
    # Retain all three folds for a short single recording as well.
    block = min(60 * RATE, n)
    regions = [(a * block // 60, b * block // 60, f) for a, b, f in REGIONS]
    for start in range(0, n, STEP):
        for length in LENGTHS:
            end = start + length
            # Include the trailing partial reference second once, if supported by the board.
            reference = start % RATE == 0 and length == RATE
            if end > n:
                if not reference or n - start < 960 or n - start in LENGTHS:
                    continue
                end = n
            if end - start < 960:
                continue
            local = start % block
            fold = next(
                (f for a, b, f in regions if a <= local and local + end - start <= b),
                "boundary",
            )
            yield (
                start,
                end,
                fold,
                reference or (start % RATE == 0 and end == n and end - start < RATE),
            )


def read_audio(build):
    sr, pcm = wavfile.read(build / "environment" / "negative.wav")
    if sr != RATE or pcm.ndim != 1:
        raise ValueError("Expected 8 kHz mono PCM")
    return pcm
