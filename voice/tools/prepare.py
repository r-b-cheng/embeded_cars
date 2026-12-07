"""Split repeats from the supplied source tracks and retain uncertain events for review."""

import argparse
import csv
import hashlib
from pathlib import Path
import subprocess
import numpy as np
from scipy import ndimage, signal
from scipy.io import wavfile

import environment_audio

ROOT = Path(__file__).resolve().parents[1]
NAMES = ["go straight", "turn left", "turn right", "reversing", "stop"]
# Short isolated events, clipped starts and low-level sounds in the supplied tracks.
REVIEW = {
    "go straight": [(17, 18)],
    "reversing": [(0, 1)],
    "stop": [(12.3, 12.6), (16.9, 17.2)],
    "turn left": [(0, 1)],
}


ORIGINAL_HASHES = {
    "go straight.mp3": "2e498890888033be7449993ae3d7ecb70b42138753e5b751b7f7140057c5cb63",
    "turn left.mp3": "efbbeb5d7cabb43811946a07cfd82c2701090b2bd0a65bd54479d825653cd09f",
    "turn right.mp3": "c22bd7b3c852237a23c6bbddcf726b55186256e5ef93a475cd26a3708448f66f",
    "reversing.mp3": "476d0261897eb6d669d954b45ae0bb55e1f3d7e35b7c2258d0ac87767eaada6b",
    "stop.mp3": "f65f52c9d37d4bceaedf4f025e5f97fe17ee047e5659a743113095ed7fa43897",
}


def segments(x):
    y = signal.sosfilt(
        signal.butter(3, [350, 3600], fs=8000, btype="bandpass", output="sos"), x
    )
    rms = 10 * np.log10(
        1 + np.mean(y[: len(y) // 80 * 80].reshape(-1, 80) ** 2, axis=1)
    )
    db = ndimage.median_filter(rms, 5)
    contrast = db - ndimage.percentile_filter(db, 20, size=201, mode="reflect")
    f = np.flatnonzero(contrast > 7)
    groups = np.split(f, np.flatnonzero(np.diff(f) > 29) + 1)
    return [
        (int(g[0]), int(g[-1]) + 1)
        for g in groups
        if len(g) >= 10 and max(contrast[g]) > 10
    ]


def assign(n):
    out = []
    for count in (n // 2, n - n // 2):
        test = max(1, round(count * 0.23))
        val = max(1, round(count * 0.14))
        out += ["train"] * (count - test - val) + ["val"] * val + ["test"] * test
    return iter(out)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("sources", type=Path)
    args = parser.parse_args()
    rows, hashes, pauses = [], [], []
    tracks = list(enumerate(NAMES, 1))
    for label, name in [(2, "turn left2"), (3, "turn right2")]:
        if (args.sources / (name + ".mp3")).is_file():
            tracks.append((label, name))
    for label, name in tracks:
        src = args.sources / (name + ".mp3")
        digest = hashlib.sha256(src.read_bytes()).hexdigest()
        original = digest == ORIGINAL_HASHES.get(src.name)
        hashes.append(digest + "  " + src.name)
        x = np.frombuffer(
            subprocess.check_output(
                [
                    "ffmpeg",
                    "-v",
                    "quiet",
                    "-i",
                    src,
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
        spans = segments(x)
        review = [
            original and any(lo <= a / 100 < hi for lo, hi in REVIEW.get(name, []))
            for a, _ in spans
        ]
        usable = len(spans) - sum(review)
        if name in ("turn left2", "turn right2"):
            if usable < 7:
                raise ValueError(f"Too few phrases to split {src.name}: {usable}")
            split = iter(["train"] * (usable - 6) + ["val"] * 2 + ["test"] * 4)
        else:
            split = assign(usable)
        for i, (a, b) in enumerate(spans):
            # Include weak consonants on both sides, keeping adjacent slices disjoint.
            start = max(0, a - 20, (spans[i - 1][1] + a) // 2 if i else 0) * 80
            end = min(
                len(x),
                80
                * min(
                    b + 18, (b + spans[i + 1][0]) // 2 if i + 1 < len(spans) else b + 18
                ),
            )
            fold = "review" if review[i] else next(split)
            stem = f"{name.replace(' ', '_')}_{i:02}"
            target = label
            if original and stem in {"turn_left_13", "turn_right_21"}:
                # User listened to both snippets and explicitly labelled them as hiss.
                fold = "hard_negative"
                target = 0
            path = Path("clips") / fold / (stem + ".wav")
            dest = ROOT / "build" / path
            dest.parent.mkdir(exist_ok=True, parents=True)
            wavfile.write(dest, 8000, x[start:end])
            rows.append([path.as_posix(), src.name, target, fold, start, end])
        if name in ("turn left2", "turn right2"):
            reserved = [r for r in rows if r[1] == src.name and r[3] == "test"]
            for previous, following in zip(reserved, reserved[1:]):
                # Use only gaps between two held-out commands, outside both padded crops.
                a, b = previous[5], following[4]
                if b - a < 960:
                    continue
                path = Path("pauses") / Path(previous[0]).name
                dest = ROOT / "build" / path
                dest.parent.mkdir(exist_ok=True, parents=True)
                wavfile.write(dest, 8000, x[a:b])
                pauses.append([path.as_posix(), src.name, a, b])
    with (ROOT / "results" / "pauses.csv").open("w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["clip", "source", "start_sample", "end_sample"])
        w.writerows(pauses)
    with (ROOT / "results" / "segments.csv").open("w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["clip", "source", "label", "split", "start_sample", "end_sample"])
        w.writerows(rows)
    field = args.sources / "negative.mp3"
    if field.is_file():
        digest, _ = environment_audio.prepare(field, ROOT / "build")
        hashes.append(digest + "  " + field.name)
    (ROOT / "results" / "sources.sha256").write_text("\n".join(hashes) + "\n")
    from collections import Counter

    print(Counter(r[3] for r in rows))


if __name__ == "__main__":
    main()
