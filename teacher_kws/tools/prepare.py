"""Prepare time-separated user repetitions and offline synthetic contrasts."""

import argparse
import csv
import hashlib
import io
import json
import subprocess
import wave
from pathlib import Path
import numpy as np
from scipy import signal
from scipy.io import wavfile

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build"
PHRASES = (
    "Who is the best teacher in the world?",
    "Who is the best teaching assistant in the world?",
)
PROMPTS = {
    "train": [
        "Who is the best teacher?",
        "The best teacher in the world.",
        "Who is the best teacher in the school?",
        "Who is the worst teacher in the world?",
        "Who is the best student in the world?",
        "Who was the best teacher in the world?",
        "Who is the teacher in the world?",
        "Who is the best teacher in the country?",
        "Where is the best teacher in the world?",
        "Who is the best coach in the world?",
        "Who is the best teacher in the room?",
        "Who is the best teacher in the whole world?",
    ],
    "val": [
        "Who is the best teacher?",
        "Who is the best teacher in the school?",
        "Who is the best doctor in the world?",
        "Who is the last teacher in the world?",
        "Who is the best teacher in the city?",
        "The best teacher in the world.",
    ],
    "test": [
        "Who is the best teacher?",
        "Who is the best teacher in the school?",
        "Who is the worst teacher in the world?",
        "Who is the best singer in the world?",
        "Who is the best teacher in the universe?",
        "Who is the only teacher in the world?",
        "She is the best teacher in the world.",
        "Who is the best teacher in the classroom?",
    ],
}
STARTS = {
    "train": [
        "who is the best",
        "who are the best",
        "he is the best",
        "where is the best",
        "who is the first",
        "who is a good",
        "who is the oldest",
    ],
    "val": [
        "who is the best",
        "what is the best",
        "who is the greatest",
        "tell me the best",
    ],
    "test": [
        "who is the best",
        "who is the worst",
        "she is the best",
        "who is the only",
    ],
}
VOICES = {
    "train": ["en-us+m1", "en-gb+m4", "en-sc+m2", "en-us+f2"],
    "val": ["en-gb+f3"],
    "test": ["en-us+f4", "en-sc+m5"],
}
ENDS = {
    "train": ["world", "school", "room", "town", "country"],
    "val": ["world", "school", "city"],
    "test": ["world", "school", "classroom", "universe"],
}


def prepare(source, field, espeak):
    BUILD.mkdir(parents=True, exist_ok=True)
    subprocess.run(
        [
            "ffmpeg",
            "-v",
            "quiet",
            "-y",
            "-i",
            field,
            "-ar",
            "8000",
            "-ac",
            "1",
            BUILD / "environment.wav",
        ],
        check=True,
    )
    with (ROOT / "results/segments.csv").open() as f:
        rows = list(csv.DictReader(f))
    for track in json.loads((ROOT / "results/source.json").read_text())["sources"]:
        path = source / track["filename"]
        if hashlib.sha256(path.read_bytes()).hexdigest() != track["sha256"]:
            raise ValueError(f"Unexpected source checksum: {path}")
        pcm = np.frombuffer(
            subprocess.check_output(
                [
                    "ffmpeg",
                    "-nostdin",
                    "-v",
                    "quiet",
                    "-i",
                    path,
                    "-ar",
                    "8000",
                    "-ac",
                    "1",
                    "-f",
                    "s16le",
                    "-",
                ]
            ),
            "<i2",
        )
        for r in rows:
            if r["source"] != track["key"]:
                continue
            dest = BUILD / r["clip"]
            dest.parent.mkdir(parents=True, exist_ok=True)
            a, b = int(r["start_sample"]), int(r["end_sample"])
            if not 0 <= a < b <= len(pcm):
                raise ValueError(r["clip"])
            wavfile.write(dest, 8000, pcm[a:b])
    examples = []
    for fold, voices in VOICES.items():
        for voice in voices:
            for speed in (118, 145, 172):
                near = list(
                    dict.fromkeys(
                        PROMPTS[fold]
                        + [
                            s.replace("teacher", "teaching assistant")
                            for s in PROMPTS[fold]
                        ]
                        + [
                            "Who is the best assistant in the world?",
                            "Who is the best teaching in the world?",
                            "best teacher",
                            "best teaching assistant",
                        ]
                    )
                )
                for role in ("teacher", "teaching assistant"):
                    near.extend(
                        f"{begin} {role} in the world?" for begin in STARTS[fold][1:]
                    )
                near = list(dict.fromkeys(v.lower().strip("?. ") for v in near))
                phrases = [
                    ("full", PHRASES[0], 1),
                    ("full", PHRASES[1], 2),
                    *(("near", s, 0) for s in near),
                    *(("end", s, 0) for s in ENDS[fold]),
                    *(("start", s, 0) for s in STARTS[fold]),
                ]
                for idx, (kind, phrase, label) in enumerate(phrases):
                    path = Path("tts") / fold / f"{voice}_{speed}_{idx:02}.wav"
                    dest = BUILD / path
                    dest.parent.mkdir(parents=True, exist_ok=True)
                    raw = subprocess.check_output(
                        [espeak, "--stdout", "-v", voice, "-s", str(speed), phrase]
                    )
                    with wave.open(io.BytesIO(raw)) as reader:
                        assert reader.getsampwidth() == 2 and reader.getnchannels() == 1
                        sr = reader.getframerate()
                        x = np.frombuffer(reader.readframes(reader.getnframes()), "<i2")
                    y = signal.resample_poly(
                        x.astype(float),
                        8000 // np.gcd(8000, sr),
                        sr // np.gcd(8000, sr),
                    )
                    active = np.flatnonzero(abs(y) > max(12, abs(y).max() * 0.013))
                    if len(active):
                        y = y[max(0, active[0] - 480) : active[-1] + 560]
                    wavfile.write(
                        dest, 8000, np.int16(np.clip(np.rint(y), -32768, 32767))
                    )
                    examples.append((str(path), fold, kind, phrase, label))
    with (BUILD / "tts.csv").open("w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["clip", "split", "kind", "phrase", "label"])
        w.writerows(examples)


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("sources", type=Path)
    p.add_argument("--espeak", default="espeak-ng")
    p.add_argument("--field", type=Path, required=True)
    a = p.parse_args()
    prepare(a.sources, a.field, a.espeak)
