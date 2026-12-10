"""Plot two held-out repeats, using a common physical amplitude scale."""
import argparse
import csv
import hashlib
import subprocess
import wave
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
from matplotlib.ticker import MultipleLocator
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
RATE, WINDOW, HOP = 8000, 256, 128
CLIPS = {"go straight.mp3": "go_straight_04", "reversing.mp3": "reversing_10"}


def read_clips(sources):
    hashes = dict(line.split("  ")[::-1] for line in
                  (ROOT / "results/sources.sha256").read_text().splitlines())
    with (ROOT / "results/segments.csv").open() as f:
        rows = list(csv.DictReader(f))
    for name, stem in CLIPS.items():
        row = next(r for r in rows if r["source"] == name and r["split"] == "test"
                   and Path(r["clip"]).stem == stem)
        source = sources / name
        if hashlib.sha256(source.read_bytes()).hexdigest() != hashes[name]:
            raise ValueError(f"Unexpected source digest for {name}")
        start, end = int(row["start_sample"]), int(row["end_sample"])
        raw = subprocess.check_output(["ffmpeg", "-v", "error", "-xerror", "-i", source,
                                      "-t", str(end / RATE),
                                      "-ac", "1", "-ar", str(RATE), "-f", "s16le", "-"])
        pcm = np.frombuffer(raw, dtype="<i2")[start:end]
        if len(pcm) != end - start:
            raise ValueError(f"Incomplete crop for {name}")
        yield row, pcm


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sources", type=Path)
    parser.add_argument("--out", type=Path, default=ROOT / "results/phonetics")
    parser.add_argument("--annotations", type=Path)
    parser.add_argument("--write-clips", action="store_true",
                        help="Also save the two 8 kHz PCM WAV crops for board replay.")
    args = parser.parse_args()
    args.out.mkdir(exist_ok=True, parents=True)
    regions = []
    if args.annotations:
        with args.annotations.open() as f:
            regions = list(csv.DictReader(f))
    clips = list(read_clips(args.sources))
    xmax = max(len(pcm) for _, pcm in clips) / RATE
    for row, pcm in clips:
        if args.write_clips:
            clip = ROOT / "build" / row["clip"]
            clip.parent.mkdir(parents=True, exist_ok=True)
            with wave.open(str(clip), "wb") as f:
                f.setparams((1, 2, RATE, len(pcm), "NONE", "not compressed"))
                f.writeframes(pcm.tobytes())
        frames = np.lib.stride_tricks.sliding_window_view(pcm / 32768., WINDOW)[::HOP]
        win = np.hanning(WINDOW)
        amp = np.abs(np.fft.rfft(frames * win)) / win.sum()
        amp[:, 1:-1] *= 2
        db = 20 * np.log10(np.maximum(amp, 1e-10))
        times = (np.arange(len(frames)) * HOP + (WINDOW - 1) / 2) / RATE
        freq = np.fft.rfftfreq(WINDOW, 1 / RATE)
        fig, ax = plt.subplots(figsize=(9.2, 4.4), layout="constrained")
        heat = ax.pcolormesh(times, freq, db.T, shading="nearest", cmap="magma",
                             vmin=-80, vmax=0, rasterized=True)
        fig.colorbar(heat, ax=ax, label="Amplitude (dBFS)")
        for r in regions:
            if r["clip"] != row["clip"]:
                continue
            a, b = float(r["start_s"]), float(r["end_s"])
            low, high = int(r["low_hz"]), int(r["high_hz"])
            ax.add_patch(Rectangle((a, low), b-a, high-low, fill=False,
                                   edgecolor="#72f3f1", linewidth=1.8))
            ax.annotate(r["id"] + "  " + r["phoneme"], (a, high),
                        xytext=(2, 2), textcoords="offset points", color="white",
                        fontsize=10, bbox=dict(facecolor="#14202b", alpha=.9, pad=2, edgecolor="none"))
        ax.set(xlim=(0, xmax), ylim=(0, 4000), xlabel="Time from clip start (s)",
               ylabel="Frequency (Hz)", facecolor="#e4e6e8")
        ax.xaxis.set_major_locator(MultipleLocator(.1))
        ax.set_title(f'{Path(row["source"]).stem}   |   {Path(row["clip"]).stem}   ·   held out',
                     loc="left", fontweight="bold")
        fig.savefig(args.out / (Path(row["clip"]).stem + ".png"), dpi=160)
        plt.close(fig)


if __name__ == "__main__":
    main()
