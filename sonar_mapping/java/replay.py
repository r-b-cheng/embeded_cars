"""Offline adapter for the dependency-free Java mapping engine.

JSON uses the original experiment/field_replay schema (angles in radians).
TSV uses the unchanged Python field collector; Java receives identical keyframes.
"""
import argparse
import json
import math
import pathlib
import subprocess
import sys
import numpy as np

ROOT = pathlib.Path(__file__).resolve().parent
sys.path.insert(0, str(ROOT.parent))
from mapping import OCC, FREE


def compile_java(classes):
    classes = pathlib.Path(classes).resolve()
    classes.mkdir(parents=True, exist_ok=True)
    subprocess.run(["javac", "-source", "8", "-target", "8", "-d", str(classes),
                    str(ROOT / "Mapping.java"), str(ROOT / "MappingTest.java")], check=True)
    return classes


def java_run(frames, mode, start, anchor, origin, classes):
    """Use exactly the same filtered motion/scan triples as mapping.run."""
    header = [*start, *origin, int(anchor is not None)]
    if anchor is not None:
        header.extend(anchor)
    lines = [" ".join(map(str, header))]
    for frame in frames:
        lines.append(f"{len(frame['motion'])} {len(frame['scan'])}")
        lines.extend(" ".join(map(str, u)) for u in frame["motion"])
        lines.extend(f"{b} {'NaN' if d is None else d} {q}" for b, d, q in frame["scan"])
    result = subprocess.run(
        ["java", "-cp", str(pathlib.Path(classes).resolve()),
         "org.embeddedcars.sonarmapping.Mapping", mode],
        input="\n".join(lines) + "\n", text=True, capture_output=True,
        check=True, timeout=180)
    header, *body = result.stdout.splitlines()
    n, matches, closed = map(int, header.split())
    if n != len(frames) or len(body) != n + 160 * 160:
        raise ValueError("Invalid Java output dimensions")
    track = np.loadtxt(body[:n], ndmin=2)
    grid = np.loadtxt(body[n:], ndmin=2)
    if track.shape != (n, 3) or grid.shape != (160 * 160, 2):
        raise ValueError("Invalid Java result shape")
    if not np.isfinite(track).all() or not np.isfinite(grid).all():
        raise ValueError("Non-finite Java output")
    return {"track": track, "prob": grid[:, 0].reshape(160, 160),
            "seen": grid[:, 1].reshape(160, 160).astype(bool),
            "matches": matches, "closed": bool(closed), "origin": np.asarray(origin)}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("input", type=pathlib.Path)
    parser.add_argument("--mode", choices=list("ABCDEFG"), default="C")
    parser.add_argument("--anchor", nargs=3, type=float, metavar=("X_M", "Y_M", "YAW_DEG"))
    parser.add_argument("--out", type=pathlib.Path, default=pathlib.Path("java_replay_result"))
    parser.add_argument("--classes", type=pathlib.Path, default=ROOT / "build")
    args = parser.parse_args()
    if args.input.suffix.lower() == ".tsv":
        if args.mode in "AB":
            parser.error("TSV contains MCU-fused odometry; use modes C-G")
        from field_replay import parse_tsv, collect
        frames, start = collect(parse_tsv(args.input))
        anchor = None
        origin = [start[0] - 4, start[1] - 4]
    else:
        data = json.loads(args.input.read_text(encoding="utf-8-sig"))
        frames, start = data["frames"], data["start"]
        anchor = data.get("anchor")
        origin = data.get("origin", [-4., -4.])
    if args.anchor is not None:
        anchor = [*args.anchor[:2], math.radians(args.anchor[2])]
    if args.mode in "FG" and anchor is None:
        parser.error("F/G require independently surveyed endpoint for offline closure")
    r = java_run(frames, args.mode, start, anchor, origin, compile_java(args.classes))
    args.out.mkdir(parents=True, exist_ok=True)
    np.savez_compressed(args.out / "map.npz", **r)
    cells = np.full(r["prob"].shape, -1, dtype=int)
    cells[r["prob"] >= OCC] = 100
    cells[r["prob"] <= FREE] = 0
    np.savetxt(args.out / "occupancy.csv", cells, fmt="%d", delimiter=",")
    (args.out / "replay.json").write_text(json.dumps({
        "frames": frames, "start": list(start), "anchor": None if anchor is None else list(anchor),
        "origin": list(origin)}, allow_nan=False))
    print(f"{len(frames)} keyframes; map matches={r['matches']}; loop={r['closed']}; saved {args.out}")


if __name__ == "__main__":
    main()
