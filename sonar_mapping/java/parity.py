"""Paired comparison against the original Python implementation and metrics.

No generated trajectory is supplied to the mapping algorithms as ground truth.
A shared surveyed endpoint is the only external constraint (F/G).
"""
import argparse
import csv
import math
import pathlib
import subprocess
import numpy as np
from replay import ROOT, compile_java, java_run
from mapping import run, wrap, OCC, FREE
from experiment import SCENES, simulate, truth_grid, metrics


def compare(py, j, truth, wall, region, mode):
    delta = py["track"] - j["track"]
    p = np.abs(py["prob"] - j["prob"])
    xy = float(np.max(np.linalg.norm(delta[:, :2], axis=1)))
    yaw = float(np.degrees(np.max(np.abs(wrap(delta[:, 2])))))
    def labels(r):
        return np.where(r["prob"] >= OCC, 100, np.where(r["prob"] <= FREE, 0, -1))
    classes = float(np.mean(labels(py) != labels(j)))
    seen = float(np.mean(py["seen"] != j["seen"]))
    pm, jm = metrics(py, truth, wall, region), metrics(j, truth, wall, region)
    differences = {k: abs(pm[k] - jm[k]) for k in pm}
    # A-E share the model and numerical decision gates. F/G share the objective,
    # but use different numerical solvers; hard grid boundaries can change cells.
    closure = mode in "FG" and py["closed"] and j["closed"]
    if closure:
        ok = (xy <= .005 and yaw <= .2 and p.mean() <= .005
              and classes <= .005 and seen <= .005
              and differences["f1"] <= .01 and differences["precision"] <= .01
              and differences["recall"] <= .01 and differences["known"] <= .005
              and differences["xy_rmse_m"] <= .005 and differences["yaw_rmse_deg"] <= .2
              and differences["ghost"] <= 30 and differences["false_free"] <= 30)
    else:
        ok = (xy <= 1e-7 and yaw <= 1e-5 and p.max() <= 1e-7
              and classes == 0 and seen == 0)
    ok = bool(ok and py["matches"] == j["matches"] and py["closed"] == j["closed"])
    return {"passed": ok, "xy_max_m": xy, "yaw_max_deg": yaw,
            "prob_mean_abs": float(p.mean()), "prob_max_abs": float(p.max()),
            "class_disagreement": classes, "seen_disagreement": seen,
            **{f"python_{k}": v for k, v in pm.items()},
            **{f"java_{k}": v for k, v in jm.items()},
            **{f"delta_{k}": v for k, v in differences.items()}}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--scene", choices=[s[0] for s in SCENES])
    parser.add_argument("--seeds", type=int, default=1)
    parser.add_argument("--first-seed", type=int, default=100)
    parser.add_argument("--profile", choices=["normal", "stress", "both"], default="both")
    parser.add_argument("--modes", default="ABCDEFG")
    parser.add_argument("--classes", type=pathlib.Path, default=ROOT / "build")
    parser.add_argument("--out", type=pathlib.Path, default=pathlib.Path("java_parity.csv"))
    args = parser.parse_args()
    if args.seeds < 1 or not args.modes or any(m not in "ABCDEFG" for m in args.modes):
        parser.error("positive seed count and modes A-G required")
    classes = compile_java(args.classes)
    subprocess.run(["java", "-cp", str(classes), "org.embeddedcars.sonarmapping.MappingTest"], check=True)
    rows, skipped = [], []
    for scene in SCENES:
        if args.scene and scene[0] != args.scene:
            continue
        for stress in (False, True):
            if args.profile != "both" and stress != (args.profile == "stress"):
                continue
            for seed in range(args.first_seed, args.first_seed + args.seeds):
                try:
                    frames, truth, start = simulate(scene, seed, stress)
                except ValueError as exc:
                    skipped.append(str(exc))
                    continue
                rng = np.random.default_rng(seed + 10000)
                anchor = truth[-1] + rng.normal(0, [.012, .012, math.radians(1.)])
                anchor[2] = wrap(anchor[2])
                origin = (scene[1][0] / 2 - 4, scene[1][1] / 2 - 4)
                wall, region = truth_grid(scene, origin, (160, 160))
                for mode in args.modes:
                    py = run(frames, mode, start, anchor, origin)
                    j = java_run(frames, mode, start, anchor, origin, classes)
                    row = compare(py, j, truth, wall, region, mode)
                    rows.append({"scene": scene[0], "stress": int(stress), "seed": seed,
                                 "mode": mode, **row})
                    print(scene[0], int(stress), seed, mode,
                          "PASS" if row["passed"] else "FAIL",
                          f"xy={row['xy_max_m']:.6g}m yaw={row['yaw_max_deg']:.6g}deg "
                          f"mean_dp={row['prob_mean_abs']:.6g} class_delta={row['class_disagreement']:.6g}",
                          flush=True)
    if not rows:
        raise RuntimeError("No valid paired experiments")
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    failed = sum(not r["passed"] for r in rows)
    print(f"{len(rows)} pairs; {failed} failed; {len(skipped)} skipped trajectories")
    for exc in skipped:
        print("SKIPPED", exc)
    raise SystemExit(int(failed > 0))


if __name__ == "__main__":
    main()
