"""Train a veto for the five-command v2 model using the field recording."""

import argparse
import csv
import hashlib
import json
import re
from pathlib import Path

import numpy as np
import torch
from torch import nn

import environment_audio as env
import train as base

ROOT = base.ROOT
BUILD = base.BUILD


def pool(features):
    # Sum pairs of neighbouring whole-phrase frames. Each input is in [-96,96].
    return (
        np.asarray(features, dtype=np.int8)
        .reshape(-1, 800)[:, :480]
        .reshape(-1, 12, 2, 20)
        .sum(axis=2, dtype=np.int16)
        .reshape(-1, 240)
        .astype(np.int8)
    )


def mix(x, background, offset, snr):
    noise = background.astype(float)
    noise = np.resize(np.roll(noise, offset), len(x))
    noise -= noise.mean()
    return x + noise * (
        np.sqrt(np.mean(x.astype(float) ** 2)) / (np.sqrt(np.mean(noise**2)) + 1)
    ) * 10 ** (-snr / 20)


def base_labels(lib, items, thresholds):
    return np.array(
        [
            base.accepted(k, m, g, thresholds)
            for _, _, k, m, g in base.classify(lib, items)
        ]
    )


def make_data(lib, objects, pcm, thresholds):
    rng = np.random.default_rng(8803)
    scenes = {k: [] for k in ("train", "val", "test", "boundary")}
    refs = []
    for start, end, fold, reference in env.windows(len(pcm)):
        f, ok = base.feature(lib, pcm[start:end])
        name = f"environment/{start}-{end}"
        scenes[fold].append((name, 0, f, ok))
        refs.append((name, start, end, fold, reference))
    training = list(objects["train"]) + scenes["train"]
    with (ROOT / "results/segments.csv").open() as f:
        manifest = list(csv.DictReader(f))
    stress = []
    train_noise = [
        (s, e) for _, s, e, fold, _ in refs if fold == "train" and e - s == env.RATE
    ]
    val_noise = [
        (s, e) for _, s, e, fold, _ in refs if fold == "val" and e - s == env.RATE
    ]
    if not train_noise or not val_noise:
        raise ValueError(
            "Recording needs both training and validation audio to fit the verifier"
        )
    for r in manifest:
        fold = r["split"]
        if fold not in ("train", "val"):
            continue
        x = base.read(BUILD / r["clip"])
        noise = train_noise if fold == "train" else val_noise
        for i in range(24 if fold == "train" else 12):
            s, e = noise[rng.integers(len(noise))]
            snr = rng.uniform(6, 24)
            f, ok = base.feature(lib, mix(x, pcm[s:e], rng.integers(e - s), snr))
            (training if fold == "train" else stress).append(
                (r["clip"] + f"#field{i}", int(r["label"]), f, ok)
            )
    train_valid = [r for r in training if r[3]]
    labels = base_labels(lib, train_valid, thresholds)
    features = pool([r[2] for r in train_valid])
    y = np.array([r[1] for r in train_valid])
    # Equal total weight for each keyword and half for negatives. Emphasize
    # actual nuisance audio that passed the original classifier.
    weights = np.ones(len(y))
    weights[(y == 0) & (labels != 0)] *= 10
    for i, r in enumerate(train_valid):
        if r[0].startswith("environment/"):
            weights[i] *= 2
    for k in range(6):
        idx = y == k
        weights[idx] *= (0.5 if k == 0 else 0.1) / weights[idx].sum()
    valid = (
        objects["val"]
        + objects["other_words_val"]
        + scenes["val"]
        + objects["hard_negative"]
        + stress
    )
    valid_pred = base_labels(lib, valid, thresholds)
    active = [(i, r) for i, r in enumerate(valid) if valid_pred[i]]
    vx = pool([r[2] for _, r in active])
    positive = np.array([r[1] != 0 for _, r in active])
    clean = np.array([r[1] != 0 and "#field" not in r[0] for _, r in active])
    motion = np.array([valid_pred[i] != 5 and r[1] == 0 for i, r in active])
    return features, y, weights, vx, positive, clean, motion, scenes, refs


def quantize(net):
    w = net[0].weight.detach().numpy()
    qscale = float(np.max(np.abs(w)) / 127)
    a = np.rint(w / qscale).astype(np.int8)
    bias = np.rint(net[0].bias.detach().numpy() / (qscale / 64)).astype(np.int32)
    scale = np.float32(qscale / 64 * 127 / 4)
    v = net[2].weight.detach().numpy().ravel()
    last = np.rint(v / (np.max(np.abs(v)) / 127)).astype(np.int8)
    # The output bias cancels against the calibration threshold.
    return a, bias, scale, last


def scores(q, x):
    a, b, s, v = q
    h = np.clip(
        np.floor(
            (x.astype(np.int32) @ a.astype(np.int32).T + b).astype(np.float32) * s + 0.5
        ),
        0,
        127,
    ).astype(np.int32)
    return h @ v.astype(np.int32)


def choose_threshold(q, vx, positive, clean, motion):
    g = scores(q, vx)
    # Keep all accepted clean validation commands and at least 95% of accepted
    # command/noise mixtures. If distributions separate, place the cutoff
    # inside the measured gap rather than directly on a validation sample.
    ceiling = int(min(g[clean].min(), np.quantile(g[positive], 0.05, method="lower")))
    noise_max = int(g[~positive].max()) if np.any(~positive) else ceiling - 1
    threshold = (noise_max + 1 + ceiling) // 2 if noise_max < ceiling else ceiling
    allowed = g >= threshold
    rank = (
        -int(np.sum(allowed & motion)),
        -int(np.sum(allowed & ~positive)),
        int(np.sum(allowed & positive)),
        ceiling - noise_max,
    )
    return rank, int(threshold)


def fit(arrays):
    x, y, weights, vx, positive, clean, motion = arrays[:7]
    torch.set_num_threads(2)
    tx = torch.tensor(x, dtype=torch.float32) / 64
    ty = torch.tensor(y > 0, dtype=torch.float32)
    sample_weights = torch.tensor(weights, dtype=torch.float32)
    best = None
    for seed in (914, 915, 916):
        torch.manual_seed(seed)
        net = nn.Sequential(nn.Linear(240, 32), nn.Hardtanh(0, 4), nn.Linear(32, 1))
        optimizer = torch.optim.AdamW(net.parameters(), lr=0.0014)
        for epoch in range(1, 51):
            for idx in torch.multinomial(sample_weights, 3072, replacement=True).split(
                96
            ):
                optimizer.zero_grad()
                z = net(tx[idx]).squeeze(1)
                loss = nn.functional.binary_cross_entropy_with_logits(
                    z, 0.02 + 0.96 * ty[idx]
                )
                loss.backward()
                optimizer.step()
            if epoch == 32:
                for group in optimizer.param_groups:
                    group["lr"] *= 0.35
            if epoch < 10 or epoch % 5:
                continue
            q = quantize(net)
            rank, threshold = choose_threshold(q, vx, positive, clean, motion)
            if best is None or rank > best[0]:
                best = (rank, q, threshold, seed, epoch)
    return best[1:]


def export(q, threshold):
    a, b, s, v = q
    lines = ["/* Generated by tools/train_gate.py. */"]
    for name, ctype, arr in [
        ("gate_w", "int8_t", a),
        ("gate_b", "int32_t", b),
        ("gate_out", "int8_t", v),
    ]:
        flat = arr.ravel()
        lines.append(f"static const {ctype} {name}[{len(flat)}] = {{")
        for i in range(0, len(flat), 24):
            lines.append("    " + ", ".join(map(str, flat[i : i + 24])) + ",")
        lines.append("};")
    lines.append(f"static const float gate_scale = {s:.10e}f;")
    lines.append(f"static const int32_t gate_threshold = {threshold};")
    (ROOT / "firmware/gate_weights.inc").write_text("\n".join(lines) + "\n")


def main():
    p = argparse.ArgumentParser()
    p.add_argument("negative", type=Path)
    p.add_argument("fsdd", type=Path)
    p.add_argument("mini", type=Path)
    args = p.parse_args()
    digest, n = env.prepare(args.negative, BUILD)
    pcm = env.read_audio(BUILD)
    source = (ROOT / "firmware/weights.inc").read_text()
    thresholds = tuple(
        float(np.float32(re.search(rf" {name} = (.+?)f;", source)[1]))
        for name in ("reject_margin", "motion_known_margin", "stop_known_margin")
    )
    lib = base.load_native(True, "-gate-training")
    obj = base.dataset(lib, args.fsdd, args.mini)
    arrays = make_data(lib, obj, pcm, thresholds)
    q, thr, seed, epoch = fit(arrays)
    scenes, refs = arrays[-2:]
    export(q, thr)
    table = {}

    def compare(items):
        v2 = base_labels(lib, items, thresholds)
        g = scores(q, pool([r[2] for r in items]))
        return [
            (r[0], int(before), int(before) if score >= thr else 0, int(score))
            for r, before, score in zip(items, v2, g)
        ]

    for part in scenes:
        table.update({n: (v2, v3, g) for n, v2, v3, g in compare(scenes[part])})
    with (ROOT / "results/environment_windows.csv").open("w") as f:
        writer = csv.writer(f, lineterminator="\n")
        writer.writerow(
            [
                "start_sample",
                "end_sample",
                "split",
                "reference",
                "v2",
                "v3",
                "gate_score",
            ]
        )
        for name, a, b, fold, ref in refs:
            writer.writerow([a, b, fold, int(ref), *table[name]])
    sets = {}
    by_name = {}
    for name in ("val", "test", "hard_negative", "other_words_val", "other_words_test"):
        rows = compare(obj[name])
        conf = np.zeros((6, 6), int)
        for r, (key, before, after, _) in zip(obj[name], rows):
            conf[r[1], after] += 1
            by_name[(name, key)] = after
        sets[name] = conf.tolist()
    # A held-out command and a held-out field interval are both unseen during fit.
    # Reuse the same interval and offset at both SNRs, so the comparison is paired.
    rng = np.random.default_rng(714)
    noise = [
        (a, b)
        for _, a, b, fold, ref in refs
        if fold == "test" and ref and b - a == env.RATE
    ]
    if not noise:
        raise ValueError("Recording has no complete held-out second")
    with (ROOT / "results/segments.csv").open() as f:
        commands = [r for r in csv.DictReader(f) if r["split"] == "test"]
    with (ROOT / "results/mixed_command_test.csv").open("w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(
            [
                "clip",
                "truth",
                "background_start_sample",
                "background_end_sample",
                "background_roll",
                "snr_db",
                "v2",
                "v3",
            ]
        )
        for r in commands:
            x = base.read(BUILD / r["clip"]).astype(float)
            a, b = noise[rng.integers(len(noise))]
            roll = int(rng.integers(b - a))
            for snr in (15, 8):
                feat, ok = base.feature(lib, mix(x, pcm[a:b], roll, snr))
                _, v2, v3, _ = compare([(r["clip"], int(r["label"]), feat, ok)])[0]
                w.writerow([r["clip"], r["label"], a, b, roll, snr, v2, v3])
    with (ROOT / "results/predictions.csv").open() as f:
        records = list(csv.DictReader(f))
    for r in records:
        key = (
            r["split"].replace("confirmed_noise_regression", "hard_negative"),
            r["example"],
        )
        r["v2_prediction"] = r.get("v2_prediction", r["prediction"])
        r["prediction"] = str(by_name[key])
    with (ROOT / "results/predictions.csv").open("w") as f:
        w = csv.DictWriter(f, fieldnames=list(records[0]), lineterminator="\n")
        w.writeheader()
        w.writerows(records)
    report = {
        "sha256": digest,
        "decoded_samples": n,
        "pcm_sha256": hashlib.sha256(pcm.tobytes()).hexdigest(),
        "sr": env.RATE,
        "seed": seed,
        "epochs": epoch,
        "integer_cutoff": thr,
        "base_weights_sha256": hashlib.sha256(
            (ROOT / "firmware/weights.inc").read_bytes()
        ).hexdigest(),
        "confusion": sets,
    }
    for fold in ("all", "train", "val", "test", "boundary"):
        for protocol in ("reference", "stress"):
            rs = [
                table[name]
                for name, _, _, part, ref in refs
                if (fold == "all" or fold == part) and (protocol == "stress" or ref)
            ]
            report[f"{fold}_{protocol}"] = {
                "n": len(rs),
                "v2": np.bincount([r[0] for r in rs], minlength=6).tolist(),
                "v3": np.bincount([r[1] for r in rs], minlength=6).tolist(),
            }
    with (ROOT / "results/environment_triggers.csv").open("w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["start_seconds", "end_seconds", "split", "v2", "v3"])
        names = ("UNKNOWN", "STRAIGHT", "LEFT90", "RIGHT90", "REVERSE", "STOP")
        for name, a, b, fold, ref in refs:
            before, after, _ = table[name]
            if ref and (before or after):
                w.writerow(
                    [a / env.RATE, b / env.RATE, fold, names[before], names[after]]
                )
    evaluation_file = ROOT / "results/evaluation.json"
    evaluation = json.loads(evaluation_file.read_text())
    for fold, field in [
        ("test", "test"),
        ("val", "validation"),
        ("hard_negative", "confirmed_noise_regression"),
        ("other_words_val", "other_words_validation"),
        ("other_words_test", "other_words_test"),
    ]:
        conf = np.array(sets[fold])
        evaluation[field] = {
            "confusion": conf.tolist(),
            "correct_commands": int(np.trace(conf[1:, 1:])),
            "commands": int(conf[1:].sum()),
            "false_accepts": int(conf[0, 1:].sum()),
            "negatives": int(conf[0].sum()),
        }
    evaluation["environment_gate"] = {
        "seed": seed,
        "epochs": epoch,
        "integer_cutoff": thr,
    }
    evaluation_file.write_text(json.dumps(evaluation, indent=2) + "\n")
    (ROOT / "results/field_evaluation.json").write_text(
        json.dumps(report, indent=2) + "\n"
    )
    print(
        {
            k: v
            for k, v in report.items()
            if k not in ("confusion", "sha256", "base_weights_sha256")
        },
        flush=True,
    )
    print(
        "command and unknown confusions:",
        sets["test"],
        sets["other_words_test"],
        flush=True,
    )


if __name__ == "__main__":
    main()
