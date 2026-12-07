"""Train, calibrate and evaluate using the MCU feature extractor and exported C model."""

import argparse
import ctypes as C
import csv
import json
import subprocess
from pathlib import Path
import numpy as np
from scipy import signal
from scipy.io import wavfile
import torch
from torch import nn

ROOT = Path(__file__).resolve().parents[1]
BUILD = ROOT / "build"
SEED = 1234
# G.711 encoder lookup. The same sign/exponent/mantissa mapping is used on Android.
values = np.arange(-32768, 32768, dtype=np.int32)
mag = np.minimum(np.abs(values), 32635) + 132
exp = np.floor(np.log2(mag)).astype(int) - 7
ULAW = (
    ~(np.where(values < 0, 128, 0) | (exp << 4) | ((mag >> (exp + 3)) & 15))
).astype(np.uint8)


def encode(x):
    return ULAW[np.clip(np.rint(x), -32768, 32767).astype(int) + 32768]


def load_native(full=False, tag=""):
    files = ["firmware/features.c", "tools/frontend.c"]
    if full:
        files.append("firmware/network.c")
    so = BUILD / (("network" if full else "features") + tag + ".so")
    subprocess.run(
        [
            "cc",
            "-O3",
            "-ffp-contract=off",
            "-std=c11",
            "-fPIC",
            "-shared",
            *files,
            "-o",
            so,
        ],
        cwd=ROOT,
        check=True,
    )
    lib = C.CDLL(str(so))
    lib.extract.argtypes = [C.c_void_p, C.c_uint, C.c_void_p]
    return lib


def augment(x, rng, bg):
    x = x.astype(float)
    speed = rng.uniform(0.79, 1.24)
    x = np.interp(np.arange(0, len(x), speed), np.arange(len(x)), x)
    # Mic colour, gain, occasional early reflection and uncorrelated background.
    x = signal.lfilter([1, rng.uniform(-0.53, 0.32)], [1], x)
    delay = int(rng.uniform(0.009, 0.075) * 8000)
    if len(x) > delay:
        x[delay:] += rng.uniform(0, 0.32) * x[:-delay].copy()
    x *= 10 ** rng.uniform(-0.62, 0.32)
    x = np.pad(x, (rng.integers(0, 1350), rng.integers(0, 1350)))[:16000]
    noise = np.resize(
        np.roll(bg[rng.integers(len(bg))], rng.integers(0, 600)), len(x)
    ).astype(float)
    noise = noise / (np.std(noise) + 1) + rng.normal(0, 0.4, len(x))
    x += noise * np.sqrt(np.mean(x * x) + 1) * 10 ** (-rng.uniform(10, 34) / 20)
    return x


def feature(lib, x):
    wire = encode(x)
    out = np.zeros(800, np.int8)
    valid = lib.extract(wire.ctypes.data, len(wire), out.ctypes.data)
    return out, bool(valid)


def read(path):
    sr, x = wavfile.read(path)
    assert sr == 8000 and x.ndim == 1
    return x


def dataset(lib, fsdd, mini):
    rng = np.random.default_rng(SEED)
    rows = list(csv.DictReader((ROOT / "results/segments.csv").open()))
    data = {f: [] for f in ("train", "val", "test", "hard_negative")}
    bg = [read(BUILD / r["clip"])[:640] for r in rows if r["split"] == "train"]

    def add(fold, name, y, x):
        a, ok = feature(lib, x)
        data[fold].append((name, y, a, ok))

    for r in rows:
        fold = r["split"]
        if fold == "review":
            continue
        x = read(BUILD / r["clip"])
        y = int(r["label"])
        add(fold, r["clip"], y, x)
        if fold == "hard_negative":
            for j in range(240):
                add(
                    "train",
                    "confirmed_noise/" + r["clip"] + "#" + str(j),
                    0,
                    augment(x, rng, bg) if j else x,
                )
        if fold == "train":
            for j in range(65):
                add(fold, r["clip"] + "#" + str(j), y, augment(x, rng, bg))
    # Construct additional "turn + left/right" utterances from real acoustic tokens.
    # All prefixes and background samples come exclusively from training clips.
    prefixes = []
    for r in rows:
        if r["split"] != "train" or int(r["label"]) not in (2, 3):
            continue
        wav = read(BUILD / r["clip"]).astype(float)
        from scipy.ndimage import gaussian_filter1d

        energy = gaussian_filter1d(
            np.mean(wav[: len(wav) // 80 * 80].reshape(-1, 80) ** 2, axis=1), 2
        )
        active = np.flatnonzero(energy > np.max(energy) * 0.065)
        if len(active) < 12:
            continue
        a, b = active[0], active[-1]
        lo = a + int((b - a) * 0.30)
        hi = a + int((b - a) * 0.70)
        cut = (lo + np.argmin(energy[lo:hi])) * 80
        prefixes.append(wav[max(0, a - 6) * 80 : cut])
    for word, y in [
        ("left", 2),
        ("right", 3),
        ("stop", 5),
        ("up", 0),
        ("down", 0),
        ("yes", 0),
        ("no", 0),
        ("go", 0),
    ]:
        candidates = sorted((mini / word).glob("*.wav"))
        assert candidates, "Expected extracted mini_speech_commands"
        for idx in rng.choice(len(candidates), 420 if y else 130, replace=False):
            path = candidates[idx]
            sr, pcm = wavfile.read(path)
            assert sr == 16000
            wav = signal.resample_poly(pcm.astype(float), 1, 2)
            env = np.convolve(np.abs(wav), np.ones(160) / 160, mode="same")
            voiced = np.flatnonzero(env > max(10, np.max(env) * 0.055))
            if len(voiced) < 80:
                continue
            wav = wav[max(0, voiced[0] - 240) : voiced[-1] + 400]
            if y in (2, 3):
                prefix = prefixes[rng.integers(len(prefixes))]
                wav *= np.std(prefix) / (np.std(wav) + 1) * rng.uniform(0.65, 1.5)
                wav = np.concatenate([prefix, np.zeros(rng.integers(0, 800)), wav])
            add("train", "mini/" + word + "/" + path.name, y, augment(wav, rng, bg))
    files = sorted((fsdd / "recordings").glob("*.wav"))
    assert len(files) == 3000, "Expected FSDD v1.0.10, 3000 recordings"
    for p in files:
        speaker = p.stem.split("_")[1]
        fold = {"theo": "val", "lucas": "test"}.get(speaker, "train")
        x = read(p)
        add(fold, p.name, 0, x)
        if fold == "train":
            add(fold, p.name + "#aug", 0, augment(x, rng, bg))
    for fold, n in [("train", 300), ("val", 64), ("test", 64)]:
        for i in range(n):
            t = np.arange(int(rng.uniform(0.3, 1.3) * 8000)) / 8000
            x = rng.normal(0, rng.uniform(5, 1500), len(t))
            if i % 3:
                x += rng.uniform(0, 4500) * np.sin(
                    2 * np.pi * rng.uniform(100, 3000) * t
                )
            if i == 0:
                x[:] = 0
            add(fold, "synthetic_" + str(i), 0, x)
    return data


class TemporalNet(nn.Module):
    def __init__(self):
        super().__init__()
        self.conv = nn.Conv1d(20, 32, 3, padding=1)
        self.depth = nn.Conv1d(32, 32, 5, padding=2, groups=32)
        self.point = nn.Conv1d(32, 48, 1)
        self.output = nn.Linear(48 * 4, 5)
        self.direction = nn.Sequential(
            nn.Linear(320, 64), nn.Hardtanh(0, 4), nn.Dropout(0.18), nn.Linear(64, 2)
        )
        self.drop = nn.Dropout(0.17)

    def forward(self, x):
        suffix = x[:, 480:]
        x = x[:, :480].reshape(-1, 24, 20).transpose(1, 2)
        a = self.conv(x).clamp(0, 4)
        b = self.depth(a).clamp(0, 4)
        c = self.point(b).clamp(0, 4)
        x = nn.functional.avg_pool1d(c, 6).transpose(1, 2).reshape(-1, 192)
        coarse = self.output(self.drop(x))
        direction = self.direction(suffix)
        return coarse, direction


def fit(data, epochs=None):
    torch.manual_seed(SEED)
    torch.set_num_threads(2)
    net = TemporalNet()
    optim = torch.optim.AdamW(net.parameters(), lr=0.0016)

    def tensors(items):
        return torch.tensor(np.stack([w[2] for w in items])).float() / 32, torch.tensor(
            [w[1] for w in items]
        )

    x, y = tensors([w for w in data["train"] if w[3]])
    vx, vy = tensors([w for w in data["val"] if w[3]])
    coarse_map = torch.tensor([0, 1, 2, 2, 3, 4])
    weights = 1 / torch.bincount(y).float()
    sampling = weights[y] * torch.tensor(
        [
            0.48
            if w[0].startswith("mini/")
            else 5.0
            if w[0].startswith("confirmed_noise/")
            else 1.0
            for w in data["train"]
            if w[3]
        ]
    )
    best = -100
    for epoch in range(epochs or 73):
        net.train()
        for pos in torch.multinomial(sampling, 4608, replacement=True).split(96):
            optim.zero_grad()
            coarse, direction = net(x[pos])
            targets = y[pos]
            mask = (targets == 2) | (targets == 3)
            loss = nn.functional.cross_entropy(
                coarse, coarse_map[targets], label_smoothing=0.035
            )
            loss += nn.functional.cross_entropy(
                direction[mask], targets[mask] - 2, label_smoothing=0.035
            )
            loss.backward()
            optim.step()
        if epoch == 52:
            for g in optim.param_groups:
                g["lr"] *= 0.3
        if epochs is not None:
            continue
        net.eval()
        with torch.no_grad():
            coarse, direction = net(vx)
            mask = (vy == 2) | (vy == 3)
            score = (
                -nn.functional.cross_entropy(
                    coarse[vy > 0], coarse_map[vy[vy > 0]]
                ).item()
                - 0.32
                * nn.functional.cross_entropy(coarse[vy == 0], vy[vy == 0]).item()
            )
            score -= nn.functional.cross_entropy(direction[mask], vy[mask] - 2).item()
        if score > best:
            best = score
            best_epoch = epoch + 1
            state = {k: v.clone() for k, v in net.state_dict().items()}
    if epochs is None:
        net.load_state_dict(state)
    return net, epochs or best_epoch


def export(net, threshold):
    output = [
        "/* Generated by tools/train.py. Row-major int8 weights, int32 biases. */\n"
    ]

    def arr(name, ctype, x):
        a = x.reshape(-1)
        output.append(f"static const {ctype} {name}[{len(a)}] = {{\n")
        for i in range(0, len(a), 24):
            output.append("    " + ", ".join(map(str, a[i : i + 24])) + ",\n")
        output.append("};\n")

    for i, l in enumerate(
        [net.conv, net.depth, net.point, net.output, net.direction[0], net.direction[3]]
    ):
        w = l.weight.detach().numpy()
        b = l.bias.detach().numpy()
        sw = np.max(np.abs(w)) / 127
        si = 1 / 32 if i in (0, 4) else 4 / 127
        if i == 0:
            w = w.transpose(0, 2, 1)
        arr("w" + str(i), "int8_t", np.clip(np.rint(w / sw), -127, 127).astype(np.int8))
        arr("b" + str(i), "int32_t", np.rint(b / (sw * si)).astype(np.int32))
        output.append(
            f"static const float s{i} = {float(sw * si / (4 / 127 if i in (0, 1, 2, 4) else 1)):.10e}f;\n"
        )
    output.append(f"static const float reject_margin = {threshold:.6f}f;\n")
    (ROOT / "firmware/weights.inc").write_text("".join(output))


def classify(lib, items):
    rows = []
    for name, y, f, ok in items:
        m = C.c_float()
        label = lib.voice_predict(C.c_void_p(f.ctypes.data), C.byref(m)) if ok else 0
        rows.append((name, y, label, float(m.value)))
    return rows


def summarize(rows, thr):
    conf = np.zeros((6, 6), int)
    for _, y, k, m in rows:
        conf[y, k if m >= thr else 0] += 1
    return {
        "confusion": conf.tolist(),
        "correct_commands": int(np.trace(conf[1:, 1:])),
        "commands": int(conf[1:].sum()),
        "false_accepts": int(conf[0, 1:].sum()),
        "negatives": int(conf[0].sum()),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("fsdd", type=Path)
    parser.add_argument("mini", type=Path)
    args = parser.parse_args()
    data = dataset(load_native(), args.fsdd, args.mini)
    net, epochs = fit(data)
    export(net, 0)
    lib = load_native(True)
    val = classify(lib, data["val"])

    # Select solely on validation data, prioritizing five-class recall with a cost for false accepts.
    def utility(t):
        s = summarize(val, t)
        return (
            s["correct_commands"] / s["commands"]
            - 3 * s["false_accepts"] / s["negatives"]
        )

    thr = float(max(np.arange(0.5, 4.01, 0.125), key=utility))
    # Refit with validation commands after fixing stopping epoch and threshold.
    rng = np.random.default_rng(SEED + 1)
    with (ROOT / "results/segments.csv").open() as f:
        rows = list(csv.DictReader(f))
    bg = [read(BUILD / r["clip"])[:640] for r in rows if r["split"] in ("train", "val")]
    for r in rows:
        if r["split"] != "val":
            continue
        x = read(BUILD / r["clip"])
        y = int(r["label"])
        for j in range(66):
            a, ok = feature(lib, augment(x, rng, bg) if j else x)
            data["train"].append((r["clip"] + "#refit" + str(j), y, a, ok))
    final, _ = fit(data, epochs)
    export(final, thr)
    released = load_native(True, "-refit")
    test = classify(released, data["test"])
    checks = classify(released, data["hard_negative"])
    with (ROOT / "results/predictions.csv").open("w") as f:
        w = csv.writer(f, lineterminator="\n")
        w.writerow(["split", "example", "truth", "prediction", "top_two_logit_margin"])
        for fold, rows in [
            ("val", val),
            ("test", test),
            ("confirmed_noise_regression", checks),
        ]:
            for name, y, k, m in rows:
                w.writerow([fold, name, y, k if m >= thr else 0, round(m, 5)])
    report = {
        "seed": SEED,
        "refit_epochs": epochs,
        "threshold": thr,
        "validation": summarize(val, thr),
        "test": summarize(test, thr),
        "confirmed_noise_regression": summarize(checks, thr),
    }
    (ROOT / "results/evaluation.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report), flush=True)


if __name__ == "__main__":
    main()
