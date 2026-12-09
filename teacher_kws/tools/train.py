"""Fit one three-output network for both fixed questions using time-separated recordings."""

import argparse
import csv
import ctypes as ct
import hashlib
import json
import struct
import subprocess
from collections import defaultdict
from pathlib import Path

import numpy as np
import torch
from torch import nn
from scipy.io import wavfile
from scipy import signal

ROOT = Path(__file__).resolve().parents[1]
# Same G.711 conversion as the public PCM16 input.
values = np.arange(-32768, 32768, dtype=np.int32)
mag = np.minimum(np.abs(values), 32635) + 132
exp = np.floor(np.log2(mag)).astype(int) - 7
ULAW = (
    ~(np.where(values < 0, 128, 0) | (exp << 4) | ((mag >> (exp + 3)) & 15))
).astype(np.uint8)


def encode(x):
    return ULAW[np.clip(np.rint(x), -32768, 32767).astype(int) + 32768]


REGIONS = ((0, 32, "train"), (34, 44, "val"), (46, 58, "test"))
SEED = 4916
RATE = 8000


def read_rows(path):
    with path.open() as f:
        return list(csv.DictReader(f))


def read_audio(path):
    sr, x = wavfile.read(path)
    assert sr == RATE and x.ndim == 1
    return x.astype(float)


def native(fitted):
    libpath = ROOT / "build" / ("model.so" if fitted else "descriptors.so")
    (ROOT / "build").mkdir(exist_ok=True)
    paths = ["frontend.c", "tools/bridge.c", "model.c" if fitted else "tools/stub.c"]
    subprocess.run(
        [
            "cc",
            "-O3",
            "-ffp-contract=off",
            "-std=c11",
            "-fPIC",
            "-shared",
            *paths,
            "-o",
            libpath,
        ],
        cwd=ROOT,
        check=True,
    )
    lib = ct.CDLL(str(libpath))
    lib.describe.argtypes = [ct.c_void_p, ct.c_uint, ct.c_void_p]
    lib.recognize.argtypes = [ct.c_void_p, ct.c_uint]
    if fitted:
        lib.teacher_logits.argtypes = [ct.c_void_p, ct.c_void_p]
        lib.teacher_logits.restype = None
    return lib


def vector(lib, x):
    u = encode(x)
    f = np.zeros(960, np.int8)
    ok = lib.describe(u.ctypes.data, len(u), f.ctypes.data)
    return f, bool(ok)


def backgrounds(path, fold):
    y = read_audio(path)
    out = []
    lo, hi = next((lo, hi) for lo, hi, f in REGIONS if f == fold)
    for start in range(0, len(y), RATE * 60):
        a = start + lo * RATE
        b = min(len(y), start + hi * RATE)
        if b - a >= RATE:
            out.append((a, y[a:b]))
    return out


def colored(x, rng, bg):
    # Perturb syllable timing independently while preserving event order.
    speed = rng.uniform(0.81, 1.26)
    knots = np.linspace(0, len(x) - 1, 7)
    durations = rng.uniform(0.65, 1.45, 6)
    out = np.r_[0, np.cumsum(durations)]
    out *= ((len(x) - 1) / speed) / out[-1]
    indexes = np.interp(np.arange(int(out[-1]) + 1), out, knots)
    y = np.interp(indexes, np.arange(len(x)), x)
    y = signal.lfilter([1.0, rng.uniform(-0.42, 0.35)], [1.0], y) * 10 ** rng.uniform(
        -0.55, 0.30
    )
    delay = int(rng.uniform(0.013, 0.075) * RATE)
    if len(y) > delay:
        y[delay:] += rng.uniform(0, 0.27) * y[:-delay].copy()
    y = np.pad(y, (rng.integers(80, 1400), rng.integers(80, 1600)))
    if len(y) > 40000:
        # Keep the whole sentence inside the transport budget.
        y = np.interp(np.linspace(0, len(y) - 1, 40000), np.arange(len(y)), y)
    _, source = bg[rng.integers(len(bg))]
    pos = int(rng.integers(max(1, len(source) - len(y) + 1)))
    n = np.resize(source[pos : pos + len(y)], len(y)).copy()
    n -= n.mean()
    gain = np.std(y) / (np.std(n) + 1) * 10 ** (-rng.uniform(9, 32) / 20)
    y = y + gain * n
    if rng.random() < 0.50:
        extra = min(int(rng.uniform(0.18, 0.72) * RATE), 40000 - len(y))
        if extra > 600:
            k = int(rng.integers(max(1, len(source) - extra + 1)))
            tail = np.resize(source[k : k + extra], extra).copy()
            tail -= tail.mean()
            tail *= np.std(x) / (np.std(tail) + 1) * rng.uniform(0.10, 0.47)
            tail *= np.hanning(extra) ** 0.55
            y = np.r_[y, tail] if rng.random() < 0.6 else np.r_[tail, y]
    return y


def crossfade(left, right):
    n = min(100, len(left), len(right))
    if n == 0:
        return np.r_[left, right]
    fade = np.linspace(0, 1, n)
    return np.r_[left[:-n], left[-n:] * (1 - fade) + right[:n] * fade, right[n:]]


def splice(x, at, token):
    other = token.copy()
    other *= np.percentile(np.abs(x), 94) / (np.percentile(np.abs(other), 94) + 1)
    return crossfade(x[:at], other)


def samples(fold, field, other_clips):
    rng = np.random.default_rng(SEED + ("train", "val", "test").index(fold))
    bg = backgrounds(field, fold)
    real = [r for r in read_rows(ROOT / "results/segments.csv") if r["split"] == fold]
    tts = [
        (r, read_audio(ROOT / "build" / r["clip"]))
        for r in read_rows(ROOT / "build/tts.csv")
        if r["split"] == fold
    ]
    words = [(r["phrase"], x) for r, x in tts if r["kind"] == "end"]
    beginnings = [(r["phrase"], x) for r, x in tts if r["kind"] == "start"]
    is_train = fold == "train"
    by_label = {y: [r for r in real if int(r["label"]) == y] for y in (1, 2)}
    for r in real:
        x = read_audio(ROOT / "build" / r["clip"])
        key = Path(r["clip"]).stem
        label = int(r["label"])
        role_start = int(r["role_start_ms"]) * 8
        pref = int(r["role_end_ms"]) * 8
        end = int(r["world_start_ms"]) * 8
        yield key, "natural_full", label, x
        if is_train or fold == "val":
            for j in range(65 if is_train else 10):
                yield key + f"_aug{j}", "natural_aug", label, colored(x, rng, bg)
        if not is_train:
            yield key + "_length_eq", "equal_duration", label, signal.resample(x, 27200)
            for snr in (15, 8):
                _, source = bg[rng.integers(len(bg))]
                start = rng.integers(len(source) - len(x))
                n = source[start : start + len(x)].copy()
                n -= n.mean()
                yield (
                    key + f"_snr{snr}",
                    f"mixed_{snr}dB",
                    label,
                    x + np.std(x) / (np.std(n) + 1) * 10 ** (-snr / 20) * n,
                )
        partials = {
            "prefix": x[:pref],
            "missing_world": x[:end],
            "suffix": x[int(0.35 * len(x)) :],
            "removed_role": np.r_[x[:role_start], x[pref:]],
            "reordered": np.r_[
                x[:role_start], x[pref:end], x[role_start:pref], x[end:]
            ],
        }
        for kind, part in partials.items():
            part = np.pad(part, (240, 640))
            yield key + "_" + kind, kind, 0, part
            if is_train:
                for j in range(10):
                    yield key + f"_{kind}_{j}", kind, 0, colored(part, rng, bg)
        for word in sorted({w for w, _ in words}):
            options = [v for w, v in words if w == word]
            for j in range(6 if is_train else 1):
                y = splice(x, end, options[rng.integers(len(options))])
                target = label if word == "world" else 0
                yield (
                    key + f"_ending_{word}_{j}",
                    "spliced_world" if target else "spliced_wrong_word",
                    target,
                    colored(y, rng, bg) if is_train else y,
                )
        # Counterexamples with the real noun and ending but a changed opening.
        for text in sorted({w for w, _ in beginnings}):
            options = [v for w, v in beginnings if w == text]
            for j in range(4 if is_train else 1):
                lead = options[rng.integers(len(options))].copy()
                lead *= np.std(x[:role_start]) / (np.std(lead) + 1)
                joined = crossfade(lead, x[role_start:])
                target = label if text == "who is the best" else 0
                kind = "correct_opening" if target else "wrong_opening"
                yield (
                    key + f"_opening_{text.replace(' ', '_')}_{j}",
                    kind,
                    target,
                    colored(joined, rng, bg) if is_train else joined,
                )
        # Swap aligned role spans across takes. Both classes can then occur with
        # either recording's surrounding phrase and microphone background.
        for donor_label in (1, 2):
            options = [o for o in by_label[donor_label] if o["clip"] != r["clip"]]
            for j in range(10 if is_train else 1):
                donor = options[rng.integers(len(options))]
                clip = read_audio(ROOT / "build" / donor["clip"])
                mid = clip[
                    int(donor["role_start_ms"]) * 8 : int(donor["role_end_ms"]) * 8
                ].copy()
                mid *= np.std(x[role_start:pref]) / (np.std(mid) + 1)

                y = crossfade(crossfade(x[:role_start], mid), x[pref:])
                yield (
                    key + f"_role_{donor_label}_{j}",
                    "role_swap",
                    donor_label,
                    colored(y, rng, bg) if is_train else y,
                )
    for r, x in tts:
        if r["kind"] in ("end", "start"):
            continue
        key = Path(r["clip"]).stem
        target = int(r["label"])
        for j in range((30 if target else 5) if is_train else 1):
            yield (
                key + f"_{j}",
                "tts_full" if target else "tts_near",
                target,
                colored(x, rng, bg) if is_train else x,
            )
    for a, source in bg:
        for sec in (2.25, 3.0, 4.0, 5.0):
            n = int(sec * RATE)
            for i in range(0, len(source) - n + 1, RATE // 2):
                yield f"field_{a + i}_{n}", "field", 0, source[i : i + n]
    # Non-target short commands with padded PTT endpoints. Their recorded split is respected.
    old = read_rows(other_clips / "segments.csv")
    for r in old:
        if r["split"] != fold:
            continue
        x = read_audio(other_clips / r["clip"])
        yield (
            "padded_" + Path(r["clip"]).stem,
            "padded_other",
            0,
            np.pad(x, (5000, 12000)),
        )


class PhraseNet(nn.Module):
    def __init__(self):
        super().__init__()
        self.conv = nn.Conv1d(20, 32, 3, padding=1)
        self.fc = nn.Linear(12 * 32, 48)
        self.out = nn.Linear(48, 3)

    def forward(self, x):
        h = self.conv(x.reshape(-1, 48, 20).transpose(1, 2)).clamp(0, 4)
        h = nn.functional.avg_pool1d(h, 4).transpose(1, 2).reshape(-1, 384)
        return self.out(self.fc(h).clamp(0, 4))


def quant(net):
    q = []
    for i, l in enumerate([net.conv, net.fc, net.out]):
        w = l.weight.detach().numpy()
        sw = float(np.max(abs(w))) / 127
        si = 1 / 32 if i == 0 else 4 / 127
        if i == 0:
            w = w.transpose(0, 2, 1)
        wi = np.rint(w / sw).clip(-127, 127).astype(np.int8)
        bi = np.rint(l.bias.detach().numpy() / (si * sw)).astype(np.int32)
        q.append((wi, bi, np.float32(si * sw * 127 / 4)))
    return q


def export(q, threshold, dest):
    lines = ["/* Fitted int8 fixed-phrase recognizer, in inference order. */"]
    data = bytearray()
    for i, (w, b, s) in enumerate(q):
        for name, v, fmt in [(f"tw{i}", w, "int8_t"), (f"tb{i}", b, "int32_t")]:
            v = v.ravel()
            data.extend(v.astype("<i4" if fmt == "int32_t" else "i1").tobytes())
            lines.append(f"static const {fmt} {name}[{len(v)}] = {{")
            for j in range(0, len(v), 24):
                lines.append("    " + ", ".join(map(str, v[j : j + 24])) + ",")
            lines.append("};")
        if i < 2:
            lines.append(f"static const float ts{i} = {s:.10e}f;")
            data.extend(struct.pack("<f", s))
    gap, c1, c2 = threshold
    lines.append(f"static const int32_t role_gap = {gap};")
    lines.append(f"static const int32_t known_min[2] = {{{c1},{c2}}};")
    data.extend(struct.pack("<iii", gap, c1, c2))
    dest.write_text("\n".join(lines) + "\n")
    return data


def tensor_data(lib, fold, field, other_clips):
    X = []
    meta = []
    for k, kind, y, x in samples(fold, field, other_clips):
        f, ok = vector(lib, x)
        X.append(f)
        meta.append((k, kind, y, len(x), ok))
    return np.stack(X), meta


def native_logits(lib, features):
    out = np.zeros((len(features), 3), np.int32)
    for f, dst in zip(features, out):
        lib.teacher_logits(f.ctypes.data, dst.ctypes.data)
    return out


def calibration(z, meta):
    y = np.array([r[2] for r in meta])
    kind = np.array([r[1] for r in meta])
    eligible = np.array([r[3] > 16000 and r[4] for r in meta])
    winner = z[:, 1:].argmax(1) + 1
    difference = np.abs(z[:, 1] - z[:, 2])
    known = z[np.arange(len(z)), winner] - z[:, 0]
    pos_weights = {
        "natural_full": 1.6,
        "natural_aug": 0.45,
        "mixed_15dB": 0.35,
        "mixed_8dB": 0.22,
        "equal_duration": 0.35,
        "role_swap": 0.18,
        "tts_full": 0.12,
        "spliced_world": 0.12,
        "correct_opening": 0.12,
    }
    best = None
    for gap in np.unique(
        np.maximum(
            1,
            np.quantile(
                difference[(y > 0) & eligible],
                [0, 0.01, 0.025, 0.05, 0.10, 0.15, 0.25],
                method="lower",
            ),
        )
    ):
        total = 0.0
        cuts = []
        for label in (1, 2):
            mask = eligible & (winner == label) & (difference >= gap)
            field = mask & (y == 0) & (kind == "field")
            floor = max(1, int(known[field].max()) + 1 if field.any() else 1)
            # Score only validation variants, balancing classes and case types.
            weights = np.zeros(len(y))
            for typ, mass in pos_weights.items():
                good = (y == label) & (kind == typ) & eligible
                wrong = (y == 3 - label) & (kind == typ) & eligible
                if good.any():
                    weights[good] = mass / good.sum()
                if wrong.any():
                    weights[wrong] = -3 * mass / wrong.sum()
            negative_weights = {
                "tts_near": 2.0,
                "spliced_wrong_word": 1.5,
                "wrong_opening": 1.7,
                "missing_world": 1.0,
                "reordered": 1.0,
                "removed_role": 0.8,
                "prefix": 0.4,
                "suffix": 0.4,
                "padded_other": 0.5,
            }
            for typ, mass in negative_weights.items():
                neg = (y == 0) & (kind == typ) & eligible
                if neg.any():
                    weights[neg] = -mass / neg.sum()
            vals = np.unique(np.r_[floor, known[mask], known[mask] + 1])
            vals = vals[vals >= floor]
            vals = np.r_[vals, vals[-1] + 1]
            optimum = None
            for a, b in zip(vals, vals[1:]):
                cutoff = (int(a) + int(b) - 1) // 2
                score = weights[mask & (known >= cutoff)].sum()
                if optimum is None or score > optimum[0] + 1e-10:
                    optimum = (score, cutoff)
            total += optimum[0]
            cuts.append(optimum[1])
        if best is None or total > best[0] + 1e-10:
            best = total, (int(gap), *cuts)
    return best


def compile_scorer(q, tag):
    path = ROOT / "build" / f"candidate_{tag}"
    path.mkdir(exist_ok=True)
    export(q, (1, 1, 1), path / "teacher_weights.inc")
    (path / "model.c").write_bytes((ROOT / "model.c").read_bytes())
    libpath = path / "score.so"
    subprocess.run(
        [
            "cc",
            "-shared",
            "-fPIC",
            "-O3",
            "-ffp-contract=off",
            "-I" + str(ROOT),
            path / "model.c",
            "-o",
            libpath,
        ],
        check=True,
    )
    lib = ct.CDLL(str(libpath))
    lib.teacher_logits.argtypes = [ct.c_void_p, ct.c_void_p]
    lib.teacher_logits.restype = None
    return lib


def main():
    p = argparse.ArgumentParser()
    p.add_argument(
        "--other-clips",
        type=Path,
        required=True,
        help="Extracted background speech clips and segments.csv",
    )
    args = p.parse_args()
    other_clips = args.other_clips
    field = ROOT / "build/environment.wav"
    front = native(False)
    tr, tm = tensor_data(front, "train", field, other_clips)
    v, vm = tensor_data(front, "val", field, other_clips)
    tx = torch.tensor(tr).float() / 32
    ty = torch.tensor([r[2] for r in tm], dtype=torch.long)
    vx = torch.tensor(v).float() / 32
    cats = np.array([r[1] for r in tm])
    w = np.zeros(len(tm))
    masses = {
        "natural_full": 0.05,
        "natural_aug": 0.26,
        "tts_full": 0.12,
        "spliced_world": 0.07,
        "correct_opening": 0.055,
        "wrong_opening": 0.10,
        "field": 0.075,
        "padded_other": 0.025,
        "tts_near": 0.16,
        "spliced_wrong_word": 0.105,
        "prefix": 0.05,
        "missing_world": 0.045,
        "suffix": 0.035,
        "removed_role": 0.035,
        "role_swap": 0.10,
        "reordered": 0.03,
    }
    for k, mass in masses.items():
        mask = cats == k
        if np.any(mask):
            for label in np.unique(ty.numpy()[mask]):
                idx = mask & (ty.numpy() == label)
                w[idx] = mass / len(np.unique(ty.numpy()[mask])) / idx.sum()
    torch.set_num_threads(2)
    candidates = []
    for seed in (431, 432, 433):
        torch.manual_seed(seed)
        net = PhraseNet()
        opt = torch.optim.AdamW(net.parameters(), lr=0.0011)
        best = None
        for ep in range(1, 57):
            for ids in torch.multinomial(torch.tensor(w), 3072, replacement=True).split(
                96
            ):
                opt.zero_grad()
                z = net(tx[ids])
                loss = nn.functional.cross_entropy(z, ty[ids], label_smoothing=0.035)
                loss.backward()
                opt.step()
            if ep == 38:
                for g in opt.param_groups:
                    g["lr"] *= 0.35
            if ep % 7 == 0:
                with torch.no_grad():
                    pred = net(vx).numpy()
                # For checkpoint choice aggregate by source type, not number of derived samples.
                vals = defaultdict(list)
                for z, (_, kind, y, n, ok) in zip(pred, vm):
                    if n > 16000 and ok:
                        vals[(kind, y)].append(float(np.logaddexp.reduce(z) - z[y]))
                vl = np.mean([np.mean(a) for a in vals.values()])
                if best is None or vl < best[0]:
                    best = (vl, ep, quant(net))
        _, ep, q = best
        c = compile_scorer(q, str(seed))
        raw = native_logits(c, v)
        criterion, thr = calibration(raw, vm)
        candidates.append((criterion, seed, ep, q, thr))
    _, seed, ep, q, thr = max(candidates, key=lambda z: z[0])
    data = export(q, thr, ROOT / "teacher_weights.inc")
    (ROOT / "teacher_weights.bin").write_bytes(data)
    lib = native(True)
    rows = []
    for fold in ("val", "test"):
        for key, kind, y, x in samples(fold, field, other_clips):
            u = encode(x)
            f, ok = vector(lib, x)
            logits = native_logits(lib, [f])[0]
            label = lib.recognize(u.ctypes.data, len(u))
            rows.append((fold, key, kind, y, len(x), *logits.tolist(), label))
    with (ROOT / "results/predictions.csv").open("w") as fp:
        out = csv.writer(fp, lineterminator="\n")
        out.writerow(
            [
                "split",
                "example",
                "type",
                "target",
                "samples",
                "unknown_logit",
                "teacher_logit",
                "assistant_logit",
                "prediction",
            ]
        )
        out.writerows(rows)
    report = {
        "seed": seed,
        "epochs": ep,
        "thresholds": thr,
        "parameter_bytes": len(data),
        "parameter_sha256": hashlib.sha256(data).hexdigest(),
        "labels": ["UNKNOWN", "BEST_TEACHER", "BEST_TEACHING_ASSISTANT"],
        "test": {},
    }
    for fold, key, kind, y, n, *_, prediction in rows:
        if fold != "test":
            continue
        conf = report["test"].setdefault(kind, [[0, 0, 0] for _ in range(3)])
        conf[y][prediction] += 1
    report["other_speech"] = dict(n=0, matches=0)
    for r in read_rows(other_clips / "segments.csv"):
        if r["split"] == "test":
            wire = encode(read_audio(other_clips / r["clip"]))
            report["other_speech"]["n"] += 1
            report["other_speech"]["matches"] += int(
                lib.recognize(wire.ctypes.data, len(wire)) != 0
            )
    (ROOT / "results/metrics.json").write_text(json.dumps(report, indent=2) + "\n")
    print(json.dumps(report), flush=True)


if __name__ == "__main__":
    main()
