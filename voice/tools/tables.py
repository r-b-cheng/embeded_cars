"""Generate the constant FFT and mel filter bank for the 8 kHz input."""

from pathlib import Path
import numpy as np

n, bands = 256, 20
mel = lambda f: 2595 * np.log10(1 + f / 700)
edges = 700 * (10 ** (np.linspace(mel(100), mel(3900), bands + 2) / 2595) - 1)
freq = np.arange(n // 2 + 1) * 8000 / n
lines = []


def table(name, ctype, values):
    values = list(values)
    lines.append(f"static const {ctype} {name}[{len(values)}] = {{\n")
    for i in range(0, len(values), 12):
        lines.append("    " + ", ".join(map(str, values[i : i + 12])) + ",\n")
    lines.append("};\n")


for name, values in [
    ("window", np.hanning(n)),
    ("cosine", np.cos(2 * np.pi * np.arange(n // 2) / n)),
    ("sine", -np.sin(2 * np.pi * np.arange(n // 2) / n)),
]:
    table(name, "float", [f"{v:.9e}f" for v in values])
table("bit_reverse", "uint8_t", [int(f"{i:08b}"[::-1], 2) for i in range(n)])
weights, start, offset = [], [], [0]
for lo, mid, hi in zip(edges, edges[1:], edges[2:]):
    w = np.maximum(0, np.minimum((freq - lo) / (mid - lo), (hi - freq) / (hi - mid)))
    indices = np.flatnonzero(w > 0)
    start.append(indices[0])
    weights.extend(f"{v:.9e}f" for v in w[indices] / w.sum())
    offset.append(len(weights))
table("first_bin", "uint8_t", start)
table("weight_offset", "uint16_t", offset)
table("mel_weights", "float", weights)
(Path(__file__).resolve().parents[1] / "firmware" / "tables.inc").write_text(
    "".join(lines)
)
