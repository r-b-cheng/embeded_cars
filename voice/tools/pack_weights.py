"""Export the inference arrays in layer order as a compact little-endian blob."""

import re
import struct
from pathlib import Path

root = Path(__file__).resolve().parents[1]
source = (root / "firmware/weights.inc").read_text()
blob = bytearray()
for layer in range(6):
    for name, fmt in [("w", "b"), ("b", "i")]:
        match = re.search(rf" {name}{layer}\[(\d+)\] = \{{([^}}]+)\}};", source)
        values = list(map(int, re.findall(r"-?\d+", match[2])))
        assert len(values) == int(match[1])
        blob.extend(struct.pack(f"<{len(values)}{fmt}", *values))
    scale = float(re.search(rf" s{layer} = (.+?)f;", source)[1])
    blob.extend(struct.pack("<f", scale))
for name in ("reject_margin", "motion_known_margin", "stop_known_margin"):
    threshold = float(re.search(rf" {name} = (.+?)f;", source)[1])
    blob.extend(struct.pack("<f", threshold))
(root / "dist").mkdir(exist_ok=True)
(root / "dist/voice-weights.bin").write_bytes(blob)
print(
    f"Exported {len(blob)} bytes including all biases, scales and rejection thresholds."
)
