"""Compile a patrol display export into sparse, flash-resident 8x8 seed tiles."""
import argparse
import csv
import io
import json
from pathlib import Path
import zlib
import zipfile


def generate(archive):
    tiles = {}
    if archive:
        with zipfile.ZipFile(archive) as files:
            with files.open("current-map-grid/grid.csv") as data:
                grid = list(csv.reader(io.TextIOWrapper(data, encoding="utf-8-sig")))
            meta = json.loads(files.read("current-map-grid/map.json"))
            if (meta.get("format") != "patrol-display-grid-v1" or meta.get("resolution_mm") != 200
                    or len(grid) != 201 or any(len(row) != 201 for row in grid)):
                raise ValueError("Expected a 201 x 201 display grid at 200 mm/cell")
        for r, row in enumerate(grid):
            for c, state in enumerate(row):
                value = {"-1": 0, "0": 8, "100": 24}[state]
                if value:
                    tile = tiles.setdefault(r // 8 * 26 + c // 8, bytearray(64))
                    tile[r % 8 * 8 + c % 8] = value
    content = "".join("{%d,{%s}},\n" % (key, ",".join(map(str, values))) for key, values in sorted(tiles.items()))
    return "#define SEED_TAG %du\nstatic const Seed seed[] = {\n%s{65535,{0}}};\n" % (
        zlib.crc32(content.encode()), content)


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--archive", type=Path)
    args = parser.parse_args()
    text = generate(args.archive)
    if not args.output.exists() or args.output.read_text() != text:
        args.output.write_text(text)
