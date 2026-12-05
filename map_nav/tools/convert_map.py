#!/usr/bin/env python3
"""Convert an explicit, pre-existing robot_sim map to bounded MAPNAV 1 text.
No experiment state is read. Unknown occupancy cells remain non-traversable.
"""
from __future__ import annotations
import argparse
import math
import sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'envs'))
from robot_sim import WorldMap


def convert(source: Path, output: Path, cell_mm: int = 100,
            radius_mm: float = 100, margin_mm: float = 200) -> dict:
    world = WorldMap.load(source)
    if not 10 <= cell_mm <= 500 or not 0 < radius_mm <= 500 or not 80 <= margin_mm <= 1000:
        raise ValueError('invalid cell/footprint settings')
    x0, y0, x1, y1 = world.bounds
    w = round((x1-x0)*1000/cell_mm)
    h = round((y1-y0)*1000/cell_mm)
    if not 2 <= w <= 512 or not 2 <= h <= 512 or abs(w*cell_mm-(x1-x0)*1000)>1e-6 or abs(h*cell_mm-(y1-y0)*1000)>1e-6:
        raise ValueError('bounds must be aligned to 2..512 cells')
    rows = []
    spec = world.to_dict()
    occupancy = spec.get('occupancy')
    for iy in range(h):
        row = []
        for ix in range(w):
            x, y = x0+(ix+.5)*cell_mm/1000, y0+(iy+.5)*cell_mm/1000
            symbol = '.' if world.is_free((x,y)) else '#'
            if occupancy:
                r = occupancy['resolution_m']
                ox, oy = occupancy.get('origin_m', [x0, y0])
                a,b = int((x-ox)/r), int((y-oy)/r)
                if occupancy['cells'][b][a] == -1:
                    symbol = '?'
            row.append(symbol)
        rows.append(''.join(row))
    lines = ['MAPNAV 1', world.sha256,
             f'{w} {h} {cell_mm} {x0*1000:g} {y0*1000:g} {radius_mm:g} {margin_mm:g}', *rows,
             str(len(world.edges))]
    lines += [' '.join(f'{v*1000:.8f}' for v in edge.ravel()) for edge in world.edges]
    output.parent.mkdir(parents=True, exist_ok=True)
    output.write_text('\n'.join(lines)+'\n', encoding='utf-8')
    return {'sha256':world.sha256, 'cells':[w,h], 'edges':len(world.edges), 'path':str(output)}

if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('source', type=Path);p.add_argument('output', type=Path)
    p.add_argument('--cell-mm',type=int,default=100)
    p.add_argument('--radius-mm',type=float,default=100)
    p.add_argument('--margin-mm',type=float,default=200)
    a=p.parse_args();print(convert(a.source,a.output,a.cell_mm,a.radius_mm,a.margin_mm))
