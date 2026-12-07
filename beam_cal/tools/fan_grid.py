"""Angular-weighted fan probability grid.

The usual "put the return on the centre ray" assumption ignores that an
HC-SR04 is only reliable inside a measured angular lobe. This module turns a
scan plus a DetectionModel into a 2-D log-odds occupancy grid:

  * a valid return marks free space along its centre ray, weighted by how
    likely that (distance, bearing) is to be detected at all;
  * the endpoint is spread over a fan, and each cell's occupancy weight is
    the measured P_detect(distance, cell_bearing - ray_bearing);
  * a no-echo ray only carves free space when the model says an echo would
    have been expected there (otherwise silence is uninformative).

All lengths are millimetres, yaw is radians, bearings are degrees relative to
the robot heading (positive = left, matching envs/map_nav conventions).
"""
from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Iterable, Sequence

import numpy as np


def wrap_deg(angle: float) -> float:
    value = math.fmod(angle + 180.0, 360.0)
    if value < 0.0:
        value += 360.0
    return value - 180.0


@dataclass
class FanGridConfig:
    x_min_mm: float = 0.0
    y_min_mm: float = 0.0
    cell_mm: float = 50.0
    nx: int = 80
    ny: int = 80
    free_logodds: float = -0.35
    occupied_logodds: float = 0.85
    miss_logodds: float = -0.15
    radial_margin_mm: float = 150.0
    min_range_mm: float = 30.0
    ray_step_mm: float = 10.0
    beam_half_deg: float = 45.0
    clamp_logodds: float = 8.0

    @property
    def width_mm(self) -> float:
        return self.nx * self.cell_mm

    @property
    def height_mm(self) -> float:
        return self.ny * self.cell_mm


class FanGrid:
    def __init__(self, config: FanGridConfig | None = None):
        self.config = config or FanGridConfig()
        if self.config.nx <= 0 or self.config.ny <= 0 or self.config.cell_mm <= 0:
            raise ValueError("grid dimensions and cell size must be positive")
        self.logodds = np.zeros((self.config.ny, self.config.nx), dtype=np.float64)

    @property
    def shape(self) -> tuple[int, int]:
        return self.logodds.shape

    def probability(self) -> np.ndarray:
        return 1.0 - 1.0 / (1.0 + np.exp(-self.logodds))

    def reset(self) -> None:
        self.logodds.fill(0.0)

    def _cell_of(self, x_mm: float, y_mm: float):
        c = self.config
        cx = int(math.floor((x_mm - c.x_min_mm) / c.cell_mm))
        cy = int(math.floor((y_mm - c.y_min_mm) / c.cell_mm))
        if cx < 0 or cy < 0 or cx >= c.nx or cy >= c.ny:
            return None
        return cy, cx

    def _add(self, cy: int, cx: int, delta: float) -> None:
        c = self.config
        value = self.logodds[cy, cx] + delta
        if value > c.clamp_logodds:
            value = c.clamp_logodds
        elif value < -c.clamp_logodds:
            value = -c.clamp_logodds
        self.logodds[cy, cx] = value

    def _free_ray(self, x0: float, y0: float, angle_rad: float,
                  stop_mm: float, weight: float) -> None:
        c = self.config
        if weight == 0.0 or stop_mm <= c.min_range_mm:
            return
        ca, sa = math.cos(angle_rad), math.sin(angle_rad)
        r = c.min_range_mm
        last = None
        while r < stop_mm:
            cell = self._cell_of(x0 + r * ca, y0 + r * sa)
            # Several ray steps fall inside one cell; count each cell once per ray.
            if cell is not None and cell != last:
                self._add(cell[0], cell[1], c.free_logodds * weight)
                last = cell
            r += c.ray_step_mm

    def _occupied_fan(self, x0: float, y0: float, yaw: float,
                      bearing_deg: float, distance_mm: float,
                      model) -> None:
        c = self.config
        d = max(c.min_range_mm, distance_mm)
        angle = yaw + math.radians(bearing_deg)
        ex = x0 + d * math.cos(angle)
        ey = y0 + d * math.sin(angle)
        reach = d * math.tan(math.radians(c.beam_half_deg)) + c.radial_margin_mm
        x_lo = min(ex - reach, ex + reach)
        x_hi = max(ex - reach, ex + reach)
        y_lo = min(ey - reach, ey + reach)
        y_hi = max(ey - reach, ey + reach)

        cx_lo = max(0, int(math.floor((x_lo - c.x_min_mm) / c.cell_mm)))
        cx_hi = min(c.nx - 1, int(math.floor((x_hi - c.x_min_mm) / c.cell_mm)))
        cy_lo = max(0, int(math.floor((y_lo - c.y_min_mm) / c.cell_mm)))
        cy_hi = min(c.ny - 1, int(math.floor((y_hi - c.y_min_mm) / c.cell_mm)))

        for cy in range(cy_lo, cy_hi + 1):
            wy = c.y_min_mm + (cy + 0.5) * c.cell_mm
            for cx in range(cx_lo, cx_hi + 1):
                wx = c.x_min_mm + (cx + 0.5) * c.cell_mm
                dx = wx - x0
                dy = wy - y0
                r = math.hypot(dx, dy)
                if abs(r - d) > c.radial_margin_mm:
                    continue
                cell_bearing = wrap_deg(math.degrees(math.atan2(dy, dx) - yaw))
                offset = wrap_deg(cell_bearing - bearing_deg)
                if abs(offset) > c.beam_half_deg:
                    continue
                p = model.p_detect(d / 10.0, offset)
                if p > 0.0:
                    self._add(cy, cx, c.occupied_logodds * p)

    def update_scan(self, pose: Sequence[float],
                    scan: Iterable[Sequence[float]], model,
                    max_range_mm: float = 2000.0) -> None:
        """Update with `(bearing_deg, distance_mm, hit)` measurements.

        `pose` is `(x_mm, y_mm, yaw_rad)`. For no-echo rays keep
        `max_range_mm` at the furthest distance covered by the model; beyond
        that P_detect is extrapolated.
        """
        x0, y0, yaw = float(pose[0]), float(pose[1]), float(pose[2])
        for measurement in scan:
            bearing_deg, distance_mm, hit = measurement
            bearing_deg = float(bearing_deg)
            distance_mm = float(distance_mm)
            if hit and 0.0 < distance_mm <= max_range_mm:
                d = distance_mm
                p_ray = model.p_detect(d / 10.0, bearing_deg)
                if p_ray <= 0.0:
                    # Bearing is outside the calibrated swath: no evidence.
                    continue
                angle = yaw + math.radians(bearing_deg)
                self._free_ray(x0, y0, angle,
                               max(self.config.min_range_mm, d - self.config.radial_margin_mm),
                               p_ray)
                self._occupied_fan(x0, y0, yaw, bearing_deg, d, model)
            else:
                p_ray = model.p_detect(max_range_mm / 10.0, bearing_deg)
                if p_ray <= 0.0:
                    continue
                angle = yaw + math.radians(bearing_deg)
                self._free_ray(x0, y0, angle, max_range_mm, p_ray)

    def to_pgm(self, path: str) -> None:
        p = self.probability()
        gray = np.clip(np.rint((1.0 - p) * 254.0), 0, 254).astype(np.uint8)
        gray[self.logodds == 0.0] = 205
        gray = np.flipud(gray)
        with open(path, "wb") as fh:
            fh.write(f"P5\n{self.config.nx} {self.config.ny}\n255\n".encode("ascii"))
            fh.write(gray.tobytes())

    def to_csv(self, path: str) -> None:
        p = self.probability()
        c = self.config
        with open(path, "w", encoding="utf-8", newline="") as fh:
            fh.write("x_mm,y_mm,p_occupied,logodds\n")
            for cy in range(c.ny):
                wy = c.y_min_mm + (cy + 0.5) * c.cell_mm
                for cx in range(c.nx):
                    wx = c.x_min_mm + (cx + 0.5) * c.cell_mm
                    fh.write(f"{wx:g},{wy:g},{p[cy, cx]:.5f},{self.logodds[cy, cx]:.5f}\n")
