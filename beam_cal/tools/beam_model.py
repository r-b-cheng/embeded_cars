"""HC-SR04 beam detection model: P_detect(d, theta).

Raw CSV (written by collect.py) has one row per HC-SR04 trigger:

    sweep,target_cm,sample,angle_deg,status,echo_us,distance_mm

`status=1` means the firmware got an echo inside its 116..23320 us window.
A row is a *detection* only when status==1 AND the measured distance is close
to the known target distance. `build_table` applies that second condition so
the result matches the experiment definition ("有效且距离正确的回波").

The model is a lookup table over (target_cm, angle_deg) with bilinear
interpolation. Nothing here assumes a uniform fan or a Gaussian beam; the
measured table is the model. A Gaussian summary is offered only for reporting.
"""
from __future__ import annotations

import bisect
import csv
import json
import math
from dataclasses import dataclass, asdict
from typing import Iterable, Sequence

RAW_COLUMNS = ("sweep", "target_cm", "sample", "angle_deg",
               "status", "echo_us", "distance_mm")
TABLE_COLUMNS = ("distance_cm", "angle_deg", "n_samples", "n_valid",
                 "n_detect", "p_valid", "p_detect")


@dataclass(frozen=True)
class Sample:
    sweep: int
    target_cm: float
    sample: int
    angle_deg: float
    status: int
    echo_us: int
    distance_mm: int


@dataclass(frozen=True)
class DetectionRow:
    distance_cm: float
    angle_deg: float
    n_samples: int
    n_valid: int
    n_detect: int

    @property
    def p_valid(self) -> float:
        return self.n_valid / self.n_samples if self.n_samples else 0.0

    @property
    def p_detect(self) -> float:
        return self.n_detect / self.n_samples if self.n_samples else 0.0


def read_raw_csv(path: str, distance_cm: float | None = None) -> list[Sample]:
    """Read one raw sweep file. `distance_cm` overrides the stored target."""
    with open(path, "r", encoding="utf-8-sig", newline="") as fh:
        lines = [ln for ln in fh if not ln.lstrip().startswith("#")]
    reader = csv.DictReader(lines)
    if reader.fieldnames is None:
        raise ValueError(f"{path}: missing header")
    missing = [c for c in RAW_COLUMNS if c not in reader.fieldnames]
    if missing:
        raise ValueError(f"{path}: missing columns {missing}")
    out: list[Sample] = []
    for row in reader:
        target = float(distance_cm) if distance_cm is not None else float(row["target_cm"])
        out.append(Sample(
            sweep=int(row["sweep"]),
            target_cm=target,
            sample=int(row["sample"]),
            angle_deg=float(row["angle_deg"]),
            status=int(row["status"]),
            echo_us=int(row["echo_us"]),
            distance_mm=int(row["distance_mm"]),
        ))
    return out


def read_many(paths: Iterable[str], distance_cm: float | None = None) -> list[Sample]:
    samples: list[Sample] = []
    for path in paths:
        samples.extend(read_raw_csv(path, distance_cm))
    return samples


def is_detection(sample: Sample, tol_abs_mm: float = 30.0,
                 tol_rel: float = 0.05) -> bool:
    """Valid echo whose distance is within tolerance of the known target."""
    if sample.status != 1 or sample.distance_mm <= 0:
        return False
    target_mm = sample.target_cm * 10.0
    tol = max(tol_abs_mm, tol_rel * target_mm)
    return abs(sample.distance_mm - target_mm) <= tol


def build_table(samples: Iterable[Sample], tol_abs_mm: float = 30.0,
                tol_rel: float = 0.05) -> list[DetectionRow]:
    """Aggregate raw samples into per-(distance, angle) detection rates."""
    groups: dict[tuple[float, float], list[int]] = {}
    for s in samples:
        key = (round(s.target_cm, 3), round(s.angle_deg, 3))
        acc = groups.setdefault(key, [0, 0, 0])
        acc[0] += 1
        if s.status == 1 and s.distance_mm > 0:
            acc[1] += 1
        if is_detection(s, tol_abs_mm, tol_rel):
            acc[2] += 1
    rows = [
        DetectionRow(distance_cm=key[0], angle_deg=key[1],
                     n_samples=v[0], n_valid=v[1], n_detect=v[2])
        for key, v in groups.items()
    ]
    rows.sort(key=lambda r: (r.distance_cm, r.angle_deg))
    return rows


def write_table_csv(rows: Sequence[DetectionRow], path: str) -> None:
    with open(path, "w", encoding="utf-8", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(TABLE_COLUMNS)
        for r in rows:
            writer.writerow([f"{r.distance_cm:g}", f"{r.angle_deg:g}",
                             r.n_samples, r.n_valid, r.n_detect,
                             f"{r.p_valid:.4f}", f"{r.p_detect:.4f}"])


def write_pivot_csv(rows: Sequence[DetectionRow], path: str) -> None:
    """distance x angle matrix of p_detect, convenient for spreadsheets."""
    distances = sorted({r.distance_cm for r in rows})
    angles = sorted({r.angle_deg for r in rows})
    lookup = {(r.distance_cm, r.angle_deg): r.p_detect for r in rows}
    with open(path, "w", encoding="utf-8", newline="") as fh:
        writer = csv.writer(fh)
        writer.writerow(["distance_cm"] + [f"{a:g}" for a in angles])
        for d in distances:
            writer.writerow([f"{d:g}"] + [
                f"{lookup[(d, a)]:.4f}" if (d, a) in lookup else ""
                for a in angles
            ])


class DetectionModel:
    """Table-based P_detect(d_cm, theta_deg) with bilinear interpolation."""

    def __init__(self, distances_cm: Sequence[float], angles_deg: Sequence[float],
                 prob: Sequence[Sequence[float]]):
        if not distances_cm or not angles_deg:
            raise ValueError("model needs at least one distance and one angle")
        if len(prob) != len(distances_cm) or any(
                len(row) != len(angles_deg) for row in prob):
            raise ValueError("prob shape must be len(distances) x len(angles)")
        self.distances_cm = [float(x) for x in distances_cm]
        self.angles_deg = [float(x) for x in angles_deg]
        self.prob = [[min(1.0, max(0.0, float(v))) for v in row] for row in prob]

    @classmethod
    def from_rows(cls, rows: Sequence[DetectionRow],
                  fill_value: float = 0.0) -> "DetectionModel":
        distances = sorted({r.distance_cm for r in rows})
        angles = sorted({r.angle_deg for r in rows})
        lookup = {(r.distance_cm, r.angle_deg): r.p_detect for r in rows}
        prob = [[lookup.get((d, a), fill_value) for a in angles] for d in distances]
        return cls(distances, angles, prob)

    @property
    def distance_range_cm(self) -> tuple[float, float]:
        return self.distances_cm[0], self.distances_cm[-1]

    @property
    def angle_range_deg(self) -> tuple[float, float]:
        return self.angles_deg[0], self.angles_deg[-1]

    def _axis_weights(self, axis: Sequence[float], value: float):
        v = min(max(value, axis[0]), axis[-1])
        if len(axis) == 1:
            return 0, 0, 1.0
        j = bisect.bisect_right(axis, v) - 1
        if j >= len(axis) - 1:
            return len(axis) - 1, len(axis) - 1, 1.0
        lo, hi = axis[j], axis[j + 1]
        w = 0.0 if hi == lo else (v - lo) / (hi - lo)
        return j, j + 1, w

    def p_detect(self, distance_cm: float, angle_deg: float) -> float:
        if not math.isfinite(distance_cm) or not math.isfinite(angle_deg):
            return 0.0
        # Outside the measured angular swath the beam response is unknown;
        # report no detection rather than inventing a uniform fan.
        if angle_deg < self.angles_deg[0] or angle_deg > self.angles_deg[-1]:
            return 0.0
        i0, i1, wd = self._axis_weights(self.distances_cm, distance_cm)
        j0, j1, wa = self._axis_weights(self.angles_deg, angle_deg)
        p00 = self.prob[i0][j0]
        p01 = self.prob[i0][j1]
        p10 = self.prob[i1][j0]
        p11 = self.prob[i1][j1]
        top = p00 + (p01 - p00) * wa
        bottom = p10 + (p11 - p10) * wa
        return top + (bottom - top) * wd

    def __call__(self, distance_cm: float, angle_deg: float) -> float:
        return self.p_detect(distance_cm, angle_deg)

    def p_detect_m(self, distance_m: float, angle_rad: float) -> float:
        return self.p_detect(distance_m * 100.0, math.degrees(angle_rad))

    def peak(self, distance_cm: float) -> float:
        return max(self.p_detect(distance_cm, a) for a in self.angles_deg)

    def effective_half_angle_deg(self, distance_cm: float,
                                 level: float = 0.5) -> float:
        """Largest |theta| whose detection probability stays above level*peak.

        Useful when a downstream consumer expects a single beam half-angle
        (e.g. the 7.5° constant in map_nav). Returns 0 if nothing reaches it.
        """
        peak = self.peak(distance_cm)
        if peak <= 0.0:
            return 0.0
        threshold = level * peak
        best = 0.0
        for a in self.angles_deg:
            if self.p_detect(distance_cm, a) >= threshold:
                best = max(best, abs(a))
        return best

    def to_dict(self) -> dict:
        return {
            "kind": "hc-sr04-detection-model",
            "version": 1,
            "distance_unit": "cm",
            "angle_unit": "deg",
            "distances_cm": self.distances_cm,
            "angles_deg": self.angles_deg,
            "p_detect": self.prob,
        }

    def save_json(self, path: str) -> None:
        with open(path, "w", encoding="utf-8") as fh:
            json.dump(self.to_dict(), fh, indent=1)
            fh.write("\n")

    @classmethod
    def load_json(cls, path: str) -> "DetectionModel":
        with open(path, "r", encoding="utf-8") as fh:
            data = json.load(fh)
        return cls(data["distances_cm"], data["angles_deg"], data["p_detect"])


def fit_gaussian_by_distance(rows: Sequence[DetectionRow]) -> list[dict]:
    """Optional compact summary: peak * exp(-0.5*|theta/sigma|^p) per distance.

    This is for reporting / sanity checks only; the fan grid uses the table.
    """
    by_distance: dict[float, list[DetectionRow]] = {}
    for r in rows:
        by_distance.setdefault(r.distance_cm, []).append(r)

    out: list[dict] = []
    for d in sorted(by_distance):
        pts = by_distance[d]
        peak = max((r.p_detect for r in pts), default=0.0)
        if peak <= 0.0:
            continue
        best = None
        for sigma in [x * 0.5 for x in range(2, 121)]:       # 1.0 .. 60.0 deg
            for power in (1.5, 2.0, 2.5, 3.0, 4.0):
                sse = 0.0
                weight = 0.0
                for r in pts:
                    q = math.exp(-0.5 * (abs(r.angle_deg) / sigma) ** power)
                    model = peak * q
                    sse += r.n_samples * (r.p_detect - model) ** 2
                    weight += r.n_samples
                score = sse / weight if weight else float("inf")
                if best is None or score < best[0]:
                    best = (score, sigma, power)
        if best is not None:
            out.append({
                "distance_cm": d,
                "peak": peak,
                "sigma_deg": best[1],
                "exponent": best[2],
                "rmse": math.sqrt(best[0]),
            })
    return out


def rows_to_dicts(rows: Sequence[DetectionRow]) -> list[dict]:
    out = []
    for r in rows:
        item = asdict(r)
        item["p_valid"] = round(r.p_valid, 6)
        item["p_detect"] = round(r.p_detect, 6)
        out.append(item)
    return out
