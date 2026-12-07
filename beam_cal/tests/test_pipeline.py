import math
import os
import sys
import tempfile
import unittest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), "..", "tools"))

from beam_model import (DetectionModel, DetectionRow, Sample, build_table,
                        is_detection, read_raw_csv, write_table_csv)
from collect import parse_capture, parse_firmware_line
from fan_grid import FanGrid, FanGridConfig, wrap_deg


def make_model(angles, distances, prob):
    return DetectionModel(distances, angles, prob)


class ParseTests(unittest.TestCase):
    def test_parse_line(self):
        ev = parse_firmware_line("#START 2 1234")
        self.assertEqual(ev, {"kind": "start", "sweep": 2, "ms": 1234})
        ev = parse_firmware_line("S 2 5 -45000 1 1164 199")
        self.assertEqual(ev["kind"], "sample")
        self.assertEqual(ev["angle_mdeg"], -45000)
        self.assertEqual(ev["valid"], 1)
        self.assertEqual(parse_firmware_line("#READY"), {"kind": "ready"})
        self.assertIsNone(parse_firmware_line("garbage"))

    def test_parse_capture(self):
        lines = [
            "#BEAMCAL 1",
            "#START 1 100",
            "S 1 0 -45000 0 0 -1",
            "S 1 1 0 1 584 100",
            "#END 1 200 2",
        ]
        rows = parse_capture(lines, 100)
        self.assertEqual(len(rows), 2)
        self.assertEqual(rows[0]["angle_deg"], "-45")
        self.assertEqual(rows[1]["distance_mm"], 100)
        self.assertEqual(rows[1]["target_cm"], "100")

    def test_read_raw_csv(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "raw.csv")
            with open(path, "w", encoding="utf-8", newline="") as fh:
                fh.write("sweep,target_cm,sample,angle_deg,status,echo_us,distance_mm\n")
                fh.write("1,100,0,-45,1,584,100\n")
            samples = read_raw_csv(path)
            self.assertEqual(len(samples), 1)
            self.assertEqual(samples[0].angle_deg, -45.0)
            self.assertEqual(samples[0].target_cm, 100.0)


class TableTests(unittest.TestCase):
    def test_detection_tolerance(self):
        good = Sample(1, 100, 0, 0, 1, 589, 1010)
        wrong = Sample(1, 100, 1, 0, 1, 700, 1200)
        miss = Sample(1, 100, 2, 0, 0, 0, -1)
        self.assertTrue(is_detection(good))
        self.assertFalse(is_detection(wrong))
        self.assertFalse(is_detection(miss))

    def test_build_table_rates(self):
        samples = [
            Sample(1, 100, 0, 0, 1, 589, 1010),
            Sample(1, 100, 1, 0, 1, 700, 1200),
            Sample(1, 100, 2, 0, 0, 0, -1),
        ]
        rows = build_table(samples)
        self.assertEqual(len(rows), 1)
        row = rows[0]
        self.assertEqual(row.n_samples, 3)
        self.assertEqual(row.n_valid, 2)
        self.assertEqual(row.n_detect, 1)
        self.assertAlmostEqual(row.p_valid, 2 / 3)
        self.assertAlmostEqual(row.p_detect, 1 / 3)

    def test_write_table_csv(self):
        rows = [DetectionRow(100, 0, 20, 18, 15)]
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "t.csv")
            write_table_csv(rows, path)
            with open(path, encoding="utf-8") as fh:
                text = fh.read()
            self.assertIn("distance_cm,angle_deg", text)
            self.assertIn("0.7500", text)


class ModelTests(unittest.TestCase):
    def test_bilinear_and_clamping(self):
        model = make_model([0, 10], [20, 200],
                           [[0.2, 0.4], [0.6, 0.8]])
        self.assertAlmostEqual(model.p_detect(110, 5), 0.5, places=6)
        self.assertAlmostEqual(model.p_detect(0, 0), 0.2, places=6)
        self.assertAlmostEqual(model.p_detect(500, 0), 0.6, places=6)
        self.assertEqual(model.p_detect(110, 30), 0.0)
        self.assertEqual(model.p_detect(110, -30), 0.0)

    def test_effective_half_angle(self):
        angles = [-45, -20, 0, 20, 45]
        row = [0.0, 0.5, 1.0, 0.5, 0.0]
        model = make_model(angles, [100], [row])
        self.assertEqual(model.effective_half_angle_deg(100, 0.5), 20.0)
        self.assertEqual(model.effective_half_angle_deg(100, 0.9), 0.0)

    def test_save_load_roundtrip(self):
        model = make_model([-10, 0, 10], [50, 100],
                           [[0.1, 0.9, 0.2], [0.0, 0.7, 0.0]])
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "model.json")
            model.save_json(path)
            loaded = DetectionModel.load_json(path)
        self.assertEqual(loaded.distances_cm, model.distances_cm)
        self.assertEqual(loaded.angles_deg, model.angles_deg)
        self.assertAlmostEqual(loaded.p_detect(75, 0), model.p_detect(75, 0))

    def test_from_rows(self):
        rows = [DetectionRow(100, a, 20, 20, v)
                for a, v in ((-2, 20), (0, 16), (2, 8))]
        model = DetectionModel.from_rows(rows)
        self.assertAlmostEqual(model.p_detect(100, 0), 0.8)
        self.assertAlmostEqual(model.p_detect(100, 2), 0.4)


class FanGridTests(unittest.TestCase):
    def setUp(self):
        self.model = make_model(
            [-45, -30, -15, 0, 15, 30, 45],
            [100],
            [[math.exp(-0.5 * (abs(a) / 15.0) ** 2) for a in (-45, -30, -15, 0, 15, 30, 45)]],
        )
        self.config = FanGridConfig(x_min_mm=0, y_min_mm=0, cell_mm=50,
                                    nx=80, ny=50, radial_margin_mm=150)
        self.pose = (2000.0, 2000.0, 0.0)

    def cell(self, grid, x, y):
        cx = int((x - self.config.x_min_mm) / self.config.cell_mm)
        cy = int((y - self.config.y_min_mm) / self.config.cell_mm)
        return grid.logodds[cy, cx]

    def test_hit_occupies_centre_and_frees_before_it(self):
        grid = FanGrid(self.config)
        grid.update_scan(self.pose, [(0.0, 1000.0, True)], self.model,
                         max_range_mm=2000)
        endpoint = self.cell(grid, 3000, 2000)
        before = self.cell(grid, 2500, 2000)
        far = self.cell(grid, 3900, 2000)
        self.assertGreater(endpoint, 0.0)
        self.assertLess(before, 0.0)
        self.assertEqual(far, 0.0)

    def test_off_axis_cell_gets_less_weight(self):
        grid = FanGrid(self.config)
        grid.update_scan(self.pose, [(0.0, 1000.0, True)], self.model,
                         max_range_mm=2000)
        centre = self.cell(grid, 3000, 2000)
        off_x = 2000 + 1000 * math.cos(math.radians(20))
        off_y = 2000 + 1000 * math.sin(math.radians(20))
        off = self.cell(grid, off_x, off_y)
        self.assertGreater(centre, off)
        self.assertGreater(off, 0.0)

    def test_no_echo_carves_free_when_expected(self):
        flat = make_model([-45, 0, 45], [100, 200],
                          [[1.0, 1.0, 1.0], [1.0, 1.0, 1.0]])
        grid = FanGrid(self.config)
        grid.update_scan(self.pose, [(0.0, 2000.0, False)], flat,
                         max_range_mm=2000)
        self.assertLess(self.cell(grid, 3000, 2000), 0.0)

    def test_no_echo_at_uncertain_angle_is_ignored(self):
        model = make_model([-45, 0, 45], [100], [[0.0, 1.0, 0.0]])
        grid = FanGrid(self.config)
        grid.update_scan(self.pose, [(45.0, 2000.0, False)], model,
                         max_range_mm=2000)
        self.assertTrue((grid.logodds == 0).all())

    def test_pgm_export(self):
        grid = FanGrid(self.config)
        grid.update_scan(self.pose, [(0.0, 1000.0, True)], self.model,
                         max_range_mm=2000)
        with tempfile.TemporaryDirectory() as tmp:
            path = os.path.join(tmp, "g.pgm")
            grid.to_pgm(path)
            with open(path, "rb") as fh:
                data = fh.read()
        self.assertTrue(data.startswith(b"P5\n80 50\n255\n"))
        self.assertEqual(len(data), len(b"P5\n80 50\n255\n") + 80 * 50)

    def test_wrap_deg(self):
        self.assertAlmostEqual(wrap_deg(190), -170)
        self.assertAlmostEqual(wrap_deg(-190), 170)
        self.assertAlmostEqual(wrap_deg(0), 0)


if __name__ == "__main__":
    unittest.main()
