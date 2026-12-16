import cmath
import json
import math
import unittest
from itertools import pairwise
from pathlib import Path

from src.input_shaper.shapers import ORDERS, impulses
from src.input_shaper.zvd import zvd
from src.trajectory.straight import DT, PLAIN, plan


class StraightTest(unittest.TestCase):
    def setUp(self):
        path = Path(__file__).resolve().parents[1] / "config" / "straight.json"
        self.cfg = json.loads(path.read_text(encoding="utf-8"))
        self.cfg.update(pickup_tcp_mm_deg=None, seated_tcp_xyz_mm=None, lift_mm=39,
                        length_mm=150, measured_period_s=None, damping_ratio=0.0)
        self.cfg.pop("shaper", None)  # 변경 전 설정의 기본 동작도 검증한다.
        self.absolute = dict(self.cfg, pickup_tcp_mm_deg=[20, 30, 40, 5, 180, -5],
                             seated_tcp_xyz_mm=[80, -50, 45], tcp_name="test",
                             rg2_close_mm=15, rg2_hold_range_mm=[20, 25])

    def test_zvd_damped_and_measured_period(self):
        self.assertEqual([w for _, w in zvd(150)], [0.25, 0.5, 0.25])
        ratio = 0.1
        root = math.sqrt(1 - ratio**2)
        k = math.exp(-math.pi * ratio / root)
        for measured in (None, 0.873):
            period = measured or math.tau * math.sqrt(0.150 / 9.81) / root
            taps = zvd(150, ratio, measured)
            for i, (delay, weight) in enumerate(taps):
                self.assertAlmostEqual(delay, period * i / 2)
                self.assertAlmostEqual(weight, (1, 2 * k, k**2)[i] / (1 + k)**2)
            pole = math.tau / period * (-ratio / root + 1j)
            residual = sum(w * cmath.exp(pole * (period - t)) for t, w in taps)
            self.assertLess(abs(residual), 1e-12)

    def test_stages_and_diagonal_transfer(self):
        parts, relative = plan(self.absolute, execute=True)
        self.assertFalse(relative)
        self.assertEqual([p.name for p in parts], ["approach", "lift", "straight", "lower"])
        for a, b in pairwise(parts):
            self.assertEqual(a.end, b.start)
        self.assertEqual(parts[0].end, tuple(self.absolute["pickup_tcp_mm_deg"]))
        self.assertEqual(parts[-1].end[:3], (80, -50, 45))
        for p in parts:
            points = [pose for _, pose in p.samples()]
            self.assertEqual((points[0], points[-1]), (p.start, p.end))
            for x, y, z, *angles in points:
                self.assertEqual(angles, [5, 180, -5])
                if p.name == "straight":
                    self.assertEqual(z, 40 + self.cfg["lift_mm"])
                    self.assertAlmostEqual(4 * (x - 20) + 3 * (y - 30), 0)
                else:
                    self.assertEqual((x, y), p.start[:2])

    def test_only_horizontal_segment_is_shaped(self):
        shaped, relative = plan(self.cfg)
        self.assertTrue(relative)
        plain, _ = plan(self.cfg, shaped=False)
        self.assertTrue(all(p.impulses == PLAIN for p in plain))
        self.assertEqual(shaped[:2] + shaped[3:], plain[:2] + plain[3:])
        self.assertEqual(shaped[2].end, plain[2].end)
        self.assertEqual(len(shaped[2].impulses), 3)
        self.assertGreater(shaped[2].ticks, plain[2].ticks)

    def test_select_shaper_per_run(self):
        plain, _ = plan(self.absolute, shaped=False)
        expected = {"none": [1.0], "zv": [0.5, 0.5], "zvd": [0.25, 0.5, 0.25],
                    "zvdd": [0.125, 0.375, 0.375, 0.125]}
        for name, weights in expected.items():
            cfg = dict(self.absolute, shaper=name.upper(), measured_period_s=0.8)
            parts, _ = plan(cfg, execute=True)
            self.assertEqual(parts[:2] + parts[3:], plain[:2] + plain[3:])
            straight = parts[2]
            self.assertEqual(straight.impulses, tuple((i * 0.4, w) for i, w in enumerate(weights)))
            self.assertEqual(straight.ticks, plain[2].ticks + 40 * (len(weights) - 1))
            self.assertEqual(list(straight.samples())[-1][1], plain[2].end)
        for invalid in ("unknown", "", None, 1):
            with self.assertRaises(ValueError):
                plan(dict(self.absolute, shaper=invalid), execute=True)

    def test_damped_shaper_family(self):
        ratio, period = 0.08, 0.837
        pole = math.tau / period * (-ratio / math.sqrt(1 - ratio**2) + 1j)
        for name, order in (("zv", 1), ("zvd", 2), ("zvdd", 3)):
            taps = impulses(name, 150, ratio, period)
            self.assertEqual(len(taps), order + 1)
            self.assertAlmostEqual(sum(w for _, w in taps), 1)
            for n in range(order):
                residual = sum(w * t**n * cmath.exp(-pole * t) for t, w in taps)
                self.assertLess(abs(residual), 1e-12)

    def test_sampled_speed_and_acceleration(self):
        for name in ORDERS:
            for p in plan(dict(self.absolute, shaper=name))[0]:
                points = [pose[:3] for _, pose in p.samples()]
                velocity = [tuple((y - x) / DT for x, y in zip(a, b))
                            for a, b in pairwise(points)]
                self.assertLessEqual(max(math.hypot(*v) for v in velocity), p.speed + 1e-8)
                rest = (0, 0, 0)
                acc = [math.dist(u, v) / DT for u, v in pairwise([rest, *velocity, rest])]
                self.assertLessEqual(max(acc), p.acceleration + 1e-8)

    def test_missing_or_invalid_setup(self):
        with self.assertRaises(ValueError):
            plan(self.cfg, execute=True)
        for key in ("pickup_tcp_mm_deg", "seated_tcp_xyz_mm"):
            with self.assertRaises(ValueError):
                plan(dict(self.absolute, **{key: None}))
        for key, value in [
            ("rg2_close_mm", 20), ("rg2_close_mm", 15.03), ("rg2_hold_range_mm", [25, 20]),
            ("tcp_name", " "), ("lift_mm", 5), ("vertical_speed_mm_s", 0),
            ("seated_tcp_xyz_mm", [20, 30, 40]), ("horizontal_speed_mm_s", float("nan")),
            ("length_mm", -1), ("damping_ratio", 1), ("measured_period_s", 0),
        ]:
            with self.subTest(key=key, value=value), self.assertRaises(ValueError):
                plan(dict(self.absolute, **{key: value}), execute=True)
