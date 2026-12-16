from math import hypot
import unittest
from unittest.mock import patch

from src.simulation.pendulum import simulate
from src.trajectory.jog import JogPlan
from src.trajectory.straight import DT


class PendulumTest(unittest.TestCase):
    def test_stationary_tcp(self):
        pose = (12.5, -8, 39, 0, 180, 0)
        trace = simulate([pose] * 3, 150, dt=0.01, tail_s=0.07)
        self.assertEqual(len(trace), 10)
        for i, (t, x, y, bx, by) in enumerate(trace):
            self.assertAlmostEqual(t, 0.01 * i)
            self.assertEqual((x, y), pose[:2])
            self.assertEqual((bx, by), (x, y))

    def test_residual_after_same_forward_hold(self):
        plan = JogPlan(dict(pickup_tcp_mm_deg=None, lift_mm=39, vertical_speed_mm_s=10,
                            horizontal_speed_mm_s=10, acceleration_mm_s2=80, length_mm=150,
                            damping_ratio=0.0, measured_period_s=None))
        residual = {}
        for name in ("none", "zv", "zvd", "zvdd"):
            with patch("src.trajectory.jog.monotonic", return_value=0.0) as clock:
                part = plan.hold(plan.ready, "forward", name)
                samples = part.samples()
                poses = []
                for i in range(round(1.9 / DT)):
                    clock.return_value = i * DT
                    part.refresh()
                    poses.append(next(samples)[1])
                clock.return_value = 1.9
                part.release()
                poses.extend(p for _, p in samples)
            self.assertEqual(poses[-1][:2], (19, 0))
            trace = simulate(poses, 150, damping_ratio=0.0, dt=DT)
            # 버튼을 놓은 시각이 아니라 각 명령의 최종 표본 이후 두 주기를 비교한다.
            tail = trace[len(poses):]
            self.assertEqual(len(tail), 156)
            residual[name] = max(hypot(bx - x, by - y) for _, x, y, bx, by in tail)
            print(f"{name} stop_s={part.ticks * DT:.2f} tail_s={len(tail) * DT:.2f} "
                  f"residual_peak_mm={residual[name]:.12g}", flush=True)
        self.assertGreater(residual["none"], 1.0)
        for name in ("zv", "zvd", "zvdd"):
            self.assertLess(residual[name], residual["none"] * 0.001, name)
