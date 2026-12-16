import json
from importlib.util import find_spec
from itertools import pairwise
from math import ceil
from pathlib import Path
import unittest
from unittest.mock import patch

from src.input_shaper.shapers import ORDERS, PLAIN
from src.trajectory.jog import JogPlan
from src.trajectory.straight import DT


class JogTest(unittest.TestCase):
    def setUp(self):
        cfg = json.loads((Path(__file__).resolve().parents[1] / "config/straight.json").read_text())
        self.cfg = dict(cfg, jog_gripper="onrobot", pickup_tcp_mm_deg=[300, 0, 200, 0, 180, 0], lift_mm=39,
                        seated_tcp_xyz_mm=[380, 60, 203], jog_lower_z_mm=None, tcp_name="test",
                        rg2_close_mm=16, rg2_hold_range_mm=[20, 24], horizontal_speed_mm_s=40,
                        acceleration_mm_s2=80, length_mm=150, damping_ratio=0, measured_period_s=None)

    def hold_for(self, plan, pose, direction, shaper, seconds):
        with patch("src.trajectory.jog.monotonic", return_value=0.0) as clock:
            part = plan.hold(pose, direction, shaper)
            self.assertEqual((part.held_s, part.end, part.ticks), (None, None, None))
            samples = part.samples()
            points = [next(samples)]
            for i in range(1, ceil(seconds / DT)):
                clock.return_value = i * DT
                part.refresh()
                points.append(next(samples))
            clock.return_value = seconds
            part.release()
            points.extend(samples)
        self.assertAlmostEqual(part.held_s, seconds)
        tail = part.ramp_s + part.impulses[-1][0]
        self.assertEqual(part.ticks, ceil((seconds + tail) / DT))
        self.assertEqual(len(points), part.ticks + 1)
        self.assertEqual(points[0], (0.0, pose))
        self.assertEqual(points[-1], (part.ticks * DT, part.end))
        self.assertEqual(points, list(part.samples()))
        return part, [p for _, p in points]

    def test_four_independent_holds_then_lower_here(self):
        plan = JogPlan(self.cfg, execute=True)
        self.assertEqual(plan.approach.end, plan.lift.start)
        self.assertEqual(plan.lift.end, plan.ready)
        pose = plan.ready
        for direction, seconds, shaper, xy in [
            ("forward", 0.75, "zvd", (330, 0)), ("right", 1.0, "zvdd", (330, -40)),
            ("back", 0.5, "none", (310, -40)), ("left", 0.375, "zv", (310, -25)),
        ]:
            part, points = self.hold_for(plan, pose, direction, shaper, seconds)
            self.assertEqual(len(part.impulses), ORDERS[shaper] + 1)
            self.assertEqual(part.end[:2], xy)
            fixed = 1 if direction in ("forward", "back") else 0
            for point in points:
                self.assertEqual(point[fixed], pose[fixed])
                self.assertEqual(point[2:], plan.ready[2:])
            v = [(b[1 - fixed] - a[1 - fixed]) / DT for a, b in pairwise(points)]
            self.assertLessEqual(max(map(abs, v)), part.speed + 1e-8)
            acc = [abs(b - a) / DT for a, b in pairwise([0, *v, 0])]
            self.assertLessEqual(max(acc), part.acceleration + 1e-8)
            pose = part.end
        lower = plan.lower(pose)
        self.assertEqual(lower.impulses, PLAIN)
        self.assertEqual(lower.end[:3], (310, -25, 203))
        self.assertTrue(all(point[:2] == pose[:2] for _, point in lower.samples()))

    def test_zvd_tail_and_short_tap(self):
        plan = JogPlan(dict(self.cfg, measured_period_s=0.8))
        part, points = self.hold_for(plan, plan.ready, "forward", "zvd", 0.75)
        self.assertAlmostEqual(part.ramp_s, 0.75)
        # 해제 후 0.75초에도 지연된 입력이 남는다. 마지막 지연은 0.8초다.
        self.assertLess(points[75][0], points[150][0])
        self.assertLess(points[150][0], part.end[0])
        self.assertAlmostEqual(part.end[0] - part.start[0], 30)
        cruise, path = self.hold_for(plan, plan.ready, "forward", "zvd", 2.0)
        distance, duration = plan.stopping(cruise.impulses)
        self.assertAlmostEqual(cruise.end[0] - path[200][0], distance)
        self.assertAlmostEqual(duration, 1.55)
        tap, _ = self.hold_for(plan, plan.ready, "forward", "zvd", 0.004)
        self.assertAlmostEqual(tap.end[0] - tap.start[0], 0.16)
        with patch("src.trajectory.jog.monotonic", return_value=0.0):
            early = plan.hold(plan.ready, "left", "zvd")
            early.release()
            self.assertTrue(all(p == plan.ready for _, p in early.samples()))
            self.assertEqual(early.held_s, 0)
            self.assertEqual(early.end, plan.ready)

    def test_speed_changes_only_next_hold(self):
        plan = JogPlan(self.cfg, execute=True)
        for speed in (0.1, 5.5, 20., 40.):
            plan.set_speed(speed)
            part, points = self.hold_for(plan, plan.ready, "forward", "zvd", 2.)
            distance, seconds = plan.stopping(part.impulses)
            self.assertAlmostEqual(part.end[0] - points[200][0], distance)
            self.assertAlmostEqual(part.end[0] - part.start[0], 2 * speed)
            self.assertAlmostEqual(seconds, max(2 * DT, 1.5 * speed / 80) + part.impulses[-1][0])
            self.assertEqual(plan.lower(plan.ready).speed, self.cfg["vertical_speed_mm_s"])
        plan.set_speed(10.)
        self.assertEqual((part.speed, part.ramp_s), (40., .75))
        for invalid in (0, -1, True, 40.1, float("nan"), float("inf")):
            with self.assertRaises(ValueError):
                plan.set_speed(invalid)
        self.assertEqual((plan.speed, plan.ramp_s), (10., .1875))
        self.assertEqual(self.cfg["horizontal_speed_mm_s"], 40.)

    @unittest.skipUnless(find_spec("PyQt5"), "수동 패널은 PyQt5 필요")
    def test_panel_uses_entered_length_for_press_and_release(self):
        from PyQt5.QtCore import Qt
        from PyQt5.QtTest import QTest
        from run_jog import QApplication, JogWindow, JogWorker

        app = QApplication.instance() or QApplication(["test", "-platform", "offscreen"])
        panel = JogWindow(dict(self.cfg, measured_period_s=0.8, shaper="zvd"), None, virtual=True)
        panel.worker = JogWorker(panel.plan, None, False, virtual=True)
        panel.arrived(panel.plan.ready)
        self.assertFalse(panel.measured.isChecked())
        panel.length.clear()
        QTest.mouseClick(panel.arrows["forward"], Qt.LeftButton)
        self.assertTrue(panel.worker.commands.empty())
        for name, length in zip(panel.arrows, (150, 300, 600, 200)):
            panel.length.selectAll()
            QTest.keyClicks(panel.length, str(length))
            arrow = panel.arrows[name]
            QTest.mousePress(arrow, Qt.LeftButton)
            part = panel.worker.commands.get_nowait()
            self.assertEqual(part.impulses, panel.plan.profile("zvd", length)[1])
            self.assertFalse(panel.length.isEnabled())
            QTest.mouseRelease(arrow, Qt.LeftButton)
            self.assertEqual(panel.state, "braking")
            self.assertFalse(panel.length.isEnabled())
            self.assertEqual(part.impulses, panel.plan.profile("zvd", length)[1])
            panel.arrived(panel.plan.ready)
        panel.measured.setChecked(True)
        self.assertFalse(panel.length.isEnabled())
        self.assertIn("0.800 s", panel.timing.text())
        panel.close()

    @unittest.skipUnless(find_spec("PyQt5"), "수동 패널은 PyQt5 필요")
    def test_virtual_speed_entry_and_braking_lock(self):
        from PyQt5.QtCore import Qt
        from PyQt5.QtTest import QTest
        from PyQt5.QtWidgets import QApplication
        from run_jog import JogWindow, JogWorker

        app = QApplication.instance() or QApplication(["test", "-platform", "offscreen"])
        panel = JogWindow(self.cfg, None, virtual=True)
        panel.worker = JogWorker(panel.plan, None, False, virtual=True)
        panel.arrived(panel.plan.ready)
        self.assertEqual((panel.speed.value(), panel.speed.maximum()), (10., 40.))
        timing = panel.timing.text()
        arrow = panel.arrows["forward"]
        panel.speed.clear()
        QTest.mouseClick(arrow, Qt.LeftButton)
        self.assertTrue(panel.worker.commands.empty())
        QTest.keyClicks(panel.speed, "19")
        QTest.mouseClick(panel.speed_adjust[1], Qt.LeftButton)
        self.assertEqual(panel.speed.value(), 20.)
        self.assertEqual(panel.timing.text(), timing)
        self.assertIn("11.5 mm", panel.tail.text())
        QTest.mousePress(arrow, Qt.LeftButton)
        part = panel.worker.commands.get_nowait()
        self.assertEqual((part.speed, part.ramp_s), (20., .375))
        controls = (panel.speed, *panel.speed_adjust)
        self.assertFalse(any(w.isEnabled() for w in controls))
        QTest.mouseRelease(arrow, Qt.LeftButton)
        self.assertEqual(panel.state, "braking")
        self.assertFalse(any(w.isEnabled() for w in controls))
        panel.arrived(panel.plan.ready)
        self.assertTrue(all(w.isEnabled() for w in controls))
        panel.speed.setValue(40.)
        self.assertIn("30.5 mm", panel.tail.text())
        self.assertEqual(part.speed, 20.)
        panel.close()

    def test_heartbeat_timeout(self):
        plan = JogPlan(self.cfg)
        with patch("src.trajectory.jog.monotonic", return_value=0.0) as clock:
            part = plan.hold(plan.ready, "forward", "zvd")
            samples = part.samples()
            next(samples)
            clock.return_value = 0.2
            part.refresh()
            clock.return_value = 0.4
            next(samples)
            clock.return_value = 0.46
            part.refresh()  # UI가 뒤늦게 재개돼도 만료된 입력을 되살리지 않는다.
            with self.assertRaises(InterruptedError):
                next(samples)

    @unittest.skipUnless(find_spec("PyQt5"), "수동 패널은 PyQt5 필요")
    def test_drag_reentry_does_not_restart(self):
        from PyQt5.QtCore import QEvent, QPointF, Qt
        from PyQt5.QtGui import QMouseEvent
        from PyQt5.QtTest import QTest
        from PyQt5.QtWidgets import QApplication
        from run_jog import JogWindow, JogWorker

        app = QApplication.instance() or QApplication(["test", "-platform", "offscreen"])
        panel = JogWindow(self.cfg, None)
        panel.worker = JogWorker(panel.plan, None, False)  # 스레드에 보내기 전 명령 큐만 검사한다.
        panel.arrived(panel.plan.ready)
        b = panel.arrows["forward"]
        QTest.mousePress(b, Qt.LeftButton)
        self.assertIs(panel.active, panel.worker.commands.get_nowait())
        self.assertFalse(panel.finish_button.isEnabled())

        def drag(x):
            app.sendEvent(b, QMouseEvent(QEvent.MouseMove, QPointF(x, 12), Qt.NoButton,
                                         Qt.LeftButton, Qt.NoModifier))

        drag(-10)
        self.assertEqual(panel.state, "braking")
        self.assertFalse(any(a.isEnabled() for a in panel.arrows.values()))
        panel.arrived(panel.plan.ready)
        drag(12)
        QTest.mouseRelease(b, Qt.LeftButton)
        self.assertEqual(panel.state, "holding")
        self.assertTrue(panel.worker.commands.empty())
        panel.close()

    def test_real_inputs_and_preview_are_separate(self):
        empty = dict(self.cfg, pickup_tcp_mm_deg=None, seated_tcp_xyz_mm=None)
        self.assertTrue(JogPlan(empty).relative)
        for cfg in (empty, dict(self.cfg, seated_tcp_xyz_mm=None), dict(self.cfg, jog_lower_z_mm=239)):
            with self.assertRaises(ValueError):
                JogPlan(cfg, execute=True)
        plan = JogPlan(dict(self.cfg, jog_lower_z_mm=202, seated_tcp_xyz_mm=None), execute=True)
        self.assertEqual(plan.lower(plan.ready).end[:3], (300, 0, 202))
        for action, name in (("diagonal", "zvd"), ("left", "unknown")):
            with self.assertRaises(ValueError):
                plan.hold(plan.ready, action, name)

    def test_length_and_measured_period(self):
        plan = JogPlan(dict(self.cfg, length_mm=150, damping_ratio=0.0, measured_period_s=0.8))
        measured = plan.hold(plan.ready, "forward", "zvd")
        self.assertEqual(measured.impulses[-1][0], 0.8)
        for name, order in ORDERS.items():
            first = plan.hold(plan.ready, "forward", name, 150)
            longer = plan.hold(plan.ready, "forward", name, 600)
            self.assertEqual([w for _, w in first.impulses], [w for _, w in longer.impulses])
            self.assertAlmostEqual(first.impulses[-1][0], 0.3884731423 * order)
            self.assertAlmostEqual(longer.impulses[-1][0], 2 * first.impulses[-1][0])
        for length in (0, -1, float("nan")):
            with self.assertRaises(ValueError):
                plan.hold(plan.ready, "forward", "zvd", length)
