import json
from importlib.util import find_spec
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

from src.planning.real_map import RealMap
from src.trajectory.real_route import DEFAULT_MAP, RealRoute, RouteTrip

ROOT = Path(__file__).resolve().parents[1]
ZVD = ((0.0, 0.25), (0.39, 0.5), (0.78, 0.25))


class RealMapTest(unittest.TestCase):
    def setUp(self):
        self.r = RealRoute(DEFAULT_MAP)
        self.start = (*self.r.home, 68.78, 22.27, 179.9, 22.77)

    def test_goal_and_home_routes_are_orthogonal_and_keep_height(self):
        go = self.r.trip(self.start, "goal", 10, 80, ZVD)
        self.assertGreater(len(go.parts), 3)
        self.assertEqual(go.start, self.start)
        self.assertAlmostEqual(go.end[0], self.r.goal[0])
        self.assertAlmostEqual(go.end[1], self.r.goal[1])
        for part in go.parts:
            self.assertEqual(part.start[2:], self.start[2:])
            self.assertEqual(part.end[2:], self.start[2:])
            moved = [abs(a - b) > 1e-6 for a, b in zip(part.start[:2], part.end[:2])]
            self.assertEqual(sum(moved), 1, part.name)
            self.assertEqual(part.impulses, ZVD)
        back = self.r.trip(go.end, "home", 10, 80, ZVD)
        self.assertEqual(back.end, self.start)

    def test_leg_cruises_at_set_speed_with_shaped_ramps(self):
        from src.trajectory.real_route import Leg
        from src.trajectory.straight import DT
        leg = Leg("t", (0, 0, 0, 0, 0, 0), (100, 0, 0, 0, 0, 0), 10, 80, ZVD)
        pts = [p for _, p in leg.samples()]
        self.assertEqual(pts[-1], leg.end)
        v = [(b[0] - a[0]) / DT for a, b in zip(pts, pts[1:])]
        self.assertLessEqual(max(v), 10 + 1e-9)
        self.assertGreaterEqual(min(v), -1e-9)
        # 정속 구간은 설정 속도, 출발 직후에는 셰이퍼 첫 임펄스(25 %)만큼만 가속한다.
        self.assertAlmostEqual(v[len(v) // 2], 10, places=6)
        first = v[int(0.3 / DT)]
        self.assertAlmostEqual(first, 2.5, places=6)
        # 셰이퍼 미적용이면 같은 시각에 이미 설정 속도에 도달한다.
        plain = [p for _, p in Leg("t", (0,) * 6, (100, 0, 0, 0, 0, 0), 10, 80, ((0.0, 1.0),)).samples()]
        i = int(0.3 / DT)
        self.assertAlmostEqual((plain[i + 1][0] - plain[i][0]) / DT, 10, places=6)

    def test_route_middle_keeps_ball_radius_from_walls(self):
        go = self.r.trip(self.start, "goal", 10, 80, ZVD)
        middle = go.points[1:-1]
        # 끝점 보정 구간을 뺀 경로는 지도상 공 반지름보다 벽이 멀다 (격자 2 mm 오차 허용)
        self.assertGreaterEqual(self.r.map.min_clearance(middle), self.r.radius - 2.0)

    def test_refuses_outside_corridor_and_same_place(self):
        with self.assertRaises(ValueError):
            self.r.trip((300., 150., 68.78, 0, 180, 0), "goal", 10, 80, ZVD)   # 왼쪽 자갈 위
        with self.assertRaises(ValueError):
            self.r.trip(self.start, "home", 10, 80, ZVD)

    def test_nav2_files(self):
        import tempfile
        m = RealMap(json.loads(DEFAULT_MAP.read_text(encoding="utf-8")))
        with tempfile.TemporaryDirectory() as d:
            pgm, yaml = m.write_nav2(d, "t")
            raw = pgm.read_bytes()
            self.assertTrue(raw.startswith(b"P5"))
            body = raw.split(b"255\n", 1)[1]
            self.assertEqual(len(body), m.cols * m.rows)
            self.assertEqual(set(body), {0, 254})
            self.assertIn("resolution: 0.0020", yaml.read_text())


class RouteSessionTest(unittest.TestCase):
    @unittest.skipUnless(find_spec("PyQt5"), "Qt 필요")
    def test_worker_runs_each_leg_and_panel_starts_trip(self):
        from run_jog import QApplication, JogWindow, JogWorker
        from src.trajectory.jog import JogPlan
        self.app = QApplication.instance() or QApplication(["test", "-platform", "offscreen"])
        cfg = json.loads((ROOT / "config" / "straight.json").read_text(encoding="utf-8"))
        w = JogWindow(cfg, None, execute=True)
        self.addCleanup(w.close)
        self.assertEqual(set(w.route_buttons), {"goal", "home"})
        start = (*w.route_map.home, 68.78, 22.27, 179.9, 22.77)
        w.plan = JogPlan.from_ready(cfg, start)
        w.outputs = (1, 0, 0)
        w.link_blocked = False
        w.controls("ready")
        with patch.object(JogWorker, "start"):
            w.begin()
            w.arrived(start)
            self.assertTrue(all(b.isEnabled() for b in w.route_buttons.values()))
            w.route_buttons["goal"].click()
            self.assertEqual(w.state, "route")
            self.assertFalse(any(b.isEnabled() for b in w.arrows.values()))
            self.assertTrue(w.stop.isEnabled())
            trip = w.worker.commands.get_nowait()
            self.assertIsInstance(trip, RouteTrip)
            # 워커는 구간마다 팔에 같은 객체를 넘기고 끝에서 도착을 알린다.
            import tempfile
            from queue import Queue
            w.worker.arm = Mock()
            arrived = []
            w.worker.arrived.connect(arrived.append)
            w.worker.commands = Queue()
            w.worker.commands.put_nowait(trip)
            w.worker.commands.put_nowait(None)
            with tempfile.TemporaryDirectory() as d, patch.object(w.worker, "_save_trace"):
                w.worker.folder = Path(d)
                w.worker._commands()
            self.assertEqual([c.args[0] for c in w.worker.arm.move.call_args_list], list(trip.parts))
            self.assertEqual(arrived, [trip.end])


class MainHandoffTest(unittest.TestCase):
    @unittest.skipUnless(find_spec("PyQt5"), "Qt 필요")
    def test_main_button_switches_to_manual_and_drives_after_session_opens(self):
        sys_path = str(ROOT / "tests")
        import sys
        if sys_path not in sys.path:
            sys.path.insert(0, sys_path)
        from test_real_main import RealPanelTest
        from run_jog import JogWorker, QApplication
        self.app = QApplication.instance() or QApplication(["test", "-platform", "offscreen"])
        panel = RealPanelTest("test_locked_without_measurements")
        from test_real_main import settings
        w = panel.panel(settings(a1_floor_xyz_mm=None))
        self.addCleanup(w.close)
        self.assertEqual(len(w.main.route_buttons), 2)
        with patch.object(w.jog, "check_robot"):
            w.main.route_buttons[1].click()          # 출발지로 복귀
        self.assertEqual(w.mode, "manual")
        self.assertEqual(w.jog.pending_route, "home")
        jog = w.jog
        from src.trajectory.jog import JogPlan
        far = (638.8, -51.4, 68.78, 22.27, 179.9, 22.77)
        jog.plan = JogPlan.from_ready(jog.plan.cfg, far)
        jog.outputs, jog.link_blocked = (1, 0, 0), False
        jog.controls("ready")
        with patch.object(JogWorker, "start"):
            jog.begin()
            jog.arrived(far)                          # 세션이 열리면 대기 주행 시작
        self.assertEqual(jog.state, "route")
        self.assertIsNone(jog.pending_route)
        trip = jog.worker.commands.get_nowait()
        self.assertEqual(trip.name, "출발지")
        self.assertAlmostEqual(trip.end[0], jog.route_map.home[0])
