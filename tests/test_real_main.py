"""실기 자동 경로 회귀 검사. 위치는 합성 데이터이며 ROS 노드·서비스를 실행하지 않는다."""
from importlib.util import find_spec
import json
from math import dist
from pathlib import Path
import unittest
from unittest.mock import Mock, call, patch

from src.robot.network import main_controller
from src.simulation.maze_motion import MazeMotion
from src.trajectory.maze_run import MazeRun
from src.trajectory.real_maze import BoardFrame

CONFIG = Path(__file__).resolve().parents[1] / "config"


def settings(**changes):
    cfg = json.loads((CONFIG / "main_real.json").read_text())
    jog = json.loads((CONFIG / "straight.json").read_text())
    cfg.update(a1_floor_xyz_mm=[400, 100, 10], board_yaw_deg=90, ball_to_a1_mm=100,
               pickup_tcp_mm_deg=[421, 2, 175, 0, 180, 0], tcp_minus_support_mm=[1, 2, 3],
               approach_mm=30, maze_seed=15, block_height_mm=25, placement_margin_mm=1,
               tcp_min_xyz_mm=[300, -50, 100], tcp_max_xyz_mm=[750, 450, 300])
    return main_controller({**cfg, **changes}, jog)


def prepared(cfg):
    run = MazeRun(cfg, frame=BoardFrame(cfg))
    run.prepare(150, 25)
    return run, MazeMotion(run, [0.] * 4)


class RealPlanTest(unittest.TestCase):
    def test_no_default_measurements_and_wrong_endpoint(self):
        with self.assertRaises(ValueError):
            BoardFrame(json.loads((CONFIG / "main_real.json").read_text()))
        for key in ("a1_floor_xyz_mm", "pickup_tcp_mm_deg", "board_yaw_deg", "maze_seed",
                    "tcp_min_xyz_mm", "tcp_max_xyz_mm", "approach_mm", "ball_to_a1_mm"):
            with self.subTest(key=key), self.assertRaises(ValueError):
                BoardFrame(settings(**{key: None}))
        for change in (dict(robot_namespace="/shaper_sim"), dict(remote_ros={"domain_id": 182}),
                       dict(tcp_name="FLAT PLATE"), dict(tool_name="Sk Weight")):
            with self.assertRaises(ValueError):
                main_controller({}, dict(settings(), **change))

    def test_measured_pickup_does_not_shift_with_length(self):
        cfg = settings()
        for length in (150, 165):
            run = MazeRun(cfg, frame=BoardFrame(cfg))
            trip = run.prepare(length, 25)
            tcp = run.frame.tcp
            self.assertLess(dist(tcp(trip.parts[0].start), (421, 2, 205, 0, 180, 0)), 1e-8)
            self.assertLess(dist(tcp(trip.parts[1].start), cfg["pickup_tcp_mm_deg"]), 1e-8)
            self.assertEqual(tcp(trip.parts[-1].end), (401, 102, length + 36, 0, 180, 0))
            self.assertEqual(trip.shaper, "zvdd")
        with self.assertRaises(ValueError):
            MazeRun(cfg, frame=BoardFrame(cfg)).prepare(140, 25)

    def test_limits_fixed_board_and_swing(self):
        run, motion = prepared(settings(tcp_max_xyz_mm=[750, 50, 300]))
        with self.assertRaisesRegex(ValueError, "작업 범위"):
            run.frame.check_path(motion)
        run, motion = prepared(settings())
        run.arrived(motion.trip, motion.poses[-1])
        with self.assertRaisesRegex(ValueError, "실물 미로"):
            run.start(2, False, "D4", 10, "zv")
        run.start(15, False, "D4", 10, "zv")
        drive = MazeMotion(run, motion.state)
        run.frame.check_path(drive)
        drive.peak = 30
        with self.assertRaisesRegex(ValueError, "벽 여유"):
            run.frame.check_path(drive)


@unittest.skipUnless(find_spec("PyQt5"), "Qt 필요")
class RealPanelTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from PyQt5.QtWidgets import QApplication
        cls.app = QApplication.instance() or QApplication(["test", "-platform", "offscreen"])

    def panel(self, cfg):
        from run_main import MainWindow
        from src.simulation.mode_window import ModeWindow
        w = ModeWindow(main=MainWindow(cfg, execute=True))
        w.show()
        self.addCleanup(w.close)
        return w

    def test_locked_without_measurements(self):
        w = self.panel(settings(a1_floor_xyz_mm=None))
        self.assertFalse(w.main.action.isEnabled())
        w.main.begin()
        self.assertIsNone(w.main.worker)
        w.main.test_button.click()
        self.assertTrue(w.jog.execute and w.jog.remote and w.jog.c1)
        self.assertFalse(w.jog.start_button.isEnabled())
        w.jog.auto_button.click()
        self.assertEqual(w.mode, "main")

    def test_shared_ui_never_starts_motion_or_setup_workers_on_ui_pc(self):
        from run_main import QMessageBox
        from src.robot.remote_client import RemoteWorker, enable_remote
        cfg = settings()
        with patch("sys.stdin", None):
            enable_remote(cfg)
        w = self.panel(cfg)
        m, j = w.main, w.jog
        self.assertTrue(j.controller)
        with patch.object(RemoteWorker, "start"), patch.object(
                QMessageBox, "question", return_value=QMessageBox.Yes), \
                patch("src.robot.real_maze.RealMazeWorker.start") as auto, \
                patch("run_jog.JogWorker.start") as jog, patch("run_jog.SetupWorker.start") as setup:
            m.length.setValue(150)
            m.action.click()
            self.assertEqual(m.worker.kind, "maze")
            self.assertEqual(m.worker.args["op"], "prepare")
            self.assertNotIn("poses", m.worker.args)
            m.worker.error = "모의 중단"
            m.worker.finished.emit()
            m.test_button.click()
            j.link_blocked = False
            j.start_setup(False)
            self.assertEqual(j.setup_job.kind, "register")
            j.setup_job.pose = (300., 0., 239., 0., 180., 0.)
            j.setup_job.outputs = (0, 0, 1)
            j.setup_job.finished.emit()
            j.begin()
            self.assertEqual(j.worker.kind, "jog")
            j.worker.arrived.emit(j.plan.ready)
            j.press("left")
            self.assertTrue(j.worker.command["held"])
            self.assertNotIn("pose", j.worker.command["move"])
            j.release()
            self.assertFalse(j.worker.command["held"])
            j.worker.arrived.emit(j.plan.ready)
            j.finish()
            self.assertTrue(j.worker.command["finish"])
            j.worker.finished.emit()
            auto.assert_not_called()
            jog.assert_not_called()
            setup.assert_not_called()

    def test_session_measurements_unlock_length_only(self):
        from run_main import QDialog
        from src.planning.measurements import FIELDS
        cfg = settings(**dict.fromkeys(FIELDS))
        m = self.panel(cfg).main
        self.assertEqual(m.steps.current, 1)
        self.assertIs(m.steps.action, m.measure)
        with patch("run_main.MeasurementDialog") as dialog:
            dialog.return_value.exec_.return_value = QDialog.Rejected
            m.measure.click()
            self.assertFalse(m.length.isEnabled())
            measured = settings(maze_seed=87, block_height_mm=25.251)
            dialog.return_value.exec_.return_value = QDialog.Accepted
            dialog.return_value.values = {key: measured[key] for key in FIELDS}
            m.measure.click()
        self.assertTrue(m.board.isVisible() and m.length.isEnabled())
        self.assertEqual(m.steps.current, 2)
        self.assertEqual((m.seed.currentData(), m.block.value()), (87, 25.251))
        self.assertFalse(m.action.isEnabled() or m.speed.isEnabled())
        self.assertIsNone(m.worker)
        self.assertIsNone(cfg["maze_seed"])

    def test_confirm_lift_replan_and_manual_switch(self):
        from run_main import QMessageBox
        from src.robot.real_maze import RealMazeWorker
        w = self.panel(settings())
        m, arm = w.main, Mock()
        self.assertFalse(m.action.isEnabled())
        m.length.setValue(150)
        with patch.object(RealMazeWorker, "start") as start, patch.object(
                QMessageBox, "question", return_value=QMessageBox.No) as ask:
            m.action.click()
            start.assert_not_called()
            self.assertIsNone(m.run.pending)
            ask.return_value = QMessageBox.Yes
            m.action.click()
            worker = m.worker
            self.assertFalse(m.test_button.isEnabled())

            def verify():
                self.assertTrue(m.confirm.isVisible())
                self.assertEqual(m.steps.current, 3)
                self.assertFalse(m.measure.isEnabled())
                self.assertFalse(m.gripped)
                self.assertEqual(arm.move.call_count, 1)
                self.assertEqual(arm.move.call_args.args[0].name, "파지점 접근")
                m.confirm.click()

            arm.poll_holding.side_effect = verify
            with patch.object(worker, "_observe"):
                worker._execute(arm, [])
            arm.preflight.assert_called_once_with(m.frame.ready, (0, 0, 1))
            arm.close_handle.assert_called_once()
            self.assertLess(dist(arm.close_handle.call_args.args[0], m.cfg["pickup_tcp_mm_deg"]), 1e-8)
            self.assertTrue(worker.confirmed.is_set())
            self.assertEqual(m.steps.current, 4)
            self.assertEqual(arm.move.call_args.args[0].name, "입구 이송")
            worker.reached = m.motion.poses[-1]
            worker.finished.emit()
            self.assertTrue(m.ready and m.gripped)
            self.assertEqual(m.steps.current, 5)
            self.assertFalse(m.grid.isEnabled() or m.seed.isEnabled() or m.length.isEnabled())
            self.assertEqual(m.speed.value(), 10)
            m.select("B2")
            m.action.click()
            drive = m.worker
            self.assertEqual(m.steps.current, 6)
            arm.reset_mock()
            with patch.object(drive, "_observe"):
                drive._execute(arm, [])
            arm.preflight.assert_called_once_with((401, 102, 186, 0, 180, 0), (1, 0, 0))
            arm.close_handle.assert_not_called()
            self.assertEqual(len(m.path)-1, arm.move.call_count)
            self.assertTrue(all(x.args[0].end[2] == 186 for x in arm.move.call_args_list))
            drive.reached = m.motion.poses[-1]
            drive.finished.emit()
            self.assertEqual(m.run.current, "B2")
            m.test_button.click()
            w.jog.auto_button.click()
            self.assertFalse(m.ready)

    def test_no_lift_on_cancel_or_fault(self):
        from src.robot.real_maze import RealMazeWorker
        run, motion = prepared(settings())
        worker = RealMazeWorker(run.cfg, motion, None, run.frame)
        arm = Mock()
        arm.poll_holding.side_effect = InterruptedError("중단")
        with self.assertRaises(InterruptedError):
            worker._execute(arm, [])
        self.assertEqual(arm.move.call_count, 1)
        self.assertIsNone(worker.reached)
        arm.reset_mock()
        arm.preflight.side_effect = RuntimeError("TCP 불일치")
        with self.assertRaises(RuntimeError):
            worker._execute(arm, [])
        arm.move.assert_not_called()
        arm.close_handle.assert_not_called()


@unittest.skipUnless(find_spec("dsr_msgs2") and find_spec("rclpy"), "ws_dsr 필요")
class RealOutputTest(unittest.TestCase):
    def test_stop_requires_a_sent_command_in_this_leg(self):
        from src.robot.real_maze import RealMazeWorker
        run, motion = prepared(settings())
        for sent in (False, True):
            worker = RealMazeWorker(run.cfg, motion, None, run.frame)
            arm = Mock()
            def fail(part, trace):
                if sent:
                    trace.append(("published",))
                raise RuntimeError("이동 중단")
            arm.move.side_effect = fail
            arm.stop.return_value = False
            with patch("rclpy.init"), patch("rclpy.create_node"), patch("rclpy.try_shutdown"), \
                    patch.object(worker, "_arm", return_value=arm), patch("src.robot.doosan.write_trace"), \
                    self.assertLogs(level="ERROR"):
                worker.run()
            self.assertEqual(arm.stop.call_count, int(sent))
            self.assertEqual("정지 요청 실패" in worker.error, sent)
            self.assertIsNone(worker.reached)
            arm.close_handle.assert_not_called()

    def test_c1_close_and_failed_readback(self):
        from src.robot.c1_auto import C1AutoArm, srv
        node = Mock()
        node.get_namespace.return_value = "/dsr01"
        node.context.get_domain_id.return_value = 182
        with self.assertRaises(RuntimeError):
            C1AutoArm(node, settings())
        node.create_publisher.assert_not_called()
        node.context.get_domain_id.return_value = 10
        arm = C1AutoArm(node, settings())
        arm.expected = (0, 0, 1)
        arm.motion_publishers = Mock(return_value=[node.get_fully_qualified_name()])
        arm.call, arm.settled, arm.check_session = Mock(), Mock(), Mock()
        arm.outputs = Mock(return_value=(0, 0, 1))
        with self.assertRaisesRegex(RuntimeError, "초기화"):
            arm.close_handle("pickup")
        setter = srv.SetCtrlBoxDigitalOutput
        clear = [call(setter, index=i, value=0) for i in (1, 2, 3)]
        self.assertEqual(arm.call.call_args_list, clear)
        arm.call.reset_mock()
        arm.outputs.return_value = (0, 0, 0)
        with patch("src.robot.c1_auto.monotonic", side_effect=[1., 3.]):
            arm.close_handle("pickup")
        self.assertEqual(arm.call.call_args_list, clear + [call(setter, index=1, value=1)])
        self.assertEqual(arm.expected, (1, 0, 0))
        with self.assertRaises(RuntimeError):
            arm.close_handle("pickup")
