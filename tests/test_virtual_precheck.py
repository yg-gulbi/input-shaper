"""가상 팔의 도달 범위와 준비 자세 확인. ROS 노드나 제어기를 실행하지 않는다."""
from importlib.util import find_spec
import json
import os
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from src.simulation.maze_motion import MazeMotion
from src.trajectory.maze_run import MazeRun


@unittest.skipUnless(find_spec("PyQt5"), "Qt 필요")
class ReachTest(unittest.TestCase):
    def test_ui_allows_length_correction_before_connecting(self):
        from run_main import QApplication, CONFIG, MainWindow
        from src.simulation.maze_arm import VirtualMazeWorker
        self.app = QApplication.instance() or QApplication(["test", "-platform", "offscreen"])
        w = MainWindow(dict(json.loads(CONFIG.read_text()), robot_namespace="/dsr01"), virtual=True)
        self.addCleanup(w.close)
        w.length.setValue(1000)
        with patch.object(VirtualMazeWorker, "start") as start, self.assertLogs(level="ERROR"):
            w.action.click()
            start.assert_not_called()
        self.assertIn("1042 mm", w.hint.text())
        self.assertTrue(w.length.isEnabled() and not w.run.interrupted)
        self.assertIsNone(w.run.pending)
        w.length.setValue(150)
        self.assertNotIn("1042 mm", w.hint.text())
        self.assertTrue(w.action.isEnabled())

    def test_long_string_reports_height_before_connection(self):
        from src.simulation.maze_arm import check_virtual_reach
        cfg = json.loads((Path(__file__).resolve().parents[1] / "config/main.json").read_text())
        run = MazeRun(cfg)
        run.prepare(1000., 25.)
        with self.assertRaisesRegex(ValueError, "도달 범위.*1000 mm.*1042 mm"):
            check_virtual_reach(cfg, MazeMotion(run, [0.] * 4))
        run = MazeRun(cfg)
        run.prepare(150., 25.)
        motion = MazeMotion(run, [0.] * 4)
        check_virtual_reach(cfg, motion)
        with self.assertRaisesRegex(ValueError, "도달 범위"):
            check_virtual_reach(dict(cfg, virtual_tool_offset_mm=1000.), motion)


@unittest.skipUnless(find_spec("dsr_msgs2") and find_spec("rclpy"), "ws_dsr 필요")
class VirtualHomeTest(unittest.TestCase):
    def setUp(self):
        from src.robot.network import configure_virtual
        from src.simulation.arm import VirtualArm, srv
        env = patch.dict(os.environ)
        env.start()
        self.addCleanup(env.stop)
        node = Mock()
        node.context.get_domain_id.return_value = 182
        self.arm = VirtualArm(node, configure_virtual({"horizontal_speed_mm_s": 10.}))
        self.arm._wait_for_controller = self.arm.check_session = self.arm.poll_holding = Mock()
        self.arm.settled, self.arm.stop = Mock(), Mock()
        self.srv = srv
        self.final = (368., 6.25, 425., 45., 180., 45.)
        self.stale = (368.174469, 6.25, 425.265564, 0., 179.917343, 0.)
        self.joints = iter(([0.]*6,))
        self.arm.call = Mock(side_effect=self.reply)

    def reply(self, cls, **fields):
        if cls is self.srv.GetCurrentPosj:
            return SimpleNamespace(pos=next(self.joints, [0., 0., 90., 0., 90., 0.]))
        if cls is self.srv.GetCurrentPosx:
            return SimpleNamespace(success=True, task_pos_info=[SimpleNamespace(data=next(self.poses))])
        return SimpleNamespace(robot_state=1, vel=[0.]*6)

    def test_stale_tcp_does_not_become_home_target(self):
        self.poses = iter([self.stale] + [self.final]*3)
        self.assertEqual(self.arm.ready(), self.final)
        self.arm.settled.assert_called_once_with(self.final)
        self.arm.stop.assert_not_called()
        self.assertEqual(sum(c.args[0] is self.srv.MoveJoint for c in self.arm.call.call_args_list), 1)
        self.arm.pub.publish.assert_not_called()

    def test_unstable_tcp_stops_before_new_motion(self):
        self.poses = iter([self.stale, self.final, self.stale])
        with patch("src.simulation.arm.monotonic", side_effect=[0., 1., 2., 3., 11.]):
            with self.assertRaisesRegex(TimeoutError, "TCP 정지"):
                self.arm.ready()
        self.arm.stop.assert_called_once()
        self.arm.settled.assert_not_called()
        self.arm.pub.publish.assert_not_called()
