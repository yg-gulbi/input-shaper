"""C-1 실기 경로 회귀 검사. 실제 ROS 노드나 서비스를 만들지 않는다."""

from importlib.util import find_spec
import json
from pathlib import Path
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from src.trajectory.jog import JogPlan


def settings():
    return json.loads((Path(__file__).resolve().parents[1] / "config/straight.json").read_text())


class RegistrationTest(unittest.TestCase):
    @unittest.skipUnless(find_spec("PyQt5"), "Qt 필요")
    def test_tcp_steps_and_registration_invalidated_after_fault(self):
        from run_jog import QApplication, JogWindow, JogWorker, SetupWorker
        self.app = QApplication.instance() or QApplication(["test", "-platform", "offscreen"])
        w = JogWindow(settings(), None, execute=True, remote=True)
        self.addCleanup(w.close)
        w.link_blocked = True
        w.controls("ready")
        self.assertIs(w.steps.action, w.check)

        def query(tcp):
            with patch.object(w, "probe") as probe:
                probe.readAllStandardError.return_value = b""
                probe.readAllStandardOutput.return_value = json.dumps(dict(report="ok", tcp=tcp)).encode()
                w.check.click()
                self.assertIn("--panel", probe.start.call_args.args[1])
                w.check_finished(0, 0)

        query("FLAT PLATE")
        self.assertIs(w.steps.action, w.tcp_button)
        self.assertFalse(w.register_button.isEnabled())
        query("GripperDA_v1")
        self.assertIs(w.steps.action, w.register_button)
        self.assertFalse(w.tcp_button.isEnabled())
        with patch.object(SetupWorker, "start"), patch.object(JogWorker, "start"):
            w.register_button.click()
            w.setup_job.pose, w.setup_job.outputs = (300, 0, 200, 0, 180, 0), (0, 0, 1)
            w.setup_job.finished.emit()
            self.assertEqual(w.steps.current, 4)
            w.start_button.click()
            w.arrived(w.plan.ready)
            self.assertEqual(w.steps.current, 5)
            w.failure("TCP 추종 오차 초과 · 위치 5.16 mm > 한도 5 mm · 정지 요청 수락")
            w.ended()
        self.assertIsNone(w.outputs)
        self.assertIs(w.steps.action, w.check)
        self.assertFalse(w.start_button.isEnabled() or w.register_button.isEnabled())
        self.assertIn("5.16", w.warning.text())
        query("GripperDA_v1")
        self.assertTrue(w.register_button.isEnabled() and not w.start_button.isEnabled())

    def test_registered_pose_has_no_vertical_plan(self):
        cfg = settings()
        del cfg["lift_mm"], cfg["vertical_speed_mm_s"]
        start = (300., -10., 239., 171.8, 179.02, 172.32)
        plan = JogPlan.from_ready(cfg, start)
        self.assertTrue(plan.c1)
        self.assertEqual(plan.ready, start)
        self.assertFalse(plan.relative)
        self.assertFalse(hasattr(plan, "approach") or hasattr(plan, "lift"))
        with self.assertRaises(ValueError):
            plan.lower(start)
        with self.assertRaises(ValueError):
            JogPlan(cfg, execute=True)
        self.assertIsNone(cfg["pickup_tcp_mm_deg"])
        with self.assertRaises(ValueError):
            JogPlan.from_ready(dict(cfg, tcp_name="FLAT PLATE"), start)
        with self.assertRaises(ValueError):
            JogPlan.from_ready(cfg, [0, 0, float("nan"), 0, 0, 0])

    @unittest.skipUnless(find_spec("PyQt5"), "Qt 필요")
    def test_startup_and_confirmation_locks(self):
        from run_jog import QApplication, JogWindow, JogWorker, QLabel, QMessageBox

        app = QApplication.instance() or QApplication(["test", "-platform", "offscreen"])
        w = JogWindow(settings(), None, execute=True, remote=True)
        self.assertTrue(w.auto_button.text().startswith("main "))
        self.assertFalse(w.auto_button.isEnabled())
        self.assertTrue(any(label.text().startswith("test_mode ") for label in w.findChildren(QLabel)))
        self.assertFalse(w.start_button.isEnabled())
        self.assertTrue(w.tcp_button.isEnabled() and w.register_button.isEnabled())
        w.begin()
        self.assertIsNone(w.worker)
        with patch.object(w, "probe") as probe:
            probe.readAllStandardOutput.return_value = b"servo conflict"
            probe.readAllStandardError.return_value = b""
            w.check_finished(2, 0)
            self.assertFalse(w.tcp_button.isEnabled() or w.register_button.isEnabled())
            self.assertTrue(w.check.isEnabled())
            w.check_finished(0, 0)
            self.assertTrue(w.tcp_button.isEnabled() and w.register_button.isEnabled())
            self.assertFalse(w.start_button.isEnabled())
        with self.assertRaises(ValueError):
            JogWorker(w.plan, None, True)
        w.plan = JogPlan.from_ready(settings(), (300, 0, 239, 0, 180, 0))
        w.outputs = (1, 0, 0)
        w.controls("ready")
        with patch.object(JogWorker, "start") as start, patch.object(QMessageBox, "question") as ask:
            ask.return_value = QMessageBox.No
            w.start_button.click()
            start.assert_not_called()
            self.assertFalse(any(b.isEnabled() for b in w.arrows.values()))
            ask.return_value = QMessageBox.Yes
            w.start_button.click()
            start.assert_called_once()
            self.assertEqual(w.worker.outputs, (1, 0, 0))
            w.arrived(w.plan.ready)
            self.assertTrue(all(b.isEnabled() for b in w.arrows.values()))
            w.finish_button.click()
            self.assertIsNone(w.worker.commands.get_nowait())
        w.close()

    @unittest.skipUnless(find_spec("PyQt5"), "Qt 필요")
    def test_same_length_profile_for_both_outputs_and_no_grip_or_lower(self):
        from run_jog import QApplication, JogWindow, JogWorker, QMessageBox

        app = QApplication.instance() or QApplication(["test", "-platform", "offscreen"])
        for outputs in ((0, 0, 1), (1, 0, 0)):
            w = JogWindow(settings(), None, execute=True)
            w.plan = JogPlan.from_ready(settings(), (300, 0, 239, 0, 180, 0))
            w.outputs = outputs
            w.controls("ready")
            with patch.object(JogWorker, "start"), patch.object(
                    QMessageBox, "question", return_value=QMessageBox.Yes) as ask:
                w.begin()
                self.assertEqual(ask.call_count, outputs[0])
            w.arrived(w.plan.ready)
            for direction, length in zip(w.arrows, (150, 300, 450, 600)):
                w.length.setValue(length)
                w.press(direction)
                part = w.worker.commands.get_nowait()
                self.assertEqual(part.impulses, w.plan.profile("zvd", length)[1])
                w.release()
                w.arrived(w.plan.ready)
            w.worker.arm = Mock()
            w.finish()
            w.worker._commands()
            w.worker.arm.grip.assert_not_called()
            w.worker.arm.move.assert_not_called()
            w.worker.commands.put_nowait(Mock(name="lower"))
            with self.assertRaises(ValueError):
                w.worker._commands()
            w.worker.arm.move.assert_not_called()
            w.close()


@unittest.skipUnless(find_spec("rclpy") and find_spec("dsr_msgs2"), "ws_dsr 필요")
class ControlTest(unittest.TestCase):
    def test_tracking_fault_includes_distance_limit_and_reference_in_log(self):
        from src.robot import doosan
        reference = (508.64606, -204.47093, 147.49055, 171.79924, 179.02019, 172.31915)
        actual = (508.64639, -209.62744, 147.51472, 171.79918, 179.02347, 172.32442)
        self.arm.settled = self.arm.check_session = self.arm.check_feedback = Mock()
        self.arm.pub.get_subscription_count.return_value = 1
        sample = self.arm.clients[doosan.srv.GetCurrentPosx].call_async.return_value
        sample.done.return_value = True
        sample.result.return_value = SimpleNamespace(success=True, task_pos_info=[SimpleNamespace(data=actual)])
        part = SimpleNamespace(name="left", start=reference, end=None, speed=40., acceleration=80.)
        with patch.object(doosan.rclpy, "spin_once"), patch.object(doosan, "monotonic", return_value=1.), \
                patch.object(doosan, "timed_samples", return_value=[(0., reference), (.01, reference)]), \
                self.assertLogs(level="ERROR") as log, self.assertRaisesRegex(RuntimeError, "5.16 mm > 한도 5 mm"):
            self.arm.move(part, [])
        self.assertIn("target=", log.output[0])
        self.assertIn("actual=", log.output[0])
        self.arm.pub.publish.assert_called_once()

    def setUp(self):
        from src.robot import c1

        self.c1 = c1
        self.node = Mock()
        self.arm = c1.C1Arm(self.node, settings())

    def test_only_controller_clients_and_no_width_subscription(self):
        self.assertNotIn(self.c1.srv.SetCtrlBoxDigitalOutput, self.arm.clients)
        for call in self.node.create_client.call_args_list:
            self.assertTrue(call.args[1].startswith("/dsr01/dsr_controller2/"))
        for call in self.node.create_subscription.call_args_list:
            self.assertNotIn("onrobot", call.args[1])
        status = self.c1.C1Status(Mock(), "/dsr01")
        self.assertTrue(all(cls.__name__.startswith("Get") for cls in status.clients))
        status.node.create_publisher.assert_not_called()

    def test_preflight_rechecks_registered_outputs(self):
        self.arm.connect = Mock()
        self.arm.environment = Mock()
        self.arm.settled = Mock()
        self.arm.outputs = Mock(return_value=(0, 0, 1))
        ready = (300., 0., 239., 0., 180., 0.)
        with patch.object(self.c1.ArmStream, "check_session"):
            for bad in (None, (1, 0, 0), (1, 0, 1), (0, 0, 0), (0, 1, 0)):
                with self.assertRaises(RuntimeError):
                    self.arm.preflight(ready, bad)
            self.arm.settled.assert_not_called()
            self.arm.preflight(ready, (0, 0, 1))
            self.arm.settled.assert_called_once_with(ready)
        self.arm.pub.publish.assert_not_called()

    def test_status_allows_only_defined_outputs_and_registered_tcp_when_closed(self):
        reader = self.c1.C1Status(self.node, "/dsr01")
        reader.connect = Mock()
        reader.motion_publishers = Mock(return_value=[])
        reply = SimpleNamespace(success=True, robot_system=0, robot_mode=1, robot_state=1,
                                task_pos_info=[SimpleNamespace(data=[300, 0, 239, 0, 180, 0])])
        for tcp, outputs, allowed in [
            ("GripperDA_v1", (0, 0, 1), True), ("GripperDA_v1", (1, 0, 0), True),
            ("GripperDA_v1", (0, 0, 0), False), ("GripperDA_v1", (1, 0, 1), False),
            ("FLAT PLATE", (1, 0, 0), False), ("FLAT PLATE", (0, 0, 1), True),
        ]:
            reader.call = Mock(side_effect=[reply, reply, reply, SimpleNamespace(info=tcp),
                                            SimpleNamespace(info="Tool Weight"), reply])
            reader.outputs = Mock(return_value=outputs)
            ok, report = reader.snapshot()
            self.assertEqual(ok, allowed, report)

    def test_closed_allows_registration_but_not_tcp_switch(self):
        setup = self.c1.C1Setup(self.node, "/dsr01")
        setup.connect = setup.check_controller = Mock()
        setup.motion_publishers = Mock(return_value=[])
        setup.environment = Mock(return_value="GripperDA_v1")
        setup.outputs = Mock(return_value=(1, 0, 0))
        pose = (300., 0., 239., 0., 180., 0.)
        setup.call = Mock(return_value=SimpleNamespace(success=True, vel=[0.]*6,
                          task_pos_info=[SimpleNamespace(data=pose)]))
        with self.assertRaisesRegex(RuntimeError, "DO1"):
            setup.prepare(True)
        setup.call.assert_not_called()
        with patch.object(self.c1, "sleep"):
            self.assertEqual(setup.prepare(False), pose)
            self.assertEqual(setup.registered_outputs, (1, 0, 0))
            setup.outputs.side_effect = [(1, 0, 0), (0, 0, 1)]
            with self.assertRaisesRegex(RuntimeError, "변경"):
                setup.prepare(False)
        self.assertTrue(all(c.args[0].__name__.startswith("Get") for c in setup.call.call_args_list))

    def test_drop_and_timeout(self):
        self.arm.expected = (1, 0, 0)
        self.arm.pending_do = Mock()
        self.arm.pending_do.result.return_value = SimpleNamespace(success=True, value=0)
        with patch.object(self.c1, "monotonic", return_value=.02):
            with self.assertRaisesRegex(RuntimeError, "DO1"):
                self.arm.check_feedback(True)
        with patch.object(self.c1, "monotonic", return_value=.26):
            with self.assertRaises(TimeoutError):
                self.arm.check_feedback(True)

    def test_no_writes_if_wrong_tcp_or_cancelled(self):
        c1 = self.c1
        for switch in (False, True):
            setup = c1.C1Setup(self.node, "/dsr01", cancelled=lambda: True)
            with self.assertRaises(InterruptedError):
                setup.prepare(switch)
            for client in setup.clients.values():
                client.call_async.assert_not_called()
        self.arm.call = Mock(return_value=SimpleNamespace(
            robot_system=0, robot_state=1, robot_mode=1, info="Tool Weight"))
        with self.assertRaisesRegex(RuntimeError, "GripperDA_v1"):
            self.arm.environment()
        self.arm.pub.publish.assert_not_called()

    def test_competing_servo_blocks_tcp_switch(self):
        setup = self.c1.C1Setup(self.node, "/dsr01")
        setup.connect = Mock()
        setup.motion_publishers = Mock(return_value=["/dsr01/scraper_pick"])
        setup.call = Mock()
        with self.assertRaisesRegex(RuntimeError, "다른 ServoL"):
            setup.prepare(True)
        setup.call.assert_not_called()
