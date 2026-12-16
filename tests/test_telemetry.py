"""실제 장비, ROS 그래프, 제어 토픽 없이 수신과 판정 시각을 분리해 검증한다."""

import csv
from importlib.util import find_spec
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
from types import SimpleNamespace as Obj
import unittest
from unittest.mock import Mock, patch


@unittest.skipUnless(find_spec("rclpy") and find_spec("dsr_msgs2"), "ws_dsr 필요")
class TelemetryTest(unittest.TestCase):
    def setUp(self):
        from rclpy.task import Future
        from src.robot import c1, doosan, telemetry

        self.Future, self.c1, self.driver, self.telemetry = Future, c1, doosan, telemetry
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.csv = Path(folder.name) / "diagnostics.csv"
        cfg = dict(robot_namespace="/dsr01", horizontal_speed_mm_s=40., acceleration_mm_s2=80.,
                   _diagnostics_folder=folder.name)
        self.arm = c1.C1Arm(Mock(), cfg)
        self.addCleanup(self.arm.close)
        self.arm.expected = (0, 0, 1)

    def rows(self):
        self.arm.close()
        with self.csv.open() as fp:
            return list(csv.DictReader(fp))

    def test_distinct_read_only_executor_shutdown(self):
        sensing, executor, started = Mock(), Mock(), Event()
        executor.spin_once.side_effect = lambda timeout_sec: started.set()
        with patch.object(self.c1.C1Status, "connect"), \
                patch.object(self.telemetry.rclpy, "create_node", return_value=sensing), \
                patch.object(self.telemetry, "SingleThreadedExecutor", return_value=executor):
            self.arm.connect()
            self.assertTrue(started.wait(1))
            self.arm.close()
        self.assertEqual([c.args[0].__name__ for c in sensing.create_client.call_args_list],
                         ["GetCtrlBoxDigitalOutput", "GetCurrentPosx", "GetCurrentVelx"])
        sensing.create_publisher.assert_not_called()
        executor.shutdown.assert_called_once()
        sensing.destroy_node.assert_called_once()

    def output_request(self):
        future = self.Future()
        client = self.arm.clients[self.c1.srv.GetCtrlBoxDigitalOutput]
        client.call_async.side_effect = [future, self.Future()]
        with patch.object(self.c1, "monotonic", return_value=1.):
            self.arm.check_feedback()
        return future

    def test_timely_output_later_checked_and_no_reply_next_channel(self):
        future = self.output_request()
        with patch.object(self.telemetry, "monotonic", return_value=1.249):
            future.set_result(Obj(success=True, value=0))
        with patch.object(self.c1, "monotonic", return_value=1.260):
            self.arm.check_feedback()
        with patch.object(self.c1, "monotonic", return_value=1.52), self.assertRaisesRegex(TimeoutError, "DO2"):
            self.arm.check_feedback()
        rows = self.rows()
        self.assertEqual((rows[1]["completion_seen_s"], rows[1]["checked_s"]), ("1.249", "1.26"))
        self.assertEqual(rows[3]["result"], "timeout")

    def test_late_output_is_rejected_even_if_done(self):
        future = self.output_request()
        with patch.object(self.telemetry, "monotonic", return_value=1.251):
            future.set_result(Obj(success=True, value=0))
        with patch.object(self.c1, "monotonic", return_value=1.260), self.assertRaisesRegex(TimeoutError, "DO1"):
            self.arm.check_feedback()
        self.assertEqual(self.rows()[1]["result"], "timeout")

    def test_early_output_mismatch_is_rejected(self):
        future = self.output_request()
        with patch.object(self.telemetry, "monotonic", return_value=1.230):
            future.set_result(Obj(success=True, value=1))
        with patch.object(self.c1, "monotonic", return_value=1.260), self.assertRaisesRegex(RuntimeError, "출력 불일치"):
            self.arm.check_feedback()
        self.assertEqual(self.rows()[1]["result"], "mismatch")

    def test_position_fault_captured_before_raise_and_trace_unchanged(self):
        arm, driver = self.arm, self.driver
        arm.settled = arm.check_session = arm.check_feedback = Mock()
        arm.pub.get_subscription_count.return_value = 1
        ref = (0.,) * 6
        actual = (0., -5.317, 0., 0., 0., 0.)
        sample = arm.clients[driver.srv.GetCurrentPosx].call_async.return_value
        sample.result.return_value = Obj(success=True, task_pos_info=[Obj(data=actual)])
        trace = []
        part = Obj(name="left", start=ref, end=None, speed=40., acceleration=80.)
        with patch.object(driver.rclpy, "spin_once"), patch.object(driver, "monotonic", return_value=1.), \
                patch.object(driver, "timed_samples", return_value=[(0., ref), (.01, ref)]), \
                self.assertLogs(level="ERROR"), self.assertRaisesRegex(RuntimeError, "5.32 mm"):
            arm.move(part, trace)
        self.assertEqual(len(trace[0]), 17)
        rows = self.rows()
        self.assertEqual(rows[0]["publish_begin_s"], "1.0")
        self.assertEqual(rows[0]["publish_end_s"], "1.0")
        self.assertEqual((rows[-1]["result"], rows[-1]["actual_y"]), ("tracking", "-5.317"))

    def test_position_request_failure_preserves_first_sent_sample(self):
        driver = self.driver
        ref = (0.,) * 6
        part = Obj(name="left", start=ref, end=None, speed=10., acceleration=80.)
        for arm in (self.arm, driver.ArmStream(Mock(), {"robot_namespace": "/shaper_sim"})):
            arm.settled = arm.check_session = arm.check_feedback = Mock()
            arm.pub.get_subscription_count.return_value = 1
            arm.clients[driver.srv.GetCurrentPosx].call_async.side_effect = RuntimeError("request failure")
            trace = []
            with patch.object(driver.rclpy, "spin_once"), patch.object(driver, "monotonic", return_value=1.), \
                    patch.object(driver, "timed_samples", return_value=[(0., ref)]), \
                    self.assertRaisesRegex(RuntimeError, "request failure"):
                arm.move(part, trace)
            arm.pub.publish.assert_called_once()
            self.assertEqual(len(trace), 1)
            self.assertEqual(trace[0][4:10], ref)
        self.assertEqual([row["result"] for row in self.rows()], ["ok", "request_failed"])

    def test_auto_close_cancels_open_read_before_writes_and_checks_closed(self):
        from src.robot.c1_auto import C1AutoArm, OPEN, CLOSED
        node = Mock()
        node.get_namespace.return_value = "/dsr01"
        node.context.get_domain_id.return_value = 10
        cfg = dict(robot_namespace="/dsr01", remote_ros={"domain_id": 10}, jog_gripper="c1_do",
                   tcp_name="GripperDA_v1", tool_name="Tool Weight", tracking_limit_mm=2.)
        arm = C1AutoArm(node, cfg)
        self.addCleanup(arm.close)
        arm.expected = OPEN
        pending = arm.pending_do = self.Future()
        arm.environment = Mock()
        arm.motion_publishers = Mock(return_value=[node.get_fully_qualified_name()])
        arm.outputs = Mock(side_effect=[OPEN, (0, 0, 0), CLOSED, CLOSED])
        arm.call = Mock(side_effect=lambda *a, **kw: self.assertTrue(pending.cancelled()))
        with patch.object(self.driver.ArmStream, "settled"), patch.object(self.driver.ArmStream, "check_session"), \
                patch("src.robot.c1_auto.monotonic", side_effect=[0., 2.]):
            arm.close_handle("pickup")
        self.assertEqual(arm.call.call_count, 4)
        self.assertEqual(arm.expected, CLOSED)
        self.assertEqual(arm.outputs.call_count, 4)

    def test_velocity_is_measured_acceleration_is_estimated(self):
        samples = self.telemetry.VelocitySamples(self.arm.diagnostics)
        client = Mock()
        for tick, start, vx in ((5, 1., 1.), (15, 1.1, 3.)):
            future = client.call_async.return_value = self.Future()
            with patch.object(self.telemetry, "monotonic", return_value=start):
                samples.tick(tick, client)
            with patch.object(self.telemetry, "monotonic", return_value=start+.01):
                future.set_result(Obj(success=True, vel=(vx, 0., 0., 0., 0., 0.)))
                samples.tick(tick+1, client)
        first, second = self.rows()
        self.assertEqual(first["estimated_acc_x"], "")
        self.assertEqual(second["vel_x"], "3.0")
        self.assertAlmostEqual(float(second["estimated_acc_x"]), 20.)

    def test_driver_limits_explicit_bounded_and_horizontal_only(self):
        part = Obj(name="forward", speed=10., acceleration=80.)
        self.assertEqual(self.arm.servo_command(part).vel[0], 10.)
        limits = self.arm.cfg["servol_limits"] = dict(speed_mm_s=15., acceleration_mm_s2=80.)
        self.assertEqual(self.arm.servo_command(part).vel[0], 15.)
        part.name = "lift"
        self.assertEqual(self.arm.servo_command(part).vel[0], 10.)
        part.name = "left"
        for value in (0., float("nan"), True, 40.1):
            limits["speed_mm_s"] = value
            with self.assertRaises(ValueError):
                self.arm.servo_command(part)
