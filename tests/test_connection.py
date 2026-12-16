"""ROS 2 인터페이스만 import한다. 하드웨어나 ROS 그래프는 사용하지 않는다."""

from importlib.util import find_spec
import os
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

from src.robot.network import configure_remote, configure_virtual


class NetworkTest(unittest.TestCase):
    @patch.dict(os.environ, ROS_DOMAIN_ID="10", ROS_DISCOVERY_SERVER=";192.0.2.1:11811",
                ROS_STATIC_PEERS="192.0.2.2", FASTDDS_DEFAULT_PROFILES_FILE="remote.xml")
    def test_virtual_does_not_inherit_remote(self):
        cfg = dict(robot_namespace="/dsr01", horizontal_speed_mm_s=40.)
        sim = configure_virtual(cfg)
        self.assertEqual((sim["robot_namespace"], sim["horizontal_speed_mm_s"]), ("/shaper_sim", 40.))
        self.assertEqual(configure_virtual(dict(cfg, horizontal_speed_mm_s=100.))["horizontal_speed_mm_s"], 40.)
        self.assertEqual((cfg["robot_namespace"], cfg["horizontal_speed_mm_s"]), ("/dsr01", 40.))
        self.assertEqual(os.environ["ROS_DOMAIN_ID"], "182")
        self.assertEqual(os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"], "LOCALHOST")
        for key in ("ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS", "FASTDDS_DEFAULT_PROFILES_FILE"):
            self.assertNotIn(key, os.environ)

    @patch.dict(os.environ)
    def test_server_and_direct(self):
        cfg = {"robot_namespace": "/test/dsr01", "remote_ros": {"domain_id": 12,
               "discovery_server": ";192.0.2.1:11811"}}
        configure_remote(cfg)
        self.assertEqual(os.environ["ROS_DISCOVERY_SERVER"], ";192.0.2.1:11811")
        self.assertEqual(os.environ["ROS_SUPER_CLIENT"], "TRUE")
        cfg["remote_ros"]["driver_pc_ip"] = "192.0.2.2"
        with self.assertRaises(ValueError):
            configure_remote(cfg)
        cfg["remote_ros"]["discovery_server"] = None
        configure_remote(cfg)
        self.assertNotIn("ROS_DISCOVERY_SERVER", os.environ)
        self.assertEqual(os.environ["ROS_STATIC_PEERS"], "192.0.2.2")
        self.assertEqual(os.environ["ROS_DOMAIN_ID"], "12")


@unittest.skipUnless(all(find_spec(name) for name in ("rclpy", "dsr_msgs2", "onrobot_rg_msgs")),
                     "ws_dsr/install/setup.bash 필요")
class ConnectionTest(unittest.TestCase):
    def setUp(self):
        from src.robot import doosan

        self.driver = doosan
        self.node = Mock()
        self.node.create_client.side_effect = lambda cls, path: Mock(srv_name=path)
        self.reader = doosan.DoosanStatus(self.node, "/dsr01")
        self.node.get_node_names_and_namespaces.return_value = [
            ("dsr_controller2", "/dsr01"), (doosan.RG2_NODE, "/dsr01")]
        self.node.count_services.return_value = 1
        self.node.get_service_names_and_types_by_node.return_value = [
            (client.srv_name, []) for client in self.reader.clients.values()
        ] + [("/onrobot/sendCommand", [])]
        self.publishers = {"/onrobot_joint_states": [
            SimpleNamespace(node_name=doosan.RG2_NODE, node_namespace="/dsr01")]}
        self.node.get_publishers_info_by_topic.side_effect = lambda name: self.publishers.get(name, [])
        self.reader.feedback(SimpleNamespace(name=["finger_joint"], position=[0.0], effort=[0.0]))
        self.reply = SimpleNamespace(robot_system=0, robot_mode=1, robot_state=1, info="test_tcp",
                                     task_pos_info=[SimpleNamespace(data=[300, 0, 239, 0, 180, 0])],
                                     success=True)
        self.reader.call = Mock(return_value=self.reply)
        spin = patch.object(doosan.rclpy, "spin_once")
        spin.start()
        self.addCleanup(spin.stop)

    def test_only_getters_and_no_motion_publisher(self):
        ok, report = self.reader.snapshot()
        self.assertTrue(ok, report)
        self.assertIn("300.00, 0.00, 239.00", report)
        self.node.create_publisher.assert_not_called()
        self.assertEqual({cls.__name__ for cls in self.reader.clients},
                         {"GetRobotSystem", "GetRobotMode", "GetRobotState", "GetCurrentTcp", "GetCurrentPosx"})
        self.assertEqual(self.reader.call.call_count, 5)

    def test_width_driver_jog_has_no_gripper_command_client(self):
        arm = self.driver.Doosan(self.node, dict(robot_namespace="/dsr01",
                                 rg2_hold_range_mm=[20., 24.]), jog_only=True)
        self.assertNotIn(self.driver.SetCommand, arm.clients)
        arm.width_at, arm.busy, arm.width = self.driver.monotonic(), False, 100.
        arm.check_feedback(holding=True)
        arm.width = 23.
        with self.assertRaises(RuntimeError):
            arm.check_feedback(holding=True)

    @patch.dict(os.environ)
    def test_virtual_rejects_other_domain_namespace_or_hardware(self):
        from src.simulation.arm import VirtualArm

        cfg = configure_virtual(dict(horizontal_speed_mm_s=10.))
        self.node.context.get_domain_id.return_value = 10
        with self.assertRaises(RuntimeError):
            VirtualArm(self.node, cfg)
        self.node.context.get_domain_id.return_value = 182
        with self.assertRaises(RuntimeError):
            VirtualArm(self.node, dict(cfg, robot_namespace="/dsr01"))
        self.node.create_publisher.assert_not_called()
        self.node.reset_mock()
        arm = VirtualArm(self.node, cfg)
        self.assertNotIn(self.driver.SetCommand, arm.clients)
        for call in self.node.create_subscription.call_args_list:
            self.assertTrue(call.args[1].startswith("/shaper_sim/"))
        arm.call = Mock(return_value=self.reply)
        with patch.object(self.driver.ArmStream, "check_session"):
            with self.assertRaisesRegex(RuntimeError, "가상 모드"):
                arm.check_session()
            self.reply.robot_system = 1
            arm.check_session()
        arm.pub.publish.assert_not_called()

    @patch.dict(os.environ)
    def test_virtual_waits_for_graph_after_endpoints_match(self):
        from src.simulation.arm import VirtualArm

        cfg = configure_virtual(dict(horizontal_speed_mm_s=10.))
        self.node.context.get_domain_id.return_value = 182
        arm = VirtualArm(self.node, cfg)
        owner = ("dsr_controller2", "/shaper_sim")
        services = [(c.srv_name, []) for c in arm.clients.values()]
        target = SimpleNamespace(node_name=owner[0], node_namespace=owner[1])
        unknown = SimpleNamespace(node_name="_NODE_NAME_UNKNOWN_", node_namespace="_NODE_NAMESPACE_UNKNOWN_")
        self.node.get_node_names_and_namespaces.side_effect = [[], [owner], [owner], [owner], [owner]]
        self.node.get_service_names_and_types_by_node.side_effect = [[], services, services, services]
        self.node.get_subscriptions_info_by_topic.side_effect = [[unknown], [unknown], [target], [target]]
        arm.pub.get_subscription_count.return_value = 1
        self.node.get_fully_qualified_name.return_value = "/shaper_sim/pendulum_jog"
        self.publishers[arm.base + "servol_stream"] = [
            SimpleNamespace(node_name="pendulum_jog", node_namespace=arm.ns)]
        arm.call = Mock(return_value=SimpleNamespace(robot_system=1, robot_state=1, pos=[1.]*6,
                         success=True, task_pos_info=self.reply.task_pos_info))
        arm.settled = Mock()
        self.assertEqual(arm.ready(), (300, 0, 239, 0, 180, 0))
        self.assertEqual(self.driver.rclpy.spin_once.call_count, 4)
        self.assertEqual([c.args[0].__name__ for c in arm.call.call_args_list],
                         ["GetRobotSystem", "GetRobotState", "GetCurrentPosj", "GetCurrentPosx"])
        arm.pub.publish.assert_not_called()

    @patch.dict(os.environ)
    def test_virtual_missing_or_duplicate_controller_never_commands(self):
        from src.simulation.arm import VirtualArm

        cfg = configure_virtual(dict(horizontal_speed_mm_s=10.))
        self.node.context.get_domain_id.return_value = 182
        arm = VirtualArm(self.node, cfg)
        arm.call = Mock()
        self.node.get_node_names_and_namespaces.return_value = []
        with patch("src.simulation.arm.monotonic", side_effect=[0., 0., 6.1]):
            with self.assertRaisesRegex(TimeoutError, "제어기 노드 이름"):
                arm.ready()
        self.node.get_node_names_and_namespaces.return_value = [("dsr_controller2", arm.ns)]*2
        self.node.get_service_names_and_types_by_node.return_value = [(c.srv_name, []) for c in arm.clients.values()]
        self.node.get_subscriptions_info_by_topic.return_value = [
            SimpleNamespace(node_name="dsr_controller2", node_namespace=arm.ns)]
        with self.assertRaisesRegex(RuntimeError, "중복"):
            arm.ready()
        arm.call.assert_not_called()
        arm.pub.publish.assert_not_called()

    @patch.dict(os.environ)
    def test_servo_tracking_settings_only_apply_in_simulation(self):
        from src.simulation.arm import VirtualArm

        cfg = configure_virtual(dict(horizontal_speed_mm_s=40.))
        self.node.context.get_domain_id.return_value = 182
        sim = VirtualArm(self.node, cfg)
        arm = self.driver.Doosan(self.node, {"robot_namespace": "/dsr01"})
        for speed, limits in [(5.5, (15., 160.)), (10., (15., 160.)),
                              (30., (45., 480.)), (40., (60., 640.))]:
            part = SimpleNamespace(speed=speed, acceleration=80.)
            virtual, real = sim.servo_command(part), arm.servo_command(part)
            self.assertEqual((virtual.vel[0], virtual.acc[0], virtual.time), (*limits, 0.1))
            self.assertEqual((real.vel[0], real.acc[0], real.time), (speed, 80., 0.))
        with self.assertRaises(ValueError):
            sim.servo_command(SimpleNamespace(speed=40.1, acceleration=80.))

    def test_motion_publisher_conflict(self):
        arm = self.driver.Doosan(self.node, {"robot_namespace": "/dsr01"})
        services = self.node.get_service_names_and_types_by_node.return_value
        services.extend((client.srv_name, []) for client in arm.clients.values())
        arm.pub.topic_name = arm.base + "servol_stream"
        self.node.get_subscriptions_info_by_topic.return_value = [
            SimpleNamespace(node_name="dsr_controller2", node_namespace="/dsr01")]
        self.node.get_fully_qualified_name.return_value = "/pendulum_jog"
        sources = [SimpleNamespace(node_name="pendulum_jog", node_namespace="/")]
        self.publishers[arm.pub.topic_name] = sources
        arm.check_session()
        sources.append(SimpleNamespace(node_name="other", node_namespace="/dsr01"))
        with self.assertRaisesRegex(RuntimeError, "단독 발행"):
            arm.check_session()
        ok, report = self.reader.snapshot()
        self.assertFalse(ok)
        self.assertIn("/dsr01/other", report)
        arm.pub.publish.assert_not_called()

    def test_timeout_preserves_other_replies(self):
        self.reader.call.side_effect = [self.reply] * 4 + [TimeoutError("위치 응답 시간 초과")]
        ok, report = self.reader.snapshot()
        self.assertFalse(ok)
        self.assertIn("test_tcp", report)
        self.assertIn("시간 초과", report)

    def test_virtual_stale_or_ambiguous_is_not_success(self):
        self.reply.robot_system = 1
        self.assertFalse(self.reader.snapshot()[0])
        self.reply.robot_system = 0
        self.reader.width_at -= 1
        self.assertFalse(self.reader.snapshot()[0])
        self.node.get_node_names_and_namespaces.return_value.append(("dsr_controller2", "/dsr01"))
        self.reader.call.reset_mock()
        self.assertFalse(self.reader.snapshot()[0])
        self.reader.call.assert_not_called()
