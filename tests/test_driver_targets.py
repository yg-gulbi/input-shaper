"""드라이버 선택과 충돌 차단 검사. ROS 노드와 그래프는 모두 모의 객체로 대체한다."""
from importlib.util import find_spec
import os
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, call, patch

from src.robot.network import configure_virtual


class LocalDriverTest(unittest.TestCase):
    @patch.dict(os.environ, ROS_DOMAIN_ID="182", ROS_DISCOVERY_SERVER=";192.0.2.1:11811",
                ROS_SUPER_CLIENT="TRUE", ROS_STATIC_PEERS="192.0.2.2", FASTDDS_DEFAULT_PROFILES_FILE="shared.xml")
    def test_sodvir_local_only(self):
        original = dict(horizontal_speed_mm_s=90., remote_ros={"domain_id": 10})
        cfg = configure_virtual(original, sodvir=True)
        self.assertTrue(cfg["sodvir"])
        self.assertEqual(cfg["robot_namespace"], "/dsr01")
        self.assertEqual(cfg["horizontal_speed_mm_s"], 40.)
        self.assertIsNone(cfg["remote_ros"])
        self.assertEqual(original["remote_ros"], {"domain_id": 10})
        self.assertEqual(os.environ["ROS_DOMAIN_ID"], "10")
        self.assertEqual(os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"], "LOCALHOST")
        for key in ("ROS_DISCOVERY_SERVER", "ROS_SUPER_CLIENT", "ROS_STATIC_PEERS", "FASTDDS_DEFAULT_PROFILES_FILE"):
            self.assertNotIn(key, os.environ)


@unittest.skipUnless(find_spec("rclpy") and find_spec("dsr_msgs2"), "ws_dsr 필요")
class DriverTargetTest(unittest.TestCase):
    def setUp(self):
        from src.robot import doosan

        self.srv = doosan.srv
        spin = patch.object(doosan.rclpy, "spin_once")
        spin.start()
        self.addCleanup(spin.stop)
        self.node = Mock()
        self.node.create_client.side_effect = lambda cls, name: Mock(srv_name=name)
        self.node.context.get_domain_id.return_value = 10
        self.node.get_node_names_and_namespaces.return_value = [("dsr_controller2", "/dsr01")]
        self.node.count_services.return_value = 1
        self.node.get_service_names_and_types_by_node.side_effect = lambda *args: [
            (c.args[1], []) for c in self.node.create_client.call_args_list]
        self.topic = "/dsr01/dsr_controller2/servol_stream"
        self.target = SimpleNamespace(node_name="dsr_controller2", node_namespace="/dsr01",
                                      topic_type="dsr_msgs2/msg/ServolStream")
        self.node.get_subscriptions_info_by_topic.return_value = [self.target]
        self.node.get_publishers_info_by_topic.return_value = []
        self.status = doosan.DriverStatus(self.node, "/dsr01")
        self.reply = SimpleNamespace(success=True, robot_system=1, robot_state=1,
                                     task_pos_info=[SimpleNamespace(data=[300, 0, 239, 0, 180, 0])])
        self.status.call = Mock(return_value=self.reply)

    def test_real_and_virtual_probes_read_only(self):
        for virtual in (False, True):
            self.reply.robot_system = int(virtual)
            self.status.call.reset_mock()
            report = self.status.check_target(virtual)
            self.assertIn(self.topic, report)
            self.assertIn("가상" if virtual else "실기", report)
            self.assertEqual(self.status.call.call_args_list,
                             [call(self.srv.GetRobotSystem), call(self.srv.GetRobotState),
                              call(self.srv.GetCurrentPosx, ref=0)])
        self.node.get_subscriptions_info_by_topic.assert_called_with(self.topic)
        self.assertTrue(all(cls.__name__.startswith("Get") for cls in self.status.clients))
        self.node.create_publisher.assert_not_called()

    def test_target_mismatch_both_directions(self):
        for virtual in (False, True):
            self.reply.robot_system = int(not virtual)
            self.status.call.reset_mock()
            with self.assertRaises(RuntimeError):
                self.status.check_target(virtual)
            self.status.call.assert_called_once_with(self.srv.GetRobotSystem)
        self.node.create_publisher.assert_not_called()

    def test_missing_wrong_or_ambiguous_subscription(self):
        wrong = SimpleNamespace(node_name="dsr_controller2", node_namespace="/dsr01",
                                topic_type="std_msgs/msg/String")
        for targets in ([], [wrong], [self.target, self.target]):
            self.node.get_subscriptions_info_by_topic.return_value = targets
            with patch("src.robot.doosan.monotonic", side_effect=[0., 0., 7.]):
                with self.assertRaises(TimeoutError):
                    self.status.check_target(True)
        self.status.call.assert_not_called()
        self.node.create_publisher.assert_not_called()

    def test_missing_and_duplicate_controller(self):
        self.node.get_node_names_and_namespaces.return_value = []
        with patch("src.robot.doosan.monotonic", side_effect=[0., 0., 7.]):
            with self.assertRaises(TimeoutError):
                self.status.check_target(True)
        self.node.get_node_names_and_namespaces.return_value = [("dsr_controller2", "/dsr01")] * 2
        with self.assertRaisesRegex(RuntimeError, "중복"):
            self.status.check_target(True)
        self.status.call.assert_not_called()
        self.node.create_publisher.assert_not_called()

    def test_competing_publisher_or_busy_driver(self):
        self.node.get_publishers_info_by_topic.return_value = [
            SimpleNamespace(node_namespace="/dsr01", node_name="scraper_pick")]
        with self.assertRaisesRegex(RuntimeError, "/dsr01/scraper_pick"):
            self.status.check_target(True)
        self.node.get_publishers_info_by_topic.return_value = []
        self.reply.robot_state = 2
        with self.assertRaises(RuntimeError):
            self.status.check_target(True)
        self.node.create_publisher.assert_not_called()

    @patch.dict(os.environ)
    def test_sodvir_rechecks_system_before_any_home_or_stream(self):
        from src.simulation.arm import VirtualArm

        cfg = configure_virtual(dict(horizontal_speed_mm_s=10.), sodvir=True)
        arm = VirtualArm(self.node, cfg)
        arm.pub.topic_name = self.topic
        arm.pub.get_subscription_count.return_value = 1
        self.node.get_fully_qualified_name.return_value = "/dsr01/pendulum_jog"
        self.node.get_publishers_info_by_topic.return_value = [
            SimpleNamespace(node_name="pendulum_jog", node_namespace="/dsr01")]
        self.reply.robot_system = 0
        arm.call = Mock(return_value=self.reply)
        with self.assertRaisesRegex(RuntimeError, "가상 모드"):
            arm.ready()
        arm.call.assert_called_once_with(self.srv.GetRobotSystem)
        arm.pub.publish.assert_not_called()
