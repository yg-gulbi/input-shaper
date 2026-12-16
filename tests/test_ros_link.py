"""기본 검사는 무통신. 명시한 로컬 전용 환경에서만 DDS 왕복을 확인한다."""

from hashlib import sha256
import os
from time import monotonic
import unittest
from unittest.mock import Mock, patch

from src.robot.ros_link import Link, MAX_FRAME, TOPIC, _Frames, new_key


class PacketTests(unittest.TestCase):
    def setUp(self):
        self.server = _Frames(server=True)
        self.client = _Frames(server=False)

    @patch("src.robot.ros_link.monotonic")
    def test_challenge_lifetime_uses_driver_clock(self, clock):
        self.assertIsNone(self.client.encode({"type": "hello"}))
        clock.return_value = 1.
        status = self.server.encode({"s": "대기"})
        self.assertEqual(self.client.decode(status), {"s": "대기"})
        packet = self.client.encode({"id": 1})
        clock.return_value = 1.25
        self.server.encode({"s": "다음"})
        self.assertEqual(self.server.decode(packet), {"id": 1})
        clock.return_value = 1.25001
        self.assertIsNone(self.server.decode(packet))
        self.assertIsNone(_Frames(server=True).decode(packet))

    def test_corrupt_malformed_and_cross_direction_frames_are_ignored(self):
        packet = self.server.encode({"id": 1})
        content = (TOPIC + "status:" + packet[64:]).encode("ascii")
        self.assertEqual(packet[:64], sha256(content).hexdigest())
        for data in (packet[:-2] + "2}", "0"*64 + packet[64:], "가" + packet[1:], "a"*MAX_FRAME, None):
            self.assertIsNone(self.client.decode(data))
        for nonce in ("g"*32, "1"*31):
            body = nonce + "{}"
            self.assertIsNone(self.client.decode(self.server._checksum("status", body) + body))
        self.assertIsNone(self.client.encode({}))
        self.assertIsNone(self.server.decode(packet))
        self.assertEqual(self.client.decode(packet), {"id": 1})
        self.assertIsNone(self.client.decode(self.client.encode({})))

    def test_reject_bad_payloads(self):
        for invalid in ({"s": "a"*MAX_FRAME}, [], {"speed": float("nan")}):
            with self.assertRaises(ValueError):
                self.server.encode(invalid)
        for raw in ("[]", "{}", '{"n":NaN}', '{"n":1e999}', '{"n":', "[["*2048):
            body = new_key() + raw
            data = self.server._checksum("status", body) + body
            self.assertEqual(self.client.decode(data), {} if raw == "{}" else None)

    def test_duplicate_status_publishers_block_remote_send(self):
        client = Link.__new__(Link)
        client.frames, client.sub, client.pub = self.client, Mock(), Mock()
        self.client.decode(self.server.encode({"serial": 1}))
        client.sub.get_publisher_count.return_value = 2
        with self.assertRaisesRegex(RuntimeError, "원격 제어 노드 중복"):
            client.send({"kind": "probe"})
        client.pub.publish.assert_not_called()


@unittest.skipUnless(os.getenv("SHAPER_TEST_LOOPBACK") == "1", "로컬 DDS 통합 검사 선택 시 실행")
class LoopbackTests(unittest.TestCase):
    def test_private_context_pair(self):
        self.assertEqual(os.environ["ROS_AUTOMATIC_DISCOVERY_RANGE"], "LOCALHOST")
        self.assertEqual(os.environ["ROS_DOMAIN_ID"], "181")
        for key in ("ROS_DISCOVERY_SERVER", "ROS_STATIC_PEERS",
                    "FASTDDS_DEFAULT_PROFILES_FILE", "FASTRTPS_DEFAULT_PROFILES_FILE"):
            self.assertNotIn(key, os.environ)
        import rclpy
        self.assertFalse(rclpy.ok())
        server = Link(server=True)
        self.addCleanup(server.close)
        client = Link(server=False)
        self.addCleanup(client.close)
        self.assertFalse(client.send({"op": "hello"}))
        deadline = monotonic() + 6.
        while monotonic() < deadline:
            server.send({"status": "idle"})
            if client.poll(0.02):
                self.assertTrue(client.send({"op": "hello"}))
            if {"op": "hello"} in server.poll(0.02):
                break
        else:
            self.fail("ROS 2 로컬 왕복 시간 초과")
        self.assertFalse(rclpy.ok())
        client.close()
        self.assertTrue(server.context.ok())


if __name__ == "__main__":
    unittest.main()
