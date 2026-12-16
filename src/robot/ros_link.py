"""UI와 드라이버 PC의 전용 ROS 2 연결. 세션과 순번 검사는 호출자가 맡는다."""

from collections import deque
from hashlib import sha256
import json
import secrets
from time import monotonic

TOPIC = "/dsr01/input_shaper/"
MAX_FRAME = 32768
FRESH_S = 0.25
DEPTH = 8


def new_key():
    return secrets.token_hex(16)


class _Frames:
    """드라이버 PC가 발행한 난수의 유효 시간을 같은 PC의 단조 시계로 검사한다."""

    def __init__(self, *, server):
        self.tx, self.rx = ("status", "command") if server else ("command", "status")
        self.issued = deque(maxlen=32) if server else None
        self.echo = None

    @staticmethod
    def _checksum(topic, body):
        """전송 오류와 방향을 검사한다. 송신자를 인증하지 않는다."""
        return sha256((TOPIC + topic + ":" + body).encode("ascii")).hexdigest()

    def encode(self, payload):
        if not isinstance(payload, dict):
            raise ValueError("메시지 본문은 객체여야 합니다.")
        nonce = new_key() if self.issued is not None else self.echo
        if nonce is None:
            return None
        body = nonce + json.dumps(payload, separators=(",", ":"), allow_nan=False)
        if len(body) + 64 > MAX_FRAME:
            raise ValueError("제어 메시지 크기 초과")
        if self.issued is not None:
            self.issued.append((nonce, monotonic()))
        return self._checksum(self.tx, body) + body

    def decode(self, data):
        if not isinstance(data, str) or not 98 <= len(data) <= MAX_FRAME or not data.isascii():
            return None
        tag, body = data[:64], data[64:]
        if tag != self._checksum(self.rx, body):
            return None
        nonce = body[:32]
        if any(c not in "0123456789abcdef" for c in nonce):
            return None
        if self.issued is not None:
            now = monotonic()
            if not any(nonce == n and 0 <= now - t <= FRESH_S for n, t in reversed(self.issued)):
                return None
        try:
            payload = json.loads(body[32:])
            if not isinstance(payload, dict):
                return None
            # JSON이 허용하지 않는 NaN, Infinity, 오버플로를 거부한다.
            json.dumps(payload, allow_nan=False)
        except (ValueError, RecursionError):
            return None
        if self.issued is None:
            self.echo = nonce
        return payload


class Link:
    """한 스레드에서 send, poll, close를 호출한다. 기본 ROS 컨텍스트를 공유하지 않는다."""

    def __init__(self, *, server: bool):
        self.frames = _Frames(server=server)
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.signals import SignalHandlerOptions
        from std_msgs.msg import String

        self.message = String
        self.inbox = []
        self.context = Context()
        self.node = self.executor = None
        rclpy.init(args=[], context=self.context, signal_handler_options=SignalHandlerOptions.NO)
        try:
            self.node = rclpy.create_node("shaper_" + ("controller" if server else "panel"),
                                           context=self.context, enable_rosout=False,
                                           start_parameter_services=False)
            self.pub = self.node.create_publisher(String, TOPIC + self.frames.tx, DEPTH)
            self.sub = self.node.create_subscription(String, TOPIC + self.frames.rx, self._receive, DEPTH)
            self.executor = SingleThreadedExecutor(context=self.context)
            self.executor.add_node(self.node)
        except BaseException:
            self.close()
            raise

    def _receive(self, msg):
        self.inbox.append(msg.data)

    def send(self, payload: dict):
        if self.frames.tx == "command" and self.sub.get_publisher_count() > 1:
            raise RuntimeError("원격 제어 노드 중복 · 같은 범위에서 제어 노드를 하나만 실행하세요.")
        data = self.frames.encode(payload)
        if data is None:
            return False
        self.pub.publish(self.message(data=data))
        return True

    def poll(self, timeout=0.0):
        self.executor.spin_once(timeout_sec=timeout)
        for _ in range(DEPTH - 1):
            pending = len(self.inbox)
            self.executor.spin_once(timeout_sec=0.0)
            if len(self.inbox) == pending:
                break
        data, self.inbox = self.inbox, []
        return [p for raw in data if (p := self.frames.decode(raw)) is not None]

    def close(self):
        if self.executor is not None:
            self.executor.shutdown()
            self.executor = None
        if self.node is not None:
            self.node.destroy_node()
            self.node = None
        self.context.try_shutdown()
