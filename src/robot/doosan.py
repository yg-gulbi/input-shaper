"""ws_dsr의 M0609 + RG2 실기 드라이버. 오프라인 실행에서는 import하지 않는다."""

import csv
import logging
from math import cos, dist, isfinite, radians, sin
from time import monotonic, sleep

import rclpy
from rclpy.signals import SignalHandlerOptions
from dsr_msgs2 import srv
from dsr_msgs2.msg import RobotDisconnection, RobotError, ServolStream
try:
    from onrobot_rg_msgs.srv import SetCommand
except ImportError:
    SetCommand = None  # C-1의 제어기 DO 경로에는 OnRobot 패키지가 필요 없다.
from sensor_msgs.msg import JointState

from src.robot.telemetry import Diagnostics, Receipt, VelocitySamples
from src.trajectory.jog import DIRECTIONS
from src.trajectory.straight import DT, timed_samples

RG2_NODE = "OnRobotRGControllerServer"  # m0609_rg2_bringup에서 지정하는 이름


def _pose(response):
    if not response.success or not response.task_pos_info:
        raise RuntimeError("TCP 위치 수신 실패")
    pose = tuple(response.task_pos_info[0].data[:6])
    if len(pose) != 6 or not all(map(isfinite, pose)):
        raise RuntimeError(f"잘못된 TCP 위치 {pose}")
    return pose


def _near(actual, target, tolerance_mm):
    # ZYZ의 B=180° 부근에서 같은 자세의 A·C 표현이 달라질 수 있다.
    a, b, c = (radians(v) / 2 for v in actual[3:])
    x, y, z = (radians(v) / 2 for v in target[3:])
    dot = (cos(b) * cos(y) * cos(a + c - x - z)
           + sin(b) * sin(y) * cos(a - c - x + z))
    return dist(actual[:3], target[:3]) <= tolerance_mm and abs(dot) >= cos(radians(0.25) / 2)


class DoosanStatus:
    """위치·상태 조회와 피드백 구독만 생성한다. 명령은 하위 클래스에서 처리한다."""

    def __init__(self, node, namespace, cancelled=None):
        self.node = node
        self.cancelled = cancelled
        self.ns = namespace.rstrip("/")
        if not self.ns.startswith("/"):
            raise ValueError("robot_namespace에 /로 시작하는 전체 이름을 입력하세요.")
        self.base = self.ns + "/dsr_controller2/"
        self.clients = {
            cls: node.create_client(cls, self.base + name) for cls, name in (
                (srv.GetRobotSystem, "system/get_robot_system"),
                (srv.GetRobotMode, "system/get_robot_mode"),
                (srv.GetRobotState, "system/get_robot_state"),
                (srv.GetCurrentTcp, "tcp/get_current_tcp"),
                (srv.GetCurrentPosx, "aux_control/get_current_posx"),
            )
        }
        self.width, self.width_at, self.busy = None, 0.0, True
        self.fault = None
        if self.uses_rg2:
            node.create_subscription(JointState, "/onrobot_joint_states", self.feedback, 1)
        node.create_subscription(RobotError, self.ns + "/error", self.alarm, 10)
        node.create_subscription(RobotDisconnection, self.ns + "/robot_disconnection", self.alarm, 1)

    uses_rg2 = True

    def alarm(self, msg):
        logging.warning("driver %s", msg)
        if isinstance(msg, RobotDisconnection) or msg.level >= 3:
            self.fault = str(msg)

    def feedback(self, msg):
        if "finger_joint" not in msg.name:
            self.fault = "RG2 finger_joint 누락"
            return
        i = msg.name.index("finger_joint")
        if (i >= len(msg.position) or i >= len(msg.effort)
                or not isfinite(msg.position[i]) or not isfinite(msg.effort[i])):
            self.fault = "RG2 위치 또는 동작 상태 누락"
            return
        # ws_dsr의 OnRobotRGControllerServer.jointValueToWidth, RG2 전용.
        self.width = 2000 * (0.055 * cos(msg.position[i] + 0.76794)
                             - 0.0144 + 0.108505 * cos(1.41371))
        self.busy = msg.effort[i] != 0
        self.width_at = monotonic()

    def _check_cancelled(self):
        if self.cancelled is not None and self.cancelled():
            raise InterruptedError("사용자 중단 요청")

    def call(self, cls, **fields):
        interruptible = self.cancelled is not None and cls is not srv.MoveStop
        if interruptible:
            self._check_cancelled()
        future = self.clients[cls].call_async(cls.Request(**fields))
        if interruptible:
            deadline = monotonic() + 2.0
            try:
                while not future.done() and monotonic() < deadline:
                    rclpy.spin_once(self.node, timeout_sec=0.02)
                    self._check_cancelled()
            except InterruptedError:
                future.cancel()
                raise
        else:
            rclpy.spin_until_future_complete(self.node, future, timeout_sec=2.0)
        if not future.done():
            future.cancel()
            raise TimeoutError(f"{cls.__name__} 응답 시간 초과 (2초)")
        reply = future.result()
        if not reply.success:
            raise RuntimeError(f"{cls.__name__} 실패 {reply}")
        return reply

    def check_owner(self):
        # RG2 서비스와 피드백은 전역 이름이다. 다른 팔 또는 중복 서버에 전송하지 않는다.
        if self.node.get_node_names_and_namespaces().count((RG2_NODE, self.ns)) != 1:
            raise RuntimeError("RG2 드라이버 없음 또는 중복")
        services = self.node.get_service_names_and_types_by_node(RG2_NODE, self.ns)
        sources = self.node.get_publishers_info_by_topic("/onrobot_joint_states")
        if (self.node.count_services("/onrobot/sendCommand") != 1 or
                "/onrobot/sendCommand" not in dict(services) or
                [(p.node_name, p.node_namespace) for p in sources] != [(RG2_NODE, self.ns)]):
            raise RuntimeError("RG2 서비스 또는 피드백의 소속이 불명확합니다.")

    def check_controller(self):
        count = self.node.get_node_names_and_namespaces().count(("dsr_controller2", self.ns))
        if not count:
            raise RuntimeError("제어기 없음 · ROS 2 도메인과 드라이버 실행 상태를 확인하세요.")
        if count != 1:
            raise RuntimeError(f"제어기 {count}개 중복 · 통신 중단")
        services = dict(self.node.get_service_names_and_types_by_node("dsr_controller2", self.ns))
        for cls, client in self.clients.items():
            if cls is SetCommand:
                continue
            if (not client.service_is_ready() or client.srv_name not in services
                    or self.node.count_services(client.srv_name) != 1):
                raise RuntimeError(f"서비스 없음 또는 중복 {client.srv_name}")

    def motion_publishers(self):
        sources = self.node.get_publishers_info_by_topic(self.base + "servol_stream")
        return [p.node_namespace.rstrip("/") + "/" + p.node_name for p in sources]

    def snapshot(self):
        """두 장치의 통신 결과를 구분한다. 파지 위치·목표 폭 설정은 사용하지 않는다."""
        deadline = monotonic() + 5.0
        nodes = []
        while monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.02)
            nodes = self.node.get_node_names_and_namespaces()
            if (self.width is not None and (RG2_NODE, self.ns) in nodes
                    and ("dsr_controller2", self.ns) in nodes
                    and self.node.count_services("/onrobot/sendCommand")
                    and all(c.service_is_ready() for c in self.clients.values())):
                break
        arm_ok = grip_ok = False
        arm = ""
        try:
            self.check_controller()
            system = self.call(srv.GetRobotSystem).robot_system
            arm = {0: "실기 모드", 1: "가상 모드"}.get(system, f"시스템 {system}") + " 응답"
            mode = self.call(srv.GetRobotMode).robot_mode
            arm += " · " + {0: "수동", 1: "자동"}.get(mode, f"모드 {mode}")
            state = self.call(srv.GetRobotState).robot_state
            arm += " · " + {0: "초기화", 1: "대기", 2: "이동 중"}.get(state, f"상태 {state}")
            tcp = self.call(srv.GetCurrentTcp).info
            arm += f" · TCP {tcp or '미등록'}"
            pose = _pose(self.call(srv.GetCurrentPosx, ref=0))
            xyz, abc = (", ".join(f"{x:.2f}" for x in group) for group in (pose[:3], pose[3:]))
            arm += f"\nBASE XYZ [mm]  {xyz}     ABC [°]  {abc}"
            arm_ok = system == 0
        except Exception as exc:
            arm += (" · " if arm else "") + (str(exc) or type(exc).__name__)
        try:
            if (RG2_NODE, self.ns) not in nodes:
                raise RuntimeError("드라이버 없음")
            self.check_owner()
            if self.width is None or monotonic() - self.width_at > 0.25 or not isfinite(self.width):
                raise RuntimeError("최신 폭 피드백 없음")
            grip = f"폭 {self.width:.1f} mm · {'동작 중' if self.busy else '대기'}"
            grip_ok = True
        except Exception as exc:
            grip = str(exc) or type(exc).__name__
        result = f"M0609   {arm}\nRG2   {grip}"
        publishers = self.motion_publishers()
        if publishers:
            result += f"\n실기 제어 차단 · 다른 servol 발행자  {', '.join(publishers)}"
        if self.fault:
            result += f"\n경고   {self.fault}"
        return arm_ok and grip_ok and not self.fault and not publishers, result


class DriverStatus(DoosanStatus):
    """화면을 열기 전에 대상 드라이버와 ServoL 토픽을 조회한다. 발행자는 만들지 않는다."""
    uses_rg2 = False

    def check_target(self, virtual):
        owner = ("dsr_controller2", self.ns)
        topic = self.base + "servol_stream"
        deadline = monotonic() + 6
        while monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if (owner not in self.node.get_node_names_and_namespaces()
                    or not all(c.service_is_ready() for c in self.clients.values())):
                continue
            services = dict(self.node.get_service_names_and_types_by_node(*owner))
            if not all(c.srv_name in services for c in self.clients.values()):
                continue
            targets = self.node.get_subscriptions_info_by_topic(topic)
            if [(t.node_name, t.node_namespace, t.topic_type) for t in targets] == [
                    (*owner, "dsr_msgs2/msg/ServolStream")]:
                break
        else:
            raise TimeoutError(f"제어기 서비스 또는 단독 구독을 확인하지 못했습니다. {topic}")
        self.check_controller()
        system = self.call(srv.GetRobotSystem).robot_system
        if system != int(virtual):
            raise RuntimeError(f"선택한 대상과 드라이버 종류가 다릅니다. 응답 {system} (0 실기, 1 가상)")
        state = self.call(srv.GetRobotState).robot_state
        pose = _pose(self.call(srv.GetCurrentPosx, ref=0))
        self.check_controller()
        others = self.motion_publishers()
        if others:
            raise RuntimeError("다른 ServoL 발행자 " + ", ".join(others))
        if self.fault or state != 1:
            raise RuntimeError(f"제어기 대기 상태를 확인하세요. 상태 {state} {self.fault or ''}")
        return f"{'가상 팔' if virtual else '실기'} · 대기 · BASE XYZ (mm)  " + ", ".join(
            f"{v:.2f}" for v in pose[:3]) + f"\n{topic}"


class ArmStream(DoosanStatus):
    tracking_limit_mm = 5.

    def __init__(self, node, cfg, *, cancelled=None, progress=None, tracking=None):
        super().__init__(node, cfg["robot_namespace"], cancelled)
        self.cfg, self.progress = cfg, progress
        # ("cmd"|"fb", monotonic 시각, pose)를 받는 화면용 콜백. 판정에는 쓰지 않는다.
        self.tracking = tracking
        self.clients[srv.GetCurrentVelx] = node.create_client(srv.GetCurrentVelx, self.base + "aux_control/get_current_velx")
        self.clients[srv.MoveStop] = node.create_client(srv.MoveStop, self.base + "motion/move_stop")
        self.pub = node.create_publisher(ServolStream, self.base + "servol_stream", 1)
        self.reader = None
        self.diagnostics = Diagnostics(cfg.get("_diagnostics_folder"))

    def close(self):
        try:
            if self.reader is not None:
                self.reader.close()
                self.reader = None
        finally:
            self.diagnostics.close()

    def stop(self):
        try:
            self.call(srv.MoveStop, stop_mode=1)
            logging.warning("MoveStop 요청 수락. RG2 해제 명령 없음.")
            return True
        except Exception:
            logging.exception("정지 요청 실패. 로봇 정지 상태 확인 필요")
            return False

    def check_session(self):
        self.check_controller()
        targets = self.node.get_subscriptions_info_by_topic(self.pub.topic_name)
        if [(p.node_name, p.node_namespace) for p in targets] != [("dsr_controller2", self.ns)]:
            raise RuntimeError("servol_stream 구독 제어기 확인 실패")
        if self.motion_publishers() != [self.node.get_fully_qualified_name()]:
            raise RuntimeError("servol_stream 단독 발행 확인 실패")

    def poll_holding(self):
        self._check_cancelled()
        rclpy.spin_once(self.node, timeout_sec=0.02)
        self._check_cancelled()
        self.check_feedback(holding=True)

    def settled(self, target):
        # servol은 check_motion()과 연동되지 않아 실제 위치와 속도를 연속 확인한다.
        deadline, count = monotonic() + 3, 0
        while monotonic() < deadline:
            self._check_cancelled()
            pose = _pose(self.call(srv.GetCurrentPosx, ref=0))
            vel = self.call(srv.GetCurrentVelx, ref=0).vel
            state = self.call(srv.GetRobotState).robot_state
            quiet = state == 1 and all(abs(v) <= 0.1 for v in vel)
            count = count + 1 if quiet and _near(pose, target, 0.25) else 0
            if count >= 3:
                logging.info("TCP settled pose=%s velocity=%s state=%s", pose, tuple(map(float, vel)), state)
                return
            sleep(0.05)
        raise RuntimeError(f"정지 위치 불일치 target={target} actual={pose} state={state}")

    def servo_command(self, part):
        speed, acceleration = part.speed, part.acceleration
        # 명시한 로컬 수평 조그 한도만 적용한다. 자동 경로와 승강 한도는 그대로 유지한다.
        limits = self.cfg.get("servol_limits")
        if limits is not None and getattr(part, "name", None) in DIRECTIONS:
            if not isinstance(limits, dict) or set(limits) != {"speed_mm_s", "acceleration_mm_s2"}:
                raise ValueError("servol_limits 속도와 가속도 한도를 확인하세요.")
            speed, acceleration = limits["speed_mm_s"], limits["acceleration_mm_s2"]
            if (not all(type(v) in (int, float) and isfinite(v) for v in (speed, acceleration))
                    or not 0 < speed <= min(40., self.cfg["horizontal_speed_mm_s"])
                    or not 0 < acceleration <= min(80., self.cfg["acceleration_mm_s2"])):
                raise ValueError("ServoL 한도가 로컬 수평 속도·가속도 범위를 벗어났습니다.")
        return ServolStream(vel=[float(speed), 5.0], acc=[float(acceleration), 10.0], time=0.0)

    def move(self, part, trace):
        self._check_cancelled()
        logging.info("move %s start=%s target=%s", part.name, part.start, part.end)
        self.settled(part.start)
        self.check_session()
        msg = self.servo_command(part)
        logging.info("ServoL vel=%s acc=%s time=%s plan_speed=%s plan_acc=%s",
                     msg.vel, msg.acc, msg.time, part.speed, part.acceleration)
        self.diagnostics.stage = part.name
        velocity = VelocitySamples(self.diagnostics)
        self.pending_position = None
        try:
            self._stream(part, trace, msg, velocity)
        finally:
            if self.pending_position is not None:
                self.pending_position.cancel()
                self.pending_position = None
            velocity.close()
            self.diagnostics.stage = "idle"
        self.settled(part.end)
        self.check_feedback(holding=part.name != "approach")

    def _stream(self, part, trace, msg, velocity):
        clients = self.reader.clients if self.reader else self.clients
        log = self.diagnostics
        next_progress = 0.0
        start = monotonic()
        for i, (t, pose) in enumerate(timed_samples(part, start, sleep)):
            rclpy.spin_once(self.node, timeout_sec=0)
            self.check_feedback(holding=part.name != "approach")
            if self.pub.get_subscription_count() != 1:
                raise RuntimeError("servol 구독 연결 이상")
            feedback = (None,) * 7
            if self.pending_position is not None:
                now = monotonic()
                status = receipt.inspect(self.pending_position, now)
                if status in ("timeout", "stale"):
                    log.record("position", status, receipt=receipt, checked_s=now, cmd=reference)
                    raise TimeoutError("TCP 피드백 지연")
                if status == "ok":
                    try:
                        actual = _pose(self.pending_position.result())
                    except Exception:
                        log.record("position", "invalid", receipt=receipt, checked_s=now, cmd=reference)
                        raise
                    self.pending_position = None
                    error_mm = dist(actual[:3], reference[:3])
                    valid = _near(actual, reference, self.tracking_limit_mm)
                    log.record("position", "ok" if valid else "tracking", receipt=receipt,
                               checked_s=now, cmd=reference, actual=actual, error_mm=error_mm)
                    if not valid:
                        logging.error("tracking stage=%s request_s=%.4f response_ms=%.2f "
                                      "error_mm=%.5f limit_mm=%g actual=%s target=%s",
                                      part.name, receipt.requested - start, ((receipt.completed or now) - receipt.requested)*1000,
                                      error_mm, self.tracking_limit_mm, actual, reference)
                        reason = (f"위치 {error_mm:.2f} mm > 한도 {self.tracking_limit_mm:g} mm"
                                  if error_mm > self.tracking_limit_mm else "자세 한도 0.25° 초과")
                        raise RuntimeError(f"TCP 추종 오차 초과 · {reason}")
                    feedback = (receipt.requested - start, *actual)
                    if self.tracking is not None:
                        self.tracking(("fb", receipt.requested, tuple(actual)))
            msg.pos = pose
            self._check_cancelled()
            before = monotonic()
            elapsed = before - start
            if elapsed - t >= DT:
                log.record("publish", "late", planned_s=t, checked_s=before, cmd=pose)
                raise TimeoutError(f"명령 지연 {elapsed - t:.4f}s")
            try:
                self.pub.publish(msg)
            except Exception:
                log.record("publish", "failed", planned_s=t, publish_begin_s=before, checked_s=monotonic(), cmd=pose)
                raise
            after = monotonic()
            # 후속 조회가 실패해도 main이 이 구간의 발행 이력을 보고 정지할 수 있어야 한다.
            trace.append((part.name, t, elapsed, self.width, *pose, *feedback))
            if self.tracking is not None and i % 5 == 0:
                self.tracking(("cmd", start + t, tuple(pose)))
            log.record("publish", "ok", planned_s=t, publish_begin_s=before, publish_end_s=after, cmd=pose)
            # 로컬 발행이 끝난 목표를 기준으로 조회한다. 제어기의 수신·적용 시각과는 다르다.
            if i % 10 == 0 and self.pending_position is None:
                receipt, reference = Receipt(monotonic()), pose
                try:
                    self.pending_position = clients[srv.GetCurrentPosx].call_async(srv.GetCurrentPosx.Request(ref=0))
                    self.pending_position.add_done_callback(receipt.mark)
                except Exception:
                    log.record("position", "request_failed", receipt=receipt, checked_s=monotonic(), cmd=reference)
                    raise
                log.record("position", "request", receipt=receipt, cmd=reference)
            if self.reader and log.thread:
                velocity.tick(i, clients[srv.GetCurrentVelx])
            if self.progress is not None and (elapsed >= next_progress or i == part.ticks):
                self.progress(tuple(pose))
                next_progress = elapsed + 0.04


class Doosan(ArmStream):
    def __init__(self, node, cfg, *, cancelled=None, progress=None, tracking=None, jog_only=False):
        if SetCommand is None:
            raise RuntimeError("폭 제어용 onrobot_rg_msgs가 없습니다.")
        super().__init__(node, cfg, cancelled=cancelled, progress=progress, tracking=tracking)
        self.jog_only = jog_only
        if not jog_only:
            self.clients[SetCommand] = node.create_client(SetCommand, "/onrobot/sendCommand")

    def check_session(self):
        super().check_session()
        self.check_owner()

    def preflight(self, ready):
        # ROS가 서비스를 발견한 직후에는 노드 이름과 토픽 소유자가 아직 보이지 않을 수 있다.
        deadline = monotonic() + 3.0
        while monotonic() < deadline:
            self._check_cancelled()
            rclpy.spin_once(self.node, timeout_sec=0.02)
            nodes = self.node.get_node_names_and_namespaces()
            if (self.width is not None and (RG2_NODE, self.ns) in nodes
                    and ("dsr_controller2", self.ns) in nodes
                    and self.pub.get_subscription_count() and all(c.service_is_ready() for c in self.clients.values())):
                break
        else:
            raise TimeoutError(f"{self.ns} 제어기 또는 RG2 통신 준비 시간 초과")
        self.check_session()
        if (self.call(srv.GetRobotSystem).robot_system != 0 or
                self.call(srv.GetRobotMode).robot_mode != 1 or
                self.call(srv.GetCurrentTcp).info != self.cfg["tcp_name"]):
            raise RuntimeError("실기 모드, 자동 운전 모드 또는 등록 TCP 불일치")
        self.settled(ready)
        self.check_feedback()
        if self.busy or self.width <= self.cfg["rg2_hold_range_mm"][1]:
            raise RuntimeError("시작 전 빈 RG2를 파지 폭 상한보다 넓게 열어 두세요.")

    def check_feedback(self, holding=None):
        if self.fault or self.width is None or monotonic() - self.width_at > 0.25 or not isfinite(self.width):
            raise RuntimeError(f"로봇 오류 또는 RG2 피드백 끊김 {self.fault}")
        low, high = self.cfg["rg2_hold_range_mm"]
        if self.jog_only:
            if self.busy or self.width <= high:
                raise RuntimeError("수평 이동 중 빈 RG2의 열림 상태를 확인하세요.")
            return
        if holding is not None:
            valid = low <= self.width <= high if holding else self.width >= 100
            if self.busy or not valid:
                raise RuntimeError(f"RG2 상태 이탈 width_mm={self.width:.3f} busy={self.busy}")

    def grip(self, close):
        self._check_cancelled()
        self.check_session()
        self.check_feedback()
        command = str(round(self.cfg["rg2_close_mm"] * 10)) if close else "o"
        logging.info("RG2 command=%s", command)
        self.call(SetCommand, command=command)
        deadline, stable_since = monotonic() + 5, None
        low, high = self.cfg["rg2_hold_range_mm"]
        while monotonic() < deadline:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            self._check_cancelled()
            self.check_feedback()
            valid = low <= self.width <= high if close else self.width >= 100
            if not self.busy and valid:
                stable_since = stable_since or self.width_at
                if self.width_at - stable_since >= 0.25:
                    logging.info("RG2 stable width_mm=%.3f", self.width)
                    return
            else:
                stable_since = None
        raise RuntimeError(f"RG2 폭 확인 실패 width_mm={self.width:.3f}")


def write_trace(folder, trace, append=False):
    with (folder / "stream.csv").open("a" if append else "w", newline="") as file:
        writer = csv.writer(file)
        if file.tell() == 0:
            writer.writerow(["stage", "planned_s", "sent_s", "width_mm", *["cmd_" + a for a in "xyzabc"],
                             "feedback_request_s", *["feedback_" + a for a in "xyzabc"]])
        writer.writerows(trace)


def execute(cfg, parts, folder):
    trace = []
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("pendulum_straight")
    try:
        arm = Doosan(node, cfg)
        arm.preflight(parts[0].start)
        try:
            arm.grip(close=False)
            arm.move(parts[0], trace)
            arm.grip(close=True)
            for part in parts[1:]:
                arm.move(part, trace)
            logging.info("하강 목표 도달. RG2 파지 유지. 공 안착 여부는 별도 확인.")
        except (Exception, KeyboardInterrupt):
            arm.stop()
            raise
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
        write_trace(folder, trace)
