"""수평 이동 중 C-1 제어함 출력을 읽기만 한다. DO 값은 물체 파지 센서가 아니다."""

import logging
from time import monotonic, sleep

import rclpy
from dsr_msgs2 import srv

from src.robot.doosan import ArmStream, DoosanStatus, _near, _pose
from src.robot.telemetry import ReadExecutor, Receipt


# C-1에서 의미가 정해진 열림·닫힘 조합만 등록한다.
JOG_OUTPUTS = ((0, 0, 1), (1, 0, 0))


class C1Status(DoosanStatus):
    uses_rg2 = False  # 별도 OnRobot 드라이버를 사용하지 않는다.

    def __init__(self, node, namespace, cancelled=None):
        super().__init__(node, namespace, cancelled)
        self.clients[srv.GetCurrentTool] = node.create_client(
            srv.GetCurrentTool, self.base + "tool/get_current_tool")
        self.clients[srv.GetCtrlBoxDigitalOutput] = node.create_client(
            srv.GetCtrlBoxDigitalOutput, self.base + "io/get_ctrl_box_digital_output")

    def connect(self):
        end = monotonic() + 8
        while monotonic() < end:
            self._check_cancelled()
            rclpy.spin_once(self.node, timeout_sec=0.03)
            if (("dsr_controller2", self.ns) in self.node.get_node_names_and_namespaces()
                    and all(c.service_is_ready() for c in self.clients.values())
                    and (not hasattr(self, "pub") or self.pub.get_subscription_count())):
                break
        self.check_controller()

    def outputs(self):
        return tuple(self.call(srv.GetCtrlBoxDigitalOutput, index=i).value for i in (1, 2, 3))

    def check_write(self):
        self._check_cancelled()
        if self.fault:
            raise RuntimeError(f"제어기 오류 · 출력 중단 {self.fault}")

    def snapshot(self):
        self.connect()
        system = self.call(srv.GetRobotSystem).robot_system
        mode = self.call(srv.GetRobotMode).robot_mode
        state = self.call(srv.GetRobotState).robot_state
        tcp = self.call(srv.GetCurrentTcp).info
        self.current_tcp = tcp
        tool = self.call(srv.GetCurrentTool).info
        pose = _pose(self.call(srv.GetCurrentPosx, ref=0))
        outputs = self.outputs()
        others = self.motion_publishers()
        lines = [f"M0609   {('실기' if system == 0 else '가상')} · "
                 f"{('자동' if mode == 1 else '수동/기타')} · {('대기' if state == 1 else '대기 아님')} "
                 f"· TCP {tcp} · 툴 {tool}",
                 "BASE XYZ [mm]  " + ", ".join(f"{v:.2f}" for v in pose[:3])
                 + "    ABC [°]  " + ", ".join(f"{v:.2f}" for v in pose[3:]),
                 f"C-1 RG2   DO1/2/3 = {outputs} · 출력 조회값 · 파지는 작업자가 확인"]
        blocked = []
        if others:
            blocked.append("다른 ServoL 발행자 " + ", ".join(others))
        if system != 0 or mode != 1 or state != 1:
            blocked.append("실기 자동·대기 상태 필요")
        if tool != "Tool Weight":
            blocked.append("툴 Tool Weight 확인 필요")
        if outputs not in JOG_OUTPUTS:
            blocked.append("그리퍼 출력 조합 확인 필요")
        elif outputs[0] and tcp != "GripperDA_v1":
            blocked.append("DO1 켜짐 · 그리퍼가 닫힌 상태에서 TCP 전환 불가")
        if self.fault:
            blocked.append(f"오류 {self.fault}")
        if blocked:
            lines.append("제어 차단 · " + " · ".join(blocked))
        elif tcp != "GripperDA_v1":
            lines.append("시작점 등록 전 TCP를 GripperDA_v1으로 전환하세요.")
        elif outputs[0]:
            lines.append("수평 이동 전 실제 그리퍼 상태를 직접 확인하세요.")
        return not blocked, "\n".join(lines)

    def environment(self, *, require_tcp=True):
        if self.fault or self.call(srv.GetRobotSystem).robot_system != 0:
            raise RuntimeError(f"실기 상태 확인 실패 {self.fault or ''}")
        if self.call(srv.GetRobotState).robot_state != 1:
            raise RuntimeError("로봇이 대기 상태가 아닙니다.")
        if self.call(srv.GetCurrentTool).info != "Tool Weight":
            raise RuntimeError("툴 Tool Weight를 확인하세요.")
        mode = self.call(srv.GetRobotMode).robot_mode
        tcp = self.call(srv.GetCurrentTcp).info
        if require_tcp and tcp != "GripperDA_v1":
            raise RuntimeError(f"현재 TCP {tcp} · GripperDA_v1 전환 후 시작점을 다시 등록하세요.")
        if mode != 1:
            raise RuntimeError("제어기가 자동 모드인지 확인하세요.")
        return tcp


class C1Setup(C1Status):
    """명시적으로 선택한 TCP 전환 또는 현재 자세 등록만 처리한다."""

    def prepare(self, switch):
        self.clients[srv.GetCurrentVelx] = self.node.create_client(
            srv.GetCurrentVelx, self.base + "aux_control/get_current_velx")
        if switch:
            for cls, path in ((srv.SetRobotMode, "system/set_robot_mode"),
                              (srv.SetCurrentTcp, "tcp/set_current_tcp")):
                self.clients[cls] = self.node.create_client(cls, self.base + path)
        self.connect()
        if self.motion_publishers():
            raise RuntimeError("다른 ServoL 발행자가 있습니다.")
        tcp = self.environment(require_tcp=not switch)
        outputs = self.outputs()
        if outputs not in JOG_OUTPUTS:
            raise RuntimeError(f"그리퍼 출력 조합을 확인하세요. DO1/2/3 = {outputs}")
        if switch and outputs[0]:
            raise RuntimeError("DO1 켜짐 · 닫힌 상태에서는 TCP를 전환할 수 없습니다.")
        pose = _pose(self.call(srv.GetCurrentPosx, ref=0))
        for _ in range(3):
            vel = self.call(srv.GetCurrentVelx, ref=0).vel
            if (not all(abs(v) <= 0.1 for v in vel)
                    or not _near(_pose(self.call(srv.GetCurrentPosx, ref=0)), pose, 0.25)):
                raise RuntimeError("로봇이 정지한 뒤 다시 시도하세요.")
            sleep(0.05)
        self.check_controller()
        if (self.motion_publishers() or self.environment(require_tcp=not switch) != tcp
                or self.outputs() != outputs):
            raise RuntimeError("로봇 상태가 변경됐습니다. 다시 확인하세요.")
        if not switch:
            self.registered_outputs = outputs
            return pose
        if tcp != "GripperDA_v1":
            logging.info("TCP switch %s -> GripperDA_v1", tcp)
            self.check_write()
            try:
                self.call(srv.SetRobotMode, robot_mode=0)
                if self.call(srv.GetRobotMode).robot_mode != 0:
                    raise RuntimeError("수동 모드 전환 실패")
                self.check_write()
                self.call(srv.SetCurrentTcp, name="GripperDA_v1")
                if self.call(srv.GetCurrentTcp).info != "GripperDA_v1":
                    raise RuntimeError("TCP 재조회 불일치")
                self.check_write()
                self.call(srv.SetRobotMode, robot_mode=1)
                sleep(1.)
                self.environment()
            except Exception as exc:
                # TCP 미확인 상태에서 자동 모드로 강제 복귀하지 않는다.
                mode = "미확인"
                try:
                    mode = {0: "수동", 1: "자동"}.get(self.call(srv.GetRobotMode).robot_mode, mode)
                except Exception:
                    logging.warning("전환 중단 후 모드 조회 불가")
                raise RuntimeError(f"TCP 전환 중단 · 모드 {mode} · 펜던트에서 TCP와 자동 모드 복구 확인 · {exc}") from exc
        return None


class C1Arm(ArmStream, C1Status):
    """세션 시작 때 확인한 출력을 유지한다. 그리퍼 쓰기 클라이언트를 만들지 않는다."""

    def __init__(self, node, cfg, **kwargs):
        super().__init__(node, cfg, **kwargs)
        self.expected = None
        self.pending_do = None
        self.next_do = 0
        self.do_receipt = Receipt()

    def connect(self):
        super().connect()
        if self.reader is None:
            self.reader = ReadExecutor(self)
        deadline = monotonic() + 2.
        while not all(client.service_is_ready() for client in self.reader.clients.values()):
            self._check_cancelled()
            if monotonic() >= deadline:
                raise TimeoutError("센싱 전용 서비스 연결 시간 초과")
            sleep(.01)

    def _cancel_do(self):
        if self.pending_do is not None:
            self.diagnostics.record("output", "cancel", receipt=self.do_receipt,
                                    channel=self.next_do + 1, checked_s=monotonic())
            self.pending_do.cancel()
            self.pending_do = None

    def close(self):
        self._cancel_do()
        super().close()

    def check_session(self):
        super().check_session()
        self.environment()
        self._cancel_do()
        if self.expected not in JOG_OUTPUTS or self.outputs() != self.expected:
            raise RuntimeError("그리퍼 출력 상태가 변경됐습니다.")

    def preflight(self, ready, expected):
        if expected not in JOG_OUTPUTS:
            raise RuntimeError("시작점 등록 시 확인한 그리퍼 출력이 필요합니다.")
        self.connect()
        self.expected = expected
        self.check_session()
        self.settled(ready)
        logging.info("C1 ready=%s DO=%s · monitor only", ready, self.expected)

    def settled(self, target):
        super().settled(target)
        if self.expected is not None:
            self.check_session()

    def check_feedback(self, holding=None):
        if self.fault or self.expected not in JOG_OUTPUTS:
            raise RuntimeError(f"제어기 또는 그리퍼 출력 상태 이상 {self.fault or ''}")
        if self.reader is not None and self.reader.error is not None:
            raise RuntimeError(f"센싱 노드 중단 {self.reader.error}")
        # 전용 실행기가 응답을 수집한다. 이 루프에서는 완료 시각과 현재 상태만 판정한다.
        now = monotonic()
        if self.pending_do is not None:
            state = self.do_receipt.inspect(self.pending_do, now)
            if state == "pending":
                return
            info = dict(receipt=self.do_receipt, channel=self.next_do + 1,
                        checked_s=now, expected=self.expected[self.next_do])
            if state in ("timeout", "stale"):
                self.diagnostics.record("output", state, **info)
                raise TimeoutError(f"DO{self.next_do + 1} 상태 확인 지연 {now - self.do_receipt.requested:.3f} s")
            try:
                reply = self.pending_do.result()
            except Exception:
                self.diagnostics.record("output", "invalid", **info)
                raise
            if not reply.success:
                self.diagnostics.record("output", "invalid", **info)
                raise RuntimeError(f"DO{self.next_do + 1} 출력 조회 실패")
            if reply.value != self.expected[self.next_do]:
                self.diagnostics.record("output", "mismatch", value=reply.value, **info)
                raise RuntimeError(f"DO{self.next_do + 1} 출력 불일치")
            self.diagnostics.record("output", "ok", value=reply.value, **info)
            self.pending_do = None
            self.next_do = (self.next_do + 1) % 3
        if now - self.do_receipt.requested >= 0.04:
            self.do_receipt = Receipt(now)
            cls = srv.GetCtrlBoxDigitalOutput
            clients = self.reader.clients if self.reader else self.clients
            self.pending_do = clients[cls].call_async(cls.Request(index=self.next_do + 1))
            self.pending_do.add_done_callback(self.do_receipt.mark)
            self.diagnostics.record("output", "request", receipt=self.do_receipt,
                                    channel=self.next_do + 1, expected=self.expected[self.next_do])
