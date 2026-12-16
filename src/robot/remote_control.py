"""드라이버 PC에서 한 번에 한 작업만 실행한다. 원격에서 ServoL 표본은 받지 않는다."""
import logging
from threading import Event, Thread
from time import monotonic

from PyQt5.QtCore import Qt

from src.robot.jog_worker import JogWorker, SetupWorker
from src.robot.ros_link import FRESH_S, new_key
from src.trajectory.jog import JogPlan
from src.trajectory.straight import _number


class Lease(Event):
    """ROS 처리 루프가 멈춰도 모션 워커가 직접 만료를 판정한다."""

    def __init__(self, received):
        super().__init__()
        self.deadline = received + FRESH_S

    def is_set(self):
        if not super().is_set() and monotonic() >= self.deadline:
            self.set()
            logging.error("UI 응답 만료 · 작업 취소")
        return super().is_set()

    def renew(self, received):
        if not self.is_set():
            self.deadline = received + FRESH_S


def snapshot(driver, cancelled):
    import rclpy
    from rclpy.signals import SignalHandlerOptions
    from src.robot.c1 import C1Status
    from src.robot.doosan import DriverStatus
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = None
    try:
        node = rclpy.create_node("pendulum_status", enable_rosout=False, start_parameter_services=False)
        if driver:
            return dict(ok=True, report=DriverStatus(node, "/dsr01", cancelled).check_target(False))
        reader = C1Status(node, "/dsr01", cancelled)
        ok, report = reader.snapshot()
        return dict(ok=ok, report=report, tcp=getattr(reader, "current_tcp", None))
    finally:
        if node is not None:
            node.destroy_node()
        rclpy.try_shutdown()


class Controller:
    def __init__(self, jog_cfg, main_cfg, folder):
        self.jog_cfg, self.main_cfg, self.folder = jog_cfg, main_cfg, folder
        self.owner = self.registration = self.maze = None
        self.thread = None
        self.state = dict(ticket=new_key(), job=None, done=True)

    def _arrived(self, pose):
        self.pose = pose
        self.hold = None
        self.state.update(ready=self.step, pose=pose)

    def _drive(self, msg):
        step = msg["step"]
        if type(step) is not int or step < self.step:
            raise ValueError("방향 순번 오류")
        if step == self.step + 1:
            if self.state.get("ready") != self.step or self.finishing:
                raise ValueError("정지 확인 전 방향 전환")
            self.step = step
            if not msg["held"]:  # 누름이 도착하기 전에 이미 놓았다.
                self._arrived(self.pose)
                return
            data = msg["move"]
            length = data["length"]
            if length is None:
                if self.jog_cfg["measured_period_s"] is None:
                    raise ValueError("실측 주기를 확인하세요.")
            elif not _number(length) or not 0.1 <= length <= 9999:
                raise ValueError("줄 길이 범위를 확인하세요.")
            self.plan.set_speed(data["speed"])
            hold = self.plan.hold(self.pose, data["direction"], data["shaper"], length)
            if [list(tap) for tap in hold.impulses] != data["taps"] or hold.ramp_s != data["ramp"]:
                raise ValueError("양쪽 PC의 셰이퍼 또는 가속도 설정이 다릅니다.")
            self.hold = hold
            logging.info("press step=%d conditions=%s", step, data)
            self.worker.commands.put_nowait(hold)
        elif step != self.step:
            raise ValueError("방향 명령 순번 불연속")
        hold = self.hold
        if hold is not None:
            if msg["held"]:
                hold.refresh()
            elif hold._released is None:
                logging.info("release step=%d", step)
                hold.release()
        if msg.get("finish") and not self.finishing:
            if self.state.get("ready") != self.step:
                raise ValueError("정지 확인 전 세션 종료")
            self.finishing = True
            self.worker.commands.put_nowait(None)

    def accept(self, msg, received):
        def identifier(value):
            return isinstance(value, str) and len(value) == 32 and all(c in "0123456789abcdef" for c in value)
        if (not identifier(msg.get("job")) or not identifier(msg.get("owner"))
                or any(type(msg.get(k)) is not int or msg[k] < 0 for k in ("seq", "step"))
                or any(type(msg.get(k, False)) is not bool for k in ("held", "cancel", "finish", "confirmed"))
                or msg.get("kind") not in ("probe", "panel", "register", "switch", "jog", "maze")
                or not isinstance(msg.get("args"), dict)
                or not 0 <= monotonic() - received < FRESH_S):
            return
        if self.state["done"]:
            if (msg.get("ticket") != self.state["ticket"] or msg["job"] == self.state["job"]
                    or msg.get("cancel") or msg.get("step") != 0):
                return
            if self.owner != msg["owner"]:
                self.registration = self.maze = None
            self.owner = msg["owner"]
            self.kind = msg["kind"]
            self.state = dict(ticket=new_key(), job=msg["job"], done=False, seq=msg["seq"])
            self.lease = Lease(received)
            self.hold = self.worker = None
            self.finishing = False
            self.step = 0
            self.thread = Thread(target=self._run, args=(msg["args"],))
            self.thread.start()
            return
        if (msg["owner"] != self.owner or msg["job"] != self.state["job"]
                or msg["kind"] != self.kind or msg["seq"] <= self.state["seq"]):
            return
        self.state["seq"] = msg["seq"]
        if msg.get("cancel"):
            self.lease.set()
        self.lease.renew(received)
        if self.lease.is_set():
            return
        try:
            if self.kind == "jog":
                self._drive(msg)
            if (self.kind == "maze" and msg.get("confirmed") and self.state.get("confirm")
                    and msg.get("confirmation") == self.state["confirmation"]):
                self.worker.confirmed.set()
        except Exception as exc:
            self.state["error"] = str(exc)
            self.lease.set()
            logging.exception("reject control command")

    def _connect(self, signal, fn):
        # QThread.run은 전용 작업 스레드에서 실행된다. 드라이버 PC에는 Qt 이벤트 루프가 없다.
        signal.connect(fn, type=Qt.DirectConnection)

    def _run(self, args):
        job, kind = self.state["job"], self.kind
        folder = self.folder / job
        try:
            folder.mkdir()
            logging.info("START job=%s kind=%s settings=%s", job, kind, args)
            if self.lease.is_set():
                raise InterruptedError("시작 전 연결 만료")
            if kind in ("probe", "panel"):
                self.state["result"] = snapshot(kind == "probe", self.lease.is_set)
                return
            previous, registration = self.maze, self.registration
            self.maze = self.registration = None
            if kind in ("switch", "register"):
                worker = SetupWorker("/dsr01", kind == "switch")
            elif kind == "jog":
                if not registration or registration != args:
                    raise ValueError("드라이버 PC에 현재 위치를 다시 등록하세요.")
                self.plan = JogPlan.from_ready(self.jog_cfg, registration["pose"])
                worker = JogWorker(self.plan, folder, True, outputs=tuple(registration["outputs"]))
                self._connect(worker.arrived, self._arrived)
                self._connect(worker.failed, lambda reason: self.state.update(error=reason))
            elif kind == "maze":
                from src.robot.real_maze import RealMazeWorker
                from src.robot.remote_maze import build_maze
                motion, frame, next_state = build_maze(args, self.main_cfg, previous)
                worker = RealMazeWorker(next_state.run.cfg, motion, folder, frame)
                self._connect(worker.confirm_grasp, lambda: self.state.update(confirm=True, confirmation=new_key()))
            else:
                raise ValueError("허용되지 않은 작업")
            if kind in ("jog", "maze"):
                self._connect(worker.progress, lambda v: self.state.update(progress=v))
                self._connect(worker.status, lambda v: self.state.update(status=v))
            self.worker = worker
            worker.cancelled = self.lease
            if self.lease.is_set():
                raise InterruptedError("제어 시작 전 연결 만료")
            worker.run()
            if getattr(worker, "error", None) or self.state.get("error"):
                raise RuntimeError(self.state.get("error") or worker.error)
            if self.lease.is_set():
                raise InterruptedError("UI 연결 만료 또는 사용자 중단")
            if kind == "register":
                self.registration = dict(pose=list(worker.pose), outputs=list(worker.outputs))
                self.state["result"] = self.registration
            elif kind == "maze":
                if worker.reached != motion.poses[-1]:
                    raise RuntimeError("실기 도착 미확인")
                self.maze = next_state
                self.state["result"] = dict(reached=worker.reached)
        except Exception as exc:
            self.maze = self.registration = None
            self.state["error"] = str(exc) or type(exc).__name__
            logging.exception("control failed job=%s", job)
        finally:
            logging.info("END job=%s error=%s", job, self.state.get("error"))
            self.state["done"] = True

    def close(self):
        if self.thread:
            self.lease.set()
            self.thread.join()
