"""그리퍼를 조작하지 않고 현재 높이에서 수평으로 이동한다."""

import csv
import logging
import sys
from queue import Empty, Queue
from threading import Event
from time import monotonic

from PyQt5.QtCore import QThread, pyqtSignal

from src.trajectory.jog import Hold
from src.trajectory.real_route import RouteTrip
from src.trajectory.straight import DT, timed_samples

# 화면 스레드가 GIL을 오래 잡으면 10 ms 위치 명령이 늦어 안전 정지된다(2026-12-18 실기 11.4 ms).
sys.setswitchinterval(0.0005)


class SetupWorker(QThread):
    """TCP 선택과 시작점 조회는 동작 세션과 분리한다."""

    def __init__(self, namespace, switch):
        super().__init__()
        self.namespace, self.switch = namespace, switch
        self.pose = self.outputs = self.error = None
        self.cancelled = Event()

    def run(self):
        node = None
        initialized = False
        logging.info("SETUP start namespace=%s switch_tcp=%s", self.namespace, self.switch)
        try:
            import rclpy
            from rclpy.signals import SignalHandlerOptions
            from src.robot.c1 import C1Setup
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
            initialized = True
            node = rclpy.create_node("pendulum_setup")
            setup = C1Setup(node, self.namespace, self.cancelled.is_set)
            self.pose = setup.prepare(self.switch)
            if not self.switch:
                self.outputs = setup.registered_outputs
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__
            logging.exception("SETUP failed")
        finally:
            if node is not None:
                node.destroy_node()
            if initialized:
                rclpy.try_shutdown()
            logging.info("SETUP end pose=%s outputs=%s error=%s", self.pose, self.outputs, self.error)


class JogWorker(QThread):
    progress = pyqtSignal(tuple)
    tracked = pyqtSignal(tuple)
    status = pyqtSignal(str)
    arrived = pyqtSignal(tuple)
    reached = pyqtSignal(tuple)   # 자동 주행 중 꼭짓점 도착
    failed = pyqtSignal(str)

    def __init__(self, plan, folder, execute, virtual=False, *, outputs=None):
        super().__init__()
        if execute and virtual:
            raise ValueError("가상 모드와 실기 제어를 함께 사용할 수 없습니다.")
        if execute and plan.relative:
            raise ValueError("실기에는 등록된 시작점이 필요합니다.")
        self.virtual = virtual
        self.outputs = outputs
        self.plan, self.folder, self.execute = plan, folder, execute
        self.commands = Queue(maxsize=1)
        self.cancelled = Event()
        self.arm = None
        self.trace = []

    def _check(self):
        if self.cancelled.is_set():
            raise InterruptedError("사용자 정지")

    def _move(self, part):
        self._check()
        logging.info("move=%s start=%s taps=%s speed=%g", part.name, part.start,
                     part.impulses, part.speed)
        if self.arm:
            self.arm.move(part, self.trace)
        else:
            start = monotonic()
            for i, (t, pose) in enumerate(timed_samples(part, start, self.cancelled.wait)):
                self._check()
                if i % 3 == 0:
                    self.progress.emit(pose)
                if i % 5 == 0:
                    self.tracked.emit(("cmd", start + t, tuple(pose)))
            self.progress.emit(part.end)
        self._check()
        with (self.folder / "plan.csv").open("a", newline="") as f:
            writer = csv.writer(f)
            if not f.tell():
                writer.writerow(["stage", "stage_s", "x_mm", "y_mm", "z_mm", "a_deg", "b_deg", "c_deg"])
            if self.arm:
                writer.writerows((row[0], row[1], *row[4:10]) for row in self.trace)
            else:
                writer.writerows((part.name, t, *p) for t, p in part.samples())
        if self.arm:
            self._save_trace()
        logging.info("complete=%s end=%s duration_s=%.2f held_s=%s", part.name, part.end,
                     part.ticks * DT, getattr(part, "held_s", None))

    def _save_trace(self):
        if self.trace:
            from src.robot.doosan import write_trace
            write_trace(self.folder, self.trace, append=True)
            self.trace.clear()

    def _commands(self):
        while True:
            self._check()
            if self.arm:
                self.arm.poll_holding()
            try:
                part = self.commands.get(timeout=0.01)
            except Empty:
                continue
            if part is None:
                return
            if isinstance(part, RouteTrip):
                # 실물 미로 자동 주행: 꼭짓점마다 멈추며 같은 높이·자세로 이동한다.
                logging.info("route=%s points=%s length_mm=%.1f tight=%s",
                             part.name, part.points, part.length_mm, part.tight)
                for segment in part.parts:
                    self._move(segment)
                    self.reached.emit(segment.end)
                self.arrived.emit(part.end)
                continue
            if not isinstance(part, Hold):
                raise ValueError("이 세션에서는 방향 버튼과 실물 미로 주행만 사용할 수 있습니다.")
            self._move(part)
            self.arrived.emit(part.end)

    def run(self):
        node = arm = None
        initialized = False
        try:
            if self.execute or self.virtual:
                import rclpy
                from rclpy.signals import SignalHandlerOptions
                from src.robot.doosan import Doosan
                self.status.emit("제어기 및 준비 위치 확인 중")
                rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
                initialized = True
                if self.virtual:
                    from src.simulation.arm import VirtualArm
                    node = rclpy.create_node("pendulum_jog", namespace=self.plan.cfg["robot_namespace"])
                    arm = VirtualArm(node, self.plan.cfg, cancelled=self.cancelled.is_set,
                                     progress=self.progress.emit, tracking=self.tracked.emit)
                    pose = arm.ready()
                    self.arm = arm
                    self.arrived.emit(pose)
                    self._commands()
                    return
                node = rclpy.create_node("pendulum_jog")
                options = dict(cancelled=self.cancelled.is_set, progress=self.progress.emit,
                               tracking=self.tracked.emit)
                cfg = dict(self.plan.cfg, _diagnostics_folder=self.folder)
                if self.plan.c1:
                    from src.robot.c1 import C1Arm
                    arm = C1Arm(node, cfg, **options)
                    arm.preflight(self.plan.ready, self.outputs)
                else:
                    arm = Doosan(node, cfg, jog_only=True, **options)
                    arm.preflight(self.plan.ready)
                self.arm = arm
            self._check()
            logging.info("Horizontal only at %s, no grip or Z commands", self.plan.ready)
            self.arrived.emit(self.plan.ready)
            self._commands()
        except Exception as exc:
            stopped = self.arm is None or self.arm.stop()
            logging.exception("jog interrupted")
            message = str(exc) or type(exc).__name__
            if self.arm:
                message += " · 정지 요청 수락" if stopped else " · 정지 요청 실패, 장비 확인 필요"
            self.failed.emit(message)
        finally:
            if arm is not None:
                arm.close()
            if node is not None:
                node.destroy_node()
            if initialized:
                rclpy.try_shutdown()
            self._save_trace()
            logging.info("jog session ended")
