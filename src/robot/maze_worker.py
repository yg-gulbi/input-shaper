"""입구 배치와 A* 주행의 ROS 세션. 구체적인 팔과 파지 동작은 각 백엔드에서 지정한다."""
import logging
from dataclasses import replace
from threading import Event
from time import monotonic

from PyQt5.QtCore import QThread, pyqtSignal

from src.trajectory.straight import DT


class MazeWorker(QThread):
    progress = pyqtSignal(int)
    status = pyqtSignal(str)

    def __init__(self, cfg, motion, folder):
        super().__init__()
        self.cfg, self.motion, self.folder = dict(cfg, _diagnostics_folder=folder), motion, folder
        self.cancelled = Event()
        self.error = self.reached = None
        self.moving = False
        self.trace_start = 0

    def _move(self, arm, trace, part, tcp, first, last):
        segment = replace(part, start=tcp(part.start), end=tcp(part.end))
        offset = first - len(trace) - 1
        arm.progress = lambda pose: self.progress.emit(offset + len(trace))
        self.trace_start = len(trace)
        self.moving = True
        arm.move(segment, trace)
        self.moving = False
        self.progress.emit(last)

    def _observe(self, arm, tcp):
        m = self.motion
        start = monotonic()
        first = i = m.ends[-1]
        shown = i
        while i < m.last:
            arm.poll_holding()
            i = min(m.last, first + int((monotonic() - start) / DT))
            if i - shown >= 5 or i == m.last:
                self.progress.emit(i)
                shown = i
        arm.check_session()
        arm.settled(tcp(m.poses[-1]))
        arm._check_cancelled()
        self.reached = m.poses[-1]

    def run(self):
        node = arm = None
        initialized = False
        trace = []
        logging.info("START %s namespace=%s", type(self).__name__, self.namespace)
        try:
            import rclpy
            from rclpy.signals import SignalHandlerOptions
            from src.robot.doosan import write_trace
            rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
            initialized = True
            node = rclpy.create_node("pendulum_main", namespace=self.namespace)
            arm = self._arm(node)
            self._execute(arm, trace)
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__
            logging.exception("maze trip failed")
            if self.moving and arm is not None and len(trace) > self.trace_start:
                self.error += " · 정지 요청 수락" if arm.stop() else " · 정지 요청 실패, 장비 확인 필요"
        finally:
            if arm is not None:
                arm.close()
            if node is not None:
                node.destroy_node()
            if initialized:
                rclpy.try_shutdown()
            if trace:
                try:
                    write_trace(self.folder, trace, append=True)
                except OSError:
                    logging.exception("maze stream trace write failed")
                    self.error = (self.error or "") + " · 피드백 저장 실패"
            logging.info("END %s reached=%s error=%s", type(self).__name__, self.reached, self.error)
