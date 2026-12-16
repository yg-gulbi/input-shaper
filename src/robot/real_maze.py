"""C-1 실기 main 전용. 실측 경로와 작업자의 파지 확인이 있어야 다음 단계로 간다."""
import logging
from threading import Event

from PyQt5.QtCore import pyqtSignal

from src.robot.maze_worker import MazeWorker
from src.trajectory.maze_run import Grasp

OPEN = (0, 0, 1)
CLOSED = (1, 0, 0)


class RealMazeWorker(MazeWorker):
    namespace = "/dsr01"
    confirm_grasp = pyqtSignal()

    def __init__(self, cfg, motion, folder, frame):
        super().__init__(cfg, motion, folder)
        self.frame = frame
        self.confirmed = Event()

    def _arm(self, node):
        from src.robot.c1_auto import C1AutoArm
        return C1AutoArm(node, self.cfg, cancelled=self.cancelled.is_set)

    def _grasp(self, arm, at):
        self.status.emit("파지점 정지 확인 · 손잡이 닫기")
        arm.close_handle(at)
        self.confirmed.clear()
        self.confirm_grasp.emit()
        logging.info("waiting for grasp confirmation TCP=%s", at)
        while not self.confirmed.is_set():
            arm.poll_holding()
        arm._check_cancelled()
        arm.settled(at)
        arm._check_cancelled()
        logging.info("operator confirmed grasp TCP=%s", at)

    def _execute(self, arm, trace):
        m = self.motion
        self.frame.check_path(m)
        tcp = self.frame.tcp
        preparing = m.trip.route is None
        start = tcp(m.poses[0])
        if preparing and (len(m.trip.parts) < 2 or start != self.frame.ready or not isinstance(m.trip.parts[1], Grasp)
                          or m.trip.parts[0].end != self.frame.grip
                          or m.trip.parts[1].start != self.frame.grip):
            raise RuntimeError("실측 준비점 또는 파지점 불일치")
        arm.preflight(start, OPEN if preparing else CLOSED)
        first = 0
        for index, (part, last) in enumerate(zip(m.trip.parts, m.ends, strict=True)):
            arm._check_cancelled()
            if isinstance(part, Grasp):
                if not preparing or index != 1:
                    raise RuntimeError("잘못된 실기 파지 단계")
                self._grasp(arm, tcp(part.start))
                self.progress.emit(last)
            else:
                self._move(arm, trace, part, tcp, first, last)
            first = last
        self._observe(arm, tcp)
