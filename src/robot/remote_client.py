"""UI는 승인한 작업과 버튼 상태만 보낸다. 원격 실기 경로에는 ServoL 발행자가 없다."""
import logging
from threading import Event
from time import monotonic

from PyQt5.QtCore import QThread, QTimer, Qt, pyqtSignal

from src.robot.ros_link import FRESH_S, Link, new_key

OWNER = new_key()


def enable_remote(cfg):
    cfg["_controller"] = True


class RemoteWorker(QThread):
    status = pyqtSignal(str)
    arrived = pyqtSignal(tuple)
    failed = pyqtSignal(str)
    progress = pyqtSignal(object)
    confirm_grasp = pyqtSignal()

    def __init__(self, kind, args=None):
        super().__init__()
        self.kind, self.args = kind, args or {}
        self.switch = kind == "switch"
        self.cancelled, self.confirmed = Event(), Event()
        self.result = {}
        self.reached = self.pose = self.outputs = self.error = None
        self.job = new_key()
        self.command = dict(step=0, held=False)
        self.last_ready = -1
        self.last_status = self.last_progress = self.confirmation = None
        self.timer = None
        self.pulse = 0.

    def start(self):
        # UI가 멈춘 동안 백그라운드 스레드 혼자 이동 허가를 갱신할 수 없다.
        self.timer = QTimer(self, interval=35, timerType=Qt.PreciseTimer)
        self.timer.timeout.connect(self._tick)
        self.finished.connect(self.timer.stop)
        self._tick()
        self.timer.start()
        super().start()

    def _tick(self):
        self.pulse = monotonic()

    def press(self, part, shaper, length):
        move = dict(direction=part.name, speed=part.speed, length=length, shaper=shaper,
                    taps=part.impulses, ramp=part.ramp_s)
        self.command = dict(step=self.command["step"] + 1, held=True, move=move)
        self._tick()

    def release(self):
        self.command = dict(self.command, held=False)
        self._tick()

    def finish(self):
        self.command = dict(self.command, finish=True)
        self._tick()

    def _status(self, data):
        if data.get("status") and self.last_status != data["status"]:
            self.last_status = data["status"]
            self.status.emit(self.last_status)
        if data.get("progress") is not None and self.last_progress != data["progress"]:
            self.last_progress = data["progress"]
            self.progress.emit(tuple(self.last_progress) if self.kind == "jog" else self.last_progress)
        if data.get("confirm") and not self.confirmation:
            self.confirmation = data["confirmation"]
            self.confirm_grasp.emit()
        if data.get("ready", -1) > self.last_ready:
            self.last_ready = data["ready"]
            self.arrived.emit(tuple(data["pose"]))

    def _exchange(self, link):
        if self.timer is None and self.kind not in ("probe", "panel"):
            raise RuntimeError("제어 작업은 UI 입력 확인이 필요합니다.")
        ticket = None
        accepted = False
        serial = seq = sent = 0
        deadline = monotonic() + 8
        while True:
            for state in link.poll(0.005):
                if state["serial"] <= serial:
                    continue
                serial = state["serial"]
                if state["job"] == self.job:
                    accepted = True
                    deadline = monotonic() + 0.8
                    if state["done"]:
                        if state.get("error"):
                            raise RuntimeError(state["error"])
                        self.result = state.get("result", {})
                        for field in ("pose", "outputs", "reached"):
                            if field in self.result:
                                setattr(self, field, tuple(self.result[field]))
                        return
                    self._status(state)
                elif not state["done"] or (ticket and state["ticket"] != ticket):
                    raise RuntimeError("다른 작업이 드라이버 PC를 사용 중입니다.")
                else:
                    ticket = state["ticket"]
            now = monotonic()
            if now > deadline:
                if not ticket:
                    raise TimeoutError("제어 노드 응답 없음 · 드라이버 PC의 실행 상태와 양쪽 프로그램 버전을 확인하세요.")
                raise TimeoutError("제어 노드 응답 중단 · 현장에서 실제 정지 상태를 확인하세요.")
            if self.cancelled.is_set() and not sent:
                raise InterruptedError("접속 취소")
            if not ticket:
                continue
            pulse = self.pulse if self.timer else now  # 동기식 조회는 모션을 실행할 수 없다.
            if self.timer and now - pulse >= FRESH_S:
                self.cancelled.set()
            if not self.cancelled.is_set() and (pulse == sent or (not self.timer and pulse - sent < .035)):
                continue
            if self.cancelled.is_set() and now - sent < .02:
                continue
            seq += 1
            link.send(dict(job=self.job, owner=OWNER, kind=self.kind, args={} if accepted else self.args,
                           seq=seq, ticket=ticket, cancel=self.cancelled.is_set(),
                           confirmed=self.confirmed.is_set(), confirmation=self.confirmation, **self.command))
            sent = now if self.cancelled.is_set() else pulse
            if seq == 1:
                deadline = now + 1.

    def run(self):
        link = None
        logging.info("START remote %s job=%s", self.kind, self.job)
        try:
            link = Link(server=False)
            self._exchange(link)
        except Exception as exc:
            self.error = str(exc) or type(exc).__name__
            logging.exception("remote %s failed", self.kind)
            self.failed.emit(self.error)
        finally:
            if link:
                link.close()
            logging.info("END remote %s job=%s error=%s", self.kind, self.job, self.error)
