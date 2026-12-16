"""드라이버 PC의 단조 시계로 조회·관측·발행을 기록한다. 제어기 시각은 알 수 없다."""

import csv
import logging
from math import isfinite
from pathlib import Path
from queue import Full, Queue
from threading import Event, Thread
from time import monotonic

import rclpy
from rclpy.executors import SingleThreadedExecutor
from dsr_msgs2 import srv


class ReadExecutor:
    """동작 노드와 분리된 읽기 전용 ROS 노드. 회신 처리는 100 Hz 루프와 독립적이다."""

    def __init__(self, owner):
        self.stop = Event()
        self.error = None
        self.node = rclpy.create_node("pendulum_sensing", context=owner.node.context,
                                      namespace=owner.ns, use_global_arguments=False,
                                      start_parameter_services=False, enable_rosout=False)
        try:
            self.clients = {cls: self.node.create_client(cls, owner.clients[cls].srv_name)
                            for cls in (srv.GetCtrlBoxDigitalOutput, srv.GetCurrentPosx, srv.GetCurrentVelx)}
            self.executor = SingleThreadedExecutor(context=self.node.context)
            self.executor.add_node(self.node)
            self.thread = Thread(target=self._spin, name="pendulum_sensing", daemon=True)
            self.thread.start()
        except Exception:
            self.node.destroy_node()
            raise

    def _spin(self):
        try:
            while not self.stop.is_set():
                self.executor.spin_once(timeout_sec=.01)
        except Exception as exc:
            self.error = exc
            logging.exception("sensing executor failed")

    def close(self):
        self.stop.set()
        self.thread.join()
        self.executor.shutdown()
        self.node.destroy_node()


class Receipt:
    """회신 콜백 실행과 동작 루프 확인 시점을 구분한다. 완료를 관측하지 못하면 보수적으로 판정한다."""

    def __init__(self, requested=0.):
        self.requested = requested
        self.completed = None

    def mark(self, future):
        if future.done() and self.completed is None:
            self.completed = monotonic()

    def inspect(self, future, now):
        # 아직 콜백이 실행되지 않았다면 done()을 본 시각만 상한으로 쓸 수 있다.
        observed = self.completed
        if observed is None and future.done():
            observed = now
        if (observed if observed is not None else now) - self.requested > .25:
            return "timeout"
        if observed is None:
            return "pending"
        return "stale" if now - observed > .25 else "ok"


class Diagnostics:
    """제어 루프에서는 파일을 쓰거나 대기하지 않는다. 누락과 쓰기 실패는 종료 로그로 남긴다."""

    fields = ("stage", "event", "result", "request_s", "completion_seen_s", "checked_s",
              "planned_s", "publish_begin_s", "publish_end_s", "channel", "expected", "value", "error_mm",
              *("cmd_" + a for a in "xyzabc"), *("actual_" + a for a in "xyzabc"),
              *("vel_" + a for a in "xyzabc"), *("estimated_acc_" + a for a in "xyz"))

    def __init__(self, folder):
        self.stage = "idle"
        self.thread = None
        self.dropped = 0
        if folder:
            self.path = Path(folder) / "diagnostics.csv"
            self.queue = Queue(maxsize=1024)
            self.thread = Thread(target=self._write, name="pendulum_csv", daemon=True)
            self.thread.start()

    def record(self, event, result, *, receipt=None, **fields):
        if self.thread is None:
            return
        if receipt is not None:
            fields.update(request_s=receipt.requested, completion_seen_s=receipt.completed)
        try:
            self.queue.put_nowait(dict(stage=self.stage, event=event, result=result, **fields))
        except Full:
            self.dropped += 1

    def _write(self):
        try:
            with self.path.open("a", newline="") as fp:
                writer = csv.DictWriter(fp, fieldnames=self.fields)
                if fp.tell() == 0:
                    writer.writeheader()
                while (row := self.queue.get()) is not None:
                    for field in ("cmd", "actual", "vel", "estimated_acc"):
                        for axis, value in zip("xyzabc", row.pop(field, ())):
                            row[field + "_" + axis] = value
                    writer.writerow(row)
                    if row["result"] != "ok":
                        fp.flush()
        except Exception:
            logging.exception("diagnostics.csv write failed")

    def close(self):
        if self.thread:
            while self.thread.is_alive():
                try:
                    self.queue.put(None, timeout=.05)
                    break
                except Full:
                    continue
            self.thread.join()
            self.thread = None
            logging.info("diagnostics=%s dropped_rows=%d", self.path, self.dropped)


class VelocitySamples:
    """속도 서비스의 반환값과 요청 시각 간격으로 추정한 가속도를 구분한다."""

    def __init__(self, diagnostics):
        self.log = diagnostics
        self.future = self.last = None

    def tick(self, i, client):
        if self.future is not None:
            now = monotonic()
            status = self.receipt.inspect(self.future, now)
            if status == "pending":
                return
            velocity = acceleration = ()
            if status == "ok":
                reply = self.future.result()
                if reply.success and len(reply.vel) == 6 and all(map(isfinite, reply.vel)):
                    velocity = tuple(reply.vel)
                    if self.last:
                        dt = self.receipt.requested - self.last[0]
                        if dt > 0:
                            acceleration = tuple((v - u) / dt for v, u in zip(velocity[:3], self.last[1]))
                else:
                    status = "invalid"
            self.last = (self.receipt.requested, velocity) if velocity else None
            self.log.record("velocity", status, receipt=self.receipt, checked_s=now,
                            vel=velocity, estimated_acc=acceleration)
            self.future.cancel()
            self.future = None
        # 위치 요청과 5틱 어긋나게 보내며 회신이 없어도 이동 루프는 기다리지 않는다.
        if i % 10 == 5:
            self.receipt = Receipt(monotonic())
            self.future = client.call_async(srv.GetCurrentVelx.Request(ref=0))
            self.future.add_done_callback(self.receipt.mark)

    def close(self):
        if self.future is not None:
            self.log.record("velocity", "cancel", receipt=self.receipt, checked_s=monotonic())
            self.future.cancel()
            self.future = None
