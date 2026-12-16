"""공용 서버·장비 없이 UI ↔ 중계 ↔ 제어 ↔ 위치를 복사하는 모의 ROS 드라이버를 시험한다."""
import csv
from datetime import datetime
import json
import logging
import multiprocessing
import os
from pathlib import Path
from time import monotonic, sleep
import unittest
from unittest.mock import patch

from src.robot.network import configure_local
from src.robot.ros_link import new_key

ROOT = Path(__file__).resolve().parents[1]


def link_child(pipe, folder):
    import run_controller
    with patch.object(run_controller, "configure_remote", lambda _: configure_local(181)):
        run_controller.relay(pipe, {}, folder)


def mock_driver(namespace, folder, ready, closing):
    configure_local(179)
    import rclpy
    from dsr_msgs2 import srv
    from dsr_msgs2.msg import ServolStream
    from std_msgs.msg import Float64MultiArray
    rclpy.init(args=[])
    node = rclpy.create_node("dsr_controller2", namespace=namespace)
    pose = [506., -227., 147., 171., 179., 172.]
    base = namespace + "/dsr_controller2/"
    with (folder / "mock_received.csv").open("w", buffering=1) as fp:
        def target(msg):
            pose[:] = msg.pos
            print(monotonic(), *pose, sep=",", file=fp)

        def respond(req, res):
            res.success = True
            if isinstance(req, srv.GetRobotState.Request):
                res.robot_state = 1
            elif isinstance(req, srv.GetRobotMode.Request):
                res.robot_mode = 1
            elif isinstance(req, srv.GetCurrentTcp.Request):
                res.info = "GripperDA_v1"
            elif isinstance(req, srv.GetCurrentTool.Request):
                res.info = "Tool Weight"
            elif isinstance(req, srv.GetCurrentPosx.Request):
                res.task_pos_info = [Float64MultiArray(data=pose)]
            elif isinstance(req, srv.GetCtrlBoxDigitalOutput.Request):
                res.value = int(req.index == 3)
            elif isinstance(req, srv.MoveStop.Request):
                print(monotonic(), "stop", sep=",", file=fp)
            return res

        node.create_subscription(ServolStream, base + "servol_stream", target, 20)
        for cls, suffix in (
            (srv.GetRobotSystem, "system/get_robot_system"), (srv.GetRobotState, "system/get_robot_state"),
            (srv.GetRobotMode, "system/get_robot_mode"), (srv.GetCurrentTcp, "tcp/get_current_tcp"),
            (srv.GetCurrentTool, "tool/get_current_tool"), (srv.GetCurrentPosx, "aux_control/get_current_posx"),
            (srv.GetCurrentVelx, "aux_control/get_current_velx"), (srv.MoveStop, "motion/move_stop"),
            (srv.GetCtrlBoxDigitalOutput, "io/get_ctrl_box_digital_output")):
            node.create_service(cls, base + suffix, respond)
        ready.set()
        while not closing.is_set():
            rclpy.spin_once(node, timeout_sec=.04)
    node.destroy_node()
    rclpy.shutdown()


def driver_child(pipe, folder, namespace, closing):
    configure_local(179)
    import run_controller
    from src.robot.remote_control import Controller
    from src.robot.doosan import DoosanStatus
    logging.basicConfig(filename=folder / "events.log", format=run_controller.FORMAT, level=logging.INFO, force=True)
    logging.info("START mock driver side domain 179 namespace=%s", namespace)
    cfg = json.loads((ROOT / "config/straight.json").read_text())
    init = DoosanStatus.__init__

    def mock_init(self, node, ns, cancelled=None):
        init(self, node, namespace, cancelled)
    # 모든 로봇 클라이언트는 이 테스트 고유의 임시 이름만 본다.
    with patch.object(DoosanStatus, "__init__", mock_init):
        controller = Controller(cfg, {}, folder)
        try:
            run_controller.serve(controller, pipe, closing)
        finally:
            controller.close()
            pipe.send(None)
            pipe.close()
            logging.info("END mock driver side")


@unittest.skipUnless(os.environ.get("SHAPER_TEST_LOOPBACK") == "1", "로컬 DDS 통합 검사 선택 시 실행")
class SplitLoopback(unittest.TestCase):
    def test_remote_jog_and_link_loss(self):
        from PyQt5.QtWidgets import QApplication
        from src.robot.remote_client import RemoteWorker
        from src.trajectory.jog import JogPlan
        app = QApplication.instance() or QApplication(["test", "-platform", "offscreen"])
        self.assertEqual(os.getenv("ROS_DOMAIN_ID"), "181")
        self.assertEqual(os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE"), "LOCALHOST")
        self.assertFalse(os.getenv("ROS_DISCOVERY_SERVER") or os.getenv("ROS_STATIC_PEERS"))
        ctx = multiprocessing.get_context("spawn")
        a, b = ctx.Pipe()
        closing, ready = ctx.Event(), ctx.Event()
        folder = ROOT / "logs" / datetime.now().strftime("%Y%m%d_%H%M%S_%f_split_mock")
        folder.mkdir(parents=True)
        print("START split ROS mock test", folder, "relay=181 driver=179", flush=True)
        configure_local(181)
        ns = "/mock_" + new_key()
        processes = []

        def start(target, *args):
            child = ctx.Process(target=target, args=args)
            child.start()
            processes.append(child)

        def wait(condition, seconds=10):
            limit = monotonic() + seconds
            while not condition() and monotonic() < limit:
                app.processEvents()
                sleep(.005)
            self.assertTrue(condition(), "UI timeout")

        worker = None
        try:
            start(mock_driver, ns, folder, ready, closing)
            start(link_child, a, folder)
            self.assertTrue(ready.wait(6))
            self.assertTrue(b.poll(8))
            self.assertIsNone(b.recv())
            start(driver_child, b, folder, ns, closing)
            a.close()
            b.close()
            for kind in ("probe", "panel", "register"):
                job = RemoteWorker(kind)
                job.start()
                wait(lambda: not job.isRunning())
                self.assertFalse(job.error, job.error)
                if kind != "register":
                    self.assertTrue(job.result["ok"])
            self.assertEqual(job.outputs, (0, 0, 1))
            self.assertFalse((folder / "mock_received.csv").read_text())
            worker = RemoteWorker("jog", job.result)
            poses = []
            worker.arrived.connect(poses.append)
            worker.start()
            wait(lambda: poses or worker.error)
            self.assertFalse(worker.error, worker.error)
            plan = JogPlan.from_ready(json.loads((ROOT / "config/straight.json").read_text()), poses[0])
            for index, speed in enumerate((10, 40), 1):
                plan.set_speed(speed)
                part = plan.hold(poses[-1], "left", "zv", 1000)
                worker.press(part, "zv", 1000)
                # 첫 이동은 이전 DO1 정지 시점(6.45 s)을 넘기고, 둘 다 정속 구간까지 진행한다.
                distance = 60 if speed == 10 else 64
                wait(lambda: worker.error or (worker.last_progress and
                     worker.last_progress[1] > poses[-1][1]+distance))
                worker.release()
                wait(lambda: worker.error or len(poses) == index+1)
                self.assertFalse(worker.error, worker.error)
                self.assertGreater(poses[-1][1], poses[-2][1])
                print("release and settle +Y", speed, "mm/s", poses[-1], flush=True)
            worker.press(plan.hold(poses[-1], "right", "zvd", 150), "zvd", 150)
            wait(lambda: worker.error or worker.last_progress[1] < poses[-1][1]-1)
            self.assertFalse(worker.error, worker.error)
            # GUI 실행 허가가 끊기면 클라이언트 발신 자체도 막아서 서버의 독립 만료를 확인한다.
            with patch("src.robot.remote_client.Link.send", return_value=False):
                worker.timer.stop()
                wait(lambda: not worker.isRunning())
            self.assertTrue(worker.error)
            received = (folder / "mock_received.csv").read_text().splitlines()
            self.assertTrue(received[-1].endswith(",stop"))
            with (folder / worker.job / "diagnostics.csv").open() as log:
                rows = list(csv.DictReader(log))
            self.assertTrue({"output", "position", "velocity", "publish"} <= {r["event"] for r in rows})
            sent = [float(r["publish_begin_s"]) for r in rows if r["event"] == "publish"]
            y = [float(r["cmd_y"]) for r in rows if r["event"] == "publish"]
            self.assertEqual(len(sent), len(received)-1)
            start = 0
            peaks = []
            for i in range(1, len(sent)+1):
                if i == len(sent) or sent[i] - sent[i-1] > .05:
                    self.assertGreater(i-start, 2)
                    peak = max(abs(y[j]-y[j-1])/.01 for j in range(start+1, i))
                    peaks.append(round(peak, 4))
                    print("samples", i-start, "avg Hz", round((i-start-1)/(sent[i-1]-sent[start]), 3),
                          "planned peak mm/s", peaks[-1])
                    start = i
            self.assertEqual(peaks[:2], [10., 40.])
            print("received", len(sent), "samples, stop after loss", received[-1], flush=True)
        finally:
            if worker and worker.isRunning():
                worker.cancelled.set()
                worker.wait(6000)
            closing.set()
            for child in reversed(processes):
                child.join(5)
                if child.is_alive():
                    child.terminate()
                    child.join(3)
            print("END mock child exits", [child.exitcode for child in processes], flush=True)
        self.assertTrue(all(child.exitcode == 0 for child in processes))
