"""별도 실행된 로컬 실기 드라이버와 연결한다. 시작만으로 로봇 명령을 내리지 않는다."""
import argparse
from datetime import datetime
import json
import logging
import multiprocessing
import os
from pathlib import Path
import signal
import sys
from threading import Event
from time import monotonic

from src.robot.network import configure_local, configure_remote, main_controller
from src.robot.ros_link import Link

ROOT = Path(__file__).resolve().parent
FORMAT = "%(asctime)s %(levelname)s %(message)s"


def relay(pipe, cfg, folder):
    """공용 검색은 이 프로세스에만 적용한다. dsr_* 서비스와 ServoL은 만들지 않는다."""
    signal.signal(signal.SIGINT, signal.SIG_IGN)
    logging.basicConfig(filename=folder / "relay.log", level=logging.INFO, format=FORMAT)
    logging.info("START relay")
    link = None
    try:
        configure_remote(cfg)
        link = Link(server=True)
        pipe.send(None)
        while True:
            if pipe.poll():
                status = pipe.recv()
                if status is None:
                    return
                link.send(status)
            for msg in link.poll(0.004):
                pipe.send((msg, monotonic()))
    except Exception:
        logging.exception("relay interrupted")
        raise
    finally:
        if link:
            link.close()
        pipe.close()
        logging.info("END relay")


def serve(controller, pipe, closing):
    deadline = 0
    serial = 0
    while not closing.is_set():
        if pipe.poll(0.005):
            msg, received = pipe.recv()
            try:
                controller.accept(msg, received)
            except Exception:
                logging.exception("invalid command")
                if not controller.state["done"]:
                    controller.lease.set()
        now = monotonic()
        if now >= deadline:
            serial += 1
            pipe.send(dict(controller.state, serial=serial))
            deadline = now + 0.04


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--real", action="store_true", required=True, help="이 PC의 실기 전용")
    parser.parse_args()
    folder = ROOT / "experiments/robot" / datetime.now().strftime("%Y%m%d_%H%M%S_%f_controller")
    folder.mkdir(parents=True)
    logging.basicConfig(level=logging.INFO, format=FORMAT,
                        handlers=[logging.FileHandler(folder / "events.log"), logging.StreamHandler()])
    os.environ["ROS_LOG_DIR"] = str(folder)
    logging.info("START controller path=%s real=True", folder)
    process = controller = pipe = None
    closing = Event()
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda *_: closing.set())
    try:
        import rclpy
        from dsr_msgs2 import srv
        from src.robot.remote_control import Controller
        jog = json.loads((ROOT / "config/straight.json").read_text())
        auto = main_controller(json.loads((ROOT / "config/main_real.json").read_text()), jog)
        configure_local()
        logging.info("local driver /dsr01 jog=%s main=%s", jog, auto)
        controller = Controller(jog, auto, folder)
        ctx = multiprocessing.get_context("spawn")
        pipe, remote = ctx.Pipe()
        process = ctx.Process(target=relay, args=(remote, jog, folder), daemon=True)
        process.start()
        remote.close()
        if not pipe.poll(10) or pipe.recv() is not None:
            raise RuntimeError("공용 통신 노드 시작 실패 · relay.log 확인")
        print("실기 제어 대기 · 원격 송신자 인증 없음 · 신뢰할 수 있는 전용망에서만 사용하세요.", flush=True)
        serve(controller, pipe, closing)
        return 0
    except Exception:
        logging.exception("controller failed · ROS 환경과 relay.log 확인")
        return 1
    finally:
        if controller:
            controller.close()
        if pipe:
            try:
                pipe.send(None)
            except (BrokenPipeError, OSError):
                pass
            pipe.close()
        if process and process.pid:
            process.join(3)
            if process.is_alive():
                process.terminate()
                process.join()
        logging.info("END controller")


if __name__ == "__main__":
    sys.exit(main())
