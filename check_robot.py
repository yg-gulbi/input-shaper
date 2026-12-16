"""실행 중인 M0609·RG2 ROS 2 드라이버를 한 번 조회한다. 로봇 동작 명령은 보내지 않는다."""

import argparse
from datetime import datetime
from importlib.util import find_spec
import json
import logging
import os
from pathlib import Path
import sys


ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--namespace", help="기본값은 config/straight.json의 robot_namespace")
    parser.add_argument("--panel", action="store_true", help="수동 화면에 상태와 TCP 이름을 JSON으로 반환")
    parser.add_argument("--remote", action="store_true", help="설정 파일의 remote_ros 사용")
    parser.add_argument("--controller", action="store_true", help="드라이버 PC 제어 노드를 통한 패널 상태 조회")
    parser.add_argument("--driver", choices=("virtual", "real"), help="UI 연결 전 드라이버 종류와 ServoL 구독 확인")
    parser.add_argument("--local-driver", action="store_true", help="이 PC의 sodvir 또는 sodreal 조회")
    parser.add_argument("--config", type=Path, default=ROOT / "config/straight.json")
    args = parser.parse_args()
    if args.local_driver and not args.driver:
        parser.error("--local-driver는 --driver와 함께 지정하세요.")
    if args.controller and (args.driver or args.remote or args.namespace not in (None, "/dsr01")):
        parser.error("--controller는 /dsr01 상태 조회 전용입니다.")
    if args.driver and (args.remote or args.namespace):
        parser.error("--driver는 전용 대상 설정을 사용하므로 --remote, --namespace와 함께 쓸 수 없습니다.")
    # 미리보기에서 시작해도 자식 프로세스에만 워크스페이스 환경을 적용한다.
    setup = ROOT.parent / "ws_dsr/install/setup.bash"
    if (setup.exists() and not os.getenv("JOG_ROS_SETUP")
            and any(find_spec(pkg) is None for pkg in ("rclpy", "dsr_msgs2", "onrobot_rg_msgs"))):
        os.environ["JOG_ROS_SETUP"] = "1"
        os.execv("/bin/bash", ["bash", "-c", 'source "$1" && shift && exec "$@"',
                               "check_robot", str(setup), sys.executable, *sys.argv])

    kind = "simulation" if args.driver == "virtual" else "robot"
    folder = ROOT / "experiments" / kind / datetime.now().strftime("%Y%m%d_%H%M%S_%f_check")
    folder.mkdir(parents=True)
    logging.basicConfig(filename=folder / "events.log", level=logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    os.environ.setdefault("ROS_LOG_DIR", str(folder))
    status = 1
    logging.info("START read_only=True argv=%s", sys.argv)
    try:
        cfg = json.loads(args.config.read_text(encoding="utf-8"))
        if args.driver == "virtual":
            from src.robot.network import configure_virtual
            cfg = configure_virtual(cfg, sodvir=args.local_driver)
        elif args.remote or args.driver == "real" or args.controller:
            from src.robot.network import configure_local, configure_remote
            if args.driver:
                from src.robot.network import main_controller
                main_controller({}, cfg)
            if args.local_driver:
                configure_local()
            else:
                configure_remote(cfg)
        ns = args.namespace or cfg["robot_namespace"]
        domain = os.getenv("ROS_DOMAIN_ID", "0")
        server = os.getenv("ROS_DISCOVERY_SERVER")
        peer = os.getenv("ROS_STATIC_PEERS")
        route = f"서버 {server.lstrip(';')}" if server else (f"지정 PC {peer}" if peer else "현재 네트워크")
        if os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST":
            route = "이 PC"
        logging.info("namespace=%s domain=%s server=%s peer=%s", ns, domain, server, peer)
        if args.controller or (args.driver == "real" and not args.local_driver):
            from src.robot.remote_client import RemoteWorker, enable_remote
            enable_remote(cfg)
            request = RemoteWorker("probe" if args.driver else "panel")
            request.run()
            if request.error:
                raise RuntimeError(request.error)
            data = request.result
            data["report"] = f"드라이버 PC · 도메인 {domain} · {ns}\n" + data["report"]
            status = 0 if data["ok"] else 2
            print(json.dumps(data, ensure_ascii=False) if args.panel else data["report"])
            logging.info("controller snapshot=%s", data)
            return status
        import rclpy
        from src.robot.doosan import DoosanStatus
        reader = DoosanStatus
        if args.driver:
            from src.robot.doosan import DriverStatus
            reader = DriverStatus
        elif cfg.get("jog_gripper") == "c1_do":
            from src.robot.c1 import C1Status
            reader = C1Status
        logging.info("status reader=%s", reader.__name__)

        rclpy.init(args=[])
        try:
            node = rclpy.create_node("pendulum_status", enable_rosout=False,
                                     start_parameter_services=False)
            try:
                status_reader = reader(node, ns)
                if args.driver:
                    report = status_reader.check_target(args.driver == "virtual")
                    ok = True
                else:
                    ok, report = status_reader.snapshot()
            finally:
                node.destroy_node()
        finally:
            rclpy.try_shutdown()
        status = 0 if ok else 2
        output = f"ROS 2 도메인 {domain} · {ns} · {route}\n{report}"
        if args.panel:
            output = json.dumps({"report": output, "tcp": getattr(status_reader, "current_tcp", None)},
                                ensure_ascii=False)
        print(output)
        logging.info("snapshot=%s", report)
    except ImportError as exc:
        logging.exception("ROS environment")
        print(f"ROS 2 환경을 확인하세요. ws_dsr/install/setup.bash 필요 ({exc})")
    except Exception as exc:
        logging.exception("snapshot failed")
        print(f"통신 조회 오류 · {exc}")
    finally:
        logging.info("END status=%s", status)
    return status


if __name__ == "__main__":
    sys.exit(main())
