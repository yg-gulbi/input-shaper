"""RG2 손잡이 파지 → 저속 상승 → 수평 직진 → 저속 안착. 기본은 오프라인 미리보기."""

import argparse
import csv
from datetime import datetime
import json
import logging
from pathlib import Path
import time

from src.input_shaper.shapers import ORDERS, shaper_name
from src.trajectory.straight import DT, plan


ROOT = Path(__file__).resolve().parent


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "config/straight.json")
    parser.add_argument("--remote", action="store_true", help="실기 연결 시 remote_ros 설정 사용")
    parser.add_argument("--shaper", type=str.lower, choices=tuple(ORDERS),
                        help="이번 실험의 직진 셰이퍼. 생략하면 설정 파일의 shaper 사용 (기본 zvd)")
    parser.add_argument("--execute", action="store_true", help="실제 M0609 및 RG2에 명령 전송")
    args = parser.parse_args()
    kind = "robot" if args.execute else "simulation"
    stamp = datetime.now().astimezone().strftime("%Y%m%d_%H%M%S_%f")
    start = time.monotonic()
    config_error = None
    try:
        cfg = json.loads(args.config.read_text(encoding="utf-8"))
        if not isinstance(cfg, dict):
            raise ValueError("설정 파일에 JSON 객체가 필요합니다.")
        name = shaper_name(args.shaper if args.shaper is not None else cfg.get("shaper", "zvd"))
        cfg["shaper"] = name
    except (OSError, ValueError) as exc:
        name, config_error = "invalid", exc
    folder = ROOT / "experiments" / kind / f"{stamp}_{name}"
    folder.mkdir(parents=True)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s",
                        handlers=[logging.FileHandler(folder / "events.log"), logging.StreamHandler()])
    logging.info("START execute=%s shaper=%s dt_s=%g config=%s output=%s",
                 args.execute, name, DT, args.config, folder)
    status = "failed"
    try:
        if config_error is not None:
            raise config_error
        logging.info("settings=%s", cfg)
        parts, relative = plan(cfg, execute=args.execute)
        frame = "relative_demo" if relative else "BASE"
        logging.info("frame=%s ready=%s impulses_s_weight=%s", frame, parts[0].start,
                     parts[2].impulses)
        with (folder / "plan.csv").open("w", newline="") as file:
            writer = csv.writer(file)
            writer.writerow(["frame", "stage", "stage_s", "x_mm", "y_mm", "z_mm", "a_deg", "b_deg", "c_deg"])
            for part in parts:
                logging.info("plan %s %.2fs target=%s", part.name, part.ticks * DT, part.end)
                for t, pose in part.samples():
                    writer.writerow([frame, part.name, f"{t:.2f}", *pose])
        if args.execute:
            if args.remote:
                from src.robot.network import configure_remote
                configure_remote(cfg)
            from src.robot.doosan import execute
            execute(cfg, parts, folder)
            status = "tcp_target_reached"
        else:
            logging.info("경로 계산만 완료. RG2 열기 → 접근 → 파지 확인 → 상승 → 직진 → 하강 → 파지 유지")
            status = "preview_only"
        return 0
    except (Exception, KeyboardInterrupt):
        logging.exception("ABORT")
        return 1
    finally:
        logging.info("END status=%s elapsed_s=%.3f", status, time.monotonic() - start)


if __name__ == "__main__":
    raise SystemExit(main())
