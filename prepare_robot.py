"""C-1 실기 준비: 툴 Tool Weight, TCP GripperDA_v1 선택과 RG2 출력 맞춤. 팔 이동 명령은 보내지 않는다."""
import argparse
from datetime import datetime
import json
import logging
import os
from pathlib import Path
import sys
from time import sleep

ROOT = Path(__file__).resolve().parent
TOOL, TCP = "Tool Weight", "GripperDA_v1"
OUTPUTS = {"open": (0, 0, 1), "close": (1, 0, 0)}


class Prepare:
    def __init__(self, ns):
        import rclpy
        from dsr_msgs2 import srv
        self.rclpy, self.srv = rclpy, srv
        rclpy.init()
        self.node = rclpy.create_node("input_shaper_prepare")
        self.base = ns.rstrip("/") + "/dsr_controller2/"
        self.clients = {}

    def call(self, cls, path, **kw):
        cli = self.clients.get(path) or self.node.create_client(cls, self.base + path)
        self.clients[path] = cli
        if not cli.wait_for_service(timeout_sec=5.0):
            raise RuntimeError(f"서비스 없음 {self.base + path}")
        fut = cli.call_async(cls.Request(**kw))
        self.rclpy.spin_until_future_complete(self.node, fut, timeout_sec=5.0)
        if fut.result() is None:
            raise RuntimeError(f"응답 없음 {self.base + path}")
        return fut.result()

    def state(self):
        s = self.srv
        return dict(
            system=self.call(s.GetRobotSystem, "system/get_robot_system").robot_system,
            mode=self.call(s.GetRobotMode, "system/get_robot_mode").robot_mode,
            state=self.call(s.GetRobotState, "system/get_robot_state").robot_state,
            tool=self.call(s.GetCurrentTool, "tool/get_current_tool").info,
            tcp=self.call(s.GetCurrentTcp, "tcp/get_current_tcp").info,
            do=tuple(int(self.call(s.GetCtrlBoxDigitalOutput, "io/get_ctrl_box_digital_output",
                                   index=i).value) for i in (1, 2, 3)),
        )

    def stationary(self):
        for _ in range(3):
            vel = self.call(self.srv.GetCurrentVelx, "aux_control/get_current_velx", ref=0).vel
            if not all(abs(v) <= 0.1 for v in vel):
                return False
            sleep(0.05)
        return True

    def set_mode(self, mode):
        self.call(self.srv.SetRobotMode, "system/set_robot_mode", robot_mode=mode)
        sleep(0.5 if mode == 0 else 1.0)

    def close(self):
        self.node.destroy_node()
        self.rclpy.shutdown()


def describe(st):
    mode = {0: "수동", 1: "자동"}.get(st["mode"], str(st["mode"]))
    return f"툴 '{st['tool']}' · TCP '{st['tcp']}' · {mode} · DO1/2/3 {st['do']}"


def run(prep, gripper, gripper_only=False):
    srv = prep.srv
    before = prep.state()
    logging.info("before %s", before)
    lines = [f"전   {describe(before)}"]
    if before["system"] != 0:
        raise RuntimeError("실기 제어기가 아닙니다.")
    if before["state"] != 1:
        raise RuntimeError("로봇이 대기 상태가 아닙니다. 펜던트에서 상태를 확인하세요.")
    if not prep.stationary():
        raise RuntimeError("로봇이 움직이는 중입니다. 정지 후 다시 시도하세요.")

    if not gripper_only and (before["tool"] != TOOL or before["tcp"] != TCP):
        logging.info("set tool/tcp %s/%s -> %s/%s", before["tool"], before["tcp"], TOOL, TCP)
        prep.set_mode(0)
        try:
            if prep.call(srv.GetRobotMode, "system/get_robot_mode").robot_mode != 0:
                raise RuntimeError("수동 모드 전환 실패")
            if before["tool"] != TOOL:
                prep.call(srv.SetCurrentTool, "tool/set_current_tool", name=TOOL)
            if before["tcp"] != TCP:
                prep.call(srv.SetCurrentTcp, "tcp/set_current_tcp", name=TCP)
            sleep(0.3)
        finally:
            # 설정 실패와 관계없이 자동 모드로 되돌린다. 결과는 아래에서 다시 조회한다.
            prep.set_mode(1)

    if gripper != "keep":
        target = OUTPUTS[gripper]
        logging.info("set DO1/2/3 %s -> %s", before["do"], target)
        for index, value in zip((1, 2, 3), target):
            prep.call(srv.SetCtrlBoxDigitalOutput, "io/set_ctrl_box_digital_output",
                      index=index, value=value)
        sleep(0.5)

    after = prep.state()
    logging.info("after %s", after)
    lines.append(f"후   {describe(after)}")
    problems = []
    if not gripper_only and after["tool"] != TOOL:
        problems.append(f"툴 {TOOL} 미설정")
    if not gripper_only and after["tcp"] != TCP:
        problems.append(f"TCP {TCP} 미설정")
    if after["mode"] != 1:
        problems.append("자동 모드 아님")
    if gripper != "keep" and after["do"] != OUTPUTS[gripper]:
        problems.append(f"출력 {OUTPUTS[gripper]} 불일치")
    lines.append("준비 완료" if not problems else "준비 실패 · " + " · ".join(problems) + " · 펜던트에서 확인")
    return not problems, "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--namespace", default=None, help="기본값은 설정 파일의 robot_namespace")
    parser.add_argument("--gripper", choices=("open", "close", "keep"), default="keep",
                        help="open (0,0,1) · close (1,0,0) · keep 출력 유지")
    parser.add_argument("--gripper-only", action="store_true", help="툴·TCP는 건드리지 않고 RG2 출력만 바꾼다")
    parser.add_argument("--config", type=Path, default=ROOT / "config" / "straight.json")
    args = parser.parse_args()
    if args.gripper_only and args.gripper == "keep":
        parser.error("--gripper-only는 --gripper open 또는 close와 함께 지정하세요.")

    folder = ROOT / "experiments" / "robot" / datetime.now().strftime("%Y%m%d_%H%M%S_%f_prepare")
    folder.mkdir(parents=True)
    logging.basicConfig(filename=folder / "events.log", level=logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    os.environ.setdefault("ROS_LOG_DIR", str(folder))
    logging.info("START argv=%s", sys.argv)
    status, report, prep = 1, "", None
    try:
        cfg = json.loads(args.config.read_text(encoding="utf-8"))
        ns = args.namespace or cfg["robot_namespace"]
        prep = Prepare(ns)
        ok, report = run(prep, args.gripper, args.gripper_only)
        status = 0 if ok else 2
    except Exception as exc:
        logging.exception("prepare failed")
        report = f"준비 중단 · {exc}"
    finally:
        if prep:
            prep.close()
    print(report)
    logging.info("END status=%s", status)
    sys.exit(status)


if __name__ == "__main__":
    main()
