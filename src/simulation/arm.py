"""가상 M0609만 허용한다. RG2 없이 준비된 TCP 위치에서 수평 이동한다."""

import logging
import os
from time import monotonic

import rclpy
from dsr_msgs2 import srv

from src.robot.doosan import ArmStream, _near, _pose


class VirtualArm(ArmStream):
    uses_rg2 = False

    def __init__(self, node, cfg, **kwargs):
        domain, namespace = (10, "/dsr01") if cfg.get("sodvir") is True else (182, "/shaper_sim")
        if (node.context.get_domain_id() != domain or cfg["robot_namespace"] != namespace
                or os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") != "LOCALHOST"
                or os.getenv("ROS_DISCOVERY_SERVER") or os.getenv("ROS_STATIC_PEERS")):
            raise RuntimeError("시뮬레이션 전용 ROS 환경을 확인하세요.")
        super().__init__(node, cfg, **kwargs)
        self.clients[srv.GetCurrentPosj] = node.create_client(srv.GetCurrentPosj, self.base + "aux_control/get_current_posj")
        self.clients[srv.MoveJoint] = node.create_client(srv.MoveJoint, self.base + "motion/move_joint")

    def check_session(self):
        super().check_session()
        if self.call(srv.GetRobotSystem).robot_system != 1:
            raise RuntimeError("두산 가상 모드 응답이 없어 시뮬레이션 중단")

    def check_feedback(self, holding=None):
        if self.fault:
            raise RuntimeError(f"가상 제어기 오류 {self.fault}")

    def servo_command(self, part):
        # 가상 제어기 전용 추종 한도. TCP 위치 명령 자체는 선택 속도와 계획 가속도를 따른다.
        if not 0 < part.speed <= 40.:
            raise ValueError("가상 팔의 계획 속도는 최대 40 mm/s입니다.")
        msg = super().servo_command(part)
        msg.vel[0] = max(15., 1.5 * part.speed)
        msg.acc[0] = max(160., 16. * part.speed)
        msg.time = 0.10
        return msg

    def _wait_for_controller(self):
        # DDS 연결이 먼저 성립해도 ROS 그래프의 노드 이름과 서비스 소속은 늦게 보일 수 있다.
        owner = ("dsr_controller2", self.ns)
        started = monotonic()
        waiting = "서비스와 ServoL 구독"
        while monotonic() - started < 6:
            self._check_cancelled()
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if not self.pub.get_subscription_count() or not all(c.service_is_ready() for c in self.clients.values()):
                waiting = "서비스와 ServoL 구독"
                continue
            if owner not in self.node.get_node_names_and_namespaces():
                waiting = "제어기 노드 이름"
                continue
            services = dict(self.node.get_service_names_and_types_by_node(*owner))
            targets = self.node.get_subscriptions_info_by_topic(self.pub.topic_name)
            if (all(c.srv_name in services for c in self.clients.values())
                    and any((t.node_name, t.node_namespace) == owner for t in targets)):
                logging.info("virtual graph ready namespace=%s elapsed=%.3fs", self.ns, monotonic() - started)
                return
            waiting = "서비스와 ServoL 구독의 소속"
        launch = "sodvir" if self.cfg.get("sodvir") else "bash start_virtual.sh"
        raise TimeoutError(f"가상 제어기 연결 시간 초과 · {waiting} 미확인 · {launch} 실행 상태를 확인하세요.")

    def ready(self, *, allow_home=True):
        self._wait_for_controller()
        self._check_cancelled()
        self.check_session()
        if self.call(srv.GetRobotState).robot_state != 1:
            raise RuntimeError("가상 팔이 대기 상태가 아닙니다.")
        joints = self.call(srv.GetCurrentPosj).pos
        logging.info("virtual system=1 joints=%s", joints)
        # 초기 0도 자세에서는 팔이 수직으로 완전히 펴져 있다.
        if max(map(abs, joints)) < 0.01:
            if not allow_home:
                raise RuntimeError("가상 팔의 위치가 초기화됐습니다. 입구 배치부터 다시 시작하세요.")
            goal = [0., 0., 90., 0., 90., 0.]
            logging.info("virtual initial pose movej=%s", goal)
            try:
                self.call(srv.MoveJoint, pos=goal, vel=30., acc=45., sync_type=1)
                end, count, anchor = monotonic() + 10, 0, None
                while monotonic() < end:
                    self.poll_holding()
                    actual = self.call(srv.GetCurrentPosj).pos
                    if (not all(abs(a-b) < 0.1 for a, b in zip(actual, goal, strict=True))
                            or self.call(srv.GetRobotState).robot_state != 1):
                        count = 0
                        continue
                    # MoveJoint 직후 첫 TCP가 이전 표본일 수 있어 같은 위치에서 정지한 뒤 기준점을 잡는다.
                    pose = _pose(self.call(srv.GetCurrentPosx, ref=0))
                    vel = self.call(srv.GetCurrentVelx, ref=0).vel
                    if not all(abs(v) <= 0.1 for v in vel):
                        count = 0
                        continue
                    if not count or not _near(pose, anchor, 0.25):
                        anchor, count = pose, 0
                    count += 1
                    if count == 3:
                        logging.info("virtual home stable TCP=%s", pose)
                        break
                else:
                    raise TimeoutError("가상 준비 자세 또는 TCP 정지 확인 시간 초과")
            except Exception:
                self.stop()
                raise
        else:
            pose = _pose(self.call(srv.GetCurrentPosx, ref=0))
        self.settled(pose)
        return pose
