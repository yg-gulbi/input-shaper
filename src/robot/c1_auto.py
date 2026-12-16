"""C-1 main 전용 쓰기 경로. 수동 제어에는 그리퍼 출력 쓰기 권한이 없다."""
import logging
from time import monotonic

from dsr_msgs2 import srv

from src.robot.c1 import C1Arm
from src.robot.network import main_controller
from src.robot.real_maze import OPEN, CLOSED


class C1AutoArm(C1Arm):
    def __init__(self, node, cfg, **kwargs):
        main_controller({}, cfg)
        if node.context.get_domain_id() != 10 or node.get_namespace() != "/dsr01":
            raise RuntimeError("실기 제어 도메인 또는 네임스페이스 불일치")
        super().__init__(node, cfg, **kwargs)
        self.tracking_limit_mm = cfg["tracking_limit_mm"]
        cls = srv.SetCtrlBoxDigitalOutput
        self.clients[cls] = node.create_client(cls, self.base + "io/set_ctrl_box_digital_output")
        self.next_owner_check = 0.

    def check_feedback(self, holding=None):
        super().check_feedback(holding)
        if monotonic() >= self.next_owner_check:
            if self.node.count_publishers(self.pub.topic_name) != 1:
                raise RuntimeError("ServoL 동시 발행 감지")
            self.next_owner_check = monotonic() + 0.1

    def close_handle(self, target):
        if self.expected != OPEN:
            raise RuntimeError("그리퍼가 열린 상태에서만 파지를 시작할 수 있습니다.")
        self.settled(target)
        # scraper_pick과 같은 순서. 오류·중단 시 자동으로 재시도하거나 열지 않는다.
        for index, value in ((1, 0), (2, 0), (3, 0), (1, 1)):
            if index == 1 and value and self.outputs() != (0, 0, 0):
                raise RuntimeError("닫기 전 그리퍼 출력 초기화 확인 실패")
            self.check_write()
            if self.motion_publishers() != [self.node.get_fully_qualified_name()]:
                raise RuntimeError("파지 중 다른 ServoL 발행자 감지")
            logging.info("C1 grasp DO%d=%d", index, value)
            self.call(srv.SetCtrlBoxDigitalOutput, index=index, value=value)
        self.expected = CLOSED
        self.check_session()
        deadline = monotonic() + 1.5
        while monotonic() < deadline:
            self.poll_holding()
        self.settled(target)
        logging.info("C1 closed output=%s · object unverified", self.expected)
