"""main 전용 로컬 가상 팔. 가상 제어기 응답을 확인하며 RG2 출력은 없다."""
import logging
from math import dist, isfinite, sqrt

from src.robot.maze_worker import MazeWorker
from src.trajectory.maze_run import Grasp
from src.trajectory.straight import Segment, DT


def check_virtual_reach(cfg, motion):
    """가상 M0609 수직 하향 플랜지의 기하학적 상한을 ROS 연결 전에 검사한다."""
    offset = cfg.get("virtual_tool_offset_mm")
    if type(offset) not in (int, float) or not isfinite(offset) or offset < 0:
        raise ValueError("가상 도구 오프셋을 확인하세요.")
    for x, y, z in motion.poses:
        remaining = 779**2 - x*x - y*y
        if (z + offset - 13.5)**2 <= remaining:
            continue
        if not isfinite(remaining) or remaining < 0:
            raise ValueError("가상 팔 도달 범위 초과 · 미로와 공의 XY 위치를 확인하세요.")
        high = 13.5 + sqrt(remaining)
        action = "줄 길이를 확인하세요." if not motion.trip.route else "다른 목표를 선택하거나 처음부터 다시 설정하세요."
        raise ValueError(f"가상 팔 도달 범위 초과 · 줄 {motion.trip.length_mm:g} mm, "
                         f"목표 Z {z + offset:g} mm (이 위치 상한 {high:.1f} mm). {action}")


class VirtualMazeWorker(MazeWorker):
    @property
    def namespace(self):
        return "/dsr01" if self.cfg.get("sodvir") else "/shaper_sim"

    def _arm(self, node):
        from src.simulation.arm import VirtualArm
        return VirtualArm(node, self.cfg, cancelled=self.cancelled.is_set)

    def _hold(self, arm, first, last):
        for i in range(first + 1, last + 1):
            if self.cancelled.wait(DT):
                raise InterruptedError("사용자 중단")
            if i % 5 == 0 or i == last:
                arm.check_feedback()
                self.progress.emit(i)

    def _execute(self, arm, trace):
        m = self.motion
        preparing = m.trip.route is None
        check_virtual_reach(self.cfg, m)
        offset = self.cfg["virtual_tool_offset_mm"]
        live = arm.ready(allow_home=preparing)

        def tcp(p):
            return p[0], p[1], p[2]+offset, *live[3:]

        above = tcp(m.poses[0])
        if preparing and dist(live[:3], above[:3]) > .01:
            self.status.emit("가상 팔 · 고정 손잡이 상공으로 이동 중")
            self.moving = True
            arm.move(Segment("손잡이 상공", live, above, self.cfg["entry_speed_mm_s"],
                             self.cfg["acceleration_mm_s2"]), trace)
            self.moving = False
        arm.settled(above)
        first = 0
        gripped = not preparing
        for part, last in zip(m.trip.parts, m.ends):
            arm._check_cancelled()
            if isinstance(part, Grasp):
                arm.check_session()
                arm.settled(tcp(part.start))
                self._hold(arm, first, last)
                arm.settled(tcp(part.end))
                gripped = True
                logging.info("simulated grasp confirmed at virtual TCP=%s RG2 outputs=0", tcp(part.end))
            else:
                if first > 0 and not gripped:
                    raise RuntimeError("모의 파지 단계가 완료되지 않았습니다.")
                self._move(arm, trace, part, tcp, first, last)
            first = last
        self._observe(arm, tcp)
