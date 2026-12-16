"""도면 좌표와 실측 BASE 좌표 사이의 강체 변환. 실기 치수가 비면 경로를 허용하지 않는다."""
import logging
from math import cos, radians, sin

from src.planning import maze
from src.trajectory.maze_run import BALL_BOTTOM_TO_CENTER, BOTTOM_MM
from src.trajectory.straight import _number, _vector

A1 = maze.base_xy(maze.NODES["A1"])


class BoardFrame:
    def __init__(self, cfg):
        self.origin = _vector(cfg.get("a1_floor_xyz_mm"), 3, "A1 바닥 BASE 중심")
        yaw = cfg.get("board_yaw_deg")
        if not _number(yaw) or not -180 <= yaw <= 180:
            raise ValueError("A1 → A2 방향의 BASE 회전각을 입력하세요 (−180~180°).")
        self.c, self.s = cos(radians(yaw)), sin(radians(yaw))
        self.offset = _vector(cfg.get("tcp_minus_support_mm"), 3, "TCP − 줄 지지점 BASE 오프셋")
        self.low = _vector(cfg.get("tcp_min_xyz_mm"), 3, "허용 TCP 하한")
        self.high = _vector(cfg.get("tcp_max_xyz_mm"), 3, "허용 TCP 상한")
        if any(lo >= hi for lo, hi in zip(self.low, self.high)):
            raise ValueError("허용 TCP 상·하한을 확인하세요.")
        self.margin = cfg.get("placement_margin_mm")
        self.tracking = cfg.get("tracking_limit_mm")
        if not _number(self.margin) or self.margin <= 0:
            raise ValueError("설치 오차 여유를 mm 단위 양수로 입력하세요.")
        if not _number(self.tracking) or not 0.25 <= self.tracking <= 5:
            raise ValueError("TCP 추종 오차 한도는 0.25~5 mm여야 합니다.")
        if self.tracking + self.margin >= BOTTOM_MM:
            raise ValueError("추종 한도와 설치 오차 여유의 합이 밑면 간격 5 mm 이상입니다.")
        self.seed = cfg.get("maze_seed")
        if type(self.seed) is not int or self.seed not in maze.SEEDS + maze.HARD_SEEDS:
            raise ValueError("조립된 실물 미로 번호를 입력하세요.")
        self.hard = self.seed in maze.HARD_SEEDS
        self.block = cfg.get("block_height_mm")
        if not _number(self.block) or not BOTTOM_MM < self.block <= 999 or round(self.block, 3) != self.block:
            raise ValueError("블록 한 단 실측 높이를 입력하세요.")
        distance = cfg.get("ball_to_a1_mm")
        if not _number(distance) or distance <= 3*maze.PITCH + maze.BALL_R:
            raise ValueError("판 앞쪽 공 중심에서 A1까지의 직선 거리를 확인하세요.")
        self.ball = (A1[0] - distance, A1[1], BALL_BOTTOM_TO_CENTER)
        self.approach = cfg.get("approach_mm")
        if not _number(self.approach) or self.approach <= 0:
            raise ValueError("파지점 바로 위 준비 높이 차이를 입력하세요.")
        pickup = _vector(cfg.get("pickup_tcp_mm_deg"), 6, "파지 TCP XYZ·ABC")
        self.abc = pickup[3:]
        self.grip = self.support(pickup)
        self.tcp(self.grip)
        self.ready = self.tcp((*self.grip[:2], self.grip[2] + self.approach))

    def base(self, point):
        x, y = point[0] - A1[0], point[1] - A1[1]
        a, b, z = self.origin
        return a + self.c*x - self.s*y, b + self.s*x + self.c*y, z + point[2]

    def support(self, tcp):
        x, y, z = (v-d-o for v, d, o in zip(tcp, self.offset, self.origin))
        return A1[0]+self.c*x+self.s*y, A1[1]-self.s*x+self.c*y, z

    def tcp(self, point):
        xyz = tuple(v+d for v, d in zip(self.base(point), self.offset))
        if not all(lo + self.tracking <= v <= hi - self.tracking
                   for v, lo, hi in zip(xyz, self.low, self.high)):
            raise ValueError(f"허용 작업 범위 밖의 TCP 목표 {xyz}")
        return xyz + self.abc

    def check_path(self, motion):
        # 고정 자세의 직선 구간과 직육면체 한계이므로 양 끝점을 검사한다.
        for part in motion.trip.parts:
            self.tcp(part.start)
            self.tcp(part.end)
        route = motion.trip.route
        if route is not None:
            nodes = maze.HARD_NODES if self.hard else maze.NODES
            walls = maze.entry_layout(self.seed, self.hard)
            gap = maze.clearance([nodes[k] for k in route["path"]], walls)*maze.PITCH - maze.BALL_R
        else:
            gap = 2*maze.PITCH - maze.BALL_R
        needed = max(motion.peak, motion.residual) + self.tracking + self.margin
        logging.info("path clearance_mm=%.4f required_mm=%.4f", gap, needed)
        if gap <= needed + 0.001:
            raise ValueError(f"벽 여유 {gap:.2f} mm 부족 · 예상 흔들림과 오차 여유 {needed:.2f} mm")
