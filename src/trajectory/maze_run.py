"""입구 이송과 미로 주행을 분리한다. BASE 단위는 mm, deg, s."""
from dataclasses import dataclass
from itertools import pairwise
from math import dist, isfinite

from src.input_shaper.shapers import impulses
from src.planning import maze
from src.trajectory.straight import DT, Segment, _vector

BOTTOM_MM = 5.0
BALL_BOTTOM_TO_CENTER = 18.0  # V2 공의 평탄부
RUN_Z = BALL_BOTTOM_TO_CENTER + BOTTOM_MM


@dataclass(frozen=True)
class Grasp:
    """파지점에서 대기하는 단계. 실기에서는 작업자가 확인할 때까지 진행하지 않는다."""
    start: tuple
    name = "손잡이 파지"
    ticks = 40

    @property
    def end(self):
        return self.start

    def samples(self):
        for i in range(self.ticks+1):
            yield i * DT, self.start


@dataclass(frozen=True)
class Trip:
    parts: tuple
    destination: str
    length_mm: float
    shaper: str
    route: dict | None = None

    @property
    def duration(self):
        return sum(p.ticks for p in self.parts) * DT

    def poses(self):
        """연속된 구간 경계의 마지막 표본과 다음 첫 표본을 중복하지 않는다."""
        yield self.parts[0].start
        for part in self.parts:
            samples = part.samples()
            next(samples)
            for _, pose in samples:
                yield pose


def _positive(x, name):
    if type(x) not in (int, float) or not isfinite(x) or x <= 0:
        raise ValueError(f"{name}에 양수를 입력하세요.")
    return x


def _leg(name, start, end, speed, acc, taps):
    if start == end:
        raise ValueError("이동 거리가 0입니다.")
    part = Segment(name, start, end, speed, acc, taps)
    if not 2 <= part.ticks <= 60000:
        raise ValueError("구간 시간 범위를 확인하세요 (0.02~600 s).")
    return part


class MazeRun:
    """실제로 도달한 마지막 칸만 출발점으로 쓴다. 중단 시 준비부터 다시 시작한다."""

    def __init__(self, cfg, *, frame=None):
        self.cfg = cfg
        self.frame = frame
        self.acc = _positive(cfg["acceleration_mm_s2"], "가속도")
        self.limit = min(40., _positive(cfg["horizontal_speed_mm_s"], "수평 속도"))
        self.current = self.pending = None
        self.interrupted = False
        self.ball = frame.ball if frame else None
        if not frame and "fixed_ball_xyz_mm" in cfg:
            self.ball = _vector(cfg["fixed_ball_xyz_mm"], 3, "공 중심")
        self.pose = self.length = self.block_height = None

    def prepare(self, length, block_height):
        """고정 손잡이 파지, XY 정렬, 줄 펴기, 수직 상승과 진입 경로를 만든다."""
        if self.interrupted or self.current is not None or self.pending is not None:
            raise RuntimeError("초기 상태에서만 입구 배치를 시작할 수 있습니다.")
        cfg = self.cfg
        _positive(length, "파지 전 유효 줄 길이")
        if _positive(block_height, "블록 한 단 높이") <= BOTTOM_MM:
            raise ValueError("공 밑면 5 mm보다 높은 블록이 필요합니다.")
        taps = impulses("zvdd", length, cfg["damping_ratio"])
        slow = _positive(cfg["vertical_speed_mm_s"], "상승 속도")
        travel = _positive(cfg["entry_speed_mm_s"], "입구 이송 속도")
        if max(travel, slow) > 40 or travel > self.limit:
            raise ValueError("준비 속도 상한을 확인하세요.")
        if not self.ball:
            raise ValueError("실기 좌표를 등록하세요.")
        x, y, z = self.ball
        if self.frame:
            if block_height != self.frame.block:
                raise ValueError("실측 블록 높이 불일치")
            grip = self.frame.grip
        else:
            dx, dy, dz = _vector(cfg["start_offset_xyz_mm"], 3, "손잡이 초기 오프셋")
            grip = (x+dx, y+dy, z+length+dz)
        if grip[2] <= z or dist(grip, self.ball) > length + 1e-8:
            raise ValueError("입력한 줄이 고정 손잡이와 공 사이 거리보다 짧습니다. 오프셋과 길이를 확인하세요.")
        entrance = maze.base_xy(maze.NODES["A1"])
        if z != BALL_BOTTOM_TO_CENTER or x >= 330-maze.BALL_R or y != entrance[1]:
            raise ValueError("공은 A1과 같은 Y, 판 앞쪽 바닥(공 중심 높이 18 mm)에 놓으세요.")
        above = (*grip[:2], grip[2]+(self.frame.approach if self.frame else 30.))
        parts = [_leg("파지점 접근", above, grip, slow, self.acc, taps), Grasp(grip)]
        pose = grip
        for name, end, speed in (
            ("XY 정렬", (x, y, grip[2]), slow),
            ("줄 펴기", (x, y, z + length), slow),
            ("수직 상승", (x, y, RUN_Z + length), slow),
            ("입구 이송", (*entrance, RUN_Z + length), travel),
        ):
            if dist(pose, end) > 1e-8:
                parts.append(_leg(name, pose, end, speed, self.acc, taps))
                pose = end
        self.pose, self.length, self.block_height = above, length, block_height
        self.pending = Trip(tuple(parts), "A1", length, "zvdd")
        return self.pending

    def start(self, seed, hard, goal, speed, shaper):
        if self.interrupted or self.current is None or self.pending is not None:
            raise RuntimeError("입구 배치 또는 이전 이동이 끝날 때까지 기다리세요.")
        if not 0 < _positive(speed, "속도") <= self.limit:
            raise ValueError(f"최대 속도는 {self.limit:g} mm/s입니다.")
        taps = impulses(shaper, self.length, self.cfg["damping_ratio"])
        if seed not in (maze.HARD_SEEDS if hard else maze.SEEDS):
            raise ValueError("미로 번호를 확인하세요.")
        if self.frame and (seed != self.frame.seed or hard != self.frame.hard):
            raise ValueError("등록된 실물 미로와 선택한 미로가 다릅니다.")
        if self.current == goal:
            raise ValueError("현재 칸과 다른 목적지를 선택하세요.")
        walls = maze.entry_layout(seed, hard)
        route = maze.plan(walls, maze.passage_graph(walls, hard), self.current, goal, hard)
        nodes = maze.HARD_NODES if hard else maze.NODES
        path = route["path"]
        points = [(*maze.base_xy(nodes[k]), *self.pose[2:]) for k in path]
        if points[0] != self.pose:
            raise RuntimeError("현재 위치와 경로 시작점이 다릅니다. 입구 배치부터 다시 진행하세요.")
        parts = tuple(_leg(f"{path[i]} → {path[i+1]}", a, b, speed, self.acc, taps)
                      for i, (a, b) in enumerate(pairwise(points)))
        self.pending = Trip(parts, goal, self.length, shaper, route)
        return self.pending

    def arrived(self, trip, pose):
        if self.interrupted or trip is None or trip is not self.pending:
            raise RuntimeError("진행 중인 이동이 없습니다.")
        if pose != trip.parts[-1].end:
            self.abort()
            raise RuntimeError("이동 종료 위치가 일치하지 않습니다.")
        self.pose, self.current, self.pending = pose, trip.destination, None

    def abort(self):
        self.current = self.pending = None
        self.interrupted = True
