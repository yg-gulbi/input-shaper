"""실물 미로 지도에서 현재 위치 → 목표 구멍 / 출발지 경로를 만들고 셰이퍼를 적용한 직선 구간으로 나눈다.

- 높이와 자세는 현재 TCP를 그대로 유지한다. 그리퍼는 조작하지 않는다.
- 꼭짓점마다 멈춘다(구간 끝 속도 0). 각 구간은 방향 버튼과 같은 속도 프로파일이다:
  짧은 가속(1.5·V/A) → 설정 속도 V로 정속 → 짧은 감속. 가감속에 셰이퍼를 적용한다.
- 벽 판정은 공 중심 기준 지도 여유(공 반지름)로 한다. 끝점의 좁은 구간은 경고로 남긴다.
"""
import json
from math import ceil, dist
from pathlib import Path

from src.planning.real_map import RealMap, length, route
from src.trajectory.straight import DT

ROOT = Path(__file__).resolve().parents[2]
DEFAULT_MAP = ROOT / "maze" / "real" / "map_20261218.json"
# 출발 구멍과 목표 구멍처럼 지도 추정이 빠듯한 끝점에서 허용하는 반지름 부족분
END_TOLERANCE_MM = 3.0


class Leg:
    """정해진 거리를 가는 셰이퍼 적용 구간. 방향 버튼을 L/V초 누른 것과 같은 명령이다.

    속도 = V · Σ wᵢ [r(t − dᵢ) − r(t − dᵢ − H)], H = L/V, r = 3u² − 2u³ 램프(길이 1.5·V/A).
    가중치 합이 1이라 이동 거리는 정확히 L이고, 속도는 V, 가속도는 A를 넘지 않는다.
    """

    def __init__(self, name, start, end, speed, acceleration, taps):
        self.name, self.start, self.end = name, tuple(start), tuple(end)
        self.speed, self.acceleration, self.impulses = speed, acceleration, tuple(taps)
        self.length = dist(self.start[:3], self.end[:3])
        if self.length <= 0:
            raise ValueError("이동 거리가 0입니다.")
        self.ramp_s = max(2 * DT, 1.5 * speed / acceleration)
        self.hold_s = self.length / speed
        self.ticks = ceil((self.hold_s + self.ramp_s + self.impulses[-1][0]) / DT)
        self.direction = tuple((b - a) / self.length for a, b in zip(self.start[:3], self.end[:3]))

    def _integral(self, t):
        if t <= 0:
            return 0.0
        if t >= self.ramp_s:
            return t - self.ramp_s / 2
        u = t / self.ramp_s
        return self.ramp_s * u**3 * (1 - u / 2)

    def distance(self, t):
        return self.speed * sum(w * (self._integral(t - d) - self._integral(t - d - self.hold_s))
                                for d, w in self.impulses)

    def samples(self):
        for i in range(self.ticks + 1):
            if i == self.ticks:
                yield i * DT, self.end
                return
            s = self.distance(i * DT)
            xyz = tuple(a + s * k for a, k in zip(self.start[:3], self.direction))
            yield i * DT, (*xyz, *self.start[3:])


class RouteTrip:
    """여러 직선 구간을 한 번의 자동 주행으로 묶는다. JogWorker가 순서대로 실행한다."""

    def __init__(self, name, parts, points, tight):
        self.name, self.parts, self.points, self.tight = name, tuple(parts), points, tight
        self.start, self.end = self.parts[0].start, self.parts[-1].end
        self.length_mm = length(points)


class RealRoute:
    def __init__(self, path=DEFAULT_MAP):
        self.path = Path(path)
        self.data = json.loads(self.path.read_text(encoding="utf-8"))
        self.map = RealMap(self.data)
        self.radius = self.data["ball_diameter_mm"] / 2
        self.home = tuple(self.data["start_base_xyz_mm"][:2])
        self.goal = self.map.uv_to_base(*self.data["goal_uv"])

    def target(self, which):
        if which == "goal":
            return "목표 구멍", self.goal
        if which == "home":
            return "출발지", self.home
        raise ValueError("목표는 goal 또는 home입니다.")

    def trip(self, pose, which, speed, acceleration, taps):
        """taps = 셰이퍼 임펄스 ((지연 s, 가중치), ...). 패널의 JogPlan.profile 결과를 그대로 쓴다."""
        name, xy = self.target(which)
        here = self.map.clearance_at(*pose[:2])
        if here <= self.radius - END_TOLERANCE_MM:
            raise ValueError(f"현재 위치가 지도 통로 밖입니다 · 벽까지 {here:.1f} mm, 공 반지름 {self.radius:g} mm")
        if abs(pose[0] - xy[0]) < 1.0 and abs(pose[1] - xy[1]) < 1.0:
            raise ValueError(f"이미 {name}에 있습니다.")
        points, tight = route(self.map, pose[:2], xy, self.radius)
        poses = [(x, y, *pose[2:]) for x, y in points]
        poses[0] = tuple(pose)
        n = len(poses) - 1
        parts = []
        for i, (a, b) in enumerate(zip(poses, poses[1:]), 1):
            part = Leg(f"{name} {i}/{n}", a, b, speed, acceleration, taps)
            if not 2 <= part.ticks <= 60000:
                raise ValueError("구간 시간 범위를 확인하세요 (0.02~600 s).")
            parts.append(part)
        return RouteTrip(name, parts, points, dict(zip(("start", "end"), tight)))
