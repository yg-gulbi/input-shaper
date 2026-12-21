"""BASE 좌표 한 축씩 이동한다. C-1은 등록된 위치에서 수평 또는 수직으로 이동하고 자세는 유지한다."""

from math import ceil, isfinite
from time import monotonic

from src.input_shaper.shapers import PLAIN, impulses, period_s
from src.trajectory.straight import DT, Segment, _number, _vector, validate_settings


# 이름, BASE X 부호, BASE Y 부호, BASE Z 부호
DIRECTIONS = {"forward": ("전진", 1, 0, 0), "back": ("후진", -1, 0, 0),
              "left": ("좌", 0, 1, 0), "right": ("우", 0, -1, 0),
              "up": ("올리기", 0, 0, 1), "down": ("내리기", 0, 0, -1)}
VERTICAL = ("up", "down")
# 한 세션에서 등록 높이 기준으로 허용하는 Z 이동 범위
Z_TRAVEL_MM = 150.0


class Hold:
    """눌림과 해제에 같은 속도 응답을 적용하고 적분한 TCP 위치를 생성한다."""

    def __init__(self, plan, start, direction, taps, speed=None):
        if direction not in DIRECTIONS:
            raise ValueError("한 방향을 선택하세요.")
        self.name, self.start, self.impulses = direction, start, taps
        self.acceleration = plan.cfg["acceleration_mm_s2"]
        if speed is None:
            self.speed, self.ramp_s = plan.speed, plan.ramp_s
        else:
            self.speed, self.ramp_s = speed, max(2 * DT, 1.5 * speed / self.acceleration)
        self.z_limits = plan.z_limits
        self.end = self.ticks = self.held_s = None
        self._released = None
        self._heartbeat = monotonic()

    def refresh(self):
        now = monotonic()
        # 이미 만료된 입력은 UI가 복구되더라도 되살리지 않는다.
        if now - self._heartbeat <= 0.25:
            self._heartbeat = now

    def release(self):
        if self._released is None:
            self._released = monotonic()

    def _integral(self, t):
        # 속도 비율 3u² − 2u³의 적분. 가속도의 최댓값은 1.5 * speed / ramp_s.
        if t <= 0:
            return 0.0
        if t >= self.ramp_s:
            return t - self.ramp_s / 2
        u = t / self.ramp_s
        return self.ramp_s * u**3 * (1 - u / 2)

    def _pose(self, mm):
        _, dx, dy, dz = DIRECTIONS[self.name]
        z = self.start[2] + mm * dz
        if dz and self.z_limits is not None:
            # 허용 범위 끝에서는 그 높이를 유지한다.
            z = min(max(z, self.z_limits[0]), self.z_limits[1])
        return (self.start[0] + mm * dx, self.start[1] + mm * dy, z, *self.start[3:])

    def samples(self):
        # 제어기 준비가 끝난 첫 샘플부터 센다. 완료된 구간은 기록된 시간으로 재현한다.
        start = monotonic()
        i = 0
        while True:
            if self.held_s is None:
                released = self._released
                if (monotonic() if released is None else released) - self._heartbeat > 0.25:
                    raise InterruptedError("방향 버튼 입력 확인 시간 초과")
                if released is not None:
                    self.held_s = max(0.0, released - start)
                    self.end = self._pose(self.speed * self.held_s)
                    tail = self.ramp_s + self.impulses[-1][0]
                    self.ticks = ceil((self.held_s + tail) / DT) if self.held_s else 0
            t = i * DT
            if i == self.ticks:
                yield t, self.end
                return
            distance = 0.0
            for delay, weight in self.impulses:
                s = self._integral(t - delay)
                if self.held_s is not None:
                    s -= self._integral(t - delay - self.held_s)
                distance += weight * s
            yield t, self._pose(self.speed * distance)
            i += 1


class JogPlan:
    def __init__(self, cfg, execute=False):
        gripper = cfg.get("jog_gripper", "onrobot")
        if gripper not in ("onrobot", "c1_do"):
            raise ValueError("지원하지 않는 jog_gripper 설정입니다.")
        self.c1 = gripper == "c1_do"
        self.cfg = cfg
        self.z_limits = None
        if self.c1:
            if execute:
                raise ValueError("C-1 실기는 현재 위치를 등록하세요.")
            for key in ("horizontal_speed_mm_s", "acceleration_mm_s2", "length_mm"):
                if not _number(cfg.get(key)) or cfg[key] <= 0:
                    raise ValueError(f"{key}는 양수여야 합니다.")
            self.set_speed(cfg["horizontal_speed_mm_s"])
            self.relative = True
            self.ready = (0.0,) * 6
            return

        validate_settings(cfg, execute)
        self.set_speed(cfg["horizontal_speed_mm_s"])
        pose = cfg["pickup_tcp_mm_deg"]
        self.relative = pose is None and not execute
        self.pickup = _vector([0.0] * 6 if self.relative else pose, 6, "pickup_tcp_mm_deg")
        z = self.pickup[2] + cfg["lift_mm"]
        self.ready = (*self.pickup[:2], z, *self.pickup[3:])
        self.lower_z = cfg.get("jog_lower_z_mm")
        if self.relative:
            self.lower_z = self.pickup[2]
        elif self.lower_z is None and cfg.get("seated_tcp_xyz_mm") is not None:
            self.lower_z = _vector(cfg["seated_tcp_xyz_mm"], 3, "seated_tcp_xyz_mm")[2]
        if not _number(self.lower_z) or not isfinite(z) or self.lower_z >= z:
            raise ValueError("하강 목표 jog_lower_z_mm에 이송 높이보다 낮은 BASE Z를 지정하세요.")
        self.approach = self.segment("approach", self.ready, self.pickup)
        self.lift = self.segment("lift", self.pickup, self.ready)
        self.lower(self.ready)  # 파지 전에 하강 구간도 검사한다.

    @classmethod
    def from_ready(cls, cfg, ready):
        """등록된 BASE 좌표와 자세를 현재 세션의 수평 이동 시작점으로 사용한다."""
        if cfg.get("jog_gripper") != "c1_do":
            raise ValueError("C-1 시작점 등록 모드가 아닙니다.")
        if cfg.get("tcp_name") != "GripperDA_v1" or cfg.get("tool_name") != "Tool Weight":
            raise ValueError("C-1 설정은 GripperDA_v1 / Tool Weight를 확인하세요.")
        plan = cls(dict(cfg))
        plan.ready = _vector(list(ready) if isinstance(ready, tuple) else ready, 6, "시작점")
        plan.relative = False
        z = plan.ready[2]
        floor = cfg.get("jog_z_min_mm")
        low = z - Z_TRAVEL_MM if floor is None else max(z - Z_TRAVEL_MM, min(floor, z))
        plan.z_limits = (low, z + Z_TRAVEL_MM)
        return plan

    @property
    def vertical_speed(self):
        speed = self.cfg.get("vertical_speed_mm_s")
        if not _number(speed) or not 0 < speed <= 20:
            raise ValueError("vertical_speed_mm_s는 0 초과 20 mm/s 이하여야 합니다.")
        return speed

    def set_speed(self, speed):
        """수평 이동 한 구간의 계획값. 생성된 Hold와 수직 구간은 바꾸지 않는다."""
        limit = self.cfg["horizontal_speed_mm_s"]
        if not _number(speed) or not 0 < speed <= limit:
            raise ValueError(f"수평 속도는 0 초과 {limit:g} mm/s 이하여야 합니다.")
        # 아주 느린 이동에서도 가속·감속에 최소 두 샘플을 사용한다.
        ramp = max(2 * DT, 1.5 * speed / self.cfg["acceleration_mm_s2"])
        if ramp > 600:
            raise ValueError("수평 가감속 시간은 600초 이하여야 합니다.")
        self.speed, self.ramp_s = speed, ramp

    def segment(self, name, start, end):
        if self.c1:
            raise ValueError("C-1은 수평 이동만 지원합니다.")
        part = Segment(name, start, end, self.cfg["vertical_speed_mm_s"],
                       self.cfg["acceleration_mm_s2"], PLAIN)
        if not 2 <= part.ticks <= 60000:
            raise ValueError("구간 시간 범위를 확인하세요 (0.02~600 s).")
        return part

    def profile(self, shaper, length_mm=None):
        # 직접 입력한 길이에 이전 길이에서 실측한 주기를 덮어쓰지 않는다.
        measured = self.cfg["measured_period_s"] if length_mm is None else None
        length = self.cfg["length_mm"] if length_mm is None else length_mm
        ratio = self.cfg["damping_ratio"]
        period = period_s(length, ratio, measured)
        return period, impulses(shaper, length, ratio, period)

    def hold(self, start, direction, shaper, length_mm=None):
        if direction in VERTICAL:
            # 줄 방향 이동은 진자를 흔들지 않으므로 셰이퍼 없이 수직 속도로 움직인다.
            return Hold(self, start, direction, PLAIN, speed=self.vertical_speed)
        _, taps = self.profile(shaper, length_mm)
        return Hold(self, start, direction, taps)

    def stopping(self, taps):
        """정속 주행 중 버튼 해제부터 명령 종료까지의 거리와 시간."""
        mean_delay = sum(delay * weight for delay, weight in taps)
        return self.speed * (self.ramp_s / 2 + mean_delay), self.ramp_s + taps[-1][0]

    def lower(self, start):
        if self.c1:
            raise ValueError("C-1은 수평 이동만 지원합니다.")
        return self.segment("lower", start, (*start[:2], self.lower_z, *start[3:]))
