"""BASE 좌표계의 TCP 직선 구간. 위치 mm, 각도 deg, 시간 s."""

from dataclasses import dataclass
from math import ceil, dist, isfinite, sqrt
from time import monotonic

from src.input_shaper.shapers import PLAIN, impulses


DT = 0.01


def timed_samples(part, start, wait, rate=1):
    """주기 대기 후에 표본을 요청해 직전까지 발생한 버튼 해제를 반영한다."""
    samples = part.samples()
    i = 0
    while part.ticks is None or i <= part.ticks:
        wait(max(0.0, start + i * DT / rate - monotonic()))
        yield next(samples)
        i += 1


def _smooth(u):
    """시작과 끝에서 속도와 가속도가 0인 5차 보간."""
    u = min(1.0, max(0.0, u))
    return u**3 * (10 + u * (-15 + 6 * u))


@dataclass(frozen=True)
class Segment:
    name: str
    start: tuple
    end: tuple
    speed: float
    acceleration: float
    impulses: tuple = PLAIN

    @property
    def base_time(self):
        length = dist(self.start[:3], self.end[:3])
        # 5차 보간의 정규화 최대 속도 15/8, 최대 가속도 10/√3.
        return max(1.875 * length / self.speed,
                   sqrt(10 / sqrt(3) * length / self.acceleration))

    @property
    def ticks(self):
        return ceil((self.base_time + self.impulses[-1][0]) / DT)

    def samples(self):
        duration, ticks = self.base_time, self.ticks
        for i in range(ticks + 1):
            t = i * DT
            # 연속 시간에서 합성해 반주기를 제어 주기에 맞춰 반올림하지 않는다.
            s = sum(w * _smooth((t - delay) / duration) for delay, w in self.impulses)
            pose = tuple(a + (b - a) * s for a, b in zip(self.start, self.end))
            yield t, self.end if i == ticks else pose


def _number(value):
    return type(value) in (int, float) and isfinite(value)


def _vector(value, size, name):
    if not isinstance(value, list) or len(value) != size or not all(map(_number, value)):
        raise ValueError(f"{name}에 유한한 숫자 {size}개를 입력하세요.")
    return tuple(map(float, value))


def validate_settings(cfg, execute):
    for key in ("lift_mm", "vertical_speed_mm_s", "horizontal_speed_mm_s",
                "acceleration_mm_s2", "length_mm"):
        if not _number(cfg[key]) or cfg[key] <= 0:
            raise ValueError(f"{key}는 양수여야 합니다.")
    if execute:
        if not isinstance(cfg["tcp_name"], str) or not cfg["tcp_name"].strip():
            raise ValueError("제어기에 등록된 tcp_name을 지정하세요.")
        low, high = _vector(cfg["rg2_hold_range_mm"], 2, "rg2_hold_range_mm")
        close = cfg["rg2_close_mm"]
        if not _number(close) or not 0 <= close < low < high < 110 or round(close * 10) / 10 != close:
            raise ValueError("RG2 닫힘 목표(0.1 mm 단위) < 파지 폭 하한 < 상한 < 110 mm가 필요합니다.")


def plan(cfg, *, execute=False, shaped=None):
    pickup, seated = cfg["pickup_tcp_mm_deg"], cfg["seated_tcp_xyz_mm"]
    relative = pickup is None and seated is None and not execute
    if relative:
        # 로봇 전송 경로로 전달할 수 없는 상대좌표 미리보기.
        pickup, seated = [0.0] * 6, [100.0, 0.0, 0.0]
    pickup = _vector(pickup, 6, "pickup_tcp_mm_deg")
    seated = _vector(seated, 3, "seated_tcp_xyz_mm") + pickup[3:]
    validate_settings(cfg, execute)
    z = pickup[2] + cfg["lift_mm"]
    if not isfinite(z) or z <= max(pickup[2], seated[2]) or pickup[:2] == seated[:2]:
        raise ValueError("이송 높이는 두 지점보다 높고 두 지점의 XY는 달라야 합니다.")
    ready = (*pickup[:2], z, *pickup[3:])
    above = (*seated[:2], z, *pickup[3:])
    slow, travel = cfg["vertical_speed_mm_s"], cfg["horizontal_speed_mm_s"]
    acc = cfg["acceleration_mm_s2"]
    name = cfg.get("shaper", "zvd")
    if shaped is not None:  # 기존 plan(..., shaped=True/False) 호출과 호환
        name = "zvd" if shaped else "none"
    taps = impulses(name, cfg["length_mm"], cfg["damping_ratio"], cfg["measured_period_s"])
    segments = (
        Segment("approach", ready, pickup, slow, acc),
        Segment("lift", pickup, ready, slow, acc),
        Segment("straight", ready, above, travel, acc, taps),
        Segment("lower", above, seated, slow, acc),
    )
    if any(not 2 <= part.ticks <= 60000 for part in segments):
        raise ValueError("구간 시간 범위를 확인하세요 (0.02~600 s).")
    return segments, relative
