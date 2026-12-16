"""단일 진동 모드의 ZV 계열 셰이퍼. 각 항은 (지연 시간[s], 가중치)다."""

from math import comb, exp, isfinite, pi, sqrt


ORDERS = {"none": 0, "zv": 1, "zvd": 2, "zvdd": 3}
PLAIN = ((0.0, 1.0),)


def shaper_name(value):
    if isinstance(value, str) and value.strip().lower() in ORDERS:
        return value.strip().lower()
    raise ValueError(f"지원하지 않는 shaper {value!r}. 선택 가능 항목은 {', '.join(ORDERS)}입니다.")


def period_s(length_mm, damping_ratio=0.0, measured_period_s=None):
    if not isfinite(length_mm) or length_mm <= 0:
        raise ValueError("유효 길이는 양수여야 합니다.")
    if not 0 <= damping_ratio < 1:
        raise ValueError("감쇠비는 0 이상 1 미만이어야 합니다.")
    root = sqrt(1 - damping_ratio**2)
    # 실측 자유진동 주기는 이미 감쇠가 반영된 주기다.
    period = measured_period_s
    if period is None:
        period = 2 * pi * sqrt(length_mm / 9810.0) / root
    if not isfinite(period) or period <= 0:
        raise ValueError("진동 주기는 양수여야 합니다.")
    return period


def impulses(name, length_mm, damping_ratio=0.0, measured_period_s=None):
    order = ORDERS[shaper_name(name)]
    if order == 0:
        return PLAIN
    period = period_s(length_mm, damping_ratio, measured_period_s)
    k = exp(-pi * damping_ratio / sqrt(1 - damping_ratio**2))
    # ZV를 반복 합성하면 반주기 간격의 이항 계수가 된다.
    norm = (1 + k) ** order
    return tuple((i * period / 2, comb(order, i) * k**i / norm)
                 for i in range(order + 1))
