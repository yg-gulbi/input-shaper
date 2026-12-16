"""기존 ZVD 단독 호출을 지원한다."""

from .shapers import impulses


def zvd(length_mm, damping_ratio=0.0, measured_period_s=None):
    return impulses("zvd", length_mm, damping_ratio, measured_period_s)
