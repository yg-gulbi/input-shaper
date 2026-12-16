"""높이가 일정한 TCP 아래에 매단 공의 소각도 진자 응답. 단위는 mm, s."""

from math import ceil, cos, exp, isfinite, nextafter, pi, sin, sqrt


def simulate(poses, length_mm, damping_ratio=0., dt=0.01, tail_s=None, *, state=None):
    """(시간, TCP X, TCP Y, 공 X, 공 Y)를 반환한다.

    state에 [상대 X, 상대 Y, 공 속도 X, 공 속도 Y]를 넘기면 정지 관측
    마지막 상태를 같은 리스트에 저장해 다음 명령까지 진동을 이어 간다.
    """
    if not isfinite(length_mm) or length_mm <= 0 or not isfinite(dt) or dt <= 0:
        raise ValueError("진자 길이와 샘플 간격은 양수여야 합니다.")
    if not 0 <= damping_ratio < 1:
        raise ValueError("감쇠비는 0 이상 1 미만이어야 합니다.")
    omega2 = 9810.0 / length_mm
    decay = damping_ratio * sqrt(omega2)
    wd = sqrt(omega2 * (1 - damping_ratio**2))
    if tail_s is None:
        tail_s = 4 * pi / wd
    if not isfinite(tail_s) or tail_s < 0:
        raise ValueError("정지 후 관측 시간은 0 이상이어야 합니다.")
    if not poses:
        return []

    # 상대변위 q의 운동방정식은 q'' + 2 decay q' + omega2 q = -TCP''.
    # TCP를 표본 사이에서 선형 보간하면 각 구간 내부는 자유진동이므로 정확해를 쓴다.
    attenuation = exp(-decay * dt)
    c = attenuation * cos(wd * dt)
    s = attenuation * sin(wd * dt) / wd
    q, v, prior = [0., 0.], [0., 0.], [0., 0.]
    if state is not None:
        q, v = state[:2], state[2:]
    prev = poses[0]
    result = [(0., prev[0], prev[1], prev[0] + q[0], prev[1] + q[1])]
    tail_ticks = ceil(nextafter(tail_s / dt, 0.0))
    for i in range(1, len(poses) + tail_ticks):
        pos = poses[min(i, len(poses) - 1)]
        for j in (0, 1):
            # 매 경계에서 TCP 속도 변화량만큼 상대속도를 보정한다. 출발 전과 도착 후는 0이다.
            speed = (pos[j] - prev[j]) / dt
            v[j] -= speed - prior[j]
            prior[j] = speed
            q[j], v[j] = ((c + decay * s) * q[j] + s * v[j],
                          -omega2 * s * q[j] + (c - decay * s) * v[j])
        result.append((i * dt, pos[0], pos[1], pos[0] + q[0], pos[1] + q[1]))
        prev = pos
    if state is not None:
        state[:] = [*q, v[0] + prior[0], v[1] + prior[1]]
    return result
