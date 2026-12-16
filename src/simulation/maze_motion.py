"""10 ms 명령 표본과 수평 소각도 진자 응답. 정지 후 두 주기까지 관측한다."""
from bisect import bisect_left
from itertools import accumulate
from math import hypot

from src.simulation.pendulum import simulate
from src.trajectory.straight import DT


class MazeMotion:
    def __init__(self, run, state):
        trip = self.trip = run.pending
        self.ends = list(accumulate(part.ticks for part in trip.parts))
        self.names = [p.name for p in trip.parts] + ["잔류진동 관측"]
        self.poses = list(trip.poses())
        # 공을 받침에 둔 상태에서 손잡이만 움직인 이력은 진자 가진으로 사용하지 않는다.
        self.liftoff = self.grip_tick = 0
        if trip.route is None:
            self.grip_tick = self.ends[1]
            self.liftoff = sum(p.ticks for p in trip.parts if p.name not in ("수직 상승", "입구 이송"))
        self.state = list(state)
        motion = simulate(self.poses[self.liftoff:], trip.length_mm,
                          run.cfg["damping_ratio"], dt=DT, state=self.state)
        self.balls = [run.ball] * self.liftoff
        self.balls.extend((bx, by, self.poses[min(i, self.ends[-1])][2] - run.length)
                          for i, (_, _, _, bx, by) in enumerate(motion, self.liftoff))
        tail = motion[len(self.poses) - self.liftoff:]
        self.residual = max(hypot(bx-x, by-y) for _, x, y, bx, by in tail)
        self.peak = max(hypot(bx-x, by-y) for _, x, y, bx, by in motion[:-len(tail)])

    @property
    def last(self):
        return len(self.balls) - 1

    def frame(self, i):
        return (self.names[bisect_left(self.ends, i)],
                self.poses[min(i, self.ends[-1])], self.balls[i])
