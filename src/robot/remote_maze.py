"""실기 main은 작업 조건만 전송한다. 경로와 진자 상태는 드라이버 PC에서 재현한다."""
from dataclasses import asdict, dataclass
from hashlib import sha256
import json

from src.planning.measurements import FIELDS
from src.simulation.maze_motion import MazeMotion
from src.trajectory.maze_run import MazeRun
from src.trajectory.real_maze import BoardFrame
from src.trajectory.straight import DT, _number


@dataclass(frozen=True)
class MazeState:
    run: MazeRun
    swing: tuple


def _digest(run, swing):
    # 양쪽에서 독립적으로 만든 계획을 대조한다.
    keys = (*FIELDS, "damping_ratio", "tracking_limit_mm")
    plan = [DT, {k: run.cfg[k] for k in keys}, asdict(run.pending),
            [p.ticks for p in run.pending.parts], [round(float(v), 8) for v in swing]]
    return sha256(json.dumps(plan, allow_nan=False, sort_keys=True).encode()).hexdigest()


def request_maze(cfg, run, swing):
    """UI에서 작업자가 승인한 이번 구간의 요청을 만든다."""
    trip = run.pending
    if trip is None or run.frame is None or run.interrupted:
        raise ValueError("승인할 실기 이동 계획이 없습니다.")
    digest = _digest(run, swing)
    if trip.route is None:
        return dict(op="prepare", measurements={k: cfg[k] for k in FIELDS},
                    length=trip.length_mm, digest=digest)
    return dict(op="route", goal=trip.destination, speed=trip.parts[0].speed,
                shaper=trip.shaper, digest=digest)


def build_maze(payload, cfg, previous):
    """반환하는 상태는 실제 도착 확인 후 같은 세션에서만 다음 구간에 사용한다."""
    if not isinstance(payload, dict):
        raise ValueError("자동 주행 요청 형식을 확인하세요.")
    preparing = payload.get("op") == "prepare"
    if preparing:
        measured = payload.get("measurements")
        if (payload.keys() != {"op", "length", "measurements", "digest"}
                or not isinstance(measured, dict) or measured.keys() != set(FIELDS)
                or not _number(payload["length"]) or not 0 < payload["length"] <= 9999):
            raise ValueError("실측값과 유효 줄 길이를 확인하세요.")
        swing = (0.,) * 4
    else:
        if (payload.get("op") != "route"
                or payload.keys() != {"op", "goal", "speed", "shaper", "digest"}
                or not isinstance(payload["goal"], str) or not _number(payload["speed"])
                or payload["speed"] < 1):
            raise ValueError("목적지 이동 요청을 확인하세요.")
        if previous is None:
            raise ValueError("현재 세션에서 입구 배치부터 진행하세요.")
        measured = {k: previous.run.cfg[k] for k in FIELDS}
        swing = previous.swing
    for name, value in measured.items():
        if cfg.get(name) is not None and cfg[name] != value:
            raise ValueError(f"드라이버 PC에 등록한 실측값 불일치 · {name}")
    config = {**cfg, **measured}
    frame = BoardFrame(config)
    run = MazeRun(config, frame=frame)
    if preparing:
        trip = run.prepare(payload["length"], frame.block)
    else:
        # 요청에 시작 좌표와 진자 상태를 받지 않는다. 이전 상태도 성공 전까지 보존한다.
        prior = previous.run
        run.pose, run.current = prior.pose, prior.current
        run.length, run.block_height = prior.length, prior.block_height
        trip = run.start(frame.seed, frame.hard, payload["goal"], payload["speed"], payload["shaper"])
    if _digest(run, swing) != payload["digest"]:
        raise ValueError("UI와 드라이버 PC의 자동 이동 계획이 다릅니다. 설정과 현재 칸을 확인하세요.")
    motion = MazeMotion(run, swing)
    frame.check_path(motion)
    run.arrived(trip, motion.poses[-1])
    return motion, frame, MazeState(run, tuple(motion.state))
