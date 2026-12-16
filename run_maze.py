"""실기 연결 없이 한 경로를 찾거나 열 가지 브릭 배치와 오프라인 지도를 만든다."""
import argparse
import json
import logging
from pathlib import Path

from src.planning.maze import (BALL_R, CUP_R, PITCH, SEEDS, SIZE, NODES, HARD_SEEDS, HARD_NODES,
                               base_xy, clearance, layout, make_map, passage_graph, plan)

ROOT = Path(__file__).resolve().parent
OUT = ROOT / "maze"
META = dict(size=SIZE, pitch_mm=PITCH, ball_diameter_mm=2 * BALL_R, cup_diameter_mm=2 * CUP_R,
            frame="uv: studs from lower left (+right, +forward); BASE XY: CAD mm, uncalibrated",
            wall_format="[u, v, width, height] per brick, one layer")


def build(hard=False):
    out = OUT / "hard" if hard else OUT
    goal = "E5" if hard else "D4"
    (out / "maps").mkdir(parents=True, exist_ok=True)
    maps = []
    for seed in (HARD_SEEDS if hard else SEEDS):
        m = make_map(seed, hard)
        sample = m["routes"]["A1"][goal]
        logging.info("seed=%02d bricks=%s A1->%s %s corners=%d cup_gap_mm=%g", seed,
                     m["bricks"], goal, sample, len(sample["path"]) - 2, m["cup_gap_mm"][goal])
        data = {**META, **m}
        data.pop("routes")
        data["example"] = sample
        (out / "maps" / f"seed_{seed:02d}.json").write_text(
            json.dumps(data, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        maps.append(m)
    template = (ROOT / "src/planning/viewer.html").read_text(encoding="utf-8")
    payload = json.dumps(dict(**META, maps=maps, hard=hard), ensure_ascii=False, separators=(",", ":"))
    viewer = out / "index.html"
    viewer.write_text(template.replace("__MAZE_DATA__", payload), encoding="utf-8")
    logging.info("maps=%d routes=%d viewer=%s", len(maps), len(maps) * len(m["nodes"])**2, viewer)
    return viewer


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--build", action="store_true", help="대표 10개 배치와 오프라인 지도 생성")
    parser.add_argument("--hard", action="store_true", help="5×5 고난도 미로. 기본 경로는 시드 4675의 A1 → E5")
    parser.add_argument("--seed", type=int)
    parser.add_argument("--start", default="A1", type=str.upper)
    parser.add_argument("--goal", type=str.upper)
    (ROOT / "logs").mkdir(exist_ok=True)
    logging.basicConfig(filename=ROOT / "logs/maze.log", encoding="utf-8", level=logging.INFO,
                        format="%(asctime)s %(levelname)s %(message)s")
    logging.info("START grid=%d pitch=%g ball_r=%d cup_r=%d", SIZE, PITCH, BALL_R, CUP_R)
    try:
        args = parser.parse_args()
        if args.seed is None:
            args.seed = HARD_SEEDS[-1] if args.hard else SEEDS[-1]
        if args.goal is None:
            args.goal = "E5" if args.hard else "D4"
        logging.info("config=%s", vars(args))
        if args.build:
            print(build(args.hard))
        else:
            nodes = HARD_NODES if args.hard else NODES
            walls = layout(args.seed, args.hard)
            route = plan(walls, passage_graph(walls, args.hard), args.start, args.goal, args.hard)
            route["base_xy_mm"] = [base_xy(nodes[k]) for k in route["path"]]
            if args.hard:
                route["cup_gap_mm"] = round(clearance([nodes[args.goal]], walls) * PITCH - CUP_R, 3)
            logging.info("result=%s", route)
            print(json.dumps(dict(seed=args.seed, **route), ensure_ascii=False))
    except (Exception, SystemExit):
        logging.exception("END interrupted")
        raise
    logging.info("END ok")


if __name__ == "__main__":
    main()
