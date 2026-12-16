"""판 왼쪽 아래가 (0,0). u는 오른쪽, v는 앞쪽. 모든 평면 길이는 스터드 단위."""
from collections import Counter
from heapq import heappop, heappush
from itertools import pairwise
from math import hypot, inf
from random import Random


SIZE = 24
PITCH = 385 / SIZE
BALL_R, CUP_R = 19, 28
SEEDS = (2, 1, 11, 8, 12, 7, 9, 42, 24, 15)  # A1→D4 경로가 서로 다른 1~8회 회전 사례
HARD_SEEDS = (87, 45, 25, 371, 884, 1433, 468, 2278, 9187, 4675)
CENTERS = (3, 9, 15, 21)  # 바깥벽 1칸, 안쪽 벽 2칸, 통로 4칸
HARD_CENTERS = (3, 7.5, 12, 16.5, 21)  # 벽 1칸, 통로 4·3·4·3·4칸


def _nodes(axis):
    return {f"{letter}{j}": (x, y) for j, y in enumerate(axis, 1)
            for letter, x in zip("ABCDE", axis)}


NODES = _nodes(CENTERS)
HARD_NODES = _nodes(HARD_CENTERS)


def base_xy(point):
    """작업맵_CAD 2026-12-12 설계 좌표. 실기 보정값이 아니다."""
    u, v = point
    return round(330 + v * PITCH, 6), round(210 - u * PITCH, 6)


def _distance(a, b):
    return abs(b[0] - a[0]) + abs(b[1] - a[1])


def _direction(a, b):
    x, y = b[0] - a[0], b[1] - a[1]
    if bool(x) == bool(y):
        raise ValueError("길이가 양수인 수평·수직 선분만 가능합니다.")
    return (1 if x > 0 else -1, 0) if x else (0, 1 if y > 0 else -1)


def astar(graph, start, goal):
    """이동 거리, 회전 횟수 순으로 최소화한다. 같은 점도 진입 방향에 따라 구분한다."""
    if start not in graph or goal not in graph:
        raise ValueError("출발지와 목적지는 통로에 있어야 합니다.")
    first = (start, (0, 0))
    best = {first: (0, 0)}
    prev = {first: None}
    queue = [(_distance(start, goal), 0, 0, first)]
    while queue:
        _, turns, cost, state = heappop(queue)
        if (cost, turns) != best[state]:
            continue
        pos, incoming = state
        if pos == goal:
            path = []
            while state is not None:
                path.append(state[0])
                state = prev[state]
            return path[::-1]
        for nxt in graph[pos]:
            direction = _direction(pos, nxt)
            key = (nxt, direction)
            g = cost + _distance(pos, nxt)
            n = turns + int(state != first and incoming != direction)
            if (g, n) < best.get(key, (inf, inf)):
                best[key] = g, n
                prev[key] = state
                heappush(queue, (g + _distance(nxt, goal), n, g, key))
    raise ValueError("연결된 경로가 없습니다.")


def simplify(path):
    """한 직선 위에서 같은 방향으로 전진하는 중간점만 제거한다."""
    result = []
    last = None
    for a, b in pairwise(path):
        direction = _direction(a, b)
        if direction != last:
            result.append(a)
        last = direction
    return result + path[-1:]


def clearance(path, walls):
    """수평·수직 선분 전체와 직사각형 벽의 최근접 거리. 반지름을 빼기 전 값."""
    if not path:
        raise ValueError("검사할 경로가 없습니다.")
    gap = inf
    for a, b in pairwise(path if len(path) > 1 else path * 2):
        if a[0] != b[0] and a[1] != b[1]:
            raise ValueError("대각선 경로는 지원하지 않습니다.")
        left, right = sorted((a[0], b[0]))
        bottom, top = sorted((a[1], b[1]))
        for x, y, w, h in walls:
            dx = max(x - right, left - x - w, 0)
            dy = max(y - top, bottom - y - h, 0)
            gap = min(gap, hypot(dx, dy))
    return gap


def _hard_wall(i, j, vertical):
    """교점 네 개를 따라 3칸 벽의 한쪽 끝을 번갈아 연장해 브릭 중첩을 피한다."""
    across = (5, 9, 14, 18)[i]
    along = (1, 6, 10, 15, 19)[j]
    if j % 2 and i % 2 == int(vertical):
        along -= 1
    if vertical:
        return [(across, along + d, 1, 2) for d in (0, 2)]
    return [(along + d, across, 2, 1) for d in (0, 2)]


def layout(seed, hard=False):
    """무작위 깊이 우선 탐색으로 모든 칸을 연결한다. 고난도는 지름길을 추가하지 않는다."""
    rng = Random(seed)
    # 인접한 두 칸과 그 사이를 막을 브릭 위치를 함께 만든다.
    axis = HARD_CENTERS if hard else CENTERS
    nodes = HARD_NODES if hard else NODES
    borders = {}
    neighbors = {p: [] for p in nodes.values()}
    for i, x in enumerate(axis):
        for j, y in enumerate(axis):
            p = (x, y)
            for vertical, a, b in [(True, i, j), (False, j, i)]:
                if a == len(axis) - 1:
                    continue
                q = (axis[a+1], y) if vertical else (x, axis[a+1])
                neighbors[p].append(q)
                neighbors[q].append(p)
                if hard:
                    borders[p, q] = _hard_wall(a, b, vertical)
                elif vertical:
                    borders[p, q] = [(x + 2, y - 2, 2, 3), (x + 2, y + 1, 2, 1)]
                else:
                    borders[p, q] = [(x - 2, y + 2, 3, 2), (x + 1, y + 2, 1, 2)]

    stack = [nodes["A1"]]
    visited = set(stack)
    while stack:
        p = stack[-1]
        choices = [q for q in neighbors[p] if q not in visited]
        if choices:
            q = rng.choice(choices)
            del borders[tuple(sorted((p, q)))]
            visited.add(q)
            stack.append(q)
        else:
            stack.pop()
    for edge in rng.sample(list(borders), 0 if hard else seed % 3):
        del borders[edge]

    # 외곽 테두리, 안쪽 교점, 닫힌 벽 순서. 모든 좌표는 브릭 좌하단.
    walls = [(u, v, 2, 1) for v in (0, 23) for u in range(0, 24, 2)]
    walls += [(u, v, 1, 2) for u in (0, 23) for v in range(1, 23, 2)]
    if not hard:
        walls += [(u, v, 2, 2) for u in (5, 11, 17) for v in (5, 11, 17)]
    return walls + [rect for blocks in borders.values() for rect in blocks]


def entry_layout(seed, hard=False):
    """main 전용 배치. A1 앞 외벽의 2×1 세 개를 1×1 두 개로 바꿔 u=1~5를 연다."""
    opening = {(u, 0, 2, 1) for u in (0, 2, 4)}
    walls = [brick for brick in layout(seed, hard) if brick not in opening]
    return walls + [(0, 0, 1, 1), (5, 0, 1, 1)]


def passage_graph(walls, hard=False):
    """생성기 내부 정보 없이 배치된 브릭과 공 반지름으로 통과 여부를 판정한다."""
    axis = HARD_CENTERS if hard else CENTERS
    nodes = HARD_NODES if hard else NODES
    graph = {point: set() for point in nodes.values()
             if clearance([point], walls) * PITCH > BALL_R}
    for a, b in pairwise(axis):
        for c in axis:
            for p, q in [((a, c), (b, c)), ((c, a), (c, b))]:
                if p in graph and q in graph and clearance([p, q], walls) * PITCH > BALL_R:
                    graph[p].add(q)
                    graph[q].add(p)
    return graph


def plan(walls, graph, start, goal, hard=False):
    """축약 후 모든 선분의 공 외곽 여유를 다시 검사한다."""
    nodes = HARD_NODES if hard else NODES
    if start not in nodes or goal not in nodes:
        raise ValueError(f"출발지와 목적지는 A1~{next(reversed(nodes))} 중에서 선택하세요.")
    raw = astar(graph, nodes[start], nodes[goal])
    path = simplify(raw)
    gap = clearance(path, walls) * PITCH - BALL_R
    if gap <= 0:
        raise ValueError("공과 벽이 접촉합니다.")
    names = {p: k for k, p in nodes.items()}
    return dict(path=[names[p] for p in path], steps=len(raw) - 1,
                length_mm=round(sum(_distance(a, b) for a, b in pairwise(path)) * PITCH, 4),
                gap_mm=round(gap, 3))


def make_map(seed, hard=False):
    """오프라인 클릭용으로 시작점·목적지의 모든 조합을 한 번씩 계산한다."""
    nodes = HARD_NODES if hard else NODES
    walls = layout(seed, hard)
    graph = passage_graph(walls, hard)
    counts = Counter(f"2x{w * h // 2}" for _, _, w, h in walls)
    return dict(seed=seed, nodes=nodes, walls=walls,
                bricks=dict(counts),
                base_xy_mm={k: base_xy(p) for k, p in nodes.items()},
                cup_gap_mm={k: round(clearance([p], walls) * PITCH - CUP_R, 3)
                            for k, p in nodes.items()},
                routes={s: {g: plan(walls, graph, s, g, hard) for g in nodes} for s in nodes})
