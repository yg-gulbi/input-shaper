"""실물 미로 지도: 벽 사각형(스터드) → BASE 점유 격자, Nav2 흑백 지도, 벽을 피하는 직각 경로.

좌표
- uv: 스터드 단위, 로봇 쪽 왼쪽 모서리 원점. +u 오른쪽(BASE −Y), +v 앞쪽(BASE +X)
- BASE: X = X0 + v·p, Y = Y0 − u·p (mm)
- 격자: BASE 축 정렬. 열 = +X, 행 = +Y (Nav2 지도와 같은 방향)
"""

from heapq import heappop, heappush
import json
from math import ceil, hypot, inf
from pathlib import Path

DIRS = ((1, 0), (-1, 0), (0, 1), (0, -1))


class RealMap:
    def __init__(self, data, resolution_mm=2.0, margin_mm=20.0):
        self.data = data
        self.p = data["pitch_mm"]
        self.x0, self.y0 = data["X0_mm"], data["Y0_mm"]
        self.res = resolution_mm
        size = data.get("size", 24) * self.p
        # 판 바깥 여유까지 포함한 BASE 범위
        self.min_x = self.x0 - margin_mm
        self.min_y = self.y0 - size - margin_mm
        self.cols = ceil((size + 2 * margin_mm) / self.res)
        self.rows = ceil((size + 2 * margin_mm) / self.res)
        self.occupied = self._rasterize()
        self._clear = None

    @classmethod
    def load(cls, path, **kwargs):
        return cls(json.loads(Path(path).read_text(encoding="utf-8")), **kwargs)

    # 좌표 변환
    def uv_to_base(self, u, v):
        return self.x0 + v * self.p, self.y0 - u * self.p

    def base_to_cell(self, x, y):
        return int((x - self.min_x) / self.res), int((y - self.min_y) / self.res)

    def cell_to_base(self, c, r):
        return self.min_x + (c + 0.5) * self.res, self.min_y + (r + 0.5) * self.res

    def _rasterize(self):
        size = self.data.get("size", 24)
        occ = [[False] * self.cols for _ in range(self.rows)]
        boxes = [*self.data["walls"].values(), *self.data.get("gravel", {}).values()]
        openings = list(self.data.get("openings", {}).values())
        for r in range(self.rows):
            for c in range(self.cols):
                x, y = self.cell_to_base(c, r)
                u, v = (self.y0 - y) / self.p, (x - self.x0) / self.p
                inside = 0 <= u <= size and 0 <= v <= size
                in_opening = any(o[0] <= u <= o[2] and o[1] <= v <= o[3] for o in openings)
                blocked = any(b[0] <= u <= b[2] and b[1] <= v <= b[3] for b in boxes)
                occ[r][c] = (blocked or not inside) and not in_opening
        return occ

    def clearance(self):
        """각 칸에서 가장 가까운 점유 칸까지의 거리(mm). 8방향 Dijkstra 근사."""
        if self._clear is not None:
            return self._clear
        dist = [[inf] * self.cols for _ in range(self.rows)]
        heap = []
        for r in range(self.rows):
            for c in range(self.cols):
                if self.occupied[r][c]:
                    dist[r][c] = 0.0
                    heap.append((0.0, c, r))
        steps = [(dc, dr, hypot(dc, dr) * self.res) for dc in (-1, 0, 1) for dr in (-1, 0, 1) if dc or dr]
        while heap:
            d, c, r = heappop(heap)
            if d > dist[r][c]:
                continue
            for dc, dr, w in steps:
                cc, rr = c + dc, r + dr
                if 0 <= cc < self.cols and 0 <= rr < self.rows and d + w < dist[rr][cc]:
                    dist[rr][cc] = d + w
                    heappush(heap, (d + w, cc, rr))
        self._clear = dist
        return dist

    def clearance_at(self, x, y):
        c, r = self.base_to_cell(x, y)
        if not (0 <= c < self.cols and 0 <= r < self.rows):
            return 0.0
        return self.clearance()[r][c]

    def plan(self, start_xy, goal_xy, radius_mm, turn_cost_mm=150.0, center_weight=3.0):
        """BASE XY 직각 경로. 공 반지름 안에 벽이 없는 칸만 지나고 통로 가운데를 선호한다.

        반환: 꼭짓점 BASE XY 목록(시작과 끝 포함). 길이·회전 수가 같으면 가운데에 가까운 경로.
        """
        clear = self.clearance()
        free = lambda c, r: 0 <= c < self.cols and 0 <= r < self.rows and clear[r][c] > radius_mm
        s, g = self.base_to_cell(*start_xy), self.base_to_cell(*goal_xy)
        for name, cell in (("출발", s), ("목표", g)):
            if not free(*cell):
                raise ValueError(f"{name} 위치가 벽과 {radius_mm:g} mm 이내입니다. "
                                 f"여유 {clear[cell[1]][cell[0]] if 0 <= cell[1] < self.rows and 0 <= cell[0] < self.cols else 0:.1f} mm")
        prefer = max(radius_mm * 2, 40.0)
        h = lambda c, r: (abs(c - g[0]) + abs(r - g[1])) * self.res
        best = {}
        heap = []
        for k in range(4):
            heappush(heap, (h(*s), 0.0, s[0], s[1], k, None))
        parent = {}
        end = None
        while heap:
            _, cost, c, r, k, prev = heappop(heap)
            key = (c, r, k)
            if key in best:
                continue
            best[key] = cost
            parent[key] = prev
            if (c, r) == g:
                end = key
                break
            for nk, (dc, dr) in enumerate(DIRS):
                cc, rr = c + dc, r + dr
                if not free(cc, rr):
                    continue
                step = self.res + center_weight * max(0.0, prefer - clear[rr][cc]) * self.res / prefer
                if nk != k:
                    step += turn_cost_mm
                nkey = (cc, rr, nk)
                if nkey not in best:
                    heappush(heap, (cost + step + h(cc, rr), cost + step, cc, rr, nk, key))
        if end is None:
            raise ValueError("벽에 닿지 않는 경로가 없습니다. 지도나 공 반지름을 확인하세요.")
        cells = []
        key = end
        while key is not None:
            cells.append(key[:2])
            key = parent[key]
        cells.reverse()
        # 같은 방향의 중간 칸을 지운다.
        corners = [cells[0]]
        for a, b, c in zip(cells, cells[1:], cells[2:]):
            if (b[0] - a[0], b[1] - a[1]) != (c[0] - b[0], c[1] - b[1]):
                corners.append(b)
        corners.append(cells[-1])
        points = [tuple(start_xy)] + [self.cell_to_base(*cell) for cell in corners[1:-1]] + [tuple(goal_xy)]
        return straighten(points)

    def min_clearance(self, points):
        """경로 선분 위 표본의 최소 벽 거리(mm). 공 반지름을 빼면 표면 여유."""
        worst = inf
        for (x1, y1), (x2, y2) in zip(points, points[1:]):
            n = max(1, int(hypot(x2 - x1, y2 - y1) / (self.res / 2)))
            for i in range(n + 1):
                t = i / n
                worst = min(worst, self.clearance_at(x1 + (x2 - x1) * t, y1 + (y2 - y1) * t))
        return worst

    # 출력
    def write_nav2(self, folder, name):
        """Nav2 map_server 형식. 검정 = 점유, 흰색 = 빈 곳. 지도 좌표 = BASE(m)."""
        folder = Path(folder)
        folder.mkdir(parents=True, exist_ok=True)
        pgm = folder / f"{name}.pgm"
        rows = []
        for r in reversed(range(self.rows)):          # 이미지 위쪽 = +Y 큰 쪽
            rows.append(bytes(0 if self.occupied[r][c] else 254 for c in range(self.cols)))
        pgm.write_bytes(f"P5\n# input shaper real maze\n{self.cols} {self.rows}\n255\n".encode() + b"".join(rows))
        yaml = folder / f"{name}.yaml"
        yaml.write_text(
            f"image: {pgm.name}\n"
            "mode: trinary\n"
            f"resolution: {self.res / 1000:.4f}\n"
            f"origin: [{self.min_x / 1000:.5f}, {self.min_y / 1000:.5f}, 0.0]\n"
            "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.25\n"
            "# 좌표계: 두산 BASE (m). 열 = +X(전진), 행 위쪽 = +Y(좌)\n",
            encoding="utf-8")
        return pgm, yaml


def straighten(points):
    """첫·끝 점을 실제 좌표로 바꾸면서 생긴 미세한 비직각을 이웃 꼭짓점에 맞춘다."""
    pts = [list(p) for p in points]
    if len(pts) >= 3:
        for i, j in ((0, 1), (-1, -2)):
            a, b = pts[i], pts[j]
            nxt = pts[j + (1 if j >= 0 else -1)]
            # b-nxt 선분이 X축 방향이면 a-b는 Y축 방향 → b의 Y를 a에 맞춘다.
            if abs(b[1] - nxt[1]) < abs(b[0] - nxt[0]):
                b[0] = a[0]
            else:
                b[1] = a[1]
    out = [tuple(pts[0])]
    for p in pts[1:]:
        if hypot(p[0] - out[-1][0], p[1] - out[-1][1]) > 1e-6:
            out.append(tuple(p))
    return out


def endpoint_escape(m, xy, radius, reach_mm=40.0):
    """벽과 가까운 끝점(출발 구멍, 목표 구멍)에서 축 방향으로 가장 가까운 여유 칸을 찾는다."""
    if m.clearance_at(*xy) > radius:
        return xy
    best = None
    for dx, dy in ((1, 0), (-1, 0), (0, 1), (0, -1)):
        d = m.res
        while d <= reach_mm:
            p = (xy[0] + dx * d, xy[1] + dy * d)
            if m.clearance_at(*p) > radius:
                if best is None or d < best[0]:
                    best = (d, p)
                break
            d += m.res
    if best is None:
        raise ValueError(f"{xy} 주변 {reach_mm:g} mm 안에 공이 지날 여유가 없습니다.")
    return best[1]


def route(m, start, goal, radius):
    """끝점 근처의 좁은 구간은 축 방향 한 구간으로 빠져나오고, 나머지는 A*로 벽을 피한다."""
    a, b = endpoint_escape(m, start, radius), endpoint_escape(m, goal, radius)
    middle = m.plan(a, b, radius)
    pts = [tuple(start)] + [p for p in middle if p not in (tuple(start), tuple(goal))] + [tuple(goal)]
    out = [pts[0]]
    for p in pts[1:]:
        if abs(p[0] - out[-1][0]) > 1e-6 or abs(p[1] - out[-1][1]) > 1e-6:
            out.append(p)
    return merge_short_ends(out), (a != tuple(start), b != tuple(goal))


def merge_short_ends(pts, short_mm=5.0):
    """끝점 보정으로 생긴 몇 mm짜리 꺾임을 바로 옆 구간에 흡수한다."""
    pts = [list(p) for p in pts]
    for _ in range(2):
        if len(pts) >= 4:
            a, b, c = pts[-3], pts[-2], pts[-1]
            if abs(b[0] - c[0]) + abs(b[1] - c[1]) < short_mm:
                axis = 1 if abs(a[1] - b[1]) < 1e-6 else 0   # a→b가 X 방향이면 Y를 맞춘다
                a[axis] = c[axis]
                pts.pop(-2)
        pts.reverse()
    # 같은 방향으로 이어지는 중간 점을 지운다.
    out = [pts[0]]
    for i in range(1, len(pts) - 1):
        a, b, c = out[-1], pts[i], pts[i + 1]
        if not ((abs(a[0] - b[0]) < 1e-6 and abs(b[0] - c[0]) < 1e-6)
                or (abs(a[1] - b[1]) < 1e-6 and abs(b[1] - c[1]) < 1e-6)):
            out.append(b)
    out.append(pts[-1])
    return [tuple(p) for p in out]


def length(points):
    return sum(abs(b[0] - a[0]) + abs(b[1] - a[1]) for a, b in zip(points, points[1:]))
