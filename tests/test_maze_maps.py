"""A* 내부 그래프 없이 브릭 배치에서 각 시드의 256개 경로를 다시 검사한다."""
from functools import cache
from itertools import pairwise, product
from math import dist, inf
import unittest

from src.planning.maze import SEEDS, make_map


PITCH = 385 / 24
BALL_RADIUS = 19
AXIS = (3, 9, 15, 21)
NODES = {col + row: (x, y) for col, x in zip("ABCD", AXIS)
         for row, y in zip("1234", AXIS)}


def wall_distance(occupied):
    # 벽 경계는 정수, 경로 끝점은 반 칸 단위이므로 축 정렬 선분의 최근접점도 이 격자에 있다.
    samples = {(x + i / 2, y + j / 2) for x, y in occupied
               for i, j in product(range(3), repeat=2)}

    @cache
    def point_gap(x, y):
        return min(dist((x, y), wall) for wall in samples) * PITCH

    def segment_gap(a, b):
        x, y = min(a, b)
        return min(point_gap(x + (a[0] != b[0]) * i / 2, y + (a[1] != b[1]) * i / 2)
                   for i in range(int(dist(a, b) * 2) + 1))

    return segment_gap


def all_distances(gap):
    # 인접 통로만 연결하고 Floyd–Warshall로 최단 거리를 구한다. 단위는 스터드다.
    costs = {}
    for i, j in product(NODES, repeat=2):
        a, b = NODES[i], NODES[j]
        adjacent = (a[0] == b[0] or a[1] == b[1]) and dist(a, b) <= 6
        costs[i, j] = dist(a, b) if adjacent and gap(a, b) > BALL_RADIUS else inf
    for k, i, j in product(NODES, repeat=3):
        costs[i, j] = min(costs[i, j], costs[i, k] + costs[k, j])
    return costs


class MazeMapsTest(unittest.TestCase):
    def check_bricks(self, walls, counts):
        occupied = set()
        totals = {"2x1": 0, "2x2": 0, "2x3": 0}
        for x, y, w, h in walls:
            self.assertTrue(all(type(v) is int for v in (x, y, w, h)))
            self.assertIn((w, h), {(2, 1), (1, 2), (2, 2), (2, 3), (3, 2)})
            self.assertTrue(0 <= x <= 24 - w and 0 <= y <= 24 - h)
            totals[f"2x{h if w == 2 else w}"] += 1
            cells = set(product(range(x, x + w), range(y, y + h)))
            self.assertTrue(occupied.isdisjoint(cells))
            occupied.update(cells)
        self.assertIn(totals["2x3"], (7, 8, 9))
        self.assertEqual(totals["2x2"], 9)
        self.assertEqual(totals["2x1"], 46 + totals["2x3"])
        self.assertEqual(counts, totals)
        for i in range(24):
            self.assertTrue({(0, i), (23, i), (i, 0), (i, 23)} <= occupied)
        return frozenset(occupied)

    def check_route(self, start, goal, route, gap, shortest):
        path = route["path"]
        self.assertEqual((path[0], path[-1]), (start, goal))
        if start == goal:
            self.assertEqual(path, [start])
        length = steps = 0
        nearest = gap(NODES[start], NODES[start])
        last_axis = None
        for a, b in pairwise(NODES[node] for node in path):
            self.assertNotEqual(a[0] == b[0], a[1] == b[1])
            horizontal = a[1] == b[1]
            self.assertNotEqual(horizontal, last_axis)
            last_axis = horizontal
            length += dist(a, b)
            steps += sum(abs(AXIS.index(x) - AXIS.index(y)) for x, y in zip(a, b))
            nearest = min(nearest, gap(a, b))
        self.assertGreater(nearest, BALL_RADIUS)
        self.assertEqual(length, shortest)
        self.assertEqual(route["steps"], steps)
        self.assertEqual(route["length_mm"], round(length * PITCH, 3))
        self.assertEqual(route["gap_mm"], round(nearest - BALL_RADIUS, 3))

    def test_ten_maps_and_all_routes(self):
        layouts, examples = set(), set()
        self.assertEqual(len(SEEDS), 10)
        for seed in SEEDS:
            with self.subTest(seed=seed):
                maze = make_map(seed)
                self.assertEqual(maze, make_map(seed))
                self.assertEqual({k: tuple(v) for k, v in maze["nodes"].items()}, NODES)
                occupied = self.check_bricks(maze["walls"], maze["bricks"])
                layouts.add(occupied)
                examples.add(tuple(maze["routes"]["A1"]["D4"]["path"]))
                gap = wall_distance(occupied)
                for name, point in NODES.items():
                    self.assertEqual(maze["cup_gap_mm"][name], round(gap(point, point) - 28, 3))
                    self.assertGreater(maze["cup_gap_mm"][name], 0)
                    x, y = point
                    self.assertEqual(maze["base_xy_mm"][name], (330 + y * 385 / 24, 210 - x * 385 / 24))
                costs = all_distances(gap)
                self.assertEqual(maze["routes"].keys(), NODES.keys())
                for start, routes in maze["routes"].items():
                    self.assertEqual(routes.keys(), NODES.keys())
                    for goal, route in routes.items():
                        with self.subTest(start=start, goal=goal):
                            self.check_route(start, goal, route, gap, costs[start, goal])
        self.assertEqual(len(layouts), 10)
        self.assertEqual(len(examples), 10)
