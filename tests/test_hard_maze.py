"""5×5 고난도 미로의 실제 브릭 점유에서 트리를 복원하고 경로 625개를 비교한다."""
from itertools import combinations, pairwise, product
from math import dist
import unittest

from src.planning.maze import HARD_SEEDS, make_map

if __package__:
    from .test_maze_maps import wall_distance
else:
    from test_maze_maps import wall_distance


AXIS = (3, 7.5, 12, 16.5, 21)
NODES = {c + r: (x, y) for c, x in zip("ABCDE", AXIS)
         for r, y in zip("12345", AXIS)}


class HardMazeTest(unittest.TestCase):
    def check_layout(self, maze):
        occupied = set()
        for x, y, w, h in maze["walls"]:
            self.assertIn((w, h), ((2, 1), (1, 2)))
            self.assertTrue(0 <= x <= 24 - w and 0 <= y <= 24 - h)
            cells = set(product(range(x, x + w), range(y, y + h)))
            self.assertTrue(occupied.isdisjoint(cells))
            occupied.update(cells)
        self.assertEqual(maze["bricks"], {"2x1": len(maze["walls"])})
        for i in range(24):
            self.assertTrue({(0, i), (23, i), (i, 0), (i, 23)} <= occupied)
        gap = wall_distance(occupied)
        cups = maze["cup_gap_mm"]
        for k, point in NODES.items():
            self.assertEqual(cups[k], round(gap(point, point) - 28, 3))
        self.assertTrue(all(cups[c + r] > 0 for c, r in product("ACE", "135")))
        self.assertLess(min(cups.values()), 0)
        graph = {k: set() for k in NODES}
        for a, b in combinations(NODES, 2):
            p, q = NODES[a], NODES[b]
            if dist(p, q) == 4.5 and gap(p, q) > 19:
                graph[a].add(b)
                graph[b].add(a)
        self.assertEqual(sum(map(len, graph.values())), 2 * 24)
        return graph, gap

    def check_routes(self, start, routes, graph, gap):
        # 트리에서는 시작점에서 각 목적지로 가는 단순 경로가 유일하다.
        paths = {start: [start]}
        stack = [start]
        while stack:
            a = stack.pop()
            for b in graph[a] - paths.keys():
                paths[b] = paths[a] + [b]
                stack.append(b)
        self.assertEqual(paths.keys(), NODES.keys())
        self.assertEqual(routes.keys(), NODES.keys())
        for goal, raw in paths.items():
            with self.subTest(start=start, goal=goal):
                corners = [b for a, b, c in zip(raw, raw[1:], raw[2:])
                           if a[0] != c[0] and a[1] != c[1]]
                route = routes[goal]
                expected = [start, *corners, goal] if start != goal else [start]
                self.assertEqual(route["path"], expected)
                steps = len(raw) - 1
                self.assertEqual(route["steps"], steps)
                self.assertEqual(route["length_mm"], steps * 4.5 * 385 / 24)
                nearest = min((gap(NODES[i], NODES[j]) for i, j in pairwise(raw)),
                              default=gap(NODES[start], NODES[start]))
                self.assertGreaterEqual(nearest - 19, 5.0625)
                self.assertEqual(route["gap_mm"], round(nearest - 19, 3))

    def test_ten_distinct_hard_routes(self):
        self.assertEqual(len(HARD_SEEDS), 10)
        examples = set()
        for seed in HARD_SEEDS:
            with self.subTest(seed=seed):
                maze = make_map(seed, hard=True)
                self.assertEqual(maze["nodes"], NODES)
                graph, gap = self.check_layout(maze)
                self.assertEqual(maze["routes"].keys(), NODES.keys())
                for start, routes in maze["routes"].items():
                    self.check_routes(start, routes, graph, gap)
                path = maze["routes"]["A1"]["E5"]["path"]
                self.assertGreaterEqual(len(path) - 2, 14)
                self.assertGreater(maze["routes"]["A1"]["E5"]["length_mm"], 1347.5)
                examples.add(tuple(path))
        self.assertEqual(len(examples), 10)
