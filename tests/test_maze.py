from itertools import pairwise
from math import inf
import unittest

from src.planning.maze import astar, clearance, simplify


def graph_of(*routes):
    graph = {}
    for route in routes:
        for a, b in pairwise(route):
            graph.setdefault(a, set()).add(b)
            graph.setdefault(b, set()).add(a)
    return graph


class MazeTest(unittest.TestCase):
    def test_distance_before_edge_and_turn_counts(self):
        # 회전이 4회여도 총거리 9인 경로가 2회 회전하는 총거리 11인 경로보다 우선한다.
        short = [(0, 0), (2, 0), (2, 1), (4, 1), (4, 0), (7, 0)]
        long = [(0, 0), (0, 2), (7, 2), (7, 0)]
        self.assertEqual(astar(graph_of(short, long), (0, 0), (7, 0)), short)

    def test_equal_distance_favors_fewer_turns(self):
        # 합류점까지 두 경로의 비용은 같다. 진입 방향에 따라 마지막 회전이 달라진다.
        graph = graph_of([(0, 0), (2, 0), (2, 4)], [(0, 0), (0, 4), (2, 4)],
                         [(2, 4), (2, 6)], [(2, 4), (5, 4)])
        self.assertEqual(astar(graph, (0, 0), (2, 6)), [(0, 0), (2, 0), (2, 4), (2, 6)])
        self.assertEqual(astar(graph, (0, 0), (5, 4)), [(0, 0), (0, 4), (2, 4), (5, 4)])

    def test_unavailable_or_disconnected(self):
        graph = graph_of([(1, 1), (1, 2)], [(3, 1), (3, 2)])
        for start, goal in [((0, 0), (1, 1)), ((1, 1), (0, 0)), ((1, 1), (3, 2))]:
            with self.subTest(start=start, goal=goal), self.assertRaises(ValueError):
                astar(graph, start, goal)

    def test_stationary(self):
        self.assertEqual(astar({(1, 2): set()}, (1, 2), (1, 2)), [(1, 2)])
        self.assertEqual(simplify([(1, 2)]), [(1, 2)])
        self.assertEqual(clearance([(1, 2)], [(4, 1, 2, 2)]), 3)

    def test_only_keep_endpoints_and_turns(self):
        path = [(9, 2), (8, 2), (3, 2), (3, 4), (3, 7), (6, 7), (7, 7)]
        corners = [(9, 2), (3, 2), (3, 7), (7, 7)]
        self.assertEqual(simplify(path), corners)
        self.assertEqual(simplify(corners), corners)

    def test_clearance_inside_segments(self):
        walls = [(3, 4, 2, 3)]
        self.assertEqual(clearance([(8, 1), (0, 1)], walls), 3)
        self.assertEqual(clearance([(8, 1), (6, 1), (6, 9)], walls), 1)
        self.assertEqual(clearance([(0, 5), (8, 5)], walls), 0)
        self.assertEqual(clearance([(5, 9), (5, 0)], walls), 0)

    def test_clearance_to_nearest_corner(self):
        path = [(0, 1), (2, 1)]
        self.assertEqual(clearance(path, [(10, 1, 2, 1), (5, 5, 2, 3)]), 5)
        self.assertEqual(clearance(path, []), inf)

    def test_diagonal_rejected(self):
        with self.assertRaises(ValueError):
            clearance([(0, 1), (2, 3)], [(4, 4, 1, 1)])
