"""실기 자동 경로를 합성 실측값으로 두 번 생성해 대조한다. ROS 접속 없음."""
import json
import unittest

from src.planning.measurements import FIELDS
from src.robot.remote_maze import build_maze, request_maze
from src.simulation.maze_motion import MazeMotion
from src.trajectory.maze_run import Grasp

if __package__:
    from .test_real_main import prepared, settings
else:
    from test_real_main import prepared, settings


class RemoteMazeTest(unittest.TestCase):
    def setUp(self):
        self.cfg = settings()
        self.driver = {**self.cfg, **dict.fromkeys(FIELDS)}
        self.run, self.entry = prepared(self.cfg)
        self.request = self.encode([0.] * 4)

    def encode(self, swing):
        return json.loads(json.dumps(request_maze(self.cfg, self.run, swing)))

    def test_entry_route_and_repeat_keep_grasp_path_and_swing(self):
        motion, frame, state = build_maze(self.request, self.driver, None)
        self.assertIsInstance(motion.trip.parts[1], Grasp)
        self.assertEqual(frame.ready, self.run.frame.ready)
        self.assertEqual(motion.poses, self.entry.poses)
        self.assertEqual(state.run.current, "A1")
        for goal in ("B2", "D4"):
            self.run.arrived(self.run.pending, motion.poses[-1])
            self.run.start(15, False, goal, 10., "zv")
            command = self.encode(motion.state)
            self.assertEqual(set(command), {"op", "goal", "speed", "shaper", "digest"})
            expected = MazeMotion(self.run, motion.state)
            motion, frame, next_state = build_maze(command, self.driver, state)
            self.assertEqual(motion.trip, expected.trip)
            self.assertEqual(motion.state, expected.state)
            self.assertEqual(state.run.current, self.run.current)
            self.assertEqual(next_state.run.current, goal)
            state = next_state

    def test_route_requires_prior_arrival_no_ui_pose_or_speed_override(self):
        _, _, state = build_maze(self.request, self.driver, None)
        self.run.arrived(self.run.pending, self.entry.poses[-1])
        self.run.start(15, False, "B2", 10, "zv")
        command = self.encode(self.entry.state)
        with self.assertRaisesRegex(ValueError, "입구 배치"):
            build_maze(command, self.driver, None)
        for changes in (dict(start=[0, 0, 0]), dict(speed=41), dict(speed=20),
                        dict(shaper="none"), dict(goal="A1"), dict(op="jump")):
            with self.subTest(changes=changes), self.assertRaises(ValueError):
                build_maze({**command, **changes}, self.driver, state)
        self.assertEqual(state.run.current, "A1")
        self.assertIsNone(state.run.pending)

    def test_preflight_limits_and_plan_disagreement(self):
        for cfg in (dict(acceleration_mm_s2=50), dict(tracking_limit_mm=3.),
                    dict(tcp_max_xyz_mm=[750, 50, 300])):
            with self.subTest(cfg=cfg), self.assertRaises(ValueError):
                build_maze(self.request, {**self.driver, **cfg}, None)
        self.request["measurements"]["tracking_limit_mm"] = 5.
        with self.assertRaises(ValueError):
            build_maze(self.request, self.driver, None)
        self.cfg["tcp_max_xyz_mm"] = [750, 50, 300]
        self.run, _ = prepared(self.cfg)
        with self.assertRaisesRegex(ValueError, "작업 범위"):
            build_maze(self.encode([0.] * 4), self.driver, None)
