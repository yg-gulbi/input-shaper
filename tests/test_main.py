"""main은 네트워크, 제어기 없이 입구 배치와 A* 주행을 시험한다."""
from importlib.util import find_spec
import json
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

from src.input_shaper.shapers import impulses, ORDERS
from src.planning import maze
from src.simulation.maze_motion import MazeMotion
from src.trajectory.maze_run import Grasp, MazeRun


def config():
    return json.loads((Path(__file__).resolve().parents[1] / "config/main.json").read_text())


class MainTest(unittest.TestCase):
    def setUp(self):
        self.run = MazeRun(config())

    def enter(self, length=150):
        trip = self.run.prepare(length, 25)
        self.run.arrived(trip, trip.parts[-1].end)

    def test_grasp_alignment_lift_entry_zvdd(self):
        r = self.run
        with self.assertRaises(RuntimeError):
            r.start(15, False, "D4", 40, "none")
        trip = r.prepare(150, 25)
        with self.assertRaises(RuntimeError):
            r.start(15, False, "D4", 40, "none")
        with self.assertRaises(RuntimeError):
            r.prepare(180, 30)
        self.assertEqual((r.length, r.block_height), (150, 25))
        approach, grasp, align, tension, up, move = trip.parts
        self.assertEqual(approach.start, r.pose)
        self.assertEqual(approach.start[:2], approach.end[:2])
        self.assertGreater(approach.start[2], approach.end[2])
        self.assertIsInstance(grasp, Grasp)
        self.assertEqual(grasp.start, approach.end)
        self.assertEqual(grasp.end, align.start)
        self.assertTrue(all(pose == grasp.start for _, pose in grasp.samples()))
        self.assertEqual(align.end[:2], r.ball[:2])
        self.assertEqual(align.start[2], align.end[2])
        self.assertEqual(align.end, tension.start)
        self.assertEqual(tension.end, up.start)
        for p in (tension, up):
            self.assertEqual(p.start[:2], r.ball[:2])
            self.assertEqual(p.end[:2], r.ball[:2])
        self.assertEqual(r.ball[2], 18)
        self.assertEqual(up.start[2], r.ball[2] + r.length)
        self.assertEqual(up.end[2] - up.start[2], 5)
        self.assertEqual(move.start, up.end)
        self.assertEqual(move.start[2], move.end[2])
        self.assertEqual(move.end[:2], maze.base_xy(maze.NODES["A1"]))
        for p in (approach, align, tension, up, move):
            self.assertEqual(p.impulses, impulses("zvdd", 150))
        m = MazeMotion(r, [0.]*4)
        self.assertEqual(len(m.poses), sum(p.ticks for p in trip.parts)+1)
        self.assertEqual(m.grip_tick, approach.ticks + grasp.ticks)
        self.assertEqual(m.liftoff, m.grip_tick + align.ticks + tension.ticks)
        self.assertTrue(all(p == r.ball for p in m.balls[:m.liftoff+1]))
        self.assertTrue(all(p[2] == 23 for p in m.balls[m.liftoff + up.ticks:]))
        self.assertLess(m.residual, .001)
        self.assertGreater(m.peak, 0.)
        self.assertEqual(m.last - m.ends[-1], 156)
        r.arrived(trip, move.end)
        self.assertEqual(r.current, "A1")
        with self.assertRaises(RuntimeError):
            r.prepare(180, 30)

    def test_no_slack_and_no_lower(self):
        r = MazeRun(dict(config(), start_offset_xyz_mm=[0., 0., 0.]))
        self.assertEqual([p.name for p in r.prepare(150, 25).parts],
                         ["파지점 접근", "손잡이 파지", "수직 상승", "입구 이송"])
        with self.assertRaises(ValueError):
            MazeRun(dict(config(), start_offset_xyz_mm=[10, 5, 0])).prepare(150, 25)

    def test_block_and_length_required_before_grasp(self):
        for length, block in ((0, 25), (150, 0), (150, 4.9), (150, 5)):
            with self.subTest(length=length, block=block):
                with self.assertRaises(ValueError):
                    self.run.prepare(length, block)
                self.assertIsNone(self.run.pending)
                self.assertIsNone(self.run.pose)
                self.assertIsNone(self.run.length)
                self.assertIsNone(self.run.block_height)

    def test_open_entry_clearance_all_maps(self):
        for hard, seeds in ((False, maze.SEEDS), (True, maze.HARD_SEEDS)):
            nodes = maze.HARD_NODES if hard else maze.NODES
            approach = [(3, -3), nodes["A1"]]
            for seed in seeds:
                with self.subTest(hard=hard, seed=seed):
                    walls = maze.entry_layout(seed, hard)
                    gap = maze.clearance(approach, walls) * maze.PITCH - maze.BALL_R
                    self.assertAlmostEqual(gap, 2 * maze.PITCH - 19)
                    self.assertEqual(maze.clearance(approach, maze.layout(seed, hard)), 0)

    def test_replan_from_reached_cell_uses_new_filters(self):
        self.enter(length=180)
        r = self.run
        with patch.object(maze, "astar", wraps=maze.astar) as search:
            for i, (target, name) in enumerate(zip(("C3","E5","B2","A1"), ORDERS)):
                speed = 30-i*5
                trip = r.start(4675, True, target, speed, name)
                self.assertEqual(trip.length_mm, 180)
                self.assertEqual(trip.route["path"][0], r.current)
                self.assertEqual(trip.route["path"][-1], target)
                self.assertEqual(trip.parts[0].start, r.pose)
                for p in trip.parts:
                    self.assertEqual(p.speed, speed)
                    self.assertEqual(p.impulses, impulses(name, 180))
                    self.assertEqual(p.start[2] - trip.length_mm, 23)
                    self.assertEqual(p.start[2:], p.end[2:])
                    self.assertNotEqual(p.start[0] == p.end[0], p.start[1] == p.end[1])
                r.arrived(trip, trip.parts[-1].end)
            self.assertEqual(search.call_count, 4)

    def test_bad_inputs_never_arm_or_overwrite_position(self):
        self.enter()
        for goal, speed, name in (("A1",10,"none"), ("E5",10,"zv"),
                                  ("D4",0,"zv"), ("C3",41,"zvd"), ("D4",10,"bad")):
            with self.assertRaises(ValueError):
                self.run.start(15, False, goal, speed, name)
            self.assertIsNone(self.run.pending)
            self.assertEqual(self.run.current, "A1")

    def test_stop_and_stale_completion_remain_locked(self):
        for abort in (False, True):
            r = MazeRun(config())
            trip = r.prepare(150, 25)
            if abort:
                r.abort()
            with self.assertRaises(RuntimeError):
                r.arrived(trip, trip.parts[-1].end if abort else trip.parts[0].end)
            self.assertTrue(r.interrupted)
            self.assertIsNone(r.current)
            with self.assertRaises(RuntimeError):
                r.start(15, False, "D4", 30, "zvd")

    def test_motion_keeps_residual_between_runs(self):
        self.enter()
        first = self.run.start(15, False, "D4", 40, "none")
        m = MazeMotion(self.run, [0.]*4)
        self.assertAlmostEqual(m.residual, .268361, places=5)
        self.run.arrived(first, m.poses[-1])
        self.run.start(15, False, "C3", 40, "zvd")
        n = MazeMotion(self.run, m.state)
        self.assertEqual(n.balls[0], m.balls[-1])
        self.assertGreater(n.residual, .26)

    @unittest.skipUnless(find_spec("PyQt5"), "Qt 필요")
    def test_virtual_reach_and_feedback_before_grasp(self):
        from src.simulation.maze_arm import VirtualMazeWorker
        for length in (150., 1000.):
            run = MazeRun(config())
            trip = run.prepare(length, 25.)
            motion = MazeMotion(run, [0.]*4)
            worker = VirtualMazeWorker(run.cfg, motion, None)
            arm = Mock()
            arm.ready.return_value = (*trip.parts[0].start, 0., 180., 0.)
            if length == 1000.:
                with self.assertRaisesRegex(ValueError, "도달 범위"):
                    worker._execute(arm, [])
                arm.ready.assert_not_called()
                arm.move.assert_not_called()
            else:
                arm.settled.side_effect = [None, RuntimeError("파지점 오차")]
                with self.assertRaisesRegex(RuntimeError, "파지점 오차"):
                    worker._execute(arm, [])
                self.assertEqual(arm.move.call_count, 1)
                self.assertEqual(arm.move.call_args.args[0].name, "파지점 접근")
            self.assertIsNone(worker.reached)
            self.assertIsNone(run.current)

    @unittest.skipUnless(find_spec("PyQt5"), "Qt 필요")
    def test_cancel_during_virtual_grip_does_not_lift(self):
        from src.simulation.maze_arm import VirtualMazeWorker
        trip = self.run.prepare(150., 25.)
        worker = VirtualMazeWorker(self.run.cfg, MazeMotion(self.run, [0.]*4), None)
        arm = Mock()
        arm.ready.return_value = (*trip.parts[0].start, 0., 180., 0.)
        arm.move.side_effect = lambda part, trace: worker.cancelled.set()
        with self.assertRaises(InterruptedError):
            worker._execute(arm, [])
        self.assertEqual(arm.move.call_count, 1)
        self.assertIsNone(worker.reached)
        self.assertIsNone(self.run.current)

    @unittest.skipUnless(find_spec("PyQt5"), "Qt 필요")
    def test_panel_lock_and_click(self):
        from PyQt5.QtTest import QTest
        from run_main import QApplication, MainWindow, Qt
        app = QApplication.instance() or QApplication(["test", "-platform", "offscreen"])
        w = MainWindow(config())
        w.show()
        app.processEvents()
        with patch.object(maze, "astar", wraps=maze.astar) as search:
            self.assertEqual(w.length.value(), 0)
            self.assertFalse(w.action.isEnabled())
            self.assertTrue(w.length.isEnabled() and w.block.isEnabled())
            self.assertTrue(all(not b.isEnabled() for b in (*w.settings, w.grid, w.seed)))
            w.length.setValue(150)
            w.block.setValue(25)
            self.assertTrue(w.action.isEnabled())
            w.action.click()
            self.assertFalse(w.action.isEnabled())
            self.assertFalse(w.length.isEnabled() or w.block.isEnabled())
            w.select("B2")
            self.assertIsNone(w.target)
            w.display_frame(w.motion.ends[-1])
            self.assertFalse(w.ready)
            w.display_frame(w.motion.last)
            w.complete()
            self.assertTrue(w.ready)
            self.assertEqual(w.target, "D4")
            self.assertFalse(w.length.isEnabled() or w.block.isEnabled())
            self.assertTrue(all(b.isEnabled() for b in (*w.settings, w.grid, w.seed)))
            QTest.mouseClick(w.board, Qt.LeftButton, pos=w.board.center_for("B2"))
            self.assertEqual(w.target, "B2")
            self.assertFalse(search.called)
            w.action.click()
            search.assert_called_once()
            self.assertFalse(w.board.selectable)
            self.assertFalse(w.speed.isEnabled())
            w.stop.click()
            self.assertFalse(w.action.isEnabled())
            self.assertFalse(w.ready)
            self.assertFalse(w.length.isEnabled() or w.block.isEnabled())
            w.reset.click()
            self.assertTrue(w.length.isEnabled() and w.block.isEnabled())
            self.assertFalse(w.board.selectable)
            self.assertIsNone(w.target)
        w.close()
