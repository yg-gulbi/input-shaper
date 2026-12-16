"""통신 없이 Controller의 작업 소유권과 정지 조건을 검증한다. 모든 팔 워커는 대역이다."""
from copy import copy
import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Event
import unittest
from unittest.mock import patch

from src.robot.real_maze import RealMazeWorker
from src.robot.remote_control import Controller, JogWorker, SetupWorker
from src.robot.remote_maze import request_maze
from src.robot.ros_link import FRESH_S, new_key

if __package__:
    from .test_real_main import CONFIG, prepared, settings
else:
    from test_real_main import CONFIG, prepared, settings


class RemoteControlTest(unittest.TestCase):
    def setUp(self):
        self.now, self.owner = 10., new_key()
        self.enterContext(patch("src.robot.remote_control.monotonic", lambda: self.now))
        self.enterContext(patch("src.robot.remote_control.snapshot", return_value={"ok": True}))
        folder = self.enterContext(TemporaryDirectory())
        jog = json.loads((CONFIG / "straight.json").read_text())
        self.control = Controller(jog, settings(), Path(folder))
        self.started, self.release = Event(), Event()
        for cls in (JogWorker, SetupWorker, RealMazeWorker):
            self.enterContext(patch.object(cls, "run", autospec=True, side_effect=self.fake_run))
        self.addCleanup(self.control.close)
        self.addCleanup(self.release.set)

    def fake_run(self, worker):
        if isinstance(worker, SetupWorker):
            worker.pose, worker.outputs = (500., 0., 150., 0., 180., 0.), (0, 0, 1)
            return
        if isinstance(worker, JogWorker):
            worker.arrived.emit(worker.plan.ready)
        self.started.set()
        if not self.release.wait(3):
            raise TimeoutError("테스트 대역 종료 대기")
        if isinstance(worker, RealMazeWorker):
            worker.reached = worker.motion.poses[-1]

    def command(self, kind, args=None):
        return dict(job=new_key(), owner=self.owner, seq=1, step=0,
                    ticket=self.control.state["ticket"], kind=kind, args=args or {},
                    cancel=False, held=False, confirmed=False)

    def send(self, command, **changes):
        self.control.accept({**command, **changes}, self.now)

    def finish(self, error=False):
        self.release.set()
        self.control.thread.join(3)
        self.assertTrue(self.control.state["done"])
        self.assertEqual(bool(self.control.state.get("error")), error, self.control.state)
        self.started.clear()
        self.release.clear()

    def register(self):
        self.send(self.command("register"))
        self.finish()
        return self.control.state["result"]

    def test_stale_missing_owner_and_replayed_start(self):
        cmd = self.command("register")
        self.control.accept(cmd, self.now - FRESH_S)
        self.control.accept(cmd, self.now + 1.)
        self.control.accept({k: v for k, v in cmd.items() if k != "owner"}, self.now)
        for flags in (dict(ticket=new_key()), dict(owner=""), dict(seq=-1), dict(cancel=True),
                      dict(step=1), dict(held="true"), dict(kind="invalid"), dict(args=None)):
            self.send(cmd, **flags)
        self.assertIsNone(self.control.thread)
        self.send(cmd)
        self.finish()
        self.send(cmd)
        self.send(cmd, job=new_key())
        self.send(cmd, ticket=self.control.state["ticket"])
        self.assertEqual(SetupWorker.run.call_count, 1)
        self.assertEqual(self.control.state["job"], cmd["job"])

    def test_registration_cannot_be_borrowed_or_changed(self):
        registered = self.register()
        self.send(self.command("jog", registered), owner=new_key())
        self.finish(error=True)
        self.assertIsNone(self.control.registration)
        registered = self.register()
        self.send(self.command("jog", dict(registered, outputs=[1, 0, 0])))
        self.finish(error=True)
        JogWorker.run.assert_not_called()

    def test_renew_requires_matching_owner_job_kind_and_new_sequence(self):
        cmd = self.command("jog", self.register())
        self.send(cmd)
        self.assertTrue(self.started.wait(3))
        lease = self.control.lease
        first = lease.deadline
        self.now += 0.1
        self.send(cmd, seq=2, owner=new_key(), cancel=True)
        self.send(cmd, seq=2, job=new_key(), cancel=True)
        self.send(cmd, seq=2, kind="panel", cancel=True)
        self.send(cmd, cancel=True)
        self.assertEqual(lease.deadline, first)
        self.assertFalse(lease.is_set())
        self.send(cmd, seq=2)
        self.assertGreater(lease.deadline, first)
        self.now = lease.deadline
        self.send(cmd, seq=3)
        self.assertTrue(lease.is_set())
        self.finish(error=True)
        self.assertIsNone(self.control.registration)

    def test_missed_press_cannot_reappear_and_invalid_plan_cancels(self):
        cmd = self.command("jog", self.register())
        self.send(cmd)
        self.assertTrue(self.started.wait(3))
        self.send(cmd, seq=3, step=1, held=False)
        self.send(cmd, seq=2, step=1, held=True)
        self.assertTrue(self.control.worker.commands.empty())
        self.assertEqual(self.control.state["ready"], 1)
        move = dict(length=1000, direction="left", speed=10, shaper="zv",
                    taps=[[0., 1.]], ramp=0.1875)
        self.send(cmd, seq=4, step=2, held=True, move=move)
        self.assertTrue(self.control.lease.is_set())
        self.assertTrue(self.control.worker.commands.empty())
        self.finish(error=True)

    def test_release_is_idempotent_and_cancel_latches(self):
        cmd = self.command("jog", self.register())
        self.send(cmd)
        self.assertTrue(self.started.wait(3))
        plan = self.control.plan
        plan.set_speed(10)
        taps = plan.profile("zv", 1000)[1]
        move = dict(length=1000, direction="left", speed=10, shaper="zv",
                    taps=list(map(list, taps)), ramp=plan.ramp_s)
        self.send(cmd, seq=2, step=1, held=True, move=move)
        hold = self.control.worker.commands.get_nowait()
        self.assertEqual(hold.impulses, taps)
        self.send(cmd, seq=2, step=1)
        self.assertIsNone(hold._released)
        self.send(cmd, seq=3, step=1)
        self.assertIsNotNone(hold._released)
        self.send(cmd, seq=4, step=1, held=True, move=move)
        self.assertTrue(self.control.worker.commands.empty())
        self.assertIsNotNone(hold._released)
        self.send(cmd, seq=5, step=1, cancel=True)
        self.send(cmd, seq=6, step=2, held=True, move=move)
        self.assertTrue(self.control.lease.is_set())
        self.assertTrue(self.control.worker.commands.empty())
        self.finish(error=True)

    def test_only_fresh_confirmation_after_prompt_and_route_for_same_owner(self):
        run, entry = prepared(self.control.main_cfg)
        cmd = self.command("maze", request_maze(run.cfg, run, [0.] * 4))
        self.send(cmd)
        self.assertTrue(self.started.wait(3))
        worker = self.control.worker
        self.send(cmd, seq=2, confirmed=True)
        self.assertFalse(worker.confirmed.is_set())
        worker.confirm_grasp.emit()
        challenge = self.control.state["confirmation"]
        self.send(cmd, seq=2, confirmed=True, confirmation=challenge)
        self.send(cmd, seq=3, confirmed=True, confirmation=challenge, owner=new_key())
        self.send(cmd, seq=3, confirmed=True, confirmation=new_key())
        self.send(cmd, seq=4, confirmed=True)
        self.assertFalse(worker.confirmed.is_set())
        self.send(cmd, seq=5, confirmed=True, confirmation=challenge)
        self.assertTrue(worker.confirmed.is_set())
        self.finish()
        self.assertEqual(self.control.maze.run.current, "A1")
        run.arrived(run.pending, entry.poses[-1])
        run.start(15, False, "B2", 10, "zv")
        self.send(self.command("maze", request_maze(run.cfg, run, entry.state)))
        self.finish()
        self.assertEqual(self.control.maze.run.current, "B2")
        run, swing = copy(self.control.maze.run), self.control.maze.swing
        run.start(15, False, "D4", 10, "zv")
        self.send(self.command("maze", request_maze(run.cfg, run, swing)), owner=new_key())
        self.finish(error=True)
        self.assertIsNone(self.control.maze)
        self.assertEqual(RealMazeWorker.run.call_count, 2)
