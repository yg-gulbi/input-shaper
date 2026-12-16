"""두 화면을 오가며 준비 상태와 세션 종료 순서를 확인한다. ROS 연결은 만들지 않는다."""
from importlib.util import find_spec
import json
import os
import unittest
from unittest.mock import patch


@unittest.skipUnless(find_spec("PyQt5"), "Qt 필요")
class ModeSwitchTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from PyQt5.QtWidgets import QApplication
        cls.app = QApplication.instance() or QApplication(["test", "-platform", "offscreen"])

    def wait_for(self, condition):
        from PyQt5.QtTest import QTest
        for _ in range(200):
            if condition():
                return
            QTest.qWait(10)
        self.fail("화면 전환 또는 워커 응답 시간 초과")

    def test_only_manual_session_invalidates_prepared_position(self):
        from run_main import CONFIG, MainWindow
        from src.simulation.mode_window import ModeWindow
        main = MainWindow(json.loads(CONFIG.read_text()))
        window = ModeWindow(main=main)
        self.addCleanup(window.close)
        window.show()
        jog = window.jog
        main.length.setValue(150)
        main.block.setValue(25)
        main.action.click()
        self.assertFalse(main.test_button.isEnabled())
        window.to_test()
        self.assertEqual(window.mode, "main")
        main.display_frame(main.motion.last)
        main.complete()
        main.select("B2")
        main.test_button.click()
        self.assertEqual(window.mode, "test_mode")
        self.assertIsNone(jog.worker)
        jog.auto_button.click()
        self.assertEqual(window.mode, "main")
        self.assertEqual((main.run.current, main.target, main.length.value()), ("A1", "B2", 150))

        main.test_button.click()
        self.assertFalse(jog.virtual or jog.execute)
        jog.start_button.click()
        try:
            self.assertFalse(jog.auto_button.isEnabled())
            self.wait_for(lambda: jog.state == "holding")
            jog.auto_button.click()
            self.assertEqual(window.mode, "test_mode")
            self.wait_for(lambda: window.mode == "main")
            self.assertFalse(jog.worker.isRunning())
            self.assertIsNone(main.run.current)
            self.assertIsNone(main.target)
            self.assertEqual(main.length.value(), 0)
        finally:
            if jog.worker.isRunning():
                jog.abort()
                jog.worker.wait(2000)

    @patch.dict(os.environ, ROS_DOMAIN_ID="10", ROS_DISCOVERY_SERVER=";127.0.0.1:11811")
    def test_virtual_from_manual_uses_same_isolated_namespace(self):
        from run_jog import JogWindow, JogWorker
        from src.robot.network import configure_virtual
        from src.simulation.mode_window import CONFIG, ModeWindow
        cfg = configure_virtual(json.loads((CONFIG / "straight.json").read_text()))
        with patch.object(JogWorker, "start") as start:
            jog = JogWindow(cfg, None, virtual=True)
            window = ModeWindow(jog=jog)
            self.addCleanup(window.close)
            jog.auto_button.click()
            self.assertEqual(window.mode, "main")
            self.assertTrue(window.main.virtual)
            for settings in (jog.plan.cfg, window.main.cfg):
                self.assertEqual(settings["robot_namespace"], "/shaper_sim")
                self.assertIsNone(settings["remote_ros"])
            self.assertEqual(os.environ["ROS_DOMAIN_ID"], "182")
            self.assertNotIn("ROS_DISCOVERY_SERVER", os.environ)
            window.main.test_button.click()
            self.assertEqual(window.mode, "test_mode")
            self.assertIsNone(window.main.worker)
            start.assert_not_called()
