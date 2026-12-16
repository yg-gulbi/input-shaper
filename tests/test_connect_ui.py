"""QProcess 실행을 차단한 상태에서 드라이버 선택과 화면 전환을 검사한다."""
from importlib.util import find_spec
import json
import os
import unittest
from unittest.mock import patch


@unittest.skipUnless(find_spec("PyQt5"), "Qt 필요")
class ConnectUiTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from run_ui import QApplication
        cls.app = QApplication.instance() or QApplication(["test", "-platform", "offscreen"])

    def test_profiles_only_start_panel_after_successful_probe(self):
        from PyQt5.QtWidgets import QLineEdit
        from run_ui import ConnectWindow, QProcess
        w = ConnectWindow()
        self.addCleanup(w.close)
        for real, index, expected_probe, expected_ui in (
            (False, 0, ["virtual", "--local-driver"], ["--virtual", "--local-driver"]),
            (True, 0, ["real"], ["--execute", "--remote"]),
            (True, 1, ["real", "--local-driver"], ["--execute", "--local-driver"]),
        ):
            (w.real if real else w.virtual).click()
            w.route.setCurrentIndex(index)
            with patch.object(w.probe, "start") as probe, patch.object(w.control, "start") as panel, \
                    patch.object(w.probe, "readAllStandardOutput", return_value=b"test status"), \
                    patch.object(w.probe, "readAllStandardError", return_value=b""):
                self.assertFalse(w.findChildren(QLineEdit))
                w.connect_button.click()
                probe.assert_called_once()
                self.assertEqual(probe.call_args.args[1], ["check_robot.py", "--driver", *expected_probe])
                self.assertFalse(w.real.isEnabled() or w.route.isEnabled())
                panel.assert_not_called()
                w.probed(1, QProcess.NormalExit)
                panel.assert_not_called()
                self.assertTrue(w.connect_button.isEnabled())
                w.connect_button.click()
                w.probed(0, QProcess.NormalExit)
                self.assertEqual(panel.call_args.args[1], ["run_main.py", *expected_ui])
                w.return_to_menu(0, QProcess.NormalExit)
                self.assertTrue(w.isVisible() and w.connect_button.isEnabled())

    @patch.dict(os.environ, ROS_DISCOVERY_SERVER=";192.0.2.1:11811")
    def test_sodvir_both_panels_stay_virtual_without_autostart(self):
        from run_main import CONFIG, MainWindow
        from src.robot.network import configure_virtual
        from src.robot.jog_worker import JogWorker
        from src.simulation.maze_arm import VirtualMazeWorker
        from src.simulation.mode_window import ModeWindow
        cfg = configure_virtual(json.loads(CONFIG.read_text()), sodvir=True)
        with patch.object(JogWorker, "start") as jog, patch.object(VirtualMazeWorker, "start") as auto:
            w = ModeWindow(main=MainWindow(cfg, virtual=True))
            self.addCleanup(w.close)
            self.assertEqual(VirtualMazeWorker(cfg, None, None).namespace, "/dsr01")
            w.main.test_button.click()
            self.assertTrue(w.jog.virtual and not w.jog.execute)
            self.assertEqual(w.jog.plan.cfg["robot_namespace"], "/dsr01")
            self.assertTrue(w.jog.plan.cfg["sodvir"])
            w.jog.auto_button.click()
            self.assertEqual(w.mode, "main")
            self.assertEqual(os.environ["ROS_DOMAIN_ID"], "10")
            self.assertNotIn("ROS_DISCOVERY_SERVER", os.environ)
            jog.assert_not_called()
            auto.assert_not_called()
