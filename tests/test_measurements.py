"""실물 입력을 합성값으로 대체한 실측 등록창 검사. 로봇 통신은 사용하지 않는다."""
from copy import deepcopy
from importlib.util import find_spec
import json
from pathlib import Path
import unittest

CONFIG = Path(__file__).resolve().parents[1] / "config/main_real.json"
MEASURED = dict(a1_floor_xyz_mm=[400, 100, 10], board_yaw_deg=90, ball_to_a1_mm=100,
                pickup_tcp_mm_deg=[421, 2, 175, 0, 180, 0], tcp_minus_support_mm=[1, 2, 3],
                approach_mm=30, maze_seed=15, block_height_mm=25, placement_margin_mm=1,
                tcp_min_xyz_mm=[300, -50, 100], tcp_max_xyz_mm=[750, 450, 300])


@unittest.skipUnless(find_spec("PyQt5"), "Qt 필요")
class MeasurementTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from PyQt5.QtWidgets import QApplication
        cls.app = QApplication.instance() or QApplication(["test", "-platform", "offscreen"])

    def dialog(self, **values):
        from src.planning.measurements import MeasurementDialog
        self.cfg = dict(json.loads(CONFIG.read_text()), **values)
        dialog = MeasurementDialog(self.cfg)
        self.addCleanup(dialog.close)
        return dialog

    def test_no_default_or_implicit_application(self):
        from src.planning.measurements import FIELDS
        w = self.dialog()
        self.assertEqual(set(FIELDS), set(MEASURED))
        self.assertEqual(len(FIELDS), 11)
        self.assertIsNone(w.seed.currentData())
        self.assertTrue(all(not item.text() for row in w.inputs.values() for item in row))
        w.next.click()
        self.assertTrue(w.error.text())
        w.seed.setCurrentIndex(1)
        w.next.click()
        self.assertEqual(w.pages.currentIndex(), 0)
        self.assertIn("A1", w.error.text())
        w.reject()
        self.assertEqual(w.values, {})

    def test_ambiguous_number_and_invalid_setup_block_next(self):
        w = self.dialog(**MEASURED)
        for bad in ("", "1,3", "1 2", "1e2", "nan", "inf", "180.1", "9" * 400):
            w.inputs["board_yaw_deg"][0].setText(bad)
            w.next.click()
            self.assertTrue(w.error.text(), bad)
            self.assertEqual(w.pages.currentIndex(), 0)
        self.assertEqual(w.values, {})

    def test_edit_back_review_and_accept_only_measured_fields(self):
        w = self.dialog(**MEASURED)
        original = deepcopy(self.cfg)
        w.seed.setCurrentIndex(w.seed.findData(87))
        w.next.click()
        w.inputs["pickup_tcp_mm_deg"][3].setText("-1.25")
        w.next.click()
        w.back.click()
        self.assertEqual(w.inputs["pickup_tcp_mm_deg"][3].text(), "-1.25")
        w.next.click()
        self.assertIn("-1.25", w.review.text())
        self.assertEqual(w.next.text(), "이번 실행에 적용")
        self.assertEqual(w.values, {})
        w.next.click()
        self.assertEqual(w.result(), w.Accepted)
        expected = dict(MEASURED, maze_seed=87, pickup_tcp_mm_deg=[421, 2, 175, -1.25, 180, 0])
        self.assertEqual(w.values, expected)
        self.assertEqual(self.cfg, original)

    def test_board_frame_rejects_insufficient_margin_and_unreachable_ready(self):
        w = self.dialog(**MEASURED)
        w.next.click()
        w.next.click()
        w.inputs["placement_margin_mm"][0].setText("3")
        w.next.click()
        self.assertIn("5 mm", w.error.text())
        w.inputs["placement_margin_mm"][0].setText("1")
        w.inputs["tcp_max_xyz_mm"][2].setText("200")
        w.next.click()
        self.assertIn("범위", w.error.text())
        self.assertEqual(w.result(), w.Rejected)
        self.assertEqual(w.values, {})
