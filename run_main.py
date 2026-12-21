"""main · 고정점에서 입구까지 ZVDD로 이송한 뒤 선택 지점까지 A*로 주행한다."""
import argparse
from copy import copy
from datetime import datetime
import json
import logging
import os
from pathlib import Path
import signal
import sys

from PyQt5.QtCore import Qt, QElapsedTimer, QTimer, pyqtSignal
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (QApplication, QButtonGroup, QComboBox, QWidget, QDoubleSpinBox, QHBoxLayout, QMessageBox,
                             QDialog, QProgressBar, QShortcut, QVBoxLayout)

from run_jog import STYLE, button, label, mode_tabs, number_control, panel
from src.input_shaper.shapers import ORDERS, impulses, period_s, shaper_name
from src.planning import maze
from src.planning.lift_view import LiftView
from src.planning.maze_view import MazeView
from src.planning.measurements import FIELDS, ROWS, STEPS, MeasurementDialog
from src.planning.steps import StepBar
from src.simulation.maze_motion import MazeMotion
from src.trajectory.maze_run import MazeRun, RUN_Z, BOTTOM_MM
from src.trajectory.real_maze import BoardFrame
from src.trajectory.straight import DT

ROOT = Path(__file__).resolve().parent
CONFIG = ROOT / "config/main.json"

EXTRA = """
QComboBox { padding:6px 12px; border:1px solid #cddaea; border-radius:8px; background:white; font-weight:600; }
QComboBox:disabled, QDoubleSpinBox:disabled { background:#f3f6fb; color:#8595a9; }
QProgressBar { border:none; background:#e4ebf6; border-radius:4px; max-height:8px; }
QProgressBar::chunk { background:#2869e9; border-radius:4px; }
QLabel#metric { font-size:15px; font-weight:600; color:#233e60; }
QPushButton#cancel { color:#bd303a; background:white; border:1px solid #f3c2c6; }
QPushButton#cancel:disabled { color:#a2adc0; border-color:#e4eaf2; }
"""


def row(parent, *widgets):
    line = QHBoxLayout()
    parent.addLayout(line)
    for widget in widgets:
        if widget is None:
            line.addStretch()
        else:
            line.addWidget(widget)
    return line


def mm(value):
    return "< 0.001 mm" if 0 < value < .001 else f"{value:.3f} mm"


class MainWindow(QWidget):
    route_requested = pyqtSignal(str)   # "goal" | "home" · 실물 미로 주행은 수동 모드 세션에서 실행
    def __init__(self, cfg, rate=4, parent=None, *, virtual=False, execute=False, folder=None):
        super().__init__(parent)
        if virtual and execute:
            raise ValueError("실기와 가상 팔을 함께 사용할 수 없습니다.")
        if not execute and "fixed_ball_xyz_mm" not in cfg:
            raise ValueError("시뮬레이션에는 main.json 설정이 필요합니다.")
        self.execute = execute
        self.cfg, self.rate = cfg, 1 if virtual or execute else rate
        self.virtual, self.folder = virtual, folder
        self.frame = None
        self.setup_error = ""
        if execute:
            try:
                self.frame = BoardFrame(cfg)
            except ValueError as exc:
                self.setup_error = str(exc)
                logging.warning("실기 main 잠금 · %s", exc)
        self.worker = None
        self.closing = False
        self.setWindowTitle("Input Shaper · main · 미로 이송" + (" · 실기" if execute else ""))
        self.setObjectName("window")
        self.setStyleSheet(STYLE + EXTRA)
        self.resize(1080, 752)
        self.clock = QElapsedTimer()
        self.timer = QTimer(self, interval=20)
        self.timer.timeout.connect(self.tick)
        root = QVBoxLayout(self)
        root.setContentsMargins(16, 9, 16, 10)
        root.setSpacing(8)
        self.reset = button("처음으로", self.reset_run, "reset")
        header = row(root)
        self.test_button = mode_tabs(header, True)
        self.test_button.setToolTip("정지 상태에서 수동 조작 화면으로 전환합니다.")
        header.addStretch()
        if execute:
            location = "이 PC" if os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST" else "원격"
            if cfg.get("_controller"):
                location = "드라이버 PC"
            header.addWidget(label(f"●  실기 자동　·　{location}　·　/dsr01　·　도메인 10", "live"))
        elif virtual:
            domain = 10 if cfg.get("sodvir") else 182
            header.addWidget(label(f"가상 M0609　·　{cfg['robot_namespace']}　·　도메인 {domain}　·　모의 파지"))
        else:
            header.addWidget(label(f"로봇 미연결　·　모델 시뮬레이션 {rate}배속"))
        header.addWidget(self.reset)
        names = (("실측값 등록", "준비점·줄 길이", "파지 확인") if execute else
                 ("줄 길이·블록 높이", "모의 파지"))
        self.steps = StepBar(*names, "A1 입구 배치", "목표·속도 설정", "주행·도착")
        root.addWidget(self.steps)
        body = QHBoxLayout()
        body.setSpacing(14)
        root.addLayout(body, 1)
        left = panel(body, QVBoxLayout, 11)
        left.setSpacing(7)
        self.title = label("", "heading")
        self.location = label("", "preview")
        row(left, self.title, None, self.location)
        self.board = MazeView()
        self.board.picked.connect(self.select)
        left.addWidget(self.board, 1)
        legend = label('<span style="color:#008465">S 입구</span>&nbsp;&nbsp;&nbsp;'
                       '<span style="color:#ce3548">G 골인</span>&nbsp;&nbsp;&nbsp;'
                       '<span style="color:#1957c7">● 지지점</span>&nbsp;&nbsp;&nbsp;'
                       '<span style="color:#9639b5">○ 공 예측</span>&nbsp;&nbsp;&nbsp;'
                       '<span style="color:#d65b0d">━ A* 경로</span>')
        legend.setAlignment(Qt.AlignCenter)
        left.addWidget(legend)
        self.legend = legend
        self.route_buttons = []
        if execute and not cfg.get("_controller"):
            real = QHBoxLayout()
            real.addWidget(label("실물 미로 (사진 지도)", "heading"))
            real.addStretch()
            for which, text in (("goal", "목표 구멍으로"), ("home", "출발지로 복귀")):
                b = button(text, lambda _=False, w=which: self.route_requested.emit(w), "reset")
                b.setToolTip("수동 모드 세션을 열고 현재 위치에서 벽을 피하는 경로로 주행합니다. 현재 높이·자세 유지.")
                self.route_buttons.append(b)
                real.addWidget(b)
            left.addLayout(real)
        if execute:
            self.guide = label("", "report")
            self.guide.setWordWrap(True)
            left.addWidget(self.guide, 1)
            self.measure = button("실측값 등록", self.edit_measurements, "reset")
            left.addWidget(self.measure)
        self.coords = label("", "metric")
        self.route_text = label("")
        self.route_text.setWordWrap(True)
        self.route_text.setMinimumHeight(36)
        left.addWidget(self.coords)
        left.addWidget(self.route_text)

        side = QVBoxLayout()
        side.setSpacing(8)
        body.addLayout(side, 10)
        prep = panel(side, QVBoxLayout)
        prep.setContentsMargins(18, 10, 18, 10)
        prep.setSpacing(4)
        self.stage = label("", "timing")
        row(prep, label("파지와 입구 배치", "heading"), None, self.stage)
        fields = row(prep)
        self.length, self.block = QDoubleSpinBox(), QDoubleSpinBox()
        for field, title in ((self.length, "줄 길이 (파지 전 필수)"), (self.block, "블록 한 단 높이")):
            col = QVBoxLayout()
            col.setSpacing(3)
            fields.addLayout(col, 1)
            col.addWidget(label(title))
            field.setAccessibleName(title)
            field.setDecimals(1)
            field.setButtonSymbols(QDoubleSpinBox.NoButtons)
            field.setRange(0., 9999.)
            field.setSpecialValueText("직접 입력")
            field.setSuffix(" mm")
            field.setAlignment(Qt.AlignCenter)
            col.addWidget(field)
        self.block.setMaximum(999.)
        if execute:
            self.block.setDecimals(3)
        self.block.setValue((self.frame.block if self.frame else 0.) if execute else (cfg.get("block_height_mm") or 0.))
        self.lift = LiftView()
        self.lift.setFixedHeight(132)
        prep.addWidget(self.lift)
        self.setup_text = label("")
        prep.addWidget(self.setup_text)
        self.result = label("", "metric")
        self.result.setWordWrap(True)

        box = panel(side, QVBoxLayout, 1)
        box.setContentsMargins(18, 10, 18, 10)
        box.setSpacing(6)
        self.lock = label("", "timing")
        row(box, label("미로 주행", "heading"), None, self.lock)
        self.grid, self.seed = QComboBox(), QComboBox()
        self.grid.addItems(["기본　4 × 4", "고난도　5 × 5"])
        if self.frame:
            self.grid.setCurrentIndex(int(self.frame.hard))
        self.grid.setAccessibleName("난이도")
        self.seed.setAccessibleName("미로 번호")
        maps = row(box, self.grid, self.seed)
        maps.setStretch(0, 1)
        maps.setStretch(1, 1)
        self.grid.currentIndexChanged.connect(self.grid_changed)
        self.seed.currentIndexChanged.connect(self.map_changed)
        numbers = row(box)
        limit = min(40., cfg["horizontal_speed_mm_s"])
        self.speed, speed_buttons = number_control(numbers, "최대 속도", limit, limit, "mm/s")
        self.speed.setMinimum(1.)
        self.filters = QButtonGroup(self)
        options = row(box)
        for name in ORDERS:
            b = button("미적용" if name == "none" else name.upper(), None)
            b.setCheckable(True)
            b.setProperty("shaper", name)
            self.filters.addButton(b)
            options.addWidget(b, 1)
        self.timing = label("", "timing")
        box.addWidget(self.timing)
        box.addWidget(self.result)
        self.filters.buttonClicked.connect(self.update_filter)
        self.length.valueChanged.connect(self.setup_changed)
        self.block.valueChanged.connect(self.setup_changed)
        box.addStretch()
        self.target_label = label("", "metric")
        self.goal = button("골인 선택", self.select_goal, "reset")
        row(box, self.target_label, None, self.goal)
        self.settings = (self.speed, *speed_buttons, *self.filters.buttons(), self.goal)
        footer = panel(root, QHBoxLayout)
        footer.setContentsMargins(18, 10, 18, 10)
        info = QVBoxLayout()
        info.setSpacing(4)
        footer.addLayout(info, 1)
        self.message = label("", "status")
        self.hint = label("")
        self.hint.setWordWrap(True)
        self.progress = QProgressBar()
        self.progress.setTextVisible(False)
        info.addWidget(self.message)
        info.addWidget(self.hint)
        info.addWidget(self.progress)
        self.stop = button("■  중단", self.abort, "cancel")
        self.action = button("입구 배치", self.begin, "primary")
        self.stop.setFixedSize(98, 51)
        self.action.setFixedSize(174, 51)
        footer.addWidget(self.stop)
        self.confirm = button("파지 확인 · 계속", self.accept_grasp, "primary")
        self.confirm.setFixedSize(174, 51)
        self.confirm.hide()
        footer.addWidget(self.confirm)
        footer.addWidget(self.action)
        QShortcut(Qt.Key_Escape, self, activated=self.abort)
        self.reset_run()

    def edit_measurements(self):
        if not self.execute or not self.measure.isEnabled() or self.closing:
            return
        dialog = MeasurementDialog(self.cfg, self)
        if dialog.exec_() != QDialog.Accepted:
            return
        cfg = {**self.cfg, **dialog.values}
        self.frame = BoardFrame(cfg)
        self.cfg = cfg
        self.setup_error = ""
        self.block.blockSignals(True)
        self.block.setValue(self.frame.block)
        self.block.blockSignals(False)
        self.grid.blockSignals(True)
        self.grid.setCurrentIndex(int(self.frame.hard))
        self.grid.blockSignals(False)
        self.seed.clear()
        logging.info("main real session measurements=%s", dialog.values)
        self.reset_run()

    def reset_run(self):
        if self.timer.isActive() or self.worker is not None:
            return
        self.run = MazeRun(self.cfg, frame=self.frame)
        self.swing = [0.]*4
        self.motion = None
        self.phase = "파지 대기"
        self.gripped = False
        self.support, self.ball = self.run.pose, self.run.ball
        self.target = None
        self.path = []
        self.progress.setRange(0, 1)
        self.progress.setValue(0)
        self.stage.setText("ZVDD 고정")
        self.lift.hide()
        self.result.hide()
        self.setup_text.setText("손잡이 하단에서 공 중심까지의 길이를 입력하세요.")
        self.message.setText("줄 길이를 먼저 입력하세요.")
        self.hint.setText(self.preparation_hint())
        self.route_text.setText("A1 앞 통로로 진입합니다. 입구 이송과 미로 주행 중에는 높이를 유지합니다.")
        self.length.setValue(0.)
        self.speed.setValue(min(10., self.run.limit) if self.execute else self.run.limit)
        for b in self.filters.buttons():
            b.setChecked(b.property("shaper") == shaper_name(self.cfg["shaper"]))
        self.update_filter()
        if not self.seed.count():
            self.grid_changed()
        if self.execute:
            self.legend.setVisible(bool(self.frame))
            self.board.setVisible(bool(self.frame))
            self.guide.setVisible(bool(self.setup_error))
            self.measure.setText("실측값 확인·수정" if self.frame else "실측값 등록   →")
        if self.setup_error:
            count = sum(self.cfg.get(k) is not None for k in FIELDS)
            self.location.setText(f"실측 입력   {count} / {len(FIELDS)}")
            sections = []
            for name, rows in zip(STEPS, ROWS):
                n = sum(self.cfg.get(key) is not None for key, _, _ in rows)
                fields = ", ".join(title.split(" · ")[0] for _, title, _ in rows)
                sections.append(f"<p><b>{name}　{n} / {len(rows)}</b><br>{fields}</p>")
            real = ("<h3>실물 미로 자동 주행은 등록 없이 바로 쓸 수 있습니다.</h3>"
                    "<p>바로 위 <b>목표 구멍으로</b> · <b>출발지로 복귀</b> 버튼을 누르면 수동 모드에서 "
                    "현재 위치부터 벽을 피해 주행합니다. 지도: maze/real/map_20261218.json</p>"
                    if self.route_buttons else "")
            self.guide.setText(real + "<hr><p style='color:#576f8e'><b>[가상 미로 A1~D4 전용]</b> "
                               "생성 미로로 파지·입구 배치부터 하려면 아래 항목을 등록하세요.</p>"
                               + "".join(sections))
            self.message.setText("실물 미로: 왼쪽 위 ‘목표 구멍으로’ / ‘출발지로 복귀’ · 가상 미로: ‘실측값 등록’")
            self.hint.setText(self.setup_error if count else "미로와 공 → 손잡이 파지점 → 작업 범위 순으로 입력하세요.")
            self.setup_text.setText("실기 좌표와 실물 미로를 먼저 등록하세요.")
            self.route_text.setText("화면에서 등록한 값은 이 창에서만 유지됩니다. 등록만으로는 로봇이 움직이지 않습니다.")
            self.title.setText("실기 자동 주행 준비")
            self.grid.setCurrentIndex(-1)
            self.seed.setCurrentIndex(-1)
        elif self.frame:
            self.message.setText("준비점과 줄 길이를 확인한 뒤 ‘파지 · 입구 배치’를 누르세요.")
            xyz = "   ".join(f"{v:.2f}" for v in self.frame.ready[:3])
            abc = "   ".join(f"{v:.2f}" for v in self.frame.ready[3:])
            self.route_text.setText(f"준비점 BASE XYZ (mm)   {xyz}\n자세 ABC (°)   {abc}")
        self.controls()
        self.length.setFocus()
        self.length.selectAll()
        logging.info("main reset pose=%s ball=%s", self.support, self.ball)

    @property
    def ready(self):
        return self.run.current is not None and self.run.pending is None and not self.run.interrupted

    def grid_changed(self):
        if self.grid.currentIndex() < 0:
            return
        self.seed.blockSignals(True)
        self.seed.clear()
        seeds = maze.HARD_SEEDS if self.grid.currentIndex() else maze.SEEDS
        for seed in seeds:
            self.seed.addItem(f"미로 {seed:02d}", seed)
        self.seed.setCurrentIndex(seeds.index(self.frame.seed) if self.frame else len(seeds)-1)
        self.seed.blockSignals(False)
        self.map_changed()

    def map_changed(self):
        if self.seed.currentIndex() < 0:
            return
        self.board.set_map(self.seed.currentData(), bool(self.grid.currentIndex()))
        self.title.setText(f"진자 {self.seed.currentText()}　·　입구 A1　/　골인 {self.board.goal}")
        if self.ready:
            self.select_goal()

    def select_goal(self):
        self.select(self.board.goal)

    def select(self, name):
        if not self.ready or name not in self.board.nodes:
            return
        self.target = name
        self.path = []
        self.progress.setValue(0)
        self.result.setText("A* 경로 계산 대기　·　코너마다 정지")
        self.route_text.setText("시작을 누르면 현재 칸에서 선택한 지점까지 A* 경로를 계산합니다.")
        self.message.setText(f"현재 {self.run.current}　→　목표 {name}")
        self.hint.setText("이미 도착한 칸입니다. 다른 칸을 선택하세요." if name == self.run.current else
                          "지도에서 목표 칸을 고르거나 골인을 유지하세요. 속도·셰이퍼 확인 후 ‘주행 시작’을 누르세요.")
        self.controls()
        logging.info("selected seed=%s target=%s planning deferred", self.seed.currentData(), name)

    def preparation_hint(self):
        if self.execute:
            return "빈 그리퍼 열림 · Tool Weight · GripperDA_v1 필요. 툴·TCP는 상단 수동 모드의 집기·열기에서 함께 맞춥니다."
        return "파지 후 XY를 정렬하고 밑면을 5 mm만 띄웁니다. A1 도착 전에는 주행이 잠깁니다."

    def setup_changed(self):
        if self.run.pending is not None or self.run.current is not None:
            return
        self.update_filter()
        if not self.run.interrupted:
            self.hint.setText(self.preparation_hint())
            self.message.setText("설정을 확인한 뒤 ‘파지 · 입구 배치’를 누르세요." if self.length.value()
                                 else "줄 길이를 먼저 입력하세요.")
            if self.block.value() <= BOTTOM_MM:
                self.message.setText("블록 높이는 공 밑면 간격 5 mm보다 커야 합니다.")
            self.setup_text.setText("파지 후 길이 고정　·　공 밑면 5 mm　·　A1까지 ZVDD" if self.length.value()
                                    else "손잡이 하단에서 공 중심까지의 길이를 입력하세요.")
        self.controls()

    def update_filter(self):
        selected = self.filters.checkedButton()
        if not selected:
            return
        name = selected.property("shaper")
        length, damping = self.length.value(), self.cfg["damping_ratio"]
        if length <= 0:
            self.timing.setText("줄 길이를 입력하면 진동 주기를 계산합니다.")
            return
        t = period_s(length, damping)
        delay = impulses(name, length, damping)[-1][0]
        self.timing.setText(f"주기 {t:.3f} s　·　구간당 필터 지연 {delay:.3f} s")

    def controls(self):
        busy = self.run.pending is not None or self.worker is not None
        if self.execute:
            self.measure.setEnabled(not busy and not self.run.current and not self.run.interrupted)
        self.test_button.setEnabled(not busy and not self.closing)
        for b in self.route_buttons:
            b.setEnabled(not busy and not self.closing)
        for field in (self.length, self.block):
            field.setEnabled(not busy and not self.run.current and not self.run.interrupted
                             and not self.setup_error and (not self.execute or field is self.length))
        for w in self.settings:
            w.setEnabled(self.ready)
        for w in (self.grid, self.seed):
            w.setEnabled(not self.execute and self.ready and self.run.current == "A1")
        self.lock.setText("중단됨" if self.run.interrupted else "설정 가능" if self.ready else
                          "이동 중" if busy and self.run.current else "입구 도착 후 활성화")
        self.reset.setEnabled(not busy and (self.ready or self.run.interrupted))
        self.stop.setEnabled(busy)
        self.target_label.setText(f"목표　{self.target or '—'}")
        self.goal.setText(f"골인 {self.board.goal} 선택")
        self.action.setEnabled(not self.setup_error and not busy and not self.run.interrupted and (
            (not self.ready and self.length.value() > 0 and self.block.value() > BOTTOM_MM) or
            (self.ready and self.target is not None and self.target != self.run.current)))
        self.action.setText("중단됨" if self.run.interrupted else "이동 중" if busy else
                            "주행 시작" if self.run.current else "파지 · 입구 배치")
        last = len(self.steps.names)
        if self.setup_error:
            self.steps.show_step(1, action=self.measure)
        elif self.run.interrupted:
            self.steps.show_step(self.steps.current, blocked=True, action=self.reset)
        elif busy:
            self.steps.show_step(last if self.run.current else last-2 if self.gripped else last-3)
        elif self.ready:
            arrived = self.target == self.run.current and bool(self.path)
            self.steps.show_step(last if arrived else last-1, complete=arrived)
        else:
            self.steps.show_step(last-4)
        self.draw()

    def draw(self):
        if self.setup_error:
            self.coords.setText("기본 설정 파일　config/main_real.json")
            self.goal.setText("골인 선택")
            return
        self.board.set_state(current=self.run.current, target=self.target, route=self.path,
                             tcp=self.support, ball=self.ball, selectable=self.ready)
        self.location.setText(self.phase if not self.ready else f"현재　{self.run.current}")
        xyz = self.frame.base(self.ball) if self.frame else self.ball
        self.coords.setText("공 중심 예측  ·  BASE mm　　 " + "　　 ".join(
            f"{axis}  {value:.1f}" for axis, value in zip("XYZ", xyz)))
        if not self.lift.isHidden() and self.motion:
            self.lift.set_state(fixed=self.run.ball, entrance=maze.base_xy(maze.NODES["A1"]),
                                 support=self.support if self.gripped else self.motion.trip.parts[0].end,
                                 ball=self.ball, phase=self.phase, high=RUN_Z, run_z=RUN_Z,
                                 block_height=self.run.block_height, gripped=self.gripped, length=self.run.length)

    def approve_trip(self, motion):
        self.frame.check_path(motion)
        trip = motion.trip
        def xyz(p):
            return "  ".join(f"{v:.2f}" for v in self.frame.tcp(p)[:3])

        job = (" → ".join(trip.route["path"]) + "\n손잡이 파지 유지와 공의 정지를 확인하세요."
               if trip.route else "파지점으로 하강해 DO1으로 닫습니다. 파지를 확인한 뒤 A1으로 이동합니다.\n"
               "빈 그리퍼 열림, DO1 닫힘·DO3 열림 배선과 준비점을 확인하세요.")
        answer = QMessageBox.question(
            self, "실기 /dsr01 · 이동 확인",
            f"미로 {self.frame.seed}　·　줄 {trip.length_mm:g} mm　·　{trip.shaper.upper()}　·　"
            f"최대 {max(getattr(p, 'speed', 0) for p in trip.parts):g} mm/s\n"
            f"시작 TCP　{xyz(motion.poses[0])}\n도착 TCP　{xyz(motion.poses[-1])}\n{job}\n"
            "실물 배치, 열린 입구, 컵 없는 경로, 로봇 동작 범위와 정지 수단을 확인했습니까?",
            QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
        logging.info("real trip requested=%s approved=%s", trip, answer == QMessageBox.Yes)
        return answer == QMessageBox.Yes and not self.closing

    def request_grasp(self):
        if not self.worker or self.worker is not self.sender() or self.worker.cancelled.is_set() or self.closing:
            return
        self.phase = "파지 확인 대기"
        self.draw()
        self.message.setText("파지 확인 대기　·　상승 전 정지")
        self.hint.setText("실제로 손잡이를 잡았으면 ‘파지 확인 · 계속’을 누르세요. 실패했거나 불확실하면 중단하세요.")
        self.action.hide()
        self.confirm.show()

    def accept_grasp(self):
        if self.confirm.isHidden() or not self.worker or self.worker.cancelled.is_set() or self.closing:
            return
        self.confirm.hide()
        self.action.show()
        self.worker.confirmed.set()
        self.message.setText("파지점과 그리퍼 출력 재확인 중")
        self.hint.setText("중단을 누르면 남은 경로를 취소합니다.")

    def begin(self):
        if (self.setup_error or self.closing or self.run.interrupted
                or self.run.pending is not None or self.worker is not None):
            return
        try:
            plan = copy(self.run)
            for field in ((self.speed,) if self.ready else (self.length, self.block)):
                if not field.hasAcceptableInput():
                    field.setFocus()
                    raise ValueError(f"{field.accessibleName()} 입력 범위를 확인하세요.")
                field.interpretText()
            if self.ready:
                trip = plan.start(self.seed.currentData(), bool(self.grid.currentIndex()),
                                  self.target, self.speed.value(), self.filters.checkedButton().property("shaper"))
            else:
                trip = plan.prepare(self.length.value(), self.frame.block if self.frame else self.block.value())
            motion = MazeMotion(plan, self.swing)
            if self.virtual:
                from src.simulation.maze_arm import check_virtual_reach
                check_virtual_reach(self.cfg, motion)
            if self.execute and not self.approve_trip(motion):
                return
            self.run, self.motion = plan, motion
            if trip.route:
                self.path = trip.route["path"]
                self.route_text.setText(" → ".join(self.path))
                self.result.setText(f"A*　{trip.route['length_mm']:g} mm　·　코너 정지 {len(self.path)-2}회"
                                    f"　·　주행 {trip.duration:.2f} s")
            else:
                self.support = trip.parts[0].start
                self.lift.show()
                self.setup_text.setText(("실기 파지" if self.execute else "가상 파지") +
                                        "　·　XY 정렬　·　5 mm 상승　·　A1 진입")
            logging.info("begin seed=%s block_height_mm=%g bottom_mm=%g trip=%s",
                         self.seed.currentData(), self.run.block_height, BOTTOM_MM, trip)
            self.controls()
            self.phase = ""
            self.progress.setRange(0, self.motion.last)
            self.hint.setText("입구 배치가 끝나면 A1에서 대기합니다." if trip.route is None else
                              "코너마다 정지합니다. 이동을 중단하면 입구 배치부터 다시 시작합니다.")
            if self.virtual or self.execute:
                if self.execute:
                    self.message.setText("실기 연결 · TCP와 그리퍼 상태 확인 중")
                    if self.cfg.get("_controller"):
                        from src.robot.remote_client import RemoteWorker
                        from src.robot.remote_maze import request_maze
                        self.worker = RemoteWorker("maze", request_maze(self.cfg, plan, self.swing))
                    else:
                        from src.robot.real_maze import RealMazeWorker
                        self.worker = RealMazeWorker(self.cfg, self.motion, self.folder, self.frame)
                    self.worker.confirm_grasp.connect(self.request_grasp)
                else:
                    from src.simulation.maze_arm import VirtualMazeWorker
                    self.message.setText("가상 팔 연결 및 위치 확인 중")
                    self.worker = VirtualMazeWorker(self.cfg, self.motion, self.folder)
                self.worker.status.connect(self.message.setText)
                self.worker.progress.connect(self.display_frame)
                self.worker.finished.connect(self.arm_end)
                self.worker.start()
            else:
                self.clock.start()
                self.timer.start()
                self.tick()
        except Exception as exc:
            logging.exception("main start failed")
            self.abort()
            if not self.run.interrupted:
                self.steps.show_step(self.steps.current, blocked=True)
                self.message.setText("출발 전 확인 필요   ·   이동 명령을 보내지 않았습니다.")
            self.hint.setText(str(exc))

    def arm_end(self):
        self.confirm.hide()
        self.action.show()
        worker, self.worker = self.worker, None
        if worker.error or worker.cancelled.is_set() or worker.reached != self.motion.poses[-1]:
            self.abort()
            self.hint.setText((worker.error or "이동 중단") +
                              (" · 정지와 파지 상태를 직접 확인하세요." if self.execute else " · 처음부터 다시 진행하세요."))
        else:
            self.display_frame(self.motion.last)
            self.complete()
        if self.closing:
            self.window().close()

    def tick(self):
        if not self.timer.isActive():
            return
        i = min(self.motion.last, int(self.clock.elapsed()*self.rate/(DT*1000)))
        self.display_frame(i)
        if i == self.motion.last:
            self.complete()

    def display_frame(self, i):
        if self.run.pending is None or (self.worker and self.worker.cancelled.is_set()):
            return
        phase, self.support, self.ball = self.motion.frame(i)
        if not self.gripped and i >= self.motion.grip_tick:
            self.gripped = True
            self.steps.show_step(len(self.steps.names)-2)
            logging.info("gripper confirmed execute=%s", self.execute)
            self.stage.setText("파지 확인　·　ZVDD" if self.execute else "모의 파지 완료　·　ZVDD")
        if phase != self.phase:
            self.phase = phase
            logging.info("phase=%s t=%.2f support=%s ball=%s", phase, i*DT, self.support, self.ball)
        self.progress.setValue(i)
        trip = self.motion.trip
        name = trip.shaper.upper() if trip.shaper != "none" else "미적용"
        self.message.setText(f"{phase}　·　{name}　　{i*DT:.1f} / {self.motion.last*DT:.1f} s")
        self.draw()

    def complete(self):
        self.timer.stop()
        m = self.motion
        if self.run.pending is not m.trip or self.progress.value() != m.last:
            self.abort()
            return
        self.run.arrived(m.trip, self.support)
        self.swing = m.state
        logging.info("arrived=%s pose=%s prediction_peak_mm=%.12g residual_2T_mm=%.12g",
                     self.run.current, self.support, m.peak, m.residual)
        if m.trip.route is None:
            self.lift.hide()
            self.stage.setText("A1 배치 완료　·　밑면 5 mm　·　ZVDD")
            self.setup_text.setText(f"입구 이송 예상 최대 편차 {mm(m.peak)}　·　잔류 {mm(m.residual)}")
            self.result.show()
            self.select_goal()
        else:
            self.result.setText(f"계획 시간 {m.trip.duration:.2f} s　·　예상 최대 편차 {mm(m.peak)}\n"
                                f"도착 후 두 주기 예상 잔류진동 {mm(m.residual)}")
            self.message.setText(f"{self.run.current} 도착　·　높이 유지")
            self.hint.setText("다음 목표를 선택하세요. 새 경로는 방금 도착한 칸에서 시작합니다.")
            self.controls()

    def abort(self):
        if self.run.pending is None:
            return
        if self.worker:
            self.worker.cancelled.set()
            self.confirm.hide()
            self.action.show()
            self.stop.setEnabled(False)
            self.message.setText("실기 중단 요청 중" if self.execute else "가상 팔 정지 요청 중")
            return
        self.timer.stop()
        self.run.abort()
        logging.warning("aborted phase=%s support=%s ball=%s", self.phase, self.support, self.ball)
        self.phase = "중단"
        if self.execute:
            self.lift.hide()
            self.stage.setText("파지 상태 확인 필요")
        self.message.setText("이동 중단　·　정지 상태를 확인하고 ‘처음으로’를 누르세요.")
        self.hint.setText("처음으로 돌아가 입구 배치부터 다시 진행하세요.")
        self.controls()

    def closeEvent(self, event):
        self.abort()
        if self.worker:
            self.closing = True
            event.ignore()
            return
        logging.info("main panel closed")
        event.accept()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, help="기본 main.json, 실기 main_real.json")
    parser.add_argument("--remote", action="store_true", help="C-1 원격 ROS 2 설정 사용 (--execute와 함께)")
    parser.add_argument("--local-driver", action="store_true", help="이 PC의 sodvir 또는 sodreal에 연결")
    parser.add_argument("--execute", action="store_true", help="실기 자동 주행 패널 (--remote 또는 --local-driver와 함께)")
    parser.add_argument("--rate", type=int, choices=(1, 4, 10), help="오프라인 재생 배속 (기본 4)")
    parser.add_argument("--virtual", action="store_true", help="로컬 가상 M0609와 연결 (모의 파지)")
    args = parser.parse_args()
    if args.execute:
        if args.virtual or args.remote == args.local_driver:
            parser.error("실기는 --execute와 --remote 또는 --local-driver 중 하나를 선택하세요.")
    elif args.remote or (args.local_driver and not args.virtual):
        parser.error("원격 실기에는 --execute, 로컬 가상 팔에는 --virtual이 필요합니다.")
    if (args.virtual or args.execute) and args.rate not in (None, 1):
        parser.error("ROS 2 제어는 1배속만 지원합니다.")
    args.rate = args.rate or (1 if args.virtual or args.execute else 4)
    args.config = args.config or (CONFIG.with_name("main_real.json") if args.execute else CONFIG)
    if args.virtual or args.execute:
        from importlib.util import find_spec
        setup = ROOT.parent / "ws_dsr/install/setup.bash"
        if (setup.exists() and not os.getenv("MAIN_ROS_SETUP")
                and any(find_spec(pkg) is None for pkg in ("rclpy", "dsr_msgs2"))):
            os.environ["MAIN_ROS_SETUP"] = "1"
            os.execv("/bin/bash", ["bash", "-c", 'source "$1" && shift && exec "$@"',
                                    "run_main", str(setup), sys.executable, *sys.argv])
    kind = "robot" if args.execute else "simulation"
    folder = ROOT / "experiments" / kind / datetime.now().strftime("%Y%m%d_%H%M%S_%f_main")
    folder.mkdir(parents=True)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s",
                        handlers=[logging.FileHandler(folder / "events.log"), logging.StreamHandler()])
    logging.info("START main virtual=%s execute=%s rate=%s config=%s folder=%s",
                 args.virtual, args.execute, args.rate, args.config, folder)
    try:
        cfg = json.loads(args.config.read_text(encoding="utf-8"))
        if args.virtual:
            from src.robot.network import configure_virtual
            cfg = configure_virtual(cfg, sodvir=args.local_driver)
        elif args.execute:
            from src.robot.network import configure_local, configure_remote, main_controller
            cfg = main_controller(cfg, json.loads(CONFIG.with_name("straight.json").read_text(encoding="utf-8")))
            if args.local_driver:
                configure_local()
            else:
                configure_remote(cfg)
                from src.robot.remote_client import enable_remote
                enable_remote(cfg)
        logging.info("settings=%s", cfg)
        app = QApplication(sys.argv[:1])
        app.setFont(QFont("Noto Sans CJK KR"))
        from src.simulation.mode_window import ModeWindow
        panel_main = MainWindow(cfg, args.rate, virtual=args.virtual, execute=args.execute, folder=folder)
        window = ModeWindow(main=panel_main)
        signal.signal(signal.SIGINT, lambda *_: window.close())
        timer = QTimer()
        timer.timeout.connect(lambda: None)
        timer.start(150)
        window.show()
        QTimer.singleShot(500, lambda: logging.info(
            "panel platform=%s exposed=%s length_mm=%s action_enabled=%s",
            app.platformName(), window.windowHandle().isExposed(), panel_main.length.value(),
            panel_main.action.isEnabled()))
        return app.exec_()
    except Exception:
        logging.exception("main failed")
        return 1
    finally:
        logging.info("END main")


if __name__ == "__main__":
    sys.exit(main())
