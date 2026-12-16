"""M0609 test_mode 수평 이동 패널. 그리퍼를 조작하지 않는다."""

import argparse
from datetime import datetime
from importlib.util import find_spec
import json
import logging
import os
from pathlib import Path
import signal
import sys

from PyQt5.QtCore import QEvent, QProcess, Qt, QTimer
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import (
    QApplication, QButtonGroup, QCheckBox, QDoubleSpinBox, QFrame, QGridLayout, QHBoxLayout,
    QLabel, QMessageBox, QPushButton, QShortcut, QVBoxLayout, QWidget,
)

from src.input_shaper.shapers import ORDERS, shaper_name
from src.planning.steps import StepBar
from src.robot.jog_worker import JogWorker, SetupWorker
from src.robot.remote_client import RemoteWorker
from src.trajectory.jog import DIRECTIONS, JogPlan
from src.trajectory.jog_plot import JogPlot


ROOT = Path(__file__).resolve().parent
STYLE = """
QWidget { color:#182d48; font-size:14px; }
QWidget#window { background:#eef3f9; }
QFrame#panel { background:white; border:1px solid #dbe4ef; border-radius:16px; }
QLabel#title { font-size:25px; font-weight:700; }
QLabel#heading { font-size:17px; font-weight:700; }
QLabel#note { color:#576f8e; font-size:13px; }
QLabel#value { font-size:22px; font-weight:600; }
QLabel#preview, QLabel#live { padding:7px 13px; border-radius:9px; font-weight:600; }
QLabel#preview { color:#2259ab; background:#dceaff; }
QLabel#live { color:#b83223; background:#ffded9; }
QLabel#status { font-size:15px; font-weight:600; }
QPushButton,QDoubleSpinBox { border:1px solid #cddaea; border-radius:9px;
                            background:#f7faff; font-weight:600; min-height:36px; }
QPushButton:hover { background:#e8f1ff; border-color:#6391ef; }
QPushButton:pressed { background:#dbeaff; }
QPushButton:checked, QPushButton#primary { background:#2364e8; color:white; border-color:#2364e8; }
QPushButton#primary:hover, QPushButton:checked:hover { background:#1352cc; }
QPushButton#direction { font-size:16px; min-height:62px; }
QPushButton#direction:pressed { background:#2364e8; border-color:#2364e8; color:white; }
QPushButton#stop { color:white; background:#d73e47; border-color:#d73e47;
                   font-size:16px; min-height:62px; }
QPushButton#stop:hover { background:#b72a34; }
QPushButton:disabled, QPushButton#primary:disabled, QPushButton#stop:disabled {
    color:#8193ac; background:#f1f5fa; border-color:#e1e8f2; }
QPushButton:checked:disabled { background:#dceaff; color:#215abe; }
QPushButton#reset { background:white; padding:0 12px; }
QPushButton#reset[nextAction="true"]:enabled { color:white; background:#2364e8; border-color:#2364e8; }
QPushButton#reset[nextAction="true"]:hover { background:#1352cc; }
QDoubleSpinBox { background:white; font-size:17px; }
QLabel#timing { color:#215abe; font-size:13px; font-weight:600; }
QLabel#report { background:white; border:1px solid #dbe4ef; border-radius:9px; padding:10px 14px; }
QCheckBox { color:#405976; font-size:13px; }
"""


def label(text, name="note"):
    widget = QLabel(text)
    widget.setObjectName(name)
    return widget


def button(text, action, name=""):
    b = QPushButton(text)
    b.setObjectName(name)
    b.setFocusPolicy(Qt.NoFocus)
    if action:
        b.clicked.connect(action)
    return b


def mode_tabs(layout, automatic):
    """두 화면에서 같은 위치에 활성 모드 표시와 전환 버튼을 놓는다."""
    for is_main, text, width in ((True, "main   ·   자동 경로", 150),
                                 (False, "test_mode   ·   수동 조작", 185)):
        if automatic == is_main:
            item = label(text, "preview")
            item.setAlignment(Qt.AlignCenter)
            item.setStyleSheet("background:#2364e8;color:white")
        else:
            item = switch = button(text, None, "reset")
            item.setCursor(Qt.PointingHandCursor)
        item.setFixedSize(width, 38)
        layout.addWidget(item)
    return switch


class DirectionButton(QPushButton):
    def mouseMoveEvent(self, event):
        # Qt 기본 동작은 드래그로 재진입할 때 새 pressed 신호를 보낸다.
        if self.isDown():
            super().mouseMoveEvent(event)


def panel(parent, layout, stretch=0):
    box = QFrame()
    box.setObjectName("panel")
    parent.addWidget(box, stretch)
    inside = layout(box)
    inside.setContentsMargins(20, 18, 20, 18)
    inside.setSpacing(12)
    return inside


def number_control(parent, title, initial, maximum, unit):
    col = QVBoxLayout()
    col.setSpacing(5)
    col.addWidget(label(title))
    row = QHBoxLayout()
    row.setSpacing(4)
    field = QDoubleSpinBox()
    field.setDecimals(1)
    field.setRange(0.1, maximum)
    field.setValue(initial)
    if field.value() != initial or field.maximum() != maximum:
        raise ValueError(f"{title} 설정은 0.1~{maximum:g} {unit}, 0.1 {unit} 단위로 입력하세요.")
    field.setSuffix(f" {unit}")
    field.setAccessibleName(title)
    field.setAlignment(Qt.AlignCenter)
    field.setButtonSymbols(QDoubleSpinBox.NoButtons)
    buttons = [button("−", field.stepDown), button("+", field.stepUp)]
    for b in buttons:
        b.setFixedWidth(32)
    row.addWidget(buttons[0])
    row.addWidget(field, 1)
    row.addWidget(buttons[1])
    col.addLayout(row)
    parent.addLayout(col, 1)
    return field, buttons


class JogWindow(QWidget):
    def __init__(self, cfg, folder, execute=False, remote=False, virtual=False, config_path=None):
        super().__init__()
        if virtual and (execute or remote):
            raise ValueError("가상 모드는 단독으로만 사용할 수 있습니다.")
        self.virtual = virtual
        self.remote = remote
        self.controller = bool(execute and remote and cfg.get("_controller"))
        self.allow_main = not (execute or remote)
        self.execute, self.folder = execute, folder
        self.config_path = config_path
        self.c1 = execute and cfg.get("jog_gripper") == "c1_do"
        self.setup_job = None
        self.outputs = None
        self.link_blocked = False
        self.current_tcp = None
        self.switching = False
        # C-1은 등록 전까지 화면 표시용 상대 경로만 갖는다. 실기 워커에서는 거부한다.
        self.plan = JogPlan(cfg, execute and not self.c1)
        if virtual or self.c1:
            self.plan.set_speed(min(10., self.plan.speed))
        self.worker = None
        self.active = None
        self.watch = QTimer(self)
        self.watch.setInterval(50)
        self.watch.timeout.connect(self.check_button)
        self.closing = False
        self.setObjectName("window")
        self.setWindowTitle(f"Input Shaper · 가상 M0609 · {cfg['robot_namespace']}" if virtual else "Input Shaper · 진자 이동 제어")
        self.setStyleSheet(STYLE)
        self.resize(970, 664)
        root = QVBoxLayout(self)
        root.setContentsMargins(16, 9, 16, 10)
        root.setSpacing(9)
        header = QHBoxLayout()
        self.auto_button = mode_tabs(header, False)
        self.auto_button.setToolTip("정지 후 수동 연결을 종료하고 자동 경로 화면으로 전환합니다."
                                    if not (execute or remote) else "실기와 원격 조회에서는 사용할 수 없습니다.")
        header.addStretch()
        location = "이 PC" if os.getenv("ROS_AUTOMATIC_DISCOVERY_RANGE") == "LOCALHOST" else "원격"
        if self.controller:
            location = "드라이버 PC"
        device = f"{location}   {cfg['robot_namespace']}" if remote else "M0609   /   RG2"
        if virtual:
            device = f"M0609   {cfg['robot_namespace']}   ·   도메인 {10 if cfg.get('sodvir') else 182}"
        header.addWidget(label(device))
        mode = "●   실기 제어" if execute else "●   미리보기   ·   수평 실시간"
        header.addWidget(label("●   시뮬레이션   ·   RG2 미사용" if virtual else mode,
                               "live" if execute else "preview"))
        self.check = button("실기 통신 확인", self.check_robot, "reset")
        self.check.setToolTip("로봇과 RG2의 현재 상태만 한 번 조회합니다. 동작 명령은 보내지 않습니다.")
        if not (virtual or self.c1):
            header.addWidget(self.check)
        self.reset = button("초기화", self.reset_preview, "reset")
        if not execute:
            header.addWidget(self.reset)
        root.addLayout(header)
        self.steps = (StepBar("통신 확인", "TCP 확인", "위치 등록", "이동 설정", "방향 조작", "종료")
                      if self.c1 else StepBar("가상 팔 연결" if virtual else "이동 설정", "방향 조작", "종료"))
        root.addWidget(self.steps)
        self.report = label("", "report")
        self.report.setTextFormat(Qt.PlainText)
        self.report.setTextInteractionFlags(Qt.TextSelectableByMouse)
        self.report.setWordWrap(True)
        self.report.hide()
        if not self.c1:
            root.addWidget(self.report)
        self.probe = QProcess(self)
        self.probe.finished.connect(self.check_finished)
        self.probe.errorOccurred.connect(self.check_error)
        setup = QHBoxLayout()
        if self.c1:
            self.tcp_button = button("TCP 전환", lambda: self.start_setup(True), "reset")
            self.register_button = button("현재 위치 등록", lambda: self.start_setup(False), "reset")
            setup.addWidget(self.check)
            setup.addWidget(self.tcp_button)
            setup.addWidget(self.register_button)
        else:
            setup.addWidget(label("진자 이동 제어", "heading"))
        setup.addStretch()
        setup.addWidget(label("현재 높이 유지   ·   그리퍼 조작 없음"))
        root.addLayout(setup)

        body = QHBoxLayout()
        body.setSpacing(16)
        root.addLayout(body, 1)
        left = panel(body, QVBoxLayout, 6)
        if self.c1:
            left.addWidget(self.report)
            self.warning = label("", "live")
            self.warning.setWordWrap(True)
            self.warning.setTextFormat(Qt.PlainText)
            self.warning.hide()
            left.addWidget(self.warning)
        title = QHBoxLayout()
        title.addWidget(label("이동 경로", "heading"))
        title.addStretch()
        title.addWidget(label("시작점 기준   /   위에서 본 모습"))
        left.addLayout(title)
        self.plot = JogPlot()
        left.addWidget(self.plot, 1)
        values = QHBoxLayout()
        self.xyz = []
        for axis in "XYZ":
            col = QVBoxLayout()
            col.setSpacing(2)
            col.addWidget(label(f"{axis}   /   mm"))
            value = label("0.0", "value")
            self.xyz.append(value)
            col.addWidget(value)
            values.addLayout(col, 1)
        left.addLayout(values)
        frame = "시작점 기준 상대좌표" if self.plan.relative and not (virtual or self.c1) else "BASE 절대좌표"
        left.addWidget(label(f"TCP 명령 위치   ·   {frame}"))

        right = panel(body, QVBoxLayout, 5)
        right.setSpacing(8)
        right.addWidget(label("이동 설정   ·   정지 중 변경 가능", "heading"))
        inputs = QHBoxLayout()
        inputs.setSpacing(16)
        self.length, self.length_adjust = number_control(inputs, "유효 줄 길이", cfg["length_mm"], 9999, "mm")
        limit = cfg["horizontal_speed_mm_s"]
        self.speed, self.speed_adjust = number_control(
            inputs, f"수평 속도 · 최대 {limit:g} mm/s", self.plan.speed, limit, "mm/s")
        self.speed.setToolTip("직접 입력은 0.1 mm/s 단위, −와 +는 1 mm/s 단위입니다. 다음 이동부터 적용합니다.")
        self.speed.valueChanged.connect(self.change_speed)
        self.length.setToolTip("줄이 꺾이는 손잡이 하단부터 공 중심까지의 거리")
        right.addLayout(inputs)
        self.measured = QCheckBox("실측 주기 사용 · 해제하면 줄 길이로 계산")
        right.addWidget(self.measured)
        # 설정 파일에 과거 실측 주기가 있어도 처음에는 패널의 길이로 계산한다.
        self.measured.setVisible(cfg["measured_period_s"] is not None)
        timing = QHBoxLayout()
        timing.addWidget(label("입력 셰이퍼"))
        timing.addStretch()
        self.timing = label("", "timing")
        timing.addWidget(self.timing)
        right.addLayout(timing)
        options = QHBoxLayout()
        self.shapers = QButtonGroup(self)
        selected = shaper_name(cfg.get("shaper", "zvd"))
        for name in ORDERS:
            b = button("미적용" if name == "none" else name.upper(), None)
            b.setCheckable(True)
            b.setProperty("shaper", name)
            self.shapers.addButton(b)
            b.setChecked(name == selected)
            options.addWidget(b, 1)
        right.addLayout(options)
        self.shapers.buttonClicked.connect(self.update_filter)
        self.length.valueChanged.connect(self.update_filter)
        self.measured.toggled.connect(self.update_filter)
        self.tail = label("", "timing")
        self.tail.setAlignment(Qt.AlignCenter)
        right.addWidget(self.tail)
        right.addStretch()
        pad = QGridLayout()
        pad.setSpacing(8)
        self.arrows = {}
        for name, row, col, text in (("forward", 0, 1, "↑  전진\n+X"),
                                     ("left", 1, 0, "←  좌\n+Y"),
                                     ("right", 1, 2, "우  →\n−Y"),
                                     ("back", 2, 1, "↓  후진\n−X")):
            b = DirectionButton(text)
            b.setObjectName("direction")
            b.setFocusPolicy(Qt.NoFocus)
            b.pressed.connect(lambda d=name: self.press(d))
            b.released.connect(self.release)
            self.arrows[name] = b
            pad.addWidget(b, row, col)
            pad.setColumnStretch(col, 1)
        self.stop = button("■  정지", self.abort, "stop")
        QShortcut(Qt.Key_Escape, self, activated=self.abort)
        pad.addWidget(self.stop, 1, 1)
        right.addLayout(pad)
        right.addStretch()
        tip = label("누르면 이동  ·  놓으면 감속  ·  Esc 또는 정지로 중단")
        tip.setAlignment(Qt.AlignCenter)
        right.addWidget(tip)

        footer = panel(root, QHBoxLayout)
        footer.setContentsMargins(18, 10, 18, 10)
        info = QVBoxLayout()
        info.setSpacing(3)
        self.message = label("", "status")
        self.message.setWordWrap(True)
        self.hint = label("")
        self.hint.setWordWrap(True)
        info.addWidget(self.message)
        info.addWidget(self.hint)
        footer.addLayout(info, 1)
        self.start_button = button("가상 팔 연결" if virtual else "수평 이동 시작", self.begin, "primary")
        self.finish_button = button("시험 종료" if virtual else "이동 종료", self.finish, "reset")
        for b in (self.start_button, self.finish_button):
            b.setFixedSize(145, 52)
            footer.addWidget(b)
        self.reset_preview()

    def guide_step(self):
        state = self.state
        last = len(self.steps.names)
        if state == "done":
            self.steps.show_step(last, complete=True, action=self.register_button if self.c1 else self.reset)
        elif state in ("holding", "jog", "braking"):
            self.steps.show_step(last-1)
        elif state == "stopping":
            self.steps.show_step(self.steps.current, blocked=True)
        elif not self.c1:
            self.steps.show_step(1, blocked=state == "error",
                                 action=self.reset if state == "error" else self.start_button)
        elif state == "setup":
            self.steps.show_step(2 if self.switching else 3)
        elif self.link_blocked or state == "error":
            self.steps.show_step(1, blocked=state == "error", action=self.check)
        elif self.outputs is not None:
            self.steps.show_step(4, action=self.start_button)
        elif self.current_tcp == "GripperDA_v1":
            self.steps.show_step(3, action=self.register_button)
        elif self.current_tcp:
            self.steps.show_step(2, action=self.tcp_button)
        else:
            self.steps.show_step(1, action=self.check)

    def controls(self, state):
        self.state = state
        self.auto_button.setEnabled(self.allow_main and not self.closing
                                    and state in ("ready", "holding", "done", "error"))
        self.check.setEnabled(not self.virtual and state in ("ready", "done", "error"))
        for name, b in self.arrows.items():
            b.setEnabled(state == "holding" or (state == "jog" and name == self.active.name))
        self.finish_button.setEnabled(state == "holding")
        self.start_button.setEnabled(state == "ready" and
                                     (not self.c1 or self.outputs is not None and not self.link_blocked))
        if self.c1:
            available = not self.link_blocked and state in ("ready", "error", "done")
            self.tcp_button.setEnabled(available and self.current_tcp != "GripperDA_v1")
            self.register_button.setEnabled(available and self.current_tcp in (None, "GripperDA_v1"))
        self.stop.setEnabled(state in ("moving", "holding", "jog", "braking", "setup"))
        self.reset.setEnabled(state in ("done", "error"))
        for w in (*self.shapers.buttons(), self.speed, *self.speed_adjust):
            w.setEnabled(state in ("ready", "holding"))
        self.measured.setEnabled(state in ("ready", "holding"))
        self.update_filter()
        self.guide_step()

    def start_setup(self, switch):
        if (not self.c1 or self.link_blocked or self.state not in ("ready", "done", "error")
                or self.probe.state() != QProcess.NotRunning):
            return
        if switch and QMessageBox.question(
                self, "실기 TCP 전환", f"{self.plan.cfg['robot_namespace']} · 빈 그리퍼와 작업 중단 상태를 확인하세요.\n"
                "필요하면 수동 모드로 바꿔 GripperDA_v1을 선택한 뒤 자동으로 복귀합니다.\n전환할까요?",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No) != QMessageBox.Yes:
            return
        self.outputs = None
        self.switching = switch
        self.report.hide()
        self.controls("setup")
        self.message.setText("TCP 전환 중" if switch else "현재 TCP 위치와 정지 상태 확인 중")
        self.hint.setText("제어기 응답을 기다리는 중입니다.")
        self.setup_job = (RemoteWorker("switch" if switch else "register") if self.controller else
                          SetupWorker(self.plan.cfg["robot_namespace"], switch))
        self.setup_job.finished.connect(self.setup_finished)
        self.setup_job.start()

    def setup_finished(self):
        job = self.setup_job
        self.setup_job = None
        self.reset_preview()
        try:
            if job.error:
                raise RuntimeError(job.error)
            if job.cancelled.is_set():
                raise InterruptedError("준비 취소 · 펜던트에서 현재 TCP와 모드를 확인하세요.")
            if job.switch:
                self.current_tcp = "GripperDA_v1"
                self.controls("ready")
                self.message.setText("GripperDA_v1 전환 확인")
                self.hint.setText("원하는 높이에서 정지를 확인하고 ‘현재 위치 등록’을 누르세요. 자동 주행은 main으로 돌아가세요.")
                return
            self.plan = JogPlan.from_ready(self.plan.cfg, job.pose)
            self.plan.set_speed(self.speed.value())
            self.origin = self.plan.ready
            self.show_pose(self.plan.ready)
            self.outputs = job.outputs
            self.current_tcp = "GripperDA_v1"
            self.message.setText(f"시작점 등록 완료   ·   Z {self.plan.ready[2]:.2f} mm   ·   DO {self.outputs}")
            self.hint.setText("줄 길이·속도·셰이퍼를 확인하고 ‘수평 이동 시작’을 누르세요. 방향 버튼을 눌러야 움직입니다.")
            logging.info("C1 registered ready=%s DO=%s", self.plan.ready, self.outputs)
            self.controls("ready")
        except Exception as exc:
            self.link_blocked = True
            self.controls("error")
            self.message.setText("실기 준비 중단   ·   정지와 장비 상태 확인 후 ‘실기 통신 확인’")
            self.hint.setText(str(exc))
            logging.error("C1 setup refused: %s", exc)
        finally:
            if self.closing:
                self.window().close()

    def check_robot(self):
        if not self.check.isEnabled():
            return
        self.auto_button.setEnabled(False)
        self.check.setEnabled(False)
        self.start_button.setEnabled(False)
        self.reset.setEnabled(False)
        if self.c1:
            self.steps.show_step(1)
            self.warning.hide()
            self.message.setText("실기 상태 조회 중")
            self.hint.setText("TCP와 그리퍼 출력을 확인합니다. 이전 위치 등록은 해제됩니다.")
            self.tcp_button.setEnabled(False)
            self.register_button.setEnabled(False)
        ns = self.plan.cfg["robot_namespace"]
        self.report.setText(f"{ns}  ·  로봇과 RG2 상태 조회 중  ·  동작 명령 없음")
        self.report.show()
        logging.info("connection check START namespace=%s", ns)
        args = [str(ROOT / "check_robot.py"), "--namespace", ns]
        if self.controller:
            args.append("--controller")
        if self.c1:
            args.append("--panel")
        if self.config_path:
            args.extend(["--config", str(self.config_path)])
        self.probe.start(sys.executable, args)

    def check_error(self, error):
        if error == QProcess.FailedToStart:
            self.check_finished(1, QProcess.CrashExit)

    def check_finished(self, code, exit_status):
        report = bytes(self.probe.readAllStandardOutput()).decode(errors="replace").strip()
        errors = bytes(self.probe.readAllStandardError()).decode(errors="replace").strip()
        logging.info("connection check END code=%s status=%s report=%s stderr=%s",
                     code, exit_status, report, errors)
        missing = exit_status == QProcess.CrashExit or not report
        if missing:
            report = "조회 프로세스 오류 · 실행 로그를 확인하세요."
        if self.c1:
            blocked = code != 0 or missing
            self.link_blocked = blocked
            self.reset_preview()
            try:
                data = json.loads(report.splitlines()[-1])
                report, self.current_tcp = data["report"], data["tcp"]
            except (ValueError, KeyError, TypeError):
                # 시작 실패 시 진단은 일반 텍스트로 전달된다.
                pass
            if blocked:
                self.message.setText("실기 조작 잠김")
                self.hint.setText("왼쪽 조회 결과에서 차단 사유를 확인하고 조치한 뒤 ‘실기 통신 확인’을 다시 누르세요.")
                self.controls("error")
            elif self.current_tcp == "GripperDA_v1":
                self.message.setText("통신 정상   ·   GripperDA_v1 확인 완료")
                self.hint.setText("원하는 높이에 맞추고 정지한 뒤 ‘현재 위치 등록’을 누르세요. 이 위치는 수동 전용입니다.")
            elif self.current_tcp:
                self.message.setText(f"현재 TCP   {self.current_tcp}   →   GripperDA_v1 필요")
                self.hint.setText("그리퍼가 비었고 다른 작업이 끝났는지 확인한 뒤 ‘TCP 전환’을 누르세요.")
        self.report.setText(f"{datetime.now():%H:%M:%S} 조회  ·  {report}")
        self.report.show()
        self.controls(self.state)

    def filter_input(self):
        name = self.shapers.checkedButton().property("shaper")
        return name, None if self.measured.isChecked() else self.length.value()

    def change_speed(self, speed):
        self.plan.set_speed(speed)
        self.update_filter()

    def update_filter(self):
        name, length = self.filter_input()
        for w in (self.length, *self.length_adjust):
            w.setEnabled(self.state in ("ready", "holding") and length is not None)
        period, taps = self.plan.profile(name, length)
        source = "실측 주기" if length is None else "진동 주기"
        self.timing.setText(f"{source} {period:.3f} s   ·   필터 지연 {taps[-1][0]:.3f} s")
        mm, seconds = self.plan.stopping(taps)
        self.tail.setText(f"정속 해제 후 추가 이동 약 {mm:.1f} mm  ·  {seconds:.2f} s 후 명령 종료")
        if self.c1:
            self.tail.setStyleSheet("color:#a5410d;" if self.plan.speed > 10 else "")

    def reset_preview(self):
        self.path = [(0.0, 0.0)]
        self.origin = None if self.virtual else self.plan.ready
        if self.virtual or self.c1:
            self.plot.set_path(self.path)
            for widget in self.xyz:
                widget.setText("—")
            if self.c1:
                self.outputs = None
                self.current_tcp = None
                self.warning.hide()
                self.message.setText("수동 이동 준비   ·   ‘실기 통신 확인’을 누르세요.")
                self.hint.setText("로봇 상태만 조회합니다. 자동 주행용 실측값은 main에서 등록합니다.")
            else:
                self.message.setText("가상 팔 연결 대기")
                self.hint.setText("최초 0° 자세에서만 준비 자세로 이동합니다. 이후 현재 위치에서 시작합니다.")
        else:
            self.show_pose(self.plan.ready)
            self.message.setText("수평 이동 대기")
            self.hint.setText("줄 길이와 셰이퍼를 선택하고 ‘수평 이동 시작’을 누르세요.")
        self.controls("ready")

    def show_pose(self, pose):
        for widget, v in zip(self.xyz, pose):
            widget.setText(f"{v:.1f}")
        if self.origin is None:
            self.origin = pose
        x, y = self.origin[:2]
        self.point = (y - pose[1], pose[0] - x)
        self.plot.set_path([*self.path, self.point])

    def begin(self):
        if (self.state != "ready" or self.probe.state() != QProcess.NotRunning
                or (self.c1 and (self.link_blocked or self.outputs is None))):
            return
        if self.c1 and self.outputs[0]:
            answer = QMessageBox.question(
                self, "그리퍼 상태 확인",
                f"{self.plan.cfg['robot_namespace']}   ·   DO1/2/3 = {self.outputs}\n"
                "출력값만으로는 실제 파지 여부를 알 수 없습니다.\n"
                "손잡이 파지 상태와 현재 높이의 이동 경로를 직접 확인했습니까?\n"
                "그리퍼를 조작하지 않고 방향 버튼만 활성화합니다.",
                QMessageBox.Yes | QMessageBox.No, QMessageBox.No)
            logging.info("Manual gripper check DO=%s confirmed=%s", self.outputs, answer == QMessageBox.Yes)
            if answer != QMessageBox.Yes:
                return
        self.report.hide()
        self.controls("moving")
        self.hint.setText("정지를 누르면 이번 세션을 중단합니다.")
        self.error = None
        if self.controller:
            self.worker = RemoteWorker("jog", dict(pose=self.plan.ready, outputs=self.outputs))
        else:
            self.worker = JogWorker(self.plan, self.folder, self.execute, self.virtual, outputs=self.outputs)
        self.worker.progress.connect(self.show_pose)
        self.worker.status.connect(self.message.setText)
        self.worker.arrived.connect(self.arrived)
        self.worker.failed.connect(self.failure)
        self.worker.finished.connect(self.ended)
        self.worker.start()

    def arrived(self, pose):
        if self.worker.cancelled.is_set():
            return
        self.pose = pose
        self.show_pose(pose)
        if self.path[-1] != self.point:
            self.path.append(self.point)
        self.message.setText(f"방향 조작 가능   ·   Z {pose[2]:.2f} mm 유지")
        self.hint.setText("방향 버튼을 길게 누르세요. 놓으면 선택한 설정으로 감속합니다.")
        self.controls("holding")
        if self.virtual:
            logging.info("virtual UI ready · %s", self.message.text())

    def press(self, direction):
        if self.state != "holding":
            return
        # 방향 버튼은 포커스를 가져가지 않아 미완성 입력이 자동으로 확정되지 않는다.
        if not self.measured.isChecked():
            if not self.length.hasAcceptableInput():
                self.hint.setText(f"유효 줄 길이를 {self.length.minimum():g}~{self.length.maximum():g} mm로 입력하세요.")
                self.length.setFocus()
                return
            self.length.interpretText()
        if not self.speed.hasAcceptableInput():
            self.hint.setText(f"수평 속도를 {self.speed.minimum():g}~{self.speed.maximum():g} mm/s로 입력하세요.")
            self.speed.setFocus()
            return
        self.speed.interpretText()
        shaper, length = self.filter_input()
        self.active = self.plan.hold(self.pose, direction, shaper, length)
        self.controls("jog")
        self.message.setText(f"{DIRECTIONS[direction][0]} 이동 중")
        self.hint.setText("버튼을 놓으면 같은 셰이퍼로 정지 명령을 처리합니다.")
        self.watch.start()
        if self.controller:
            self.worker.press(self.active, shaper, length)
        else:
            self.worker.commands.put_nowait(self.active)
        logging.info("press=%s speed_mm_s=%g ramp_s=%.5f shaper=%s length_mm=%g source=%s",
                     direction, self.active.speed, self.active.ramp_s, shaper,
                     self.plan.cfg["length_mm"] if length is None else length,
                     "measured" if length is None else "length")

    def check_button(self):
        if not self.active:
            return
        if (self.isActiveWindow() and self.arrows[self.active.name].isDown()
                and QApplication.mouseButtons() & Qt.LeftButton):
            self.active.refresh()
        else:
            self.release()

    def release(self):
        if not self.active:
            return
        self.active.release()
        if self.controller:
            self.worker.release()
        self.watch.stop()
        self.arrows[self.active.name].setDown(False)
        logging.info("release=%s", self.active.name)
        self.active = None
        self.controls("braking")
        self.message.setText("버튼 해제  ·  정지 진행 중")
        self.hint.setText("남은 명령을 처리하고 정지가 확인되면 다음 입력을 받습니다.")

    def event(self, event):
        if event.type() in (QEvent.WindowDeactivate, QEvent.Hide):
            self.release()
        return super().event(event)

    def finish(self):
        if self.state != "holding":
            return
        self.controls("moving")
        self.message.setText("수평 이동 종료 중")
        if self.controller:
            self.worker.finish()
        else:
            self.worker.commands.put_nowait(None)

    def abort(self):
        if self.setup_job is not None:
            self.setup_job.cancelled.set()
            self.controls("stopping")
            self.message.setText("준비 취소 요청 중")
            return
        if self.worker and self.worker.isRunning():
            self.worker.cancelled.set()
            self.watch.stop()
            self.active = None
            self.controls("stopping")
            self.message.setText("정지 요청 중")

    def failure(self, text):
        self.error = text

    def ended(self):
        self.watch.stop()
        self.active = None
        if self.error:
            if self.c1:
                self.outputs = None
                self.link_blocked = True
                self.warning.setText(f"수동 이동 중단\n{self.error}")
                self.warning.show()
                self.message.setText("실제 정지와 파지 상태 확인 → 실기 통신 확인 → 현재 위치 재등록")
                self.hint.setText("추종 오차 원인을 점검하고 낮은 속도로 재검증하세요. 설정 속도는 그대로입니다."
                                  if "추종 오차" in self.error else "원인을 해결할 때까지 이동을 재개하지 마세요.")
            else:
                self.message.setText("세션 중단   ·   상태 확인 후 초기화하세요." if not self.execute else "세션 중단")
                self.hint.setText(self.error)
            self.controls("error")
        else:
            self.message.setText("수평 이동 종료   ·   높이와 그리퍼 상태 유지")
            self.hint.setText("다시 시작하려면 현재 위치를 등록하세요." if self.c1 else
                              "창을 다시 열어 주세요." if self.execute else "초기화하면 다시 시험할 수 있습니다.")
            self.controls("done")
        if self.closing:
            self.window().close()

    def closeEvent(self, event):
        if self.setup_job is not None:
            self.closing = True
            self.abort()
            event.ignore()
            return
        if self.probe.state() != QProcess.NotRunning:
            self.probe.kill()
            self.probe.waitForFinished(1000)
        if self.worker and self.worker.isRunning():
            self.closing = True
            self.abort()
            event.ignore()
        else:
            event.accept()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", type=Path, default=ROOT / "config/straight.json")
    parser.add_argument("--remote", action="store_true", help="remote_ros로 원격 드라이버 상태 조회")
    parser.add_argument("--execute", action="store_true", help="실기 test_mode. 방향 버튼으로만 수평 이동")
    parser.add_argument("--virtual", action="store_true", help="로컬 가상 M0609에 연결, RG2 없이 수평 이동")
    args = parser.parse_args()
    if args.virtual and (args.execute or args.remote):
        parser.error("--virtual은 --remote 또는 --execute와 함께 사용할 수 없습니다.")
    setup = ROOT.parent / "ws_dsr/install/setup.bash"
    if ((args.execute or args.virtual) and setup.exists() and not os.getenv("JOG_ROS_SETUP")
            and any(find_spec(name) is None for name in ("rclpy", "dsr_msgs2"))):
        os.environ["JOG_ROS_SETUP"] = "1"
        os.execv("/bin/bash", ["bash", "-c", 'source "$1" && shift && exec "$@"',
                               "run_jog", str(setup), sys.executable, *sys.argv])
    kind = "robot" if args.execute else "simulation"
    suffix = "virtual" if args.virtual else "jog"
    folder = ROOT / "experiments" / kind / datetime.now().strftime(f"%Y%m%d_%H%M%S_%f_{suffix}")
    folder.mkdir(parents=True)
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s",
                        handlers=[logging.FileHandler(folder / "events.log"), logging.StreamHandler()])
    logging.info("START execute=%s virtual=%s config=%s folder=%s", args.execute, args.virtual, args.config, folder)
    try:
        cfg = json.loads(args.config.read_text(encoding="utf-8"))
        if args.virtual:
            from src.robot.network import configure_virtual
            cfg = configure_virtual(cfg)
        logging.info("settings=%s", cfg)
        if args.remote:
            from src.robot.network import configure_remote
            configure_remote(cfg)
            if args.execute:
                from src.robot.network import main_controller
                from src.robot.remote_client import enable_remote
                main_controller({}, cfg)
                enable_remote(cfg)
        elif args.execute:
            from src.robot.network import configure_local
            configure_local()
        app = QApplication(sys.argv[:1])
        app.setFont(QFont("Noto Sans CJK KR"))
        jog = JogWindow(cfg, folder, args.execute, args.remote, args.virtual, args.config)
        window = jog
        if not (args.execute or args.remote) or (args.execute and args.remote and jog.c1):
            from src.simulation.mode_window import ModeWindow
            window = ModeWindow(jog=jog)
        signal.signal(signal.SIGINT, lambda *_: window.close())
        timer = QTimer()
        timer.timeout.connect(lambda: None)
        timer.start(150)
        window.show()
        if args.virtual:
            startup = QTimer(window)
            startup.setSingleShot(True)
            startup.timeout.connect(jog.begin)
            window.currentChanged.connect(startup.stop)
            startup.start(100)
        if args.remote:
            jog.check_robot()
        QTimer.singleShot(500, lambda: logging.info("panel platform=%s exposed=%s mode=%s",
                          app.platformName(), window.windowHandle().isExposed(), jog.state))
        return app.exec_()
    except Exception:
        logging.exception("UI startup failed")
        return 1
    finally:
        logging.info("END")


if __name__ == "__main__":
    sys.exit(main())
