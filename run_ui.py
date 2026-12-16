"""별도로 실행한 M0609 드라이버의 종류와 토픽을 확인하고 같은 main 창을 연다."""
from datetime import datetime
import logging
from pathlib import Path
import signal
import sys

from PyQt5.QtCore import QProcess, QTimer, Qt
from PyQt5.QtGui import QFont
from PyQt5.QtWidgets import QApplication, QButtonGroup, QComboBox, QHBoxLayout, QVBoxLayout, QWidget

from run_jog import STYLE, button, label, panel

ROOT = Path(__file__).resolve().parent
CONNECT = "연결 확인 후 제어 화면 열기"


def retry_hint(report):
    if "드라이버 종류" in report:
        return "1단계에서 가상 팔과 실기 중 실행한 드라이버를 선택하세요."
    if "발행자" in report:
        return "다른 제어 프로그램의 ServoL 발행이 종료된 뒤 다시 확인하세요."
    if "원격 제어 노드 중복" in report:
        return "공용 서버에 연결된 Input Shaper 제어 노드가 한 대인지 확인하세요."
    if "중복" in report:
        return "같은 범위에서 /dsr01 드라이버가 하나만 실행 중인지 확인하세요."
    if "대기 상태" in report:
        return "제어기 상태와 경보를 확인하고 대기 상태에서 다시 시도하세요."
    return "2단계의 PC와 드라이버 실행 상태를 확인한 후 다시 시도하세요."


class ConnectWindow(QWidget):
    def __init__(self):
        super().__init__()
        self.setObjectName("window")
        self.setWindowTitle("Input Shaper · 드라이버 연결")
        self.setStyleSheet(STYLE + """
            QComboBox { background:white; border:1px solid #cddaea; padding:7px; border-radius:7px; }
            QPushButton#real:checked { background:#b83223; color:white; border-color:#b83223; }
            QLabel#topic { color:#576f8e; font-family:monospace; font-size:13px; }
            QLabel#step { background:#e4eeff; color:#215abe; font-weight:700; border-radius:12px; }
            QLabel#guide { background:#f3f7fd; border-radius:8px; padding:10px; color:#334f73; font-size:13px; }
        """)
        self.setFixedWidth(554)
        root = QVBoxLayout(self)
        root.setContentsMargins(20, 18, 20, 18)
        root.setSpacing(14)
        title = QHBoxLayout()
        title.addWidget(label("드라이버 연결", "title"))
        title.addStretch()
        title.addWidget(label("M0609   /dsr01   ·   도메인 10", "preview"))
        root.addLayout(title)
        box = panel(root, QVBoxLayout)
        box.setSpacing(8)

        def step(number, title):
            row = QHBoxLayout()
            badge = label(str(number), "step")
            badge.setFixedSize(24, 24)
            badge.setAlignment(Qt.AlignCenter)
            row.addWidget(badge)
            row.addWidget(label(title, "heading"), 1)
            box.addLayout(row)

        step(1, "제어 대상 선택")
        line = QHBoxLayout()
        box.addLayout(line)
        self.targets = QButtonGroup(self)
        self.virtual = button("가상 팔", None)
        self.real = button("실기", None, "real")
        for b in (self.virtual, self.real):
            b.setCheckable(True)
            b.setCursor(Qt.PointingHandCursor)
            self.targets.addButton(b)
            line.addWidget(b)
        self.virtual.setChecked(True)
        box.addSpacing(6)
        step(2, "드라이버를 실행할 PC 확인")
        self.route = QComboBox()
        self.route.setAccessibleName("드라이버 위치")
        box.addWidget(self.route)
        self.help = label("")
        self.help.setWordWrap(True)
        box.addWidget(self.help)
        box.addSpacing(6)
        step(3, "드라이버 연결 확인")
        self.topic = label("", "topic")
        box.addWidget(self.topic)
        self.connect_button = button(CONNECT, self.connect_driver, "primary")
        self.connect_button.setMinimumHeight(44)
        self.connect_button.setCursor(Qt.PointingHandCursor)
        box.addWidget(self.connect_button)
        self.report = label("", "report")
        self.report.setWordWrap(True)
        self.report.setTextFormat(Qt.PlainText)
        self.report.setTextInteractionFlags(Qt.TextSelectableByMouse)
        box.addWidget(self.report)
        guide = panel(root, QVBoxLayout)
        guide.setContentsMargins(20, 14, 20, 14)
        guide.setSpacing(8)
        guide.addWidget(label("연결 후에는 main 화면이 열립니다", "status"))
        self.next_steps = label("", "guide")
        self.next_steps.setWordWrap(True)
        guide.addWidget(self.next_steps)
        self.probe, self.control = QProcess(self), QProcess(self)
        for process in (self.probe, self.control):
            process.setWorkingDirectory(str(ROOT))
            process.errorOccurred.connect(self.failed)
        self.probe.finished.connect(self.probed)
        self.control.setProcessChannelMode(QProcess.ForwardedChannels)
        self.control.started.connect(self.hide)
        self.control.finished.connect(self.return_to_menu)
        self.targets.buttonClicked.connect(self.select_target)
        self.route.currentIndexChanged.connect(self.describe)
        self.select_target()

    def select_target(self):
        self.route.blockSignals(True)
        self.route.clear()
        if self.real.isChecked():
            self.route.addItem("다른 PC   ·   제어 노드와 공용 서버", "shared")
            self.route.addItem("이 PC   ·   sodreal", "local")
        else:
            self.route.addItem("이 PC   ·   sodvir", "local")
        self.route.blockSignals(False)
        self.describe()

    def describe(self):
        shared = self.route.currentData() == "shared"
        self.topic.setText("제어 노드　/dsr01/input_shaper/command" if shared else
                           "이동 토픽　/dsr01/dsr_controller2/servol_stream")
        if self.virtual.isChecked():
            text = "별도 터미널에서 sod → sodvir 순서로 실행하세요."
            auto = "줄 길이 입력 → 파지 · 입구 배치 → 목적지 선택"
            jog = "가상 팔 연결 → 설정 확인 → 방향 길게 누르기"
        elif shared:
            text = ("터미널 1　sodreal (로컬 전용)\n터미널 2　python3 run_controller.py --real\n"
                    "원격 송신자 인증이 없습니다. 신뢰할 수 있는 전용망에서만 사용하세요.")
        else:
            text = "별도 터미널에서 sod → sodreal 순서로 실행하세요."
        if self.real.isChecked():
            auto = "실측값 등록 → 준비점·줄 길이 확인 → 파지"
            jog = "실기 통신 확인 → TCP 확인 → 현재 위치 등록"
        self.help.setText(text if shared else text + "\n이미 실행 중이면 추가로 켜지 마세요.")
        self.help.setMinimumHeight(self.help.fontMetrics().lineSpacing() * 2 + 6)
        self.next_steps.setText(
            f'<table cellspacing="2"><tr><td width="126"><b>main · 자동</b></td><td>{auto}</td></tr>'
            f'<tr><td><b>test_mode · 수동</b></td><td>{jog}</td></tr></table>')
        self.connect_button.setText(CONNECT)
        self.report.setMinimumHeight(0)
        self.report.setStyleSheet("")
        self.report.setText("연결 확인 중에는 로봇에 이동 명령을 보내지 않습니다.")

    def busy(self, active):
        for widget in (self.virtual, self.real, self.route, self.connect_button):
            widget.setEnabled(not active)
        self.connect_button.setText("드라이버 확인 중…" if active else CONNECT)

    def connect_driver(self):
        if not self.connect_button.isEnabled():
            return
        self.busy(True)
        self.report.setMinimumHeight(0)
        self.report.setStyleSheet("")
        kind = "virtual" if self.virtual.isChecked() else "real"
        local = self.route.currentData() == "local"
        network = ["--local-driver"] if local else []
        self.options = ["--virtual" if kind == "virtual" else "--execute",
                        "--local-driver" if local else "--remote"]
        logging.info("probe target=%s route=%s", kind, self.route.currentData())
        self.report.setText("ROS 2 응답 대기 중　·　/dsr01\n실행 중인 드라이버와 이동 토픽을 확인합니다.")
        self.probe.start(sys.executable, ["check_robot.py", "--driver", kind, *network])

    def probed(self, code, status):
        report = bytes(self.probe.readAllStandardOutput()).decode(errors="replace").strip()
        err = bytes(self.probe.readAllStandardError()).decode(errors="replace").strip()
        logging.info("probe exit=%s report=%s stderr=%s", code, report, err)
        if code or status != QProcess.NormalExit or not report:
            self.busy(False)
            self.connect_button.setText("연결 다시 확인")
            detail = report or "조회 실패 · 터미널과 실행 로그를 확인하세요."
            self.report.setStyleSheet("color:#9e341b; background:#fff5f0; border-color:#f2c7b6;")
            self.report.setText(f"{retry_hint(detail)}\n{detail}")
            self.report.setMinimumHeight(self.report.heightForWidth(self.report.width()))
            return
        self.report.setText(report)
        logging.info("opening control panel options=%s", self.options)
        self.control.start(sys.executable, ["run_main.py", *self.options])

    def failed(self, error):
        if error == QProcess.FailedToStart:
            logging.error("start failed %s", self.sender().errorString())
            self.busy(False)
            self.report.setText("프로그램을 실행할 수 없습니다. 실행 로그를 확인하세요.")

    def return_to_menu(self, code, status):
        logging.info("panel ended exit=%s status=%s", code, status)
        self.busy(False)
        self.report.setText("제어 화면을 닫았습니다. 대상을 선택해 다시 연결할 수 있습니다."
                            if code == 0 else "제어 화면 오류 · 터미널과 실행 로그를 확인하세요.")
        self.show()

    def closeEvent(self, event):
        if self.control.state() != QProcess.NotRunning:
            event.ignore()
            return
        if self.probe.state() != QProcess.NotRunning:
            self.probe.finished.disconnect(self.probed)
            self.probe.kill()
            self.probe.waitForFinished(1000)
        event.accept()


def main():
    logs = ROOT / "logs"
    logs.mkdir(exist_ok=True)
    path = logs / datetime.now().strftime("driver_ui_%Y%m%d_%H%M%S_%f.log")
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s",
                        handlers=[logging.FileHandler(path), logging.StreamHandler()])
    logging.info("START driver UI, namespace=/dsr01 domain=10")
    try:
        app = QApplication(sys.argv[:1])
        app.setFont(QFont("Noto Sans CJK KR"))
        window = ConnectWindow()
        signal.signal(signal.SIGINT, lambda *_: window.close())
        timer = QTimer()
        timer.timeout.connect(lambda: None)
        timer.start(150)
        window.show()
        return app.exec_()
    except Exception:
        logging.exception("driver UI failed")
        return 1
    finally:
        logging.info("END driver UI")


if __name__ == "__main__":
    sys.exit(main())
