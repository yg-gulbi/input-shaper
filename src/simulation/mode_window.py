"""한 창에서 자동·수동 화면을 전환한다. 서로의 제어 세션을 공유하지 않는다."""
import json
import logging
from pathlib import Path

from PyQt5.QtCore import QProcess
from PyQt5.QtWidgets import QStackedWidget


CONFIG = Path(__file__).resolve().parents[2] / "config"


class ModeWindow(QStackedWidget):
    def __init__(self, *, main=None, jog=None):
        super().__init__()
        if (main is None) == (jog is None):
            raise ValueError("시작 화면을 하나 지정하세요.")
        first = main if main is not None else jog
        real = first.execute
        if jog is not None and (real or jog.remote) and not (real and jog.remote and jog.c1):
            raise ValueError("원격 조회만 하는 창에서는 자동 제어를 지원하지 않습니다.")
        path = CONFIG / ("straight.json" if main is not None else "main_real.json" if real else "main.json")
        cfg = json.loads(path.read_text(encoding="utf-8"))
        if real and (main.cfg if main is not None else jog.plan.cfg).get("_controller"):
            cfg["_controller"] = True
        if first.virtual:
            from src.robot.network import configure_virtual
            current_cfg = main.cfg if main is not None else jog.plan.cfg
            cfg = configure_virtual(cfg, sodvir=current_cfg.get("sodvir", False))
        logging.info("mode companion config=%s settings=%s", path, cfg)
        if jog is None:
            from run_jog import JogWindow
            jog = JogWindow(cfg, main.folder, execute=real, remote=real, virtual=main.virtual, config_path=path)
        else:
            from run_main import MainWindow
            if real:
                from src.robot.network import main_controller
                cfg = main_controller(cfg, jog.plan.cfg)
            main = MainWindow(cfg, virtual=jog.virtual, execute=real, folder=jog.folder)
        if real:
            jog.allow_main = True
            jog.auto_button.setToolTip("수동 세션을 종료하고 실기 자동 경로 화면으로 전환합니다.")
            jog.controls(jog.state)
        self.main, self.jog = main, jog
        self.addWidget(first)
        self.addWidget(jog if first is main else main)
        self.resize(max(main.width(), jog.width()), max(main.height(), jog.height()))
        self.setWindowTitle(first.windowTitle())
        self.setStyleSheet("QStackedWidget { background:#eef3f9; }")
        self.main.test_button.clicked.connect(self.to_test)
        self.jog.auto_button.clicked.connect(self.to_main)
        self.main.route_requested.connect(self.route_to)
        self.currentChanged.connect(self.changed)
        self.previous_worker = None
        logging.info("mode initial=%s virtual=%s execute=%s", self.mode, first.virtual, real)

    @property
    def mode(self):
        return "main" if self.currentWidget() is self.main else "manual"

    def changed(self):
        self.setWindowTitle(self.currentWidget().windowTitle())
        logging.info("mode switched=%s virtual=%s", self.mode, self.main.virtual)

    def to_test(self):
        main, jog = self.main, self.jog
        if (self.currentWidget() is not main or main.closing or main.worker is not None
                or main.timer.isActive() or main.run.pending is not None):
            return
        jog.reset_preview()
        if jog.execute:
            jog.report.hide()
            jog.link_blocked = True
            jog.controls("ready")
            jog.hint.setText("상태 조회 후 현재 위치에서 수동 세션을 엽니다.")
        self.previous_worker = jog.worker
        if main.ready:
            jog.hint.setText("main 복귀 시 입구 배치부터 다시 진행합니다." if jog.execute else
                             "수동 세션을 시작하면 main 복귀 시 입구 배치부터 다시 진행합니다.")
        self.setCurrentWidget(jog)
        if jog.c1 and not jog.controller:
            # 화면에 들어오면 바로 조회하고, 정상이면 현재 위치에서 세션을 연다.
            jog.check_robot()

    def route_to(self, which):
        """main의 실물 미로 버튼: 수동 모드로 넘어가 세션이 열리면 바로 주행한다."""
        jog = self.jog
        if jog.route_map is None:
            self.main.hint.setText("실물 미로 지도를 불러오지 못했습니다. maze/real/ 지도 파일을 확인하세요.")
            return
        jog.pending_route = which
        if self.currentWidget() is not jog:
            self.to_test()
        if self.currentWidget() is jog and jog.state == "holding":
            jog.run_pending_route()

    def to_main(self):
        jog = self.jog
        if self.currentWidget() is not jog or jog.closing:
            return
        if jog.probe.state() != QProcess.NotRunning and jog.state in ("ready", "done", "error"):
            # 진입 시 자동 조회는 읽기 전용이므로 끊고 전환한다.
            jog.probe.kill()
            jog.probe.waitForFinished(1000)
            jog.controls(jog.state)
        if not jog.auto_button.isEnabled() or jog.probe.state() != QProcess.NotRunning:
            return
        if jog.state == "holding":
            # 방향 버튼 대기 중에도 ROS 발행자가 살아 있다. 워커의 정리 완료 후에만 전환한다.
            jog.worker.finished.connect(self.after_finish)
            jog.finish()
            jog.message.setText("수동 세션 종료 후 main으로 전환합니다.")
            return
        if jog.state not in ("ready", "done", "error") or (jog.worker and jog.worker.isRunning()):
            return
        if self.main.ready and (jog.execute or jog.worker is not self.previous_worker):
            self.main.reset_run()
            self.main.hint.setText("수동 화면에서 복귀했습니다. 준비점과 파지 상태를 확인하고 입구 배치부터 다시 진행하세요.")
        self.previous_worker = None
        jog.pending_route = None
        self.setCurrentWidget(self.main)

    def after_finish(self):
        if self.jog.state == "done" and self.sender() is self.jog.worker:
            self.to_main()

    def closeEvent(self, event):
        # 활성 화면이 정지 요청을 처리하는 동안 상위 창을 유지한다.
        if not self.currentWidget().close():
            event.ignore()
        else:
            event.accept()
