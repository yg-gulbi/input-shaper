"""실기 자동 주행용 실측값을 현재 실행에만 적용하는 입력창."""
from math import isfinite
import re

from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import (QComboBox, QDialog, QFrame, QGridLayout, QHBoxLayout,
                             QLabel, QLineEdit, QPushButton, QStackedWidget, QVBoxLayout)

from src.planning import maze
from src.trajectory.real_maze import BoardFrame

STEPS = ("미로와 공", "손잡이 파지점", "작업 범위")
ROWS = (
    (("maze_seed", "조립한 미로", ""),
     ("a1_floor_xyz_mm", "A1 바닥 중심 · mm", "XYZ"),
     ("board_yaw_deg", "판 회전각 · °", "−180 ~ 180°"),
     ("ball_to_a1_mm", "공 중심 ↔ A1 · mm", f"수평 거리  {3 * maze.PITCH + maze.BALL_R:g} mm 초과"),
     ("block_height_mm", "블록 한 단 · mm", "5 mm 초과 ~ 999 mm 이하 · 소수 3자리까지")),
    (("pickup_tcp_mm_deg", "파지 TCP 위치 · mm", "XYZABC"),
     ("tcp_minus_support_mm", "TCP − 줄 지지점 · mm", "XYZ"),
     ("approach_mm", "준비 높이 차 · mm", "파지점에서 바로 위 준비점까지의 거리")),
    (("tcp_min_xyz_mm", "TCP 하한 · mm", "XYZ"),
     ("tcp_max_xyz_mm", "TCP 상한 · mm", "XYZ"),
     ("placement_margin_mm", "설치 오차 여유 · mm", "설치와 실측 오차에 배정한 양수")),
)
FIELDS = tuple(key for rows in ROWS for key, _, _ in rows)

NUMBER = re.compile(r"[+-]?(?:[0-9]+(?:\.[0-9]+)?|\.[0-9]+)")


class MeasurementDialog(QDialog):
    def __init__(self, cfg, parent=None):
        super().__init__(parent)
        self.cfg, self.values, self.inputs = cfg, {}, {}
        self.setWindowTitle("실기 자동 주행 · 실측값 등록")
        self.setObjectName("window")
        self.setStyleSheet("""
            QLineEdit { background:white; border:1px solid #cddaea; padding:8px;
                        border-radius:7px; min-width:78px; }
            QLineEdit:focus { border-color:#2364e8; background:#f5f9ff; }
        """)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(22, 22, 22, 20)
        layout.setSpacing(14)
        title = QHBoxLayout()
        title.addWidget(QLabel("실측값 등록", objectName="title"))
        title.addStretch()
        title.addWidget(QLabel("이번 실행에만 적용 · 파일 저장 안 함", objectName="preview"))
        layout.addLayout(title)
        steps = QHBoxLayout()
        self.tabs = []
        for i, name in enumerate(STEPS, 1):
            tab = QLabel(f"{i}   {name}", alignment=Qt.AlignCenter)
            self.tabs.append(tab)
            steps.addWidget(tab, 1)
        layout.addLayout(steps)
        self.pages = QStackedWidget()
        layout.addWidget(self.pages)
        instructions = (
            "BASE 좌표를 입력하세요. 판 회전각은 BASE +X에서 A1 → A2까지 +Z축 기준입니다.",
            "GripperDA_v1 기준입니다. 각 축의 TCP 좌표에서 줄 지지점의 BASE 좌표를 빼세요.",
            f"검증한 BASE 범위를 입력하세요. 설치 여유와 추종 한도({cfg.get('tracking_limit_mm')} mm)의 합은 5 mm 미만이어야 합니다.",
        )
        for rows, hint in zip(ROWS, instructions):
            panel = QFrame(objectName="panel")
            grid = QGridLayout(panel)
            grid.setContentsMargins(20, 18, 20, 20)
            grid.setSpacing(10)
            grid.addWidget(QLabel(hint, objectName="timing"), 0, 0, 1, 7)
            for key, title, spec in rows:
                self._field(grid, key, title, spec)
            if rows == ROWS[-1]:
                self.review = QLabel(wordWrap=True, textFormat=Qt.PlainText, objectName="report")
                grid.addWidget(self.review, grid.rowCount(), 0, 1, 7)
            grid.setRowStretch(grid.rowCount(), 1)
            self.pages.addWidget(panel)
        self.error = QLabel("", wordWrap=True, textFormat=Qt.PlainText)
        self.error.setStyleSheet("color:#b52b36; font-weight:600;")
        self.error.setMinimumHeight(24)
        layout.addWidget(self.error)
        actions = QHBoxLayout()
        cancel = QPushButton("취소", objectName="reset")
        self.back = QPushButton("이전", objectName="reset")
        self.next = QPushButton(objectName="primary")
        self.next.setMinimumWidth(174)
        self.next.setDefault(True)
        cancel.clicked.connect(self.reject)
        self.back.clicked.connect(lambda: self._show(self.pages.currentIndex() - 1))
        self.next.clicked.connect(self.accept)
        actions.addWidget(cancel)
        actions.addStretch()
        actions.addWidget(self.back)
        actions.addWidget(self.next)
        layout.addLayout(actions)
        self._show(0)

    def _field(self, grid, key, title, spec):
        row = grid.rowCount()
        grid.addWidget(QLabel(title, objectName="metric"), row, 0)
        value = self.cfg.get(key)
        if key == "maze_seed":
            self.seed = QComboBox()
            self.seed.addItem("실물과 같은 미로 번호 선택")
            for size, seeds in (("4 × 4", maze.SEEDS), ("5 × 5", maze.HARD_SEEDS)):
                for seed in sorted(seeds):
                    self.seed.addItem(f"{size}    ·    미로 {seed}", seed)
            if type(value) is int:
                self.seed.setCurrentIndex(max(0, self.seed.findData(value)))
            grid.addWidget(self.seed, row, 1, 1, 6)
            return
        axes = spec if spec in ("XYZ", "XYZABC") else " "
        if len(axes) == 1:
            grid.addWidget(QLabel(spec, objectName="note"), row, 3, 1, 4)
            value = [value]
        if not isinstance(value, list) or len(value) != len(axes):
            value = [None] * len(axes)
        self.inputs[key] = []
        for i, axis in enumerate(axes):
            if i == 3:
                row += 1
                title = "파지 TCP 자세 · °"
                grid.addWidget(QLabel(title, objectName="metric"), row, 0)
            col = 1 + 2 * (i % 3)
            grid.addWidget(QLabel(axis, objectName="note"), row, col)
            field = QLineEdit(alignment=Qt.AlignRight)
            field.setAccessibleName(f"{title} {axis}".strip())
            if type(value[i]) in (int, float):
                field.setText(str(value[i]))
            grid.addWidget(field, row, col + 1)
            self.inputs[key].append(field)

    def _show(self, index):
        self.pages.setCurrentIndex(index)
        self.error.clear()
        self.back.setEnabled(index > 0)
        self.next.setText("이번 실행에 적용" if index == 2 else f"다음 · {STEPS[index + 1]}")
        for i, tab in enumerate(self.tabs):
            color = "#2364e8; color:white" if i == index else "#dfe9f6; color:#496382"
            tab.setStyleSheet(f"background:{color}; padding:9px; border-radius:8px; font-weight:600;")

    def _read(self, key):
        if key == "maze_seed":
            if self.seed.currentData() is None:
                self.seed.setFocus()
                raise ValueError("조립한 미로 번호를 선택하세요.")
            return self.seed.currentData()
        numbers = []
        for field in self.inputs[key]:
            text = field.text().strip()
            if not NUMBER.fullmatch(text) or not isfinite(float(text)):
                field.setFocus()
                field.selectAll()
                raise ValueError(f"{field.accessibleName()} 칸에 숫자 하나를 입력하세요. 소수점은 점(.)을 사용하세요.")
            numbers.append(float(text))
        return numbers[0] if len(numbers) == 1 else numbers

    def accept(self):
        index = self.pages.currentIndex()
        try:
            values = {key: self._read(key) for rows in ROWS[:index + 1] for key, _, _ in rows}
            if not -180 <= values["board_yaw_deg"] <= 180:
                raise ValueError("판 회전각은 −180°부터 180°까지 입력하세요.")
            if values["ball_to_a1_mm"] <= 3 * maze.PITCH + maze.BALL_R:
                raise ValueError("공 전체가 판 밖에 놓이도록 공 중심에서 A1까지의 거리를 확인하세요.")
            block = values["block_height_mm"]
            if not 5 < block <= 999 or round(block, 3) != block:
                raise ValueError("블록 한 단 높이의 범위와 소수 자릿수를 확인하세요.")
            if index == 1:
                if values["approach_mm"] <= 0:
                    raise ValueError("준비 높이 차는 0 mm보다 커야 합니다.")
                self.review.setText(
                    f"{self.seed.currentText()}    ·    A1 바닥 {values['a1_floor_xyz_mm']} mm\n"
                    f"파지 TCP    XYZ {values['pickup_tcp_mm_deg'][:3]} mm    ABC {values['pickup_tcp_mm_deg'][3:]}°")
            if index < 2:
                self._show(index + 1)
                return
            BoardFrame({**self.cfg, **values})
        except ValueError as exc:
            self.error.setText(str(exc))
            return
        self.values = values
        super().accept()
