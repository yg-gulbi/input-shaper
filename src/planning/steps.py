"""자동·수동 패널이 공유하는 진행 표시. 동작은 각 패널의 버튼에서만 시작한다."""
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QHBoxLayout, QLabel, QWidget


class StepBar(QWidget):
    def __init__(self, *names):
        super().__init__()
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(5)
        self.names = names
        self.labels = []
        self.current = self.action = None
        for _ in names:
            item = QLabel()
            item.setAlignment(Qt.AlignCenter)
            item.setFixedHeight(34)
            layout.addWidget(item, 1)
            self.labels.append(item)

    def show_step(self, number, *, action=None, blocked=False, complete=False):
        """1부터 시작한다. 오류가 나면 해당 단계에 멈추고 복구 버튼을 강조한다."""
        if action is not self.action:
            for b in (self.action, action):
                if b is not None:
                    b.setProperty("nextAction", b is action)
                    b.style().unpolish(b)
                    b.style().polish(b)
                    b.update()
            self.action = action
        self.current = number
        for i, (item, name) in enumerate(zip(self.labels, self.names), 1):
            prefix, bg, fg = str(i), "#e2e9f3", "#50627a"
            if i < number or complete:
                prefix, bg, fg = "✓", "#d5efe9", "#116859"
            elif i == number:
                if blocked:
                    prefix, bg, fg = f"{i} !", "#ffe1ce", "#962f10"
                else:
                    bg, fg = "#174daa", "white"
            item.setText(f"{prefix}   {name}")
            item.setStyleSheet(f"background:{bg};color:{fg};border-radius:7px;font-weight:600;")
