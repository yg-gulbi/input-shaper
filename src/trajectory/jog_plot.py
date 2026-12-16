"""시작점 기준 수평 이동 궤적. 오른쪽과 전진 방향이 각각 화면의 +X와 위쪽이다."""

from math import floor, log10

from PyQt5.QtCore import QPointF, QRectF, Qt
from PyQt5.QtGui import QColor, QPainter, QPainterPath, QPen, QPolygonF
from PyQt5.QtWidgets import QWidget


class JogPlot(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(250, 190)
        self.set_path([])

    def set_path(self, points):
        self.points = list(points) or [(0.0, 0.0)]
        self.update()

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        box = QPainterPath()
        box.addRoundedRect(QRectF(0.5, 0.5, w - 1, h - 1), 12, 12)
        p.fillPath(box, QColor("#f7faff"))
        p.setClipPath(box)

        # 등방 축척을 유지하고 궤적이 초기 표시 범위를 벗어날 때만 축소한다.
        xs, ys = zip(*self.points)
        scale = min((w - 88) / max(100, 2 * max(map(abs, xs))),
                    (h - 88) / max(100, 2 * max(map(abs, ys))))
        unit = 10 ** floor(log10(20 / scale))
        step = next(n * unit for n in (1, 2, 5, 10) if n * unit * scale >= 20)
        pitch = step * scale
        origin = QPointF(w / 2, h / 2)
        for i in range(-int(max(w, h) / (2 * pitch)), int(max(w, h) / (2 * pitch)) + 1):
            x, y = w / 2 + i * pitch, h / 2 + i * pitch
            p.setPen(QPen(QColor("#e3ebf6" if i else "#bfcee2"), 1))
            p.drawLine(QPointF(x, 0), QPointF(x, h))
            p.drawLine(QPointF(0, y), QPointF(w, y))
        p.setPen(QPen(QColor("#dce5ef"), 1))
        p.drawPath(box)

        font = p.font()
        font.setPixelSize(12)
        font.setBold(True)
        p.setFont(font)
        for x, y, label in ((w/2, 17, "전진"), (w/2, h-17, "후진"), (17, h/2, "좌"), (w-17, h/2, "우")):
            rect = QRectF(x - 16, y - 10, 32, 20)
            p.fillRect(rect, QColor("#f7faff"))
            p.setPen(QColor("#405976"))
            p.drawText(rect, Qt.AlignCenter, label)
        p.fillRect(QRectF(8, h - 28, pitch + 67, 20), QColor("#f7faff"))
        p.drawLine(14, h - 17, 14 + round(pitch), h - 17)
        for x in (14, 14 + round(pitch)):
            p.drawLine(x, h - 20, x, h - 14)
        p.drawText(21 + round(pitch), h - 13, f"{step:g} mm")

        line = QPolygonF([origin + QPointF(x * scale, -y * scale) for x, y in self.points])
        blue = QColor("#2364e8")
        p.setPen(QPen(blue, 3, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
        p.drawPolyline(line)
        p.setBrush(Qt.white)
        p.setPen(QPen(QColor("#576f8e"), 2))
        p.drawEllipse(origin, 5, 5)
        here = line[-1]
        p.setPen(Qt.NoPen)
        p.setBrush(QColor(35, 100, 232, 35))
        p.drawEllipse(here, 14, 14)
        p.setPen(QPen(blue, 1.5))
        for v in (QPointF(1, 0), QPointF(-1, 0), QPointF(0, 1), QPointF(0, -1)):
            p.drawLine(here + v * 11, here + v * 17)
        p.setPen(QPen(Qt.white, 2))
        p.setBrush(blue)
        p.drawEllipse(here, 7, 7)
