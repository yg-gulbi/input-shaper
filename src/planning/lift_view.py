"""고정점에서 A1을 바라본 이송 단면. 줄은 중간을 생략해 높이 변화를 강조한다."""

from math import dist

from PyQt5.QtCore import QPointF, QRectF, QSize, Qt
from PyQt5.QtGui import QColor, QPainter, QPainterPath, QPen, QPolygonF
from PyQt5.QtWidgets import QWidget

from src.planning.maze import BALL_R


class LiftView(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(285, 125)
        self.setAccessibleName("공을 들어 미로 입구에 배치하는 단면도")
        self.fixed = None

    def sizeHint(self):
        return QSize(400, 150)

    def set_state(self, *, fixed, entrance, support, ball, high, run_z, length, phase,
                  block_height=25., gripped=False):
        self.fixed, self.entrance = fixed, entrance
        self.support, self.ball = support, ball
        self.high, self.run_z, self.length, self.phase = high, run_z, length, phase
        self.block_height, self.gripped = block_height, gripped
        self.update()

    def paintEvent(self, event):
        if self.fixed is None:
            return
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        p.setPen(QPen(QColor("#e2eaf6"), 1))
        p.setBrush(QColor("#f6f9fe"))
        p.drawRoundedRect(QRectF(.5, .5, w - 1, h - 1), 10, 10)
        left, right, floor = max(45, w * .19), w - max(79, w * .23), h - 26
        x, y, z = self.fixed
        dx, dy = self.entrance[0] - x, self.entrance[1] - y
        scale = min(1.35, (h - 75) / max(self.high + BALL_R, self.block_height))

        def height(z_mm):
            return floor - z_mm * scale

        def project(pose):
            f = ((pose[0] - x) * dx + (pose[1] - y) * dy) / max(dx*dx + dy*dy, 1e-9)
            return left + (right - left) * f

        def caption(cx, cy, text, color="#455f7d"):
            p.setPen(QColor(color))
            p.drawText(QRectF(cx - 75, cy - 10, 150, 20), Qt.AlignCenter, text)

        font = p.font()
        font.setPixelSize(12 if w >= 350 else 11)
        font.setBold(True)
        p.setFont(font)
        # 블록은 통로 바깥의 눈금으로만 표시한다. 입구까지 수평 이송한다.
        p.setPen(QPen(QColor("#93a7c3"), 2))
        p.drawLine(QPointF(12, floor), QPointF(w - 12, floor))
        tick = w - 27
        level = height(self.block_height)
        p.setPen(QPen(QColor("#607d99"), 1.5))
        p.drawLine(QPointF(tick, level), QPointF(tick, floor))
        for y_tick in (level, floor):
            p.drawLine(QPointF(tick - 7, y_tick), QPointF(tick + 7, y_tick))
        caption(tick, level - 28, "1단")
        caption(tick, level - 13, f"{self.block_height:g} mm")

        top = height(self.high)
        route = [QPointF(left, height(z)), QPointF(left, top), QPointF(right, top)]
        p.setPen(QPen(QColor("#8aa3c4"), 2, Qt.DashLine))
        p.drawPolyline(QPolygonF(route))
        p.setBrush(Qt.white)
        p.setPen(QPen(QColor("#7895ba"), 2))
        for point in route[1:]:
            p.drawEllipse(point, 3.5, 3.5)
        p.drawLine(route[0] - QPointF(4, 0), route[0] + QPointF(4, 0))
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#5479aa"))
        middle = (left + right) / 2
        p.drawPolygon(QPolygonF([QPointF(middle - 5, top - 6), QPointF(middle + 5, top),
                                 QPointF(middle - 5, top + 6)]))
        caption(left, h - 13, f"시작 Z {z:g}")
        caption(right, h - 13, f"A1 Z {self.run_z:g}", "#008064")
        # 공의 평탄부에서 중심까지의 높이는 반지름이 아니라 초기 중심 높이 z이다.
        clearance = max(0., self.ball[2] - z)
        caption(middle, h - 13, f"밑면 {clearance:.1f} mm", "#2259ab")

        # 단면에 보이지 않는 횡방향 정렬 오차도 수치에는 반영한다.
        slack = max(0., self.length - dist(self.support[:3], self.ball[:3]))
        if self.phase == "XY 정렬":
            caption(middle + 22, 36, f"XY 간격  {dist(self.support[:2], self.ball[:2]):.1f} mm")
        elif self.phase == "줄 펴기":
            caption(middle + 22, 36, f"줄 여유  {slack:.1f} mm")

        ball = QPointF(project(self.ball), height(self.ball[2]))
        radius = BALL_R * scale
        gap = min(top - 32, max(radius + 14, self.length * scale))
        support_y = height(self.support[2] - self.length) - gap
        handle = QPointF(project(self.support), min(ball.y() - radius - 10, support_y))
        line = QPainterPath(handle)
        mid = (handle + ball - QPointF(0, radius)) / 2
        line.quadTo((handle + ball) / 2 + QPointF(min(22, slack * 3), 0), ball)
        p.setPen(QPen(QColor("#415773"), 1.8))
        p.setBrush(Qt.NoBrush)
        p.drawPath(line)
        if gap < self.length * scale and slack < .1:
            for shift in (-2, 2):
                p.drawLine(mid + QPointF(-4, shift + 2), mid + QPointF(4, shift - 2))
        # 파지 전에도 손잡이와 줄은 제자리에 둔다. 집게의 폭과 색으로 파지를 구분한다.
        p.setPen(Qt.NoPen)
        p.setBrush(QColor("#1c3555"))
        p.drawRoundedRect(QRectF(handle.x() - 9, handle.y() - 12, 18, 12), 3, 3)
        waiting = self.phase == "파지 확인 대기"
        grip_color = "#008064" if self.gripped else "#b65b00" if waiting else "#2364e8"
        grip_width = 9 if self.gripped or waiting else 16
        grip_y = handle.y() - (7 if self.phase == "파지 대기" else 0)
        p.setBrush(QColor(grip_color))
        p.drawRoundedRect(QRectF(handle.x() - 22, grip_y - 23, 44, 7), 2, 2)
        for x_jaw in (handle.x() - grip_width - 5, handle.x() + grip_width):
            p.drawRoundedRect(QRectF(x_jaw, grip_y - 18, 5, 17), 2, 2)
        caption(handle.x() + 40, grip_y - 17, "파지" if self.gripped else "닫힘" if waiting else "열림", grip_color)

        # 모형의 구 아랫부분을 잘라 실제 평탄부와 바닥의 간격을 유지한다.
        p.setClipRect(QRectF(0, 0, w, height(clearance)))
        p.setBrush(QColor("#953bb4"))
        p.setPen(Qt.NoPen)
        p.drawEllipse(ball, radius, radius)
        p.setBrush(QColor(255, 255, 255, 125))
        p.drawEllipse(ball - QPointF(radius * .32, radius * .32), radius * .2, radius * .2)
