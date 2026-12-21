"""목표 속도, 셰이퍼를 거친 명령 속도, 제어기 피드백으로 계산한 실제 속도를 시간축에 겹쳐 그린다."""

from math import dist, floor, log10

from PyQt5.QtCore import QPointF, QRectF, Qt, QTimer
from PyQt5.QtGui import QColor, QPainter, QPainterPath, QPen, QPolygonF
from PyQt5.QtWidgets import QWidget

WINDOW_S = 12.0
GAP_S = 0.5   # 이보다 긴 간격은 다른 이동으로 보고 선을 잇지 않는다.
TARGET_COLOR, CMD_COLOR, ACT_COLOR = "#8193ac", "#2364e8", "#e07b16"


def nice_step(span, ticks=4):
    raw = max(span, 1e-6) / ticks
    unit = 10 ** floor(log10(raw))
    return next(n * unit for n in (1, 2, 5, 10) if n * unit >= raw)


class SpeedSeries:
    """연속한 위치 샘플의 차분으로 속력을 구한다."""

    def __init__(self):
        self.points = []   # (t, mm/s) 또는 None(끊김)
        self.last = None

    def add(self, t, pose):
        if self.last is not None:
            t0, p0 = self.last
            dt = t - t0
            if 0 < dt <= GAP_S:
                self.points.append((t0 + dt / 2, dist(pose[:3], p0[:3]) / dt))
            elif dt > GAP_S:
                self.points.append(None)
        self.last = (t, tuple(pose[:3]))

    def trim(self, cut):
        while self.points and (self.points[0] is None or self.points[0][0] < cut):
            self.points.pop(0)

    def latest(self):
        return next((p[1] for p in reversed(self.points) if p is not None), None)


class TrackPlot(QWidget):
    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(250, 180)
        # 10 ms 명령 스레드와 GIL을 다투지 않도록 샘플마다 그리지 않고 100 ms마다 한 번 그린다.
        self.dirty = False
        self.timer = QTimer(self)
        self.timer.setInterval(100)
        self.timer.timeout.connect(self._refresh)
        self.timer.start()
        self.clear()

    def _refresh(self):
        if self.dirty:
            self.dirty = False
            self.update()

    def clear(self):
        self.command, self.actual = SpeedSeries(), SpeedSeries()
        self.target = []   # (t, mm/s) 계단
        self.t0 = None
        self.update()

    def _time(self, t):
        if self.t0 is None:
            self.t0 = t
        return t - self.t0

    def set_target(self, t, speed):
        """버튼을 누른 순간 설정 속도, 놓은 순간 0."""
        self.target.append((self._time(t), speed))
        self._trim()
        self.dirty = True

    def add_sample(self, sample):
        """sample = ("cmd" | "fb", monotonic 시각, pose)"""
        kind, t, pose = sample
        (self.command if kind == "cmd" else self.actual).add(self._time(t), pose)
        self._trim()
        self.dirty = True

    def _latest_t(self):
        times = [p[0] for s in (self.command, self.actual) for p in s.points[-1:] if p is not None]
        times += [t for t, _ in self.target[-1:]]
        return max(times, default=0.0)

    def _trim(self):
        cut = self._latest_t() - WINDOW_S * 2
        self.command.trim(cut)
        self.actual.trim(cut)
        while len(self.target) > 1 and self.target[1][0] < cut:
            self.target.pop(0)

    def paintEvent(self, event):
        p = QPainter(self)
        p.setRenderHint(QPainter.Antialiasing)
        w, h = self.width(), self.height()
        box = QPainterPath()
        box.addRoundedRect(QRectF(0.5, 0.5, w - 1, h - 1), 12, 12)
        p.fillPath(box, QColor("#f7faff"))
        p.setPen(QPen(QColor("#dce5ef"), 1))
        p.drawPath(box)
        font = p.font()
        font.setPixelSize(11)
        p.setFont(font)

        t1 = max(self._latest_t(), WINDOW_S)
        t0 = t1 - WINDOW_S
        rect = QRectF(48, 30, w - 60, h - 54)
        speeds = [v for _, v in self.target] + [q[1] for s in (self.command, self.actual)
                                                  for q in s.points if q is not None and q[0] >= t0]
        top = max(speeds + [5.0]) * 1.2

        def tx(t):
            return rect.left() + (t - t0) / (t1 - t0) * rect.width()

        def ty(v):
            return rect.bottom() - v / top * rect.height()

        step = nice_step(top)
        v = 0.0
        while v <= top + 1e-9:
            y = ty(v)
            p.setPen(QPen(QColor("#bfcee2" if v == 0 else "#e3ebf6"), 1))
            p.drawLine(QPointF(rect.left(), y), QPointF(rect.right(), y))
            p.setPen(QColor("#6a7f99"))
            p.drawText(QRectF(2, y - 8, rect.left() - 6, 16), Qt.AlignRight | Qt.AlignVCenter, f"{v:g}")
            v += step
        p.drawText(QRectF(2, rect.top() - 22, 80, 14), Qt.AlignLeft, "mm/s")
        tstep = nice_step(WINDOW_S, 6)
        t = floor(t0 / tstep) * tstep
        while t <= t1 + 1e-9:
            if t >= t0:
                p.drawText(QRectF(tx(t) - 20, h - 20, 40, 14), Qt.AlignCenter, f"{t:g}s")
            t += tstep

        p.save()
        p.setClipRect(rect.adjusted(-4, -6, 4, 4))
        # 목표: 계단
        if self.target:
            pts = []
            for i, (t, v) in enumerate(self.target):
                if pts:
                    pts.append(QPointF(tx(t), pts[-1].y()))
                pts.append(QPointF(tx(t), ty(v)))
            pts.append(QPointF(tx(t1), pts[-1].y()))
            p.setPen(QPen(QColor(TARGET_COLOR), 2, Qt.DashLine))
            p.drawPolyline(QPolygonF(pts))

        def draw(series, color, dots):
            run = []
            runs = [run]
            for q in series.points:
                if q is None:
                    run = []
                    runs.append(run)
                elif q[0] >= t0 - 1:
                    run.append(QPointF(tx(q[0]), ty(q[1])))
            for r in runs:
                if len(r) > 1:
                    p.setPen(QPen(QColor(color), 1.4 if dots else 2.4, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
                    p.drawPolyline(QPolygonF(r))
                if dots:
                    p.setPen(QPen(QColor(color), 1.2))
                    p.setBrush(Qt.white)
                    for pt in r:
                        p.drawEllipse(pt, 3, 3)

        draw(self.command, CMD_COLOR, False)
        draw(self.actual, ACT_COLOR, True)
        p.restore()

        # 범례와 현재값
        x = rect.left()
        for color, text, style in ((TARGET_COLOR, "목표", Qt.DashLine), (CMD_COLOR, "명령 (셰이퍼 적용)", Qt.SolidLine),
                                   (ACT_COLOR, "실제 (피드백)", None)):
            if style is None:
                p.setPen(QPen(QColor(color), 1.2))
                p.setBrush(Qt.white)
                p.drawEllipse(QPointF(x + 8, 12), 3, 3)
            else:
                p.setPen(QPen(QColor(color), 2.2, style))
                p.drawLine(QPointF(x, 12), QPointF(x + 16, 12))
            p.setPen(QColor("#405976"))
            width = p.fontMetrics().horizontalAdvance(text)
            p.drawText(QRectF(x + 20, 4, width + 4, 16), Qt.AlignLeft | Qt.AlignVCenter, text)
            x += width + 36
        goal = self.target[-1][1] if self.target else None
        actual = self.actual.latest()
        parts = []
        if goal is not None:
            parts.append(f"목표 {goal:.1f}")
        parts.append("실제 —" if actual is None else f"실제 {actual:.1f}")
        bold = p.font()
        bold.setBold(True)
        p.setFont(bold)
        p.setPen(QColor("#215abe"))
        p.drawText(QRectF(x, 4, rect.right() - x, 16), Qt.AlignRight | Qt.AlignVCenter, " · ".join(parts) + " mm/s")
