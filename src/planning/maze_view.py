"""BASE 좌표의 TCP와 공을 미로 위에 표시한다. 경로와 이동은 외부에서 결정한다."""

from itertools import pairwise

from PyQt5.QtCore import QPointF, QRectF, QSize, Qt, pyqtSignal
from PyQt5.QtGui import QColor, QPainter, QPen, QPixmap, QPolygonF
from PyQt5.QtWidgets import QWidget

from src.planning.maze import BALL_R, HARD_NODES, NODES, PITCH, SEEDS, SIZE, base_xy, entry_layout


UNIT = 20  # 그림 좌표계에서 스터드 1칸
SIDE = SIZE * UNIT
X0, Y0 = base_xy((0, 0))


def _point(uv):
    return QPointF(uv[0] * UNIT, SIDE - uv[1] * UNIT)


def _base_point(pose):
    return _point(((Y0 - pose[1]) / PITCH, (pose[0] - X0) / PITCH))


class MazeView(QWidget):
    picked = pyqtSignal(str)

    def __init__(self, parent=None):
        super().__init__(parent)
        self.setMinimumSize(260, 260)
        self.setMouseTracking(True)
        self.setAccessibleName("미로 목적지 선택")
        self.set_map(SEEDS[-1])

    def sizeHint(self):
        return QSize(430, 430)

    def set_map(self, seed, hard=False):
        self.nodes = HARD_NODES if hard else NODES
        self.walls = entry_layout(seed, hard)
        self.goal = "E5" if hard else "D4"
        self._centers = {k: _point(uv) for k, uv in self.nodes.items()}
        self._background = None
        self._hover = None
        self.set_state(current=None, target=None, route=[], tcp=None, ball=None, selectable=False)

    def set_state(self, *, current, target, route, tcp, ball, selectable):
        self.current, self.target, self.route = current, target, tuple(route)
        self.tcp, self.ball, self.selectable = tcp, ball, selectable
        if not selectable and self._hover:
            self._hover_at(None)
        self.update()

    def _geometry(self):
        length = min(self.width(), self.height())
        scale = length / (SIDE + 32)
        origin = QPointF((self.width() - length) / 2 + 28 * scale,
                         (self.height() - length) / 2 + 4 * scale)
        return origin, scale

    def center_for(self, name):
        origin, scale = self._geometry()
        return (origin + self._centers[name] * scale).toPoint()

    def _hit(self, pos):
        if self.selectable:
            origin, scale = self._geometry()
            q = (pos - origin) / scale
            for k, (u, v) in self.nodes.items():
                d = q - self._centers[k]
                # 고난도 7.5와 16.5의 통로 폭은 3칸, 나머지는 4칸이다.
                if abs(d.x()) < (2 - u % 1) * UNIT and abs(d.y()) < (2 - v % 1) * UNIT:
                    return k

    def _hover_at(self, name):
        if name != self._hover:
            self._hover = name
            self.setCursor(Qt.PointingHandCursor if name else Qt.ArrowCursor)
            self.setToolTip(name or "")
            self.update()

    def mouseMoveEvent(self, event):
        self._hover_at(self._hit(event.localPos()))

    def leaveEvent(self, event):
        self._hover_at(None)

    def mousePressEvent(self, event):
        if event.button() == Qt.LeftButton:
            name = self._hit(event.localPos())
            if name:
                self.picked.emit(name)

    def _draw_board(self, p):
        # 브릭과 눈금은 지도나 화면 크기가 바뀔 때만 다시 그린다.
        p.setRenderHint(QPainter.Antialiasing)
        for x, y, w, h in [(0, 0, SIZE, SIZE), *self.walls]:
            floor = w == SIZE
            if floor:
                face, rim, top = "#f1f5f4", "#dfe7e6", "#f9fbfa"
            elif x == 0 or y == 0 or x + w == SIZE or y + h == SIZE:
                face, rim, top = "#35536c", "#183247", "#4b6b84"
            elif w == h:
                face, rim, top = "#21435f", "#102d44", "#365d7a"
            else:
                face, rim, top = "#29658a", "#144567", "#3c7b9e"
            r = QRectF(x * UNIT, SIDE - (y + h) * UNIT, w * UNIT, h * UNIT)
            p.setPen(Qt.NoPen if floor else QPen(QColor("#14334e"), 1))
            p.setBrush(QColor(face))
            p.drawRoundedRect(r.adjusted(.45, .45, -.45, -.45), 2, 2)
            p.setPen(Qt.NoPen)
            for i in range(w):
                for j in range(h):
                    pt = _point((x + i + .5, y + j + .5))
                    p.setBrush(QColor(rim))
                    p.drawEllipse(pt + QPointF(0, 1.5), 5.9, 5.9)
                    p.setBrush(QColor(top))
                    p.drawEllipse(pt, 5.6, 5.6)

        font = p.font()
        font.setBold(True)
        font.setPixelSize(16)
        p.setFont(font)
        for name, pt in self._centers.items():
            p.setPen(QColor("#52677e"))
            if name[0] == "A":
                p.drawText(QRectF(-28, pt.y() - 12, 24, 24), Qt.AlignCenter, name[1])
            if name[1] == "1":
                p.drawText(QRectF(pt.x() - 12, SIDE + 1, 24, 24), Qt.AlignCenter, name[0])
            p.setPen(QPen(Qt.white, 2))
            p.setBrush(QColor("#7895aa"))
            p.drawEllipse(pt, 6, 6)

    def paintEvent(self, event):
        origin, scale = self._geometry()
        dpr = self.devicePixelRatioF()
        if self._background is None or self._cache_key != (self.size(), dpr):
            self._cache_key = self.size(), dpr
            self._background = QPixmap(self.size() * dpr)
            self._background.setDevicePixelRatio(dpr)
            self._background.fill(Qt.transparent)
            painter = QPainter(self._background)
            painter.translate(origin)
            painter.scale(scale, scale)
            self._draw_board(painter)
            painter.end()

        p = QPainter(self)
        p.drawPixmap(0, 0, self._background)
        p.setRenderHint(QPainter.Antialiasing)
        p.translate(origin)
        p.scale(scale, scale)
        radius = BALL_R * UNIT / PITCH
        if len(self.route) > 1:
            path = QPolygonF([self._centers[k] for k in self.route])
            orange = QColor("#ed620d")
            for color, width in ((QColor(255, 207, 132, 150), 2 * radius), (orange, 6)):
                p.setPen(QPen(color, width, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin))
                p.drawPolyline(path)
            p.setPen(QPen(orange, 3))
            p.setBrush(Qt.white)
            for k in self.route[1:-1]:
                p.drawEllipse(self._centers[k], 6, 6)
            p.setPen(Qt.NoPen)
            p.setBrush(orange)
            for a, b in pairwise(path):
                mid = (a + b) / 2
                d = (b - a) * (10 / (b - a).manhattanLength())
                v = QPointF(-d.y(), d.x())
                p.drawPolygon(QPolygonF([mid + d, mid - d + v, mid - d - v]))

        font = p.font()
        font.setBold(True)
        font.setPixelSize(19)
        p.setFont(font)
        for key, color, text in (("A1", "#008465", "S"), (self.goal, "#d8364c", "G")):
            pt = self._centers[key]
            p.setPen(QPen(Qt.white, 3))
            p.setBrush(QColor(color))
            p.drawEllipse(pt, 18, 18)
            p.setPen(Qt.white)
            p.drawText(QRectF(pt.x() - 18, pt.y() - 18, 36, 36), Qt.AlignCenter, text)
        if self._hover:
            pt = self._centers[self._hover]
            p.setPen(QPen(QColor("#2364e8"), 2))
            p.setBrush(QColor(35, 100, 232, 32))
            p.drawRoundedRect(QRectF(pt.x() - 27, pt.y() - 27, 54, 54), 10, 10)
        if self.target:
            p.setPen(QPen(QColor("#d8364c"), 3, Qt.DashLine))
            p.setBrush(QColor(216, 54, 76, 16))
            p.drawEllipse(self._centers[self.target], 27, 27)

        p.setClipRect(QRectF(0, 0, SIDE, SIDE))
        if self.ball is not None:
            p.setPen(QPen(QColor("#9639b5"), 3))
            p.setBrush(QColor(165, 66, 203, 36))
            p.drawEllipse(_base_point(self.ball), radius, radius)
        if self.tcp is not None or self.current:
            pt = _base_point(self.tcp) if self.tcp is not None else self._centers[self.current]
            p.setPen(QPen(Qt.white, 2.5))
            p.setBrush(QColor("#1758d6"))
            p.drawEllipse(pt, 8, 8)
