"""Lightweight 2D Side-View (R-Z plane) kinematic preview widget for SAPS 6-DOF arm."""

import math
from typing import List, Optional, Tuple

from PyQt5.QtCore import QPointF, Qt
from PyQt5.QtGui import QBrush, QColor, QFont, QPainter, QPen
from PyQt5.QtWidgets import QWidget


class ArmView2D(QWidget):
    """Draws the 6-DOF arm in its radial-vertical (R-Z) plane matching saps_robot.xacro."""

    BASE_X = 0.095
    Z_J2 = 0.230
    L2 = 0.200
    L3 = 0.200
    L4 = 0.100
    L5 = 0.188

    def __init__(self, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self.setMinimumHeight(130)
        self.setMaximumHeight(165)
        self._q_deg: List[float] = [0.0] * 6
        self._target_rz: Optional[Tuple[float, float]] = None

    def set_joints_deg(self, q_deg: List[float]) -> None:
        if len(q_deg) >= 6:
            self._q_deg = list(q_deg[:6])
            self.update()

    def set_target_xyz(self, x: float, y: float, z: float) -> None:
        r = math.hypot(x - self.BASE_X, y)
        self._target_rz = (r, z)
        self.update()

    def _compute_rz_points(self) -> List[Tuple[float, float]]:
        a2 = math.radians(self._q_deg[1])
        a3 = a2 + math.radians(self._q_deg[2])
        a4 = a3 + math.radians(self._q_deg[3])
        a5 = a4 + math.radians(self._q_deg[4])

        p0 = (0.0, self.Z_J2)
        p1 = (p0[0] + self.L2 * math.sin(a2), p0[1] + self.L2 * math.cos(a2))
        p2 = (p1[0] + self.L3 * math.sin(a3), p1[1] + self.L3 * math.cos(a3))
        p3 = (p2[0] + self.L4 * math.sin(a4), p2[1] + self.L4 * math.cos(a4))
        p4 = (p3[0] + self.L5 * math.sin(a5), p3[1] + self.L5 * math.cos(a5))
        return [p0, p1, p2, p3, p4]

    def paintEvent(self, event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)

        w = self.width()
        h = self.height()

        # Background
        painter.fillRect(0, 0, w, h, QColor('#161b22'))
        painter.setPen(QPen(QColor('#21262d'), 1))
        painter.drawRoundedRect(0, 0, w - 1, h - 1, 5, 5)

        # Origin & scale (fit R in [-0.35, 0.80], Z in [0.0, 1.00])
        scale = min((w - 50) / 1.10, (h - 24) / 1.02)
        ox = w * 0.30
        oy = h - 16.0

        def to_px(r_val: float, z_val: float) -> QPointF:
            return QPointF(ox + r_val * scale, oy - z_val * scale)

        # Ground line & Z axis
        painter.setPen(QPen(QColor('#30363d'), 1))
        painter.drawLine(12, int(oy), w - 12, int(oy))

        dash_pen = QPen(QColor('#30363d'), 1, Qt.DashLine)
        painter.setPen(dash_pen)
        painter.drawLine(int(ox), 10, int(ox), int(oy))

        # Axis labels
        painter.setFont(QFont('Monospace', 9))
        painter.setPen(QColor('#8b949e'))
        painter.drawText(w - 30, int(oy) - 4, 'R')
        painter.drawText(int(ox) + 5, 18, 'Z')
        painter.drawText(10, 18, f'J1 Yaw: {self._q_deg[0]:+.1f}°')

        # Base pedestal
        base_top = to_px(0.0, self.Z_J2)
        painter.setPen(Qt.NoPen)
        painter.setBrush(QBrush(QColor('#30363d')))
        painter.drawRoundedRect(
            int(ox - 16), int(oy - 10), 32, 10, 2, 2
        )
        painter.setPen(QPen(QColor('#484f58'), 4, Qt.SolidLine, Qt.RoundCap))
        painter.drawLine(QPointF(ox, oy - 8), base_top)

        # Optional IK Target marker
        if self._target_rz is not None:
            tp = to_px(*self._target_rz)
            painter.setPen(QPen(QColor('#f0b429'), 1.5))
            painter.setBrush(Qt.NoBrush)
            painter.drawEllipse(tp, 6, 6)
            painter.drawLine(QPointF(tp.x() - 4, tp.y()), QPointF(tp.x() + 4, tp.y()))
            painter.drawLine(QPointF(tp.x(), tp.y() - 4), QPointF(tp.x(), tp.y() + 4))

        # Arm Links
        pts = [to_px(r, z) for r, z in self._compute_rz_points()]
        link_pen = QPen(QColor('#58a6ff'), 4, Qt.SolidLine, Qt.RoundCap, Qt.RoundJoin)
        painter.setPen(link_pen)
        for i in range(len(pts) - 1):
            painter.drawLine(pts[i], pts[i + 1])

        # Joint circles & TCP highlight
        for idx, pt in enumerate(pts):
            is_tcp = idx == len(pts) - 1
            painter.setPen(QPen(QColor('#0d1117'), 1.5))
            painter.setBrush(QBrush(QColor('#3fb950' if is_tcp else '#f0f6fc')))
            radius = 4.5 if is_tcp else 3.2
            painter.drawEllipse(pt, radius, radius)

        painter.end()
