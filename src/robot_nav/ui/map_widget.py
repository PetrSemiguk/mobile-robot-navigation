"""Interactive navigation map: shows obstacles, the inflated margin, the
planned path, the goal and the robot pose. Click to set a goal, or (in
obstacle mode) to toggle manual obstacle cells."""

import math

import numpy as np
from PyQt5.QtCore import QPointF, Qt, pyqtSignal
from PyQt5.QtGui import QBrush, QColor, QPainter, QPen, QPixmap, QPolygonF
from PyQt5.QtWidgets import QWidget

from ..config import RESOLUTION
from ..mapping import SceneMapper
from .style import COLOR_ACCENT, COLOR_SUCCESS


class MapWidget(QWidget):
    goalPicked = pyqtSignal(float, float)
    mapEdited = pyqtSignal()

    def __init__(self, parent=None):
        super().__init__(parent)
        self.size_m = 4.0
        self.center = (0.0, 0.0)
        self.auto_grid = None
        self.inflated = None
        self.grid_origin = (-2.0, -2.0)
        self.resolution_m = RESOLUTION
        self.grid_dim = 80
        self.manual = set()
        self.robot_pose = (0.0, 0.0, 0.0)
        self.goal = None
        self.path = []
        self.mode = 'goal'
        self._bg_cache = None
        self.setFixedSize(430, 430)
        self.setCursor(Qt.CrossCursor)

    def set_map(self, mapper: SceneMapper, inflated):
        self.auto_grid = mapper.grid
        self.inflated = inflated
        self.grid_origin = (float(mapper.origin[0]), float(mapper.origin[1]))
        self.resolution_m = mapper.resolution
        self.grid_dim = mapper.dim
        self.size_m = mapper.dim * mapper.resolution
        self.center = (self.grid_origin[0] + self.size_m / 2.0,
                       self.grid_origin[1] + self.size_m / 2.0)
        self._bg_cache = None
        self.update()

    def set_inflated(self, inflated):
        self.inflated = inflated
        self._bg_cache = None
        self.update()

    def set_mode(self, mode):
        self.mode = mode

    def set_robot_pose(self, x, y, theta):
        self.robot_pose = (x, y, theta)
        self.update()

    def set_goal(self, x, y):
        self.goal = (x, y)
        self.update()

    def set_path(self, path_world):
        self.path = path_world
        self.update()

    def clear_path(self):
        self.path = []
        self.goal = None
        self.update()

    def clear_manual(self):
        self.manual = set()
        self._bg_cache = None
        self.update()

    def world_to_pixel(self, x, y):
        w = self.width()
        ppm = w / self.size_m
        return (w / 2 + (x - self.center[0]) * ppm,
                w / 2 - (y - self.center[1]) * ppm)

    def pixel_to_world(self, px, py):
        w = self.width()
        ppm = w / self.size_m
        return ((px - w / 2) / ppm + self.center[0],
                (w / 2 - py) / ppm + self.center[1])

    def world_to_grid(self, x, y):
        c = int((x - self.grid_origin[0]) / self.resolution_m)
        r = int((y - self.grid_origin[1]) / self.resolution_m)
        return (max(0, min(self.grid_dim - 1, r)),
                max(0, min(self.grid_dim - 1, c)))

    def grid_to_world(self, r, c):
        return (self.grid_origin[0] + (c + 0.5) * self.resolution_m,
                self.grid_origin[1] + (r + 0.5) * self.resolution_m)

    def mousePressEvent(self, event):
        x, y = self.pixel_to_world(event.pos().x(), event.pos().y())
        if self.mode == 'goal':
            self.goalPicked.emit(x, y)
        else:
            key = self.world_to_grid(x, y)
            if key in self.manual:
                self.manual.discard(key)
            else:
                self.manual.add(key)
            self._bg_cache = None
            self.update()
            self.mapEdited.emit()

    def _render_background(self):
        w = self.width()
        img = QPixmap(w, w)
        img.fill(QColor("#0b0d11"))
        p = QPainter(img)
        cell_px = w / self.grid_dim
        if self.inflated is not None:
            p.setPen(Qt.NoPen)
            p.setBrush(QBrush(QColor(60, 66, 80)))
            rs, cs = np.nonzero(self.inflated & ~(self.auto_grid
                                                  if self.auto_grid is not None
                                                  else self.inflated))
            for r, c in zip(rs, cs):
                px, py = self.world_to_pixel(*self.grid_to_world(r, c))
                p.drawRect(int(px - cell_px / 2), int(py - cell_px / 2),
                           int(cell_px) + 1, int(cell_px) + 1)
        if self.auto_grid is not None:
            p.setBrush(QBrush(QColor(150, 156, 170)))
            rs, cs = np.nonzero(self.auto_grid)
            for r, c in zip(rs, cs):
                px, py = self.world_to_pixel(*self.grid_to_world(r, c))
                p.drawRect(int(px - cell_px / 2), int(py - cell_px / 2),
                           int(cell_px) + 1, int(cell_px) + 1)
        p.setBrush(QBrush(QColor("#7a2b2b")))
        for (r, c) in self.manual:
            px, py = self.world_to_pixel(*self.grid_to_world(r, c))
            p.drawRect(int(px - cell_px / 2), int(py - cell_px / 2),
                       int(cell_px) + 1, int(cell_px) + 1)
        pen = QPen(QColor("#1c2029"))
        pen.setWidth(1)
        p.setPen(pen)
        for i in range(9):
            g = int(w / 8 * i)
            p.drawLine(g, 0, g, w)
            p.drawLine(0, g, w, g)
        p.end()
        return img

    def paintEvent(self, event):
        painter = QPainter(self)
        painter.setRenderHint(QPainter.Antialiasing)
        if self._bg_cache is None:
            self._bg_cache = self._render_background()
        painter.drawPixmap(0, 0, self._bg_cache)

        if len(self.path) > 1:
            pen = QPen(QColor(COLOR_ACCENT))
            pen.setWidth(3)
            painter.setPen(pen)
            pts = [QPointF(*self.world_to_pixel(px, py))
                   for (px, py) in self.path]
            for i in range(len(pts) - 1):
                painter.drawLine(pts[i], pts[i + 1])

        if self.goal is not None:
            gx, gy = self.world_to_pixel(*self.goal)
            pen = QPen(QColor(COLOR_SUCCESS))
            pen.setWidth(2)
            painter.setPen(pen)
            r = 7
            painter.drawLine(int(gx - r), int(gy - r), int(gx + r), int(gy + r))
            painter.drawLine(int(gx - r), int(gy + r), int(gx + r), int(gy - r))

        rx, ry, rtheta = self.robot_pose
        px, py = self.world_to_pixel(rx, ry)
        size = 10
        a = -rtheta
        p1 = QPointF(px + size * math.cos(a), py + size * math.sin(a))
        p2 = QPointF(px + size * 0.6 * math.cos(a + 2.5),
                     py + size * 0.6 * math.sin(a + 2.5))
        p3 = QPointF(px + size * 0.6 * math.cos(a - 2.5),
                     py + size * 0.6 * math.sin(a - 2.5))
        painter.setPen(Qt.NoPen)
        painter.setBrush(QBrush(QColor(COLOR_ACCENT)))
        painter.drawPolygon(QPolygonF([p1, p2, p3]))
        painter.end()
