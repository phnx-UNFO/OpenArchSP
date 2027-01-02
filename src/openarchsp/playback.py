"""Playback scale and smooth wheel angles for route playback."""

from __future__ import annotations

import math
from bisect import bisect_right
from dataclasses import dataclass

from PySide6.QtCore import QPointF, QRectF, QSize, Qt, Signal
from PySide6.QtGui import QFont, QPainter, QPen, QPolygonF
from PySide6.QtWidgets import QSizePolicy, QToolTip, QWidget

from openarchsp import theme
from openarchsp.placement import END_WAYPOINT_COLOR, START_WAYPOINT_COLOR, STOP_WAYPOINT_COLOR, motion_direction


@dataclass(frozen=True)
class ScaleMark:
    frame: int
    label: str
    kind: str  # "start", "end", "stop" or "through"


class PlaybackScale(QWidget):
    """A timeline of the route, with a thick tick at every waypoint.

    Clicking or dragging along the scale moves the vehicle; a click near a
    waypoint tick snaps to that waypoint.
    """

    seek = Signal(int)

    SNAP_PX = 7

    def __init__(self, parent=None) -> None:
        super().__init__(parent)
        self.count = 0
        self.position = 0
        self.marks: list[ScaleMark] = []
        self.setMouseTracking(True)
        self.setMinimumWidth(180)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.setAccessibleName("Playback scale")
        self.setToolTip("Click or drag to move the vehicle; click a waypoint tick to go to that waypoint")

    def sizeHint(self) -> QSize:
        return QSize(240, 46)

    def set_timeline(self, count: int, marks: list[ScaleMark]) -> None:
        self.count = max(0, count)
        self.marks = marks
        self.position = min(self.position, max(0, self.count - 1))
        self.update()

    def set_position(self, frame: int) -> None:
        if frame != self.position:
            self.position = frame
            self.update()

    # Geometry --------------------------------------------------------------

    def _track(self) -> QRectF:
        return QRectF(10, 20, max(1.0, self.width() - 20), 0)

    def _x(self, frame: int) -> float:
        track = self._track()
        return track.left() + track.width() * frame / max(1, self.count - 1)

    def _frame_at(self, x: float) -> int:
        track = self._track()
        t = (x - track.left()) / max(1.0, track.width())
        return round(max(0.0, min(1.0, t)) * max(0, self.count - 1))

    def _mark_near(self, x: float) -> ScaleMark | None:
        near = [(abs(self._x(m.frame) - x), m) for m in self.marks]
        near = [(d, m) for d, m in near if d <= self.SNAP_PX]
        return min(near, key=lambda pair: pair[0])[1] if near else None

    # Events ----------------------------------------------------------------

    def mousePressEvent(self, event) -> None:
        if self.count and event.button() == Qt.MouseButton.LeftButton:
            x = event.position().x()
            mark = self._mark_near(x)
            self.seek.emit(mark.frame if mark else self._frame_at(x))
            event.accept()

    def mouseMoveEvent(self, event) -> None:
        x = event.position().x()
        mark = self._mark_near(x)
        self.setCursor(Qt.CursorShape.PointingHandCursor if mark else Qt.CursorShape.ArrowCursor)
        if mark is not None:
            QToolTip.showText(event.globalPosition().toPoint(), mark.label, self)
        if self.count and event.buttons() & Qt.MouseButton.LeftButton:
            self.seek.emit(self._frame_at(x))

    # Painting --------------------------------------------------------------

    def paintEvent(self, _event) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        track = self._track()
        y = track.top()
        enabled = self.count > 1
        base = theme.tone("#7d878f" if enabled else "#4a5157")
        painter.setPen(QPen(base, 2))
        painter.drawLine(QPointF(track.left(), y), QPointF(track.right(), y))
        if enabled:
            # Fine ticks: forty steps along the route.
            painter.setPen(QPen(theme.tone("#5d666d"), 1))
            for step in range(41):
                x = track.left() + track.width() * step / 40
                h = 4 if step % 5 else 6
                painter.drawLine(QPointF(x, y - h), QPointF(x, y + h))
            colors = {"start": START_WAYPOINT_COLOR, "end": END_WAYPOINT_COLOR,
                      "stop": STOP_WAYPOINT_COLOR, "through": "#d8dde3"}
            font = QFont(self.font())
            font.setPointSizeF(7.5)
            painter.setFont(font)
            for mark in self.marks:
                x = self._x(mark.frame)
                color = theme.tone(colors.get(mark.kind, "#d8dde3"))
                tick = QPen(color, 3.2)
                tick.setCapStyle(Qt.PenCapStyle.FlatCap)
                painter.setPen(tick)
                painter.drawLine(QPointF(x, y - 10), QPointF(x, y + 10))
                painter.setPen(color)
                number = mark.label.split()[-1] if mark.label else ""
                painter.drawText(QRectF(x - 12, y + 11, 24, 12), Qt.AlignmentFlag.AlignHCenter, number)
            # Current position.
            x = self._x(self.position)
            handle = QPolygonF([QPointF(x, y - 3), QPointF(x - 6, y - 14), QPointF(x + 6, y - 14)])
            painter.setPen(Qt.PenStyle.NoPen)
            painter.setBrush(theme.tone("#8fcbb7"))
            painter.drawPolygon(handle)
            painter.setPen(QPen(theme.tone("#8fcbb7"), 1.4))
            painter.drawLine(QPointF(x, y - 3), QPointF(x, y + 8))
        painter.end()


def driven_wheel_angles(result) -> list[tuple[float, float]]:
    """Left and right road-wheel angles at each pose while the vehicle is moving.

    The last pose may hold an angle set after the vehicle has stopped, so it is
    shown with the angle it arrives with.
    """
    angles = list(result.front_wheel_angles_deg)
    if len(angles) > 1:
        angles[-1] = angles[-2]
    return angles


def angles_at(angles, u: float) -> tuple[float, float]:
    """Left and right wheel angles at fractional pose position ``u``."""
    low = max(0, min(int(u), len(angles) - 1))
    before, after = angles[low], angles[min(low + 1, len(angles) - 1)]
    return tuple(a + (b - a) * (u - low) for a, b in zip(before, after))


def interpolated_poses(result, u: float):
    """Each unit's (reference point, heading) at fractional pose position ``u``."""
    last = len(result.steer_axle_path) - 1
    u = max(0.0, min(float(u), float(last)))
    i = min(int(math.floor(u)), max(0, last - 1))
    t = u - i
    j = min(i + 1, last)
    poses = []
    for unit in result.units:
        (x0, y0), (x1, y1) = unit.reference_points[i], unit.reference_points[j]
        h0, h1 = unit.headings_rad[i], unit.headings_rad[j]
        dh = math.atan2(math.sin(h1 - h0), math.cos(h1 - h0))
        poses.append(((x0 + (x1 - x0) * t, y0 + (y1 - y0) * t), h0 + dh * t))
    return poses


def _travelled(route) -> list[float]:
    """Distance along ``route`` at each of its points."""
    along = [0.0]
    for first, second in zip(route, route[1:]):
        along.append(along[-1] + math.dist(first, second))
    return along


def position_on_route(result, fraction: float) -> float:
    """Fractional pose position a share ``fraction`` of the way along the driven route."""
    along = _travelled(result.steer_axle_path)
    target = max(0.0, min(1.0, fraction)) * along[-1]
    index = max(0, min(bisect_right(along, target) - 1, len(along) - 2))
    step = along[index + 1] - along[index]
    return index + (min(1.0, (target - along[index]) / step) if step > 1e-12 else 0.0)


def nearest_on_route(route, point) -> tuple[float, float]:
    """(share of the way along, distance away) of the spot on ``route`` nearest ``point``."""
    along = _travelled(route)
    best, station = math.inf, 0.0
    for index, ((x0, y0), (x1, y1)) in enumerate(zip(route, route[1:])):
        dx, dy = x1 - x0, y1 - y0
        t = min(1.0, max(0.0, ((point[0] - x0) * dx + (point[1] - y0) * dy) / max(dx * dx + dy * dy, 1e-12)))
        away = math.dist(point, (x0 + dx * t, y0 + dy * t))
        if away < best:
            best, station = away, along[index] + (along[index + 1] - along[index]) * t
    return (station / along[-1] if along[-1] > 0 else 0.0), best


@dataclass(frozen=True)
class RoutePose:
    """How the vehicle stands at one spot on its route."""

    distance_m: float
    poses: list                       # each unit's (reference point, heading)
    wheel_angles: tuple[float, float]  # left and right steer wheels, degrees
    direction: float                  # 1 driving forward, -1 reversing

    @property
    def heading_deg(self) -> float:
        return math.degrees(self.poses[0][1]) % 360.0

    @property
    def steer_deg(self) -> float:
        return sum(self.wheel_angles) / 2


def route_pose(result, fraction: float) -> RoutePose:
    u = position_on_route(result, fraction)
    last = len(result.steer_axle_path) - 1
    lead = result.units[0]
    return RoutePose(
        max(0.0, min(1.0, fraction)) * _travelled(result.steer_axle_path)[-1],
        interpolated_poses(result, u),
        angles_at(result.front_wheel_angles_deg, u),
        motion_direction(lead.reference_points, lead.headings_rad, min(last, round(u))),
    )
