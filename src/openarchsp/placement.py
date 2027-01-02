"""Vehicle placement, start/end waypoint controls and panel helpers for the editor."""

from __future__ import annotations

import math
from collections.abc import Callable, Sequence
from dataclasses import dataclass

from openarchsp import theme
from PySide6.QtCore import QPointF, QRectF, QSize, Qt, QTimer, Signal
from PySide6.QtGui import QBrush, QColor, QFont, QPainter, QPainterPath, QPainterPathStroker, QPen, QTransform
from PySide6.QtWidgets import (
    QAbstractButton,
    QApplication,
    QButtonGroup,
    QDoubleSpinBox,
    QGraphicsItem,
    QGraphicsPathItem,
    QGraphicsRectItem,
    QGraphicsSimpleTextItem,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QSizePolicy,
    QSlider,
    QToolButton,
    QVBoxLayout,
    QWidget,
)

from openarchsp.vehicle_kinematics import CombinationGeometry, static_combination_poses

START_WAYPOINT_COLOR = "#3fbf6f"
END_WAYPOINT_COLOR = "#f39c32"
# Outline of the vehicle drawn at the selected waypoint.
SELECTED_POSE_COLOR = "#ffd166"
UNIT_COLORS = ("#f2f4f5", "#c9d0d5", "#aeb7be", "#e3e7eb")

Point = tuple[float, float]

VEHICLE_BODY_Z = 62.0   # drawing order of vehicle bodies on the route


def wrap_degrees(value: float) -> float:
    """Normalise to the range [0, 360)."""
    return value % 360.0


def front_wheel_angles(geometry: CombinationGeometry, centre_deg: float) -> tuple[float, float]:
    """Left and right Ackermann road-wheel angles for a centre steer angle."""
    if abs(centre_deg) < 1e-9:
        return 0.0, 0.0
    lead = geometry.units[0]
    angle = math.radians(centre_deg)
    rear_radius = geometry.steer_axle_m / abs(math.tan(angle))
    inner = math.atan(geometry.steer_axle_m / max(0.01, rear_radius - lead.track_m / 2))
    outer = math.atan(geometry.steer_axle_m / (rear_radius + lead.track_m / 2))
    sign = 1.0 if angle > 0 else -1.0
    left, right = (sign * inner, sign * outer) if sign > 0 else (sign * outer, sign * inner)
    return math.degrees(left), math.degrees(right)


def _polygon_path(points: list[Point], scale: float) -> QPainterPath:
    path = QPainterPath()
    path.moveTo(points[0][0] * scale, -points[0][1] * scale)
    for x, y in points[1:]:
        path.lineTo(x * scale, -y * scale)
    path.closeSubpath()
    return path


FORWARD_ARROW_COLOR = "#8fcbb7"
REVERSE_ARROW_COLOR = "#f39c32"


def _to_scene(point: Point, scale: float) -> QPointF:
    return QPointF(point[0] * scale, -point[1] * scale)


def body_path(reference: Point, heading: float, front: float, rear: float, width: float,
              scale: float, *, rounded_front: bool) -> QPainterPath:
    """Outline of one unit; the lead unit gets a rounded front bumper."""
    forward = (math.cos(heading), math.sin(heading))
    normal = (-forward[1], forward[0])

    def at(along: float, across: float) -> QPointF:
        return _to_scene((reference[0] + forward[0] * along + normal[0] * across,
                          reference[1] + forward[1] * along + normal[1] * across), scale)

    half = width / 2
    path = QPainterPath()
    path.moveTo(at(-rear, half))
    if rounded_front:
        # The nose stays inside the unit's length; only its corners are drawn back.
        r = min(0.5 * half, 0.15 * (front + rear))
        path.lineTo(at(front - r, half))
        path.cubicTo(at(front - r * 0.2, half), at(front, half * 0.5), at(front, 0.0))
        path.cubicTo(at(front, -half * 0.5), at(front - r * 0.2, -half), at(front - r, -half))
    else:
        path.lineTo(at(front, half))
        path.lineTo(at(front, -half))
    path.lineTo(at(-rear, -half))
    path.closeSubpath()
    return path


def travel_arrow_path(reference: Point, heading: float, front: float, rear: float, width: float,
                      scale: float, direction: float) -> QPainterPath:
    """Block arrow in the middle of a unit pointing the way it moves."""
    forward = (math.cos(heading), math.sin(heading))
    normal = (-forward[1], forward[0])
    centre = (front - rear) / 2
    length = min(0.42 * (front + rear), 1.25 * width)
    head = 0.42 * length
    head_half = 0.24 * width
    shaft_half = 0.08 * width
    sign = 1.0 if direction >= 0 else -1.0

    def at(along: float, across: float) -> QPointF:
        along = centre + sign * along
        return _to_scene((reference[0] + forward[0] * along + normal[0] * across,
                          reference[1] + forward[1] * along + normal[1] * across), scale)

    path = QPainterPath()
    path.moveTo(at(-length / 2, shaft_half))
    path.lineTo(at(length / 2 - head, shaft_half))
    path.lineTo(at(length / 2 - head, head_half))
    path.lineTo(at(length / 2, 0.0))
    path.lineTo(at(length / 2 - head, -head_half))
    path.lineTo(at(length / 2 - head, -shaft_half))
    path.lineTo(at(-length / 2, -shaft_half))
    path.closeSubpath()
    return path


def _wheel_item(centre: Point, heading: float, scale: float, tooltip: str) -> QGraphicsPathItem:
    forward = (math.cos(heading), math.sin(heading))
    normal = (-forward[1], forward[0])
    corners = [
        (centre[0] + forward[0] * along + normal[0] * across, centre[1] + forward[1] * along + normal[1] * across)
        for along, across in ((0.48, 0.12), (0.48, -0.12), (-0.48, -0.12), (-0.48, 0.12))
    ]
    wheel = QGraphicsPathItem(_polygon_path(corners, scale))
    wheel.setBrush(QBrush(QColor("#17191b")))
    wheel.setPen(QPen(QColor("#e24a4a"), 0))
    if tooltip:
        wheel.setToolTip(tooltip)
    return wheel


def combination_items(
    geometry: CombinationGeometry,
    poses: list[tuple[Point, float]],
    wheel_angles: tuple[float, float],
    scale: float,
    *,
    direction: float = 1.0,
    ghost: bool = False,
    outline: str | None = None,
    tooltip: str = "",
    z: float = VEHICLE_BODY_Z,
) -> list[tuple[QGraphicsItem, str]]:
    """Bodies, travel arrows, wheels and couplings for one pose of a combination.

    ``poses`` gives each unit's reference point (m) and heading; ``wheel_angles``
    the lead steer axle's left and right road-wheel angles. Each item comes with
    its display kind: "vehicle" or "wheel".
    """
    items: list[tuple[QGraphicsItem, str]] = []
    body_alpha = 90 if ghost else 165
    for unit_index, ((reference, heading), unit) in enumerate(zip(poses, geometry.units)):
        body = QGraphicsPathItem(body_path(
            reference, heading, unit.front_extent_m, unit.rear_extent_m, unit.width_m, scale,
            rounded_front=unit_index == 0,
        ))
        body.setBrush(QBrush(QColor(20, 22, 24, body_alpha)))
        pen_color = QColor(outline or UNIT_COLORS[unit_index % len(UNIT_COLORS)])
        pen_color.setAlpha(170 if ghost else 255)
        pen = QPen(pen_color)
        pen.setCosmetic(True)
        pen.setWidthF(2.0)
        if ghost:
            pen.setStyle(Qt.PenStyle.DashLine)
        body.setPen(pen)
        body.setZValue(z)
        body.setToolTip(f"{tooltip} · {unit.name}" if tooltip else unit.name)
        items.append((body, "vehicle"))
        arrow = QGraphicsPathItem(travel_arrow_path(
            reference, heading, unit.front_extent_m, unit.rear_extent_m, unit.width_m, scale, direction,
        ))
        arrow_color = QColor(FORWARD_ARROW_COLOR if direction >= 0 else REVERSE_ARROW_COLOR)
        arrow_color.setAlpha(120 if ghost else 215)
        arrow.setBrush(QBrush(arrow_color))
        arrow.setPen(QPen(Qt.PenStyle.NoPen))
        arrow.setZValue(z + 1)
        arrow.setToolTip("Travelling forward" if direction >= 0 else "Reversing")
        items.append((arrow, "vehicle"))
        forward = (math.cos(heading), math.sin(heading))
        normal = (-forward[1], forward[0])
        for axle_offset in unit.axle_offsets_m:
            is_steer = unit_index == 0 and math.isclose(axle_offset, geometry.steer_axle_m, abs_tol=1e-6)
            for side, angle in zip((1, -1), wheel_angles if is_steer else (0.0, 0.0)):
                centre = (reference[0] + forward[0] * axle_offset + normal[0] * side * unit.track_m / 2,
                          reference[1] + forward[1] * axle_offset + normal[1] * side * unit.track_m / 2)
                wheel = _wheel_item(centre, heading + math.radians(angle), scale,
                                    f"{unit.name} wheel" + (f" · {angle:.1f}° steer" if is_steer else ""))
                wheel.setZValue(z + 2)
                items.append((wheel, "wheel"))
    for index in range(1, len(poses)):
        (towing_ref, towing_heading), (trailer_ref, trailer_heading) = poses[index - 1], poses[index]
        p1 = (towing_ref[0] - math.cos(towing_heading) * geometry.units[index - 1].rear_hitch_m,
              towing_ref[1] - math.sin(towing_heading) * geometry.units[index - 1].rear_hitch_m)
        p2 = (trailer_ref[0] + math.cos(trailer_heading) * geometry.units[index].front_hitch_m,
              trailer_ref[1] + math.sin(trailer_heading) * geometry.units[index].front_hitch_m)
        coupling = QPainterPath()
        coupling.moveTo(_to_scene(p1, scale))
        coupling.lineTo(_to_scene(p2, scale))
        pen = QPen(QColor("#f2f4f5"))
        pen.setCosmetic(True)
        pen.setWidthF(1.5)
        pen.setStyle(Qt.PenStyle.DashLine)
        item = QGraphicsPathItem(coupling)
        item.setPen(pen)
        item.setZValue(z + 1)
        items.append((item, "vehicle"))
    return items


def motion_direction(units_reference: Sequence[Point], headings: Sequence[float], index: int) -> float:
    """+1 when the lead unit moves forward at pose ``index``, -1 when it reverses."""
    count = len(units_reference)
    for step in (1, -1):
        cursor = index
        while 0 <= cursor + step < count:
            a, b = units_reference[cursor], units_reference[cursor + step]
            dx, dy = (b[0] - a[0]) * step, (b[1] - a[1]) * step
            if math.hypot(dx, dy) > 1e-9:
                heading = headings[cursor]
                return 1.0 if dx * math.cos(heading) + dy * math.sin(heading) >= 0 else -1.0
            cursor += step
    return 1.0


def static_vehicle_items(
    geometry: CombinationGeometry | None,
    point: Point,
    heading_deg: float,
    steer_deg: float,
    units_per_metre: float,
    *,
    rigid_size: tuple[float, float] = (5.2, 1.9),
    ghost: bool = False,
    label: str = "",
    direction: float = 1.0,
    outline: str | None = None,
) -> list[QGraphicsItem]:
    """Graphics items for a stationary vehicle drawn like the route's start pose.

    ``point`` is in drawing units: the steer-axle centre for configured
    geometry, or the body centre for a rigid preview vehicle.
    """
    scale = units_per_metre
    heading = math.radians(heading_deg)
    origin = (point[0] / scale, point[1] / scale)
    if geometry is None:
        length, width = rigid_size
        items: list[QGraphicsItem] = []
        body = QGraphicsPathItem(body_path(origin, heading, length / 2, length / 2, width, scale,
                                           rounded_front=True))
        body.setBrush(QBrush(QColor(20, 22, 24, 90 if ghost else 165)))
        pen_color = QColor(outline or UNIT_COLORS[0])
        pen = QPen(pen_color)
        pen.setCosmetic(True)
        pen.setWidthF(2.0)
        if ghost:
            pen.setStyle(Qt.PenStyle.DashLine)
        body.setPen(pen)
        body.setZValue(66)
        body.setToolTip(label or "Placed vehicle")
        items.append(body)
        arrow = QGraphicsPathItem(travel_arrow_path(origin, heading, length / 2, length / 2, width,
                                                    scale, direction))
        arrow_color = QColor(FORWARD_ARROW_COLOR if direction >= 0 else REVERSE_ARROW_COLOR)
        arrow_color.setAlpha(120 if ghost else 215)
        arrow.setBrush(QBrush(arrow_color))
        arrow.setPen(QPen(Qt.PenStyle.NoPen))
        arrow.setZValue(67)
        items.append(arrow)
        return items
    poses = static_combination_poses(geometry, origin, heading)
    return [item for item, _kind in combination_items(
        geometry, poses, front_wheel_angles(geometry, steer_deg), scale,
        direction=direction, ghost=ghost, outline=outline, tooltip=label, z=66,
    )]


def vehicle_reach(geometry: CombinationGeometry | None, rigid_size: tuple[float, float]) -> float:
    """Largest distance (m) from the placement point to any body corner."""
    if geometry is None:
        return math.hypot(rigid_size[0] / 2, rigid_size[1] / 2)
    reach = 0.0
    for (reference, _heading), unit in zip(static_combination_poses(geometry, (0.0, 0.0), 0.0), geometry.units):
        for along in (unit.front_extent_m, -unit.rear_extent_m):
            for across in (unit.width_m / 2, -unit.width_m / 2):
                reach = max(reach, math.hypot(reference[0] + along, reference[1] + across))
    return reach


class ProtractorItem(QGraphicsItem):
    """360° protractor ring around a placed vehicle.

    Ticks mark every degree, with longer ticks every 5°, 10° and 30°. The
    section facing the vehicle's heading is drawn bold. When interactive,
    pressing and dragging on the ring rotates the vehicle.
    """

    FORWARD_HALF_ARC = 15.0

    def __init__(
        self,
        centre: Point,
        radius: float,
        heading_deg: float,
        rotated: Callable[[float, bool], None] | None = None,
    ) -> None:
        super().__init__()
        self._centre = centre
        self.radius = radius
        self.heading_deg = heading_deg
        self.rotated = rotated
        self._dragging = False
        self.setPos(centre[0], -centre[1])
        self.setZValue(120)
        self.setAcceptHoverEvents(rotated is not None)
        self.setAcceptedMouseButtons(Qt.MouseButton.LeftButton if rotated else Qt.MouseButton.NoButton)
        if rotated:
            self.setCursor(Qt.CursorShape.SizeAllCursor)
            self.setToolTip("Press and drag on the protractor to rotate the vehicle")
        self._labels: list[QGraphicsSimpleTextItem] = []
        for degree in range(0, 360, 30):
            label = QGraphicsSimpleTextItem(f"{degree}°", self)
            label.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
            label.setFont(QFont("Segoe UI", 7))
            label.setBrush(QColor("#9eaaa6"))
            self._labels.append(label)
        self.readout = QGraphicsSimpleTextItem("", self)
        self.readout.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
        self.readout.setFont(QFont("Segoe UI", 9, QFont.Weight.DemiBold))
        self.readout.setBrush(QColor(START_WAYPOINT_COLOR))
        self._place_labels()

    def set_heading(self, heading_deg: float) -> None:
        self.heading_deg = heading_deg
        self._place_labels()
        self.update()

    def _place_labels(self) -> None:
        for index, label in enumerate(self._labels):
            angle = math.radians(index * 30)
            distance = self.radius * 1.17
            bounds = label.boundingRect()
            label.setPos(math.cos(angle) * distance, -math.sin(angle) * distance)
            # The label ignores view zoom, so centre it in screen pixels.
            label.setTransform(QTransform.fromTranslate(-bounds.width() / 2, -bounds.height() / 2))
            highlighted = self._in_forward_arc(index * 30)
            label.setBrush(QColor(START_WAYPOINT_COLOR if highlighted else "#9eaaa6"))
            # The live heading readout replaces the nearest fixed label.
            difference = (index * 30 - self.heading_deg + 180.0) % 360.0 - 180.0
            label.setVisible(abs(difference) > 12.0)
        angle = math.radians(self.heading_deg)
        self.readout.setText(f"{wrap_degrees(self.heading_deg):.1f}°")
        bounds = self.readout.boundingRect()
        self.readout.setTransform(QTransform.fromTranslate(-bounds.width() / 2, -bounds.height() / 2))
        self.readout.setPos(math.cos(angle) * self.radius * 1.32, -math.sin(angle) * self.radius * 1.32)

    def _in_forward_arc(self, degree: float) -> bool:
        difference = (degree - self.heading_deg + 180.0) % 360.0 - 180.0
        return abs(difference) <= self.FORWARD_HALF_ARC + 1e-9

    def boundingRect(self) -> QRectF:
        extent = self.radius * 1.12
        return QRectF(-extent, -extent, 2 * extent, 2 * extent)

    def shape(self) -> QPainterPath:
        # Only the ring band reacts to the mouse, so clicks inside it still
        # reach the vehicle, waypoints and drawing.
        ring = QPainterPath()
        ring.addEllipse(QPointF(0, 0), self.radius, self.radius)
        stroker = QPainterPathStroker()
        stroker.setWidth(self.radius * 0.24)
        return stroker.createStroke(ring)

    def paint(self, painter: QPainter, _option: object, _widget: object = None) -> None:
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        ring_pen = QPen(theme.tone(QColor(158, 170, 166, 150)))
        ring_pen.setCosmetic(True)
        ring_pen.setWidthF(1.0)
        painter.setPen(ring_pen)
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawEllipse(QPointF(0, 0), self.radius, self.radius)

        thin = QPen(theme.tone(QColor(158, 170, 166, 140)))
        thin.setCosmetic(True)
        thin.setWidthF(0.8)
        bold = QPen(theme.tone(START_WAYPOINT_COLOR))
        bold.setCosmetic(True)
        bold.setWidthF(2.4)
        for degree in range(360):
            if degree % 30 == 0:
                length = 0.12
            elif degree % 10 == 0:
                length = 0.08
            elif degree % 5 == 0:
                length = 0.055
            else:
                length = 0.03
            forward = self._in_forward_arc(degree)
            painter.setPen(bold if forward else thin)
            angle = math.radians(degree)
            cos_a, sin_a = math.cos(angle), -math.sin(angle)
            inner = self.radius * (1.0 - length)
            painter.drawLine(QPointF(cos_a * inner, sin_a * inner), QPointF(cos_a * self.radius, sin_a * self.radius))

        # Bold forward arc on the ring itself and a heading pointer.
        arc_pen = QPen(theme.tone(START_WAYPOINT_COLOR))
        arc_pen.setCosmetic(True)
        arc_pen.setWidthF(4.0)
        arc_pen.setCapStyle(Qt.PenCapStyle.FlatCap)
        painter.setPen(arc_pen)
        rect = QRectF(-self.radius, -self.radius, 2 * self.radius, 2 * self.radius)
        start = (self.heading_deg - self.FORWARD_HALF_ARC) * 16
        painter.drawArc(rect, int(round(start)), int(round(2 * self.FORWARD_HALF_ARC * 16)))
        pointer = QPen(theme.tone(START_WAYPOINT_COLOR))
        pointer.setCosmetic(True)
        pointer.setWidthF(1.4)
        pointer.setStyle(Qt.PenStyle.DashLine)
        painter.setPen(pointer)
        angle = math.radians(self.heading_deg)
        painter.drawLine(QPointF(0, 0), QPointF(math.cos(angle) * self.radius * 1.08,
                                                -math.sin(angle) * self.radius * 1.08))

    def _heading_at(self, position: QPointF) -> float:
        return wrap_degrees(math.degrees(math.atan2(-position.y(), position.x())))

    def mousePressEvent(self, event: object) -> None:
        if self.rotated is None or event.button() != Qt.MouseButton.LeftButton:
            event.ignore()
            return
        self._dragging = True
        self.set_heading(self._heading_at(event.pos()))
        self.rotated(self.heading_deg, True)
        event.accept()

    def mouseMoveEvent(self, event: object) -> None:
        if self._dragging and self.rotated is not None:
            heading = self._heading_at(event.pos())
            if event.modifiers() & Qt.KeyboardModifier.ShiftModifier:
                heading = round(heading / 15.0) * 15.0 % 360.0
            self.set_heading(heading)
            self.rotated(self.heading_deg, True)
            event.accept()

    def mouseReleaseEvent(self, event: object) -> None:
        if self._dragging and self.rotated is not None:
            self._dragging = False
            self.rotated(self.heading_deg, False)
            event.accept()


class SteeringControl(QWidget):
    """Road-wheel angle slider with a matching degree input box."""

    changed = Signal(float, bool)  # value, live (still dragging)

    def __init__(self, limit_deg: float = 35.0, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        layout = QHBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setMinimumWidth(150)
        self.slider.setToolTip("Left is positive, right is negative")
        self.spin = QDoubleSpinBox()
        self.spin.setDecimals(1)
        self.spin.setSingleStep(0.5)
        self.spin.setSuffix(" °")
        self.spin.setKeyboardTracking(False)
        self.spin.setAccessibleName("Road-wheel angle in degrees")
        layout.addWidget(self.slider, 1)
        layout.addWidget(self.spin)
        self.set_limit(limit_deg)
        self.slider.valueChanged.connect(self._slider_moved)
        self.slider.sliderReleased.connect(lambda: self.changed.emit(self.value(), False))
        self.spin.valueChanged.connect(self._spin_changed)

    def set_limit(self, limit_deg: float) -> None:
        limit = max(1.0, float(limit_deg))
        self.slider.blockSignals(True)
        self.spin.blockSignals(True)
        self.slider.setRange(-round(limit * 10), round(limit * 10))
        self.spin.setRange(-limit, limit)
        self.slider.blockSignals(False)
        self.spin.blockSignals(False)

    def value(self) -> float:
        return self.spin.value()

    def set_value(self, value: float) -> None:
        self.slider.blockSignals(True)
        self.spin.blockSignals(True)
        self.spin.setValue(value)
        self.slider.setValue(round(self.spin.value() * 10))
        self.slider.blockSignals(False)
        self.spin.blockSignals(False)

    def _slider_moved(self, raw: int) -> None:
        self.spin.blockSignals(True)
        self.spin.setValue(raw / 10)
        self.spin.blockSignals(False)
        self.changed.emit(raw / 10, self.slider.isSliderDown())

    def _spin_changed(self, value: float) -> None:
        self.slider.blockSignals(True)
        self.slider.setValue(round(value * 10))
        self.slider.blockSignals(False)
        self.changed.emit(value, False)


STOP_WAYPOINT_COLOR = "#e25c5c"


@dataclass
class WaypointSteering:
    """What the Steering controls show for one waypoint."""

    index: int
    count: int
    path_name: str
    role: str  # "start", "end", "stop" or "through"
    reverse: bool  # gear of the leg leaving this waypoint
    steer_deg: float | None  # angle set at the stop; None keeps the angle as driven
    driven_deg: float | None  # angle the simulation reaches at this waypoint
    limit_deg: float
    heading_deg: float | None = None  # start only
    parking: bool = False  # a parking check, where wheels can be set at every waypoint
    arrives_reverse: bool = False  # gear of the leg that ends at this waypoint


class ToggleSwitch(QAbstractButton):
    """A sliding switch between two named states, the second one when checked."""

    def __init__(self, off_text: str, on_text: str, color: str, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.off_text, self.on_text, self.color = off_text, on_text, color
        self.setCheckable(True)
        self.setCursor(Qt.CursorShape.PointingHandCursor)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)

    def sizeHint(self) -> QSize:
        metrics = self.fontMetrics()
        return QSize(metrics.horizontalAdvance(self.off_text + self.on_text) + 84, 28)

    def paintEvent(self, _event: object) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        if not self.isEnabled():
            painter.setOpacity(0.5)
        on, middle = self.isChecked(), self.height() / 2
        left = self.fontMetrics().horizontalAdvance(self.off_text) + 10
        font = painter.font()
        for text, active, rect in (
            (self.off_text, not on, QRectF(0, 0, left, self.height())),
            (self.on_text, on, QRectF(left + 46, 0, self.width() - left - 46, self.height())),
        ):
            font.setBold(active)
            painter.setFont(font)
            painter.setPen(theme.tone("#f1f4f2" if active else "#9aa3a9"))
            painter.drawText(rect, Qt.AlignmentFlag.AlignVCenter | Qt.AlignmentFlag.AlignLeft, text)
        track = QRectF(left, middle - 9, 36, 18)
        painter.setPen(QPen(theme.tone("#ffd166"), 1.5) if self.hasFocus() else Qt.PenStyle.NoPen)
        painter.setBrush(QColor(self.color) if on else theme.tone("#3d7165"))
        painter.drawRoundedRect(track, 9, 9)
        painter.setPen(Qt.PenStyle.NoPen)
        painter.setBrush(QColor("#ffffff"))
        painter.drawEllipse(QPointF(track.right() - 9 if on else track.left() + 9, middle), 6.5, 6.5)


class SteeringControlsPanel(QWidget):
    """Steering controls for the selected waypoint, shown in a floating, dockable window.

    Every waypoint gets the panel, and so does a selected segment, for its gear.
    A waypoint is driven through or a full stop; choosing another gear at one
    makes it a full stop. The start and the end are always stops.
    """

    fullStopToggled = Signal(bool)
    gearChanged = Signal(bool)  # True for reverse
    steeringChanged = Signal(float, bool)  # value, live
    steeringReset = Signal()
    headingChanged = Signal(float)

    def __init__(self, forward_icon=None, reverse_icon=None, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setObjectName("steeringControls")
        self.setStyleSheet(
            "#steeringControls QLabel { background: transparent; }"
            "#steeringControls QToolButton { border: 1px solid #454b52; padding: 5px 10px; }"
            "#steeringControls QToolButton:checked { background: #3d7165; border-color: #8fcbb7; }"
        )
        self.setMinimumWidth(300)
        outer = QVBoxLayout(self)
        outer.setContentsMargins(12, 10, 12, 12)
        outer.setSpacing(8)

        self.empty_label = QLabel("Select a waypoint on the drawing or in Path parameters "
                                  "to set its steering.")
        self.empty_label.setWordWrap(True)
        self.empty_label.setStyleSheet("color: #9eaaa6;")
        outer.addWidget(self.empty_label)

        self.controls = QWidget()
        layout = QVBoxLayout(self.controls)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(8)
        self.title = QLabel()
        self.title.setStyleSheet("font-weight: 600; font-size: 13px;")
        self.role_label = QLabel()
        self.role_label.setWordWrap(True)
        self.role_label.setStyleSheet("color: #bbc4ca;")
        layout.addWidget(self.title)
        layout.addWidget(self.role_label)

        self.full_stop_button = ToggleSwitch("Continuous", "Full stop", STOP_WAYPOINT_COLOR)
        self.full_stop_button.setAccessibleName("Full stop")
        self.full_stop_button.setToolTip(
            "Continuous: the vehicle drives through this waypoint in the same gear.\n"
            "Full stop: it halts here, and can change gear and turn its wheels."
        )
        layout.addWidget(self.full_stop_button)

        self.gear_row = QWidget()
        gear_layout = QHBoxLayout(self.gear_row)
        gear_layout.setContentsMargins(0, 0, 0, 0)
        gear_layout.setSpacing(0)
        self.gear_caption = QLabel("Gear")
        self.gear_caption.setMinimumWidth(92)
        self.gear_caption.setStyleSheet("color: #bbc4ca;")
        gear_layout.addWidget(self.gear_caption)
        self.forward_button = QToolButton()
        self.forward_button.setText("Forward")
        self.reverse_button = QToolButton()
        self.reverse_button.setText("Reverse")
        self.gear_group = QButtonGroup(self)
        for button, icon in ((self.forward_button, forward_icon), (self.reverse_button, reverse_icon)):
            button.setCheckable(True)
            button.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
            if icon is not None:
                button.setIcon(icon)
            self.gear_group.addButton(button)
            gear_layout.addWidget(button)
        gear_layout.addStretch(1)
        layout.addWidget(self.gear_row)

        wheel_row = QHBoxLayout()
        self.wheel_caption = QLabel("Road wheels")
        self.wheel_caption.setMinimumWidth(92)
        self.wheel_caption.setStyleSheet("color: #bbc4ca;")
        self.steering = SteeringControl(parent=self)
        wheel_row.addWidget(self.wheel_caption)
        wheel_row.addWidget(self.steering, 1)
        layout.addLayout(wheel_row)
        reset_row = QHBoxLayout()
        self.steer_status = QLabel()
        self.steer_status.setStyleSheet("color: #838c92; font-size: 11px;")
        self.reset_button = QPushButton("As driven")
        self.reset_button.setToolTip("Keep the wheel angle the vehicle arrives with")
        reset_row.addWidget(self.steer_status, 1)
        reset_row.addWidget(self.reset_button)
        layout.addLayout(reset_row)

        self.heading_row = QWidget()
        heading_layout = QHBoxLayout(self.heading_row)
        heading_layout.setContentsMargins(0, 0, 0, 0)
        heading_caption = QLabel("Heading")
        heading_caption.setMinimumWidth(92)
        heading_caption.setStyleSheet("color: #bbc4ca;")
        self.heading = QDoubleSpinBox()
        self.heading.setRange(0.0, 359.9)
        self.heading.setWrapping(True)
        self.heading.setDecimals(1)
        self.heading.setSuffix(" °")
        self.heading.setKeyboardTracking(False)
        self.heading.setToolTip("Vehicle heading, anticlockwise from the drawing's +X axis. "
                                "Or drag the protractor ring on the drawing.")
        heading_layout.addWidget(heading_caption)
        heading_layout.addWidget(self.heading, 1)
        layout.addWidget(self.heading_row)

        self.hint = QLabel()
        self.hint.setWordWrap(True)
        self.hint.setStyleSheet("color: #838c92; font-size: 11px;")
        layout.addWidget(self.hint)
        outer.addWidget(self.controls)
        outer.addStretch(1)

        self.full_stop_button.clicked.connect(self.fullStopToggled)
        self.forward_button.clicked.connect(lambda: self.gearChanged.emit(False))
        self.reverse_button.clicked.connect(lambda: self.gearChanged.emit(True))
        self.steering.changed.connect(self.steeringChanged)
        self.reset_button.clicked.connect(self.steeringReset)
        self.heading.valueChanged.connect(self.headingChanged)
        self.show_empty()

    def show_empty(self, message: str | None = None) -> None:
        if message:
            self.empty_label.setText(message)
        self.empty_label.show()
        self.controls.hide()

    def load(self, state: WaypointSteering) -> None:
        self.empty_label.hide()
        self.controls.show()
        color = {"start": START_WAYPOINT_COLOR, "end": END_WAYPOINT_COLOR,
                 "stop": STOP_WAYPOINT_COLOR}.get(state.role, "#e5e8eb")
        name = {"start": "Start", "end": "End", "stop": "Full stop"}.get(state.role, "Waypoint")
        self.title.setText(f"Waypoint {state.index + 1} of {state.count} · {name}")
        theme.set_css(self.title, f"font-weight: 600; font-size: 13px; color: {color};")
        stopped = state.role != "through"
        locked = state.role in ("start", "end")
        self.full_stop_button.setChecked(stopped)
        self.full_stop_button.setEnabled(not locked)
        self.full_stop_button.show()
        self.role_label.setText({
            "start": f"{state.path_name} · the vehicle starts here, stationary.",
            "end": f"{state.path_name} · the vehicle finishes here and stops.",
            "stop": f"{state.path_name} · the vehicle stops here, then sets off in the chosen gear.",
            "through": f"{state.path_name} · driven through without stopping. Choosing the other gear "
                       "makes it a full stop.",
        }[state.role])
        # The gear is for the segment after the waypoint, and the end has none.
        self.gear_row.setVisible(state.role != "end")
        self.gear_caption.setText("Gear from here")
        self.steering.show()
        self.wheel_caption.show()
        self.steer_status.show()
        self.forward_button.setChecked(not state.reverse)
        self.reverse_button.setChecked(state.reverse)
        self.steering.set_limit(state.limit_deg)
        shown = state.steer_deg if state.steer_deg is not None else (state.driven_deg or 0.0)
        self.steering.set_value(shown)
        self.steering.setEnabled(stopped or state.parking)
        if state.role == "start":
            self.wheel_caption.setText("Wheels at start")
            self.steer_status.setText("Set before moving off")
            self.reset_button.hide()
        elif stopped or state.parking:
            self.wheel_caption.setText("Wheels at stop" if stopped else "Wheels here")
            self.steer_status.setText(
                "Set by you" if state.steer_deg is not None else "Found for you" if state.parking else "As driven")
            self.reset_button.setText("Automatic" if state.parking else "As driven")
            self.reset_button.show()
            self.reset_button.setEnabled(state.steer_deg is not None)
        else:
            self.wheel_caption.setText("Road wheels")
            self.steer_status.setText(
                "As driven" if state.driven_deg is not None else "Calculated when the path is driven"
            )
            self.reset_button.hide()
        self.heading_row.setVisible(state.role == "start" and state.heading_deg is not None)
        if state.heading_deg is not None:
            self.set_heading(state.heading_deg)
        hint = {
            "start": "Drag the protractor ring on the drawing to turn the vehicle · Shift snaps to 15°.",
            "stop": "For parking and tight turns, set this path to Parking lot on the Path tab.",
            "end": "The wheel angle is set while stopped and changes the final pose only.",
            "through": "",
        }[state.role]
        if state.parking and state.role != "start":
            hint = ("Reached in reverse: the rear axle comes to this point." if state.arrives_reverse
                    else "Reached driving forward: the front axle comes to this point.")
        self.hint.setText(hint)
        self.hint.setVisible(bool(self.hint.text()))

    def load_segment(self, leg: int, path_name: str, reverse: bool) -> None:
        """Show the gear of the segment that leaves waypoint ``leg``."""
        self.empty_label.hide()
        self.controls.show()
        self.title.setText(f"Segment {leg + 1} to {leg + 2}")
        theme.set_css(self.title, "font-weight: 600; font-size: 13px; color: #e5e8eb;")
        self.role_label.setText(f"{path_name} · the vehicle drives from waypoint {leg + 1} to {leg + 2} in this gear. "
                                "It stops where the gear changes.")
        self.gear_caption.setText("Gear")
        self.gear_row.show()
        self.forward_button.setChecked(not reverse)
        self.reverse_button.setChecked(reverse)
        for widget in (self.full_stop_button, self.steering, self.wheel_caption, self.steer_status,
                       self.reset_button, self.heading_row):
            widget.hide()
        self.hint.setText("Drag the segment on the drawing to move it with its two waypoints.")
        self.hint.show()

    def set_heading(self, heading_deg: float) -> None:
        self.heading.blockSignals(True)
        self.heading.setValue(round(wrap_degrees(heading_deg), 1) % 360.0)
        self.heading.blockSignals(False)


class CollapsibleSection(QWidget):
    """Titled section whose content can be folded away."""

    toggled = Signal(bool)

    def __init__(self, title: str, content: QWidget, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(0, 0, 0, 0)
        layout.setSpacing(0)
        self.header = QToolButton()
        self.header.setText(title)
        self.header.setCheckable(True)
        self.header.setChecked(True)
        self.header.setArrowType(Qt.ArrowType.DownArrow)
        self.header.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        self.header.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.header.setStyleSheet(
            "QToolButton { background: #30363c; color: #e5e8eb; font-weight: 600; "
            "padding: 6px 7px; border-radius: 0; text-align: left; }"
            "QToolButton:checked { background: #30363c; color: #e5e8eb; }"
            "QToolButton:hover { background: #3a4148; }"
        )
        self.header.setAccessibleName(title)
        layout.addWidget(self.header)
        self.content = content
        layout.addWidget(content, 1)
        self.header.toggled.connect(self.set_expanded)

    def set_expanded(self, expanded: bool) -> None:
        self.header.blockSignals(True)
        self.header.setChecked(expanded)
        self.header.blockSignals(False)
        self.header.setArrowType(Qt.ArrowType.DownArrow if expanded else Qt.ArrowType.RightArrow)
        self.content.setVisible(expanded)
        header_height = self.header.sizeHint().height()
        self.setMaximumHeight(16_777_215 if expanded else header_height)
        self.toggled.emit(expanded)


SNAPSHOT_COLOR = "#70b7d3"


class _FrameHandle(QGraphicsRectItem):
    """Screen-sized grip on a snapshot frame's corner or edge."""

    CURSORS = {
        "tl": Qt.CursorShape.SizeFDiagCursor, "br": Qt.CursorShape.SizeFDiagCursor,
        "tr": Qt.CursorShape.SizeBDiagCursor, "bl": Qt.CursorShape.SizeBDiagCursor,
        "t": Qt.CursorShape.SizeVerCursor, "b": Qt.CursorShape.SizeVerCursor,
        "l": Qt.CursorShape.SizeHorCursor, "r": Qt.CursorShape.SizeHorCursor,
    }

    def __init__(self, role: str, frame: "SnapshotFrameItem") -> None:
        super().__init__(-5, -5, 10, 10)
        self.role = role
        self.frame = frame
        self.setBrush(QColor(SNAPSHOT_COLOR))
        pen = QPen(QColor("#f2f4f5"))
        pen.setCosmetic(True)
        self.setPen(pen)
        self.setZValue(131)
        self.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
        self.setCursor(self.CURSORS[role])
        self.setToolTip("Drag to resize the snapshot frame")
        self.setAcceptedMouseButtons(Qt.MouseButton.LeftButton)

    def mousePressEvent(self, event: object) -> None:
        event.accept()

    def mouseMoveEvent(self, event: object) -> None:
        self.frame.drag_handle(self.role, event.scenePos())
        event.accept()

    def mouseReleaseEvent(self, event: object) -> None:
        self.frame.finished()
        event.accept()


class SnapshotFrameItem(QGraphicsRectItem):
    """Movable, resizable frame marking the area to export as a snapshot.

    Coordinates passed in and out are drawing units with y up; the item works
    in scene coordinates, where y points down.
    """

    MIN_SIZE = 1e-3

    def __init__(self, rect: tuple[float, float, float, float],
                 changed: Callable[[tuple[float, float, float, float], bool], None]) -> None:
        super().__init__()
        self.changed = changed
        pen = QPen(QColor(SNAPSHOT_COLOR))
        pen.setCosmetic(True)
        pen.setWidthF(2.0)
        pen.setStyle(Qt.PenStyle.DashLine)
        self.setPen(pen)
        fill = QColor(SNAPSHOT_COLOR)
        fill.setAlpha(18)
        self.setBrush(fill)
        self.setZValue(130)
        self.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsMovable)
        self.setCursor(Qt.CursorShape.SizeAllCursor)
        self.setToolTip("Snapshot frame · drag to move, drag a handle to resize")
        self.handles = {role: _FrameHandle(role, self) for role in _FrameHandle.CURSORS}
        for handle in self.handles.values():
            handle.setParentItem(self)
        self.label = QGraphicsSimpleTextItem("", self)
        self.label.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
        self.label.setFont(QFont("Segoe UI", 8, QFont.Weight.DemiBold))
        self.label.setBrush(QColor(SNAPSHOT_COLOR))
        self.set_drawing_rect(rect)

    def set_drawing_rect(self, rect: tuple[float, float, float, float]) -> None:
        x0, y0, x1, y1 = rect
        self.setPos(0, 0)
        self.setRect(QRectF(min(x0, x1), -max(y0, y1), abs(x1 - x0), abs(y1 - y0)))
        self._layout()

    def drawing_rect(self) -> tuple[float, float, float, float]:
        scene = self.mapRectToScene(self.rect())
        return (scene.left(), -scene.bottom(), scene.right(), -scene.top())

    def _layout(self) -> None:
        r = self.rect()
        points = {
            "tl": r.topLeft(), "t": QPointF(r.center().x(), r.top()), "tr": r.topRight(),
            "r": QPointF(r.right(), r.center().y()), "br": r.bottomRight(),
            "b": QPointF(r.center().x(), r.bottom()), "bl": r.bottomLeft(),
            "l": QPointF(r.left(), r.center().y()),
        }
        for role, point in points.items():
            self.handles[role].setPos(point)
        x0, y0, x1, y1 = self.drawing_rect()
        self.label.setText(f"Snapshot · {abs(x1 - x0):.2f} × {abs(y1 - y0):.2f}")
        self.label.setPos(r.topLeft())
        self.label.setTransform(QTransform.fromTranslate(0, -self.label.boundingRect().height() - 4))

    def drag_handle(self, role: str, scene_pos: QPointF) -> None:
        local = self.mapFromScene(scene_pos)
        r = QRectF(self.rect())
        if "l" in role:
            r.setLeft(min(local.x(), r.right() - self.MIN_SIZE))
        if "r" in role:
            r.setRight(max(local.x(), r.left() + self.MIN_SIZE))
        if "t" in role:
            r.setTop(min(local.y(), r.bottom() - self.MIN_SIZE))
        if "b" in role:
            r.setBottom(max(local.y(), r.top() + self.MIN_SIZE))
        self.setRect(r)
        self._layout()
        self.changed(self.drawing_rect(), True)

    def mouseMoveEvent(self, event: object) -> None:
        super().mouseMoveEvent(event)
        self._layout()
        self.changed(self.drawing_rect(), True)

    def mouseReleaseEvent(self, event: object) -> None:
        super().mouseReleaseEvent(event)
        self.finished()

    def finished(self) -> None:
        # Keep the geometry in the rectangle itself, at zero offset.
        self.set_drawing_rect(self.drawing_rect())
        self.changed(self.drawing_rect(), False)


class HitPathItem(QGraphicsPathItem):
    """A drawn line that is easy to click: its pick area is a few screen pixels wide.

    When selected it is drawn with a wider, brighter halo instead of Qt's
    dashed selection box.
    """

    HIT_PX = 6.0

    def __init__(self, path: QPainterPath, tag: str | None = None) -> None:
        super().__init__(path)
        if tag:
            self.setData(1, tag)

    def mouseReleaseEvent(self, event) -> None:
        super().mouseReleaseEvent(event)
        moved = getattr(self, "on_moved", None)
        if moved is not None and (abs(self.pos().x()) > 1e-12 or abs(self.pos().y()) > 1e-12):
            moved(self)

    def _scene_per_pixel(self) -> float:
        scene = self.scene()
        views = scene.views() if scene is not None else []
        if not views:
            return 1.0
        scale = abs(views[0].transform().m11()) or 1.0
        return 1.0 / scale

    def boundingRect(self) -> QRectF:
        margin = self.HIT_PX * self._scene_per_pixel() * 2
        return self.path().controlPointRect().adjusted(-margin, -margin, margin, margin)

    def shape(self) -> QPainterPath:
        stroker = QPainterPathStroker()
        stroker.setWidth(self.HIT_PX * 2 * self._scene_per_pixel())
        shape = stroker.createStroke(self.path())
        if self.brush().style() != Qt.BrushStyle.NoBrush:
            shape.addPath(self.path())
        return shape

    def halo_path(self) -> QPainterPath:
        """What is lit up when it is selected."""
        return self.path()

    def paint(self, painter: QPainter, option, widget=None) -> None:
        if self.isSelected():
            halo = QPen(theme.tone("#ffd166"))
            halo.setCosmetic(True)
            halo.setWidthF(max(4.0, self.pen().widthF() + 3.0))
            painter.save()
            painter.setOpacity(0.55)
            painter.setPen(halo)
            painter.setBrush(Qt.BrushStyle.NoBrush)
            painter.drawPath(self.halo_path())
            painter.restore()
        painter.setPen(self.pen())
        painter.setBrush(self.brush())
        painter.drawPath(self.path())


class RouteLineItem(HitPathItem):
    """The active path's line through its waypoints.

    The first click selects the path and the next one the segment under it.
    What is selected can then be dragged: the whole path, or one segment.
    """

    def __init__(self, points: Sequence[Point], tag: str, leg: int | None,
                 picked: Callable[[int | None], None],
                 dragged: Callable[[int | None, float, float, bool], None]) -> None:
        super().__init__(QPainterPath(), tag)
        self.leg, self.picked, self.dragged = leg, picked, dragged
        self._pressed = self._offset = None
        self._pressed_leg = None
        self.set_points(points)
        self.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsSelectable)

    def set_points(self, points: Sequence[Point]) -> None:
        self.points = [QPointF(x, -y) for x, y in points]
        path = QPainterPath(self.points[0])
        for point in self.points[1:]:
            path.lineTo(point)
        self.setPath(path)

    def leg_at(self, point: QPointF) -> int | None:
        """The segment nearest to a point."""
        def away(leg: int) -> float:
            a, b = self.points[leg], self.points[leg + 1]
            along, offset = b - a, point - a
            length = QPointF.dotProduct(along, along)
            share = min(1.0, max(0.0, QPointF.dotProduct(offset, along) / length)) if length > 0 else 0.0
            gap = offset - along * share
            return math.hypot(gap.x(), gap.y())
        return min(range(len(self.points) - 1), key=away) if len(self.points) > 1 else None

    def halo_path(self) -> QPainterPath:
        if self.leg is None or self.leg + 1 >= len(self.points):
            return self.path()
        path = QPainterPath(self.points[self.leg])
        path.lineTo(self.points[self.leg + 1])
        return path

    def mousePressEvent(self, event) -> None:
        # Only what was selected before can be dragged, so that selecting never moves anything.
        ready = event.button() == Qt.MouseButton.LeftButton and self.isSelected() and not event.modifiers()
        super().mousePressEvent(event)
        self._pressed = event.scenePos() if ready else None
        self._pressed_leg = self.leg_at(event.scenePos())
        self._offset = None

    def mouseDoubleClickEvent(self, event) -> None:
        # Two quick clicks are a first and a second click.
        self.mousePressEvent(event)

    def mouseMoveEvent(self, event) -> None:
        if self._pressed is None:
            return
        if self._offset is None and (event.screenPos() - event.buttonDownScreenPos(Qt.MouseButton.LeftButton)
                                     ).manhattanLength() < QApplication.startDragDistance():
            return
        self._offset = event.scenePos() - self._pressed
        self.dragged(self._drag_leg(), self._offset.x(), -self._offset.y(), True)

    def _drag_leg(self) -> int | None:
        return self.leg if self.leg is not None and self.leg == self._pressed_leg else None

    def mouseReleaseEvent(self, event) -> None:
        super().mouseReleaseEvent(event)
        pressed, offset, leg = self._pressed, self._offset, self._pressed_leg
        self._pressed = self._offset = None
        if pressed is None:
            return
        # Later, as both redraw the path and with it this item.
        if offset is not None:
            moved, x, y = (self.leg if self.leg == leg else None), offset.x(), -offset.y()
            QTimer.singleShot(0, lambda: self.dragged(moved, x, y, False))
        else:
            QTimer.singleShot(0, lambda: self.picked(leg))


class GripItem(QGraphicsPathItem):
    """A screen-sized stretch point or button on a drawn element.

    ``callback(role, scene_point, live)`` gets every drag step with live set,
    then the release with live cleared. A click without dragging sends just
    the release.
    """

    def __init__(self, role: str, kind: str, scene_point: QPointF, callback, tooltip: str = "",
                 angle_deg: float = 0.0, color: str = "#70b7d3") -> None:
        super().__init__()
        self.role = role
        self.callback = callback
        path = QPainterPath()
        if kind == "plus":
            path.addEllipse(QPointF(0, 0), 9, 9)
            path.moveTo(-5, 0)
            path.lineTo(5, 0)
            path.moveTo(0, -5)
            path.lineTo(0, 5)
            self.setBrush(QColor("#22313a"))
        elif kind == "arrow":
            # A small double-headed stretch mark.
            path.moveTo(-9, 0)
            path.lineTo(-3, -5)
            path.lineTo(-3, 5)
            path.closeSubpath()
            path.moveTo(9, 0)
            path.lineTo(3, -5)
            path.lineTo(3, 5)
            path.closeSubpath()
            self.setBrush(QColor(color))
        else:
            path.addRect(-5, -5, 10, 10)
            self.setBrush(QColor(color))
        self.setPath(path)
        pen = QPen(QColor("#f2f4f5"))
        pen.setCosmetic(True)
        pen.setWidthF(1.4 if kind == "plus" else 1.0)
        self.setPen(pen)
        self.setRotation(angle_deg)
        self.setPos(scene_point)
        self.setZValue(140)
        self.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
        self.setCursor(Qt.CursorShape.PointingHandCursor if kind == "plus" else Qt.CursorShape.SizeAllCursor)
        self.setToolTip(tooltip)
        self.setAcceptedMouseButtons(Qt.MouseButton.LeftButton)
        self._moved = False

    def mousePressEvent(self, event) -> None:
        self._moved = False
        event.accept()

    def mouseMoveEvent(self, event) -> None:
        self._moved = True
        self.setPos(event.scenePos())
        self.callback(self.role, event.scenePos(), True)
        event.accept()

    def mouseReleaseEvent(self, event) -> None:
        self.callback(self.role, event.scenePos() if self._moved else self.pos(), False)
        event.accept()
