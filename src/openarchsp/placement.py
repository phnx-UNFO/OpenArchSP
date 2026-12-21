"""Vehicle placement, start/end waypoint controls and panel helpers for the editor."""

from __future__ import annotations

import math
from collections.abc import Callable
from dataclasses import dataclass

from PySide6.QtCore import QPointF, QRectF, Qt, Signal
from PySide6.QtGui import QBrush, QColor, QFont, QPainter, QPainterPath, QPainterPathStroker, QPen, QTransform
from PySide6.QtWidgets import (
    QButtonGroup,
    QDoubleSpinBox,
    QFrame,
    QGraphicsItem,
    QGraphicsPathItem,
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
ACCENT = "#8fcbb7"
UNIT_COLORS = ("#f2f4f5", "#c9d0d5", "#aeb7be", "#e3e7eb")

Point = tuple[float, float]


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
) -> list[QGraphicsItem]:
    """Graphics items for a stationary vehicle drawn like the route's start pose.

    ``point`` is in drawing units: the steer-axle centre for configured
    geometry, or the body centre for a rigid preview vehicle.
    """
    scale = units_per_metre
    heading = math.radians(heading_deg)
    items: list[QGraphicsItem] = []
    body_alpha = 90 if ghost else 165
    pen_alpha = 170 if ghost else 255
    origin = (point[0] / scale, point[1] / scale)

    def body_item(corners: list[Point], color: str, tooltip: str) -> None:
        item = QGraphicsPathItem(_polygon_path(corners, scale))
        item.setBrush(QBrush(QColor(20, 22, 24, body_alpha)))
        pen_color = QColor(color)
        pen_color.setAlpha(pen_alpha)
        pen = QPen(pen_color)
        pen.setCosmetic(True)
        pen.setWidthF(2.0)
        if ghost:
            pen.setStyle(Qt.PenStyle.DashLine)
        item.setPen(pen)
        item.setZValue(66)
        item.setToolTip(tooltip)
        items.append(item)

    if geometry is None:
        length, width = rigid_size
        forward = (math.cos(heading), math.sin(heading))
        normal = (-forward[1], forward[0])
        corners = [
            (origin[0] + forward[0] * along + normal[0] * across,
             origin[1] + forward[1] * along + normal[1] * across)
            for along, across in ((length / 2, width / 2), (length / 2, -width / 2),
                                  (-length / 2, -width / 2), (-length / 2, width / 2))
        ]
        body_item(corners, UNIT_COLORS[0], label or "Placed vehicle")
        # Small chevron so the facing direction reads at any zoom.
        tip = (origin[0] + forward[0] * length * 0.42, origin[1] + forward[1] * length * 0.42)
        back = (origin[0] + forward[0] * length * 0.18, origin[1] + forward[1] * length * 0.18)
        chevron = QPainterPath()
        chevron.moveTo((back[0] + normal[0] * width * 0.3) * scale, -(back[1] + normal[1] * width * 0.3) * scale)
        chevron.lineTo(tip[0] * scale, -tip[1] * scale)
        chevron.lineTo((back[0] - normal[0] * width * 0.3) * scale, -(back[1] - normal[1] * width * 0.3) * scale)
        arrow = QGraphicsPathItem(chevron)
        pen = QPen(QColor(START_WAYPOINT_COLOR))
        pen.setCosmetic(True)
        pen.setWidthF(2.0)
        arrow.setPen(pen)
        arrow.setZValue(67)
        items.append(arrow)
    else:
        poses = static_combination_poses(geometry, origin, heading)
        steer_pair = front_wheel_angles(geometry, steer_deg)
        for unit_index, ((reference, unit_heading), unit) in enumerate(zip(poses, geometry.units)):
            forward = (math.cos(unit_heading), math.sin(unit_heading))
            normal = (-forward[1], forward[0])

            def world(along: float, across: float) -> Point:
                return (reference[0] + forward[0] * along + normal[0] * across,
                        reference[1] + forward[1] * along + normal[1] * across)

            body_item(
                [world(unit.front_extent_m, unit.width_m / 2), world(unit.front_extent_m, -unit.width_m / 2),
                 world(-unit.rear_extent_m, -unit.width_m / 2), world(-unit.rear_extent_m, unit.width_m / 2)],
                UNIT_COLORS[unit_index % len(UNIT_COLORS)],
                label or unit.name,
            )
            for axle_offset in unit.axle_offsets_m:
                is_steer = unit_index == 0 and math.isclose(axle_offset, geometry.steer_axle_m, abs_tol=1e-6)
                for side, angle in zip((1, -1), steer_pair if is_steer else (0.0, 0.0)):
                    wheel_heading = unit_heading + math.radians(angle)
                    wf = (math.cos(wheel_heading), math.sin(wheel_heading))
                    wn = (-wf[1], wf[0])
                    centre = world(axle_offset, side * unit.track_m / 2)
                    corners = [
                        (centre[0] + wf[0] * along + wn[0] * across, centre[1] + wf[1] * along + wn[1] * across)
                        for along, across in ((0.48, 0.12), (0.48, -0.12), (-0.48, -0.12), (-0.48, 0.12))
                    ]
                    wheel = QGraphicsPathItem(_polygon_path(corners, scale))
                    wheel.setBrush(QBrush(QColor("#17191b")))
                    wheel.setPen(QPen(QColor("#e24a4a"), 0))
                    wheel.setZValue(68)
                    if is_steer:
                        wheel.setToolTip(f"{angle:.1f}° steer")
                    items.append(wheel)
        for index in range(1, len(poses)):
            (towing_ref, towing_heading), (trailer_ref, trailer_heading) = poses[index - 1], poses[index]
            p1 = (towing_ref[0] - math.cos(towing_heading) * geometry.units[index - 1].rear_hitch_m,
                  towing_ref[1] - math.sin(towing_heading) * geometry.units[index - 1].rear_hitch_m)
            p2 = (trailer_ref[0] + math.cos(trailer_heading) * geometry.units[index].front_hitch_m,
                  trailer_ref[1] + math.sin(trailer_heading) * geometry.units[index].front_hitch_m)
            coupling = QPainterPath()
            coupling.moveTo(p1[0] * scale, -p1[1] * scale)
            coupling.lineTo(p2[0] * scale, -p2[1] * scale)
            pen = QPen(QColor("#f2f4f5"))
            pen.setCosmetic(True)
            pen.setWidthF(1.5)
            pen.setStyle(Qt.PenStyle.DashLine)
            item = QGraphicsPathItem(coupling)
            item.setPen(pen)
            item.setZValue(67)
            items.append(item)
    return items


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
        ring_pen = QPen(QColor(158, 170, 166, 150))
        ring_pen.setCosmetic(True)
        ring_pen.setWidthF(1.0)
        painter.setPen(ring_pen)
        painter.setBrush(Qt.BrushStyle.NoBrush)
        painter.drawEllipse(QPointF(0, 0), self.radius, self.radius)

        thin = QPen(QColor(158, 170, 166, 140))
        thin.setCosmetic(True)
        thin.setWidthF(0.8)
        bold = QPen(QColor(START_WAYPOINT_COLOR))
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
        arc_pen = QPen(QColor(START_WAYPOINT_COLOR))
        arc_pen.setCosmetic(True)
        arc_pen.setWidthF(4.0)
        arc_pen.setCapStyle(Qt.PenCapStyle.FlatCap)
        painter.setPen(arc_pen)
        rect = QRectF(-self.radius, -self.radius, 2 * self.radius, 2 * self.radius)
        start = (self.heading_deg - self.FORWARD_HALF_ARC) * 16
        painter.drawArc(rect, int(round(start)), int(round(2 * self.FORWARD_HALF_ARC * 16)))
        pointer = QPen(QColor(START_WAYPOINT_COLOR))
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


class SteeringControlsPanel(QWidget):
    """Steering controls for the selected waypoint, shown in a floating, dockable window.

    Every waypoint gets the panel. A waypoint that is driven through follows the
    default mechanics; pressing Full stop makes the vehicle halt there, which
    unlocks a gear selector and a road-wheel angle set while stopped. The start
    and the end are always stops.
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
            "#fullStopButton { padding: 7px 10px; font-weight: 600; }"
            f"#fullStopButton:checked {{ background: #7a2f2f; border-color: {STOP_WAYPOINT_COLOR}; color: #fff; }}"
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

        self.full_stop_button = QPushButton("Full stop")
        self.full_stop_button.setObjectName("fullStopButton")
        self.full_stop_button.setCheckable(True)
        self.full_stop_button.setToolTip(
            "Stop the vehicle at this waypoint. While stopped the gear can change and the "
            "wheels can be turned."
        )
        layout.addWidget(self.full_stop_button)

        self.gear_row = QWidget()
        gear_layout = QHBoxLayout(self.gear_row)
        gear_layout.setContentsMargins(0, 0, 0, 0)
        gear_layout.setSpacing(0)
        caption = QLabel("Gear")
        caption.setMinimumWidth(92)
        caption.setStyleSheet("color: #bbc4ca;")
        gear_layout.addWidget(caption)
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
        self.title.setStyleSheet(f"font-weight: 600; font-size: 13px; color: {color};")
        stopped = state.role != "through"
        locked = state.role in ("start", "end")
        self.full_stop_button.setChecked(stopped)
        self.full_stop_button.setEnabled(not locked)
        self.full_stop_button.setText("Full stop" + (" · path start" if state.role == "start" else
                                                     " · path end" if state.role == "end" else ""))
        self.role_label.setText({
            "start": f"{state.path_name} · the vehicle starts here, stationary.",
            "end": f"{state.path_name} · the vehicle finishes here and stops.",
            "stop": f"{state.path_name} · the vehicle stops here, then sets off in the chosen gear.",
            "through": f"{state.path_name} · driven through with the default mechanics. "
                       "Press Full stop to stop here.",
        }[state.role])
        # Gear only exists at a stop, and the end has no leg after it.
        self.gear_row.setVisible(stopped and state.role != "end")
        self.forward_button.setChecked(not state.reverse)
        self.reverse_button.setChecked(state.reverse)
        self.steering.set_limit(state.limit_deg)
        shown = state.steer_deg if state.steer_deg is not None else (state.driven_deg or 0.0)
        self.steering.set_value(shown)
        self.steering.setEnabled(stopped)
        if state.role == "start":
            self.wheel_caption.setText("Wheels at start")
            self.steer_status.setText("Set before moving off")
            self.reset_button.hide()
        elif stopped:
            self.wheel_caption.setText("Wheels at stop")
            self.steer_status.setText("Turned while stopped" if state.steer_deg is not None else "As driven")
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
        self.hint.setText({
            "start": "Drag the protractor ring on the drawing to turn the vehicle · Shift snaps to 15°.",
            "stop": "Changing gear here makes a three-point-turn style manoeuvre.",
            "end": "The wheel angle is set while stopped and changes the final pose only.",
            "through": "",
        }[state.role])
        self.hint.setVisible(bool(self.hint.text()))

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

    def is_expanded(self) -> bool:
        return self.header.isChecked()

    def set_expanded(self, expanded: bool) -> None:
        self.header.blockSignals(True)
        self.header.setChecked(expanded)
        self.header.blockSignals(False)
        self.header.setArrowType(Qt.ArrowType.DownArrow if expanded else Qt.ArrowType.RightArrow)
        self.content.setVisible(expanded)
        header_height = self.header.sizeHint().height()
        self.setMaximumHeight(16_777_215 if expanded else header_height)
        self.toggled.emit(expanded)
