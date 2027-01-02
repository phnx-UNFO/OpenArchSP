"""The Vertical page: a section drawing, the lines marked on it and the vehicle driven along them."""

from __future__ import annotations

import math
from dataclasses import replace

import ezdxf
from PySide6.QtCore import QPointF, QRectF, Qt, QTimer, Signal
from PySide6.QtGui import QBrush, QColor, QImage, QPainter, QPainterPath, QPen
from PySide6.QtWidgets import (
    QApplication, QComboBox, QDoubleSpinBox, QFormLayout, QFrame, QGraphicsItem, QGraphicsPathItem, QHBoxLayout,
    QLabel, QPushButton, QScrollArea, QSlider, QVBoxLayout, QWidget,
)

from openarchsp import sketch as sketching
from openarchsp import theme
from openarchsp.dimension import DimensionBox
from openarchsp.drawing import make_scene
from openarchsp.placement import GripItem, HitPathItem
from openarchsp.section import (
    BOUNDARY, GROUND, OVERHEAD, ROLES, SAG_LIMIT, STANDARD_PROFILES, SUMMIT_LIMIT, Section, SectionResult,
    analyse, body_points,
)
from openarchsp.sketch import SketchElement
from openarchsp.swept_path import polygons
from openarchsp.underlay import UnderlayIndex

ROLE_COLORS = {GROUND: "#d8b46a", OVERHEAD: "#70b7d3", BOUNDARY: "#e24a4a"}
TOOLS = ("line", "rect", "circle", "arc_3pt", "arc_centre", "arc_tangent", "spline", "pick")
UNITS = (("Millimetres", 1000.0), ("Centimetres", 100.0), ("Metres", 1.0), ("Inches", 39.37007874015748),
         ("Feet", 3.280839895013123))
PASS, FAIL = "#8fcbb7", "#ff7b72"


def _line_path(points, closed=False) -> QPainterPath:
    """Drawing points (height up) as a scene path."""
    path = QPainterPath()
    path.moveTo(points[0][0], -points[0][1])
    for x, y in points[1:]:
        path.lineTo(x, -y)
    if closed:
        path.closeSubpath()
    return path


def _pen(color: str, width: float, style=Qt.PenStyle.SolidLine) -> QPen:
    pen = QPen(QColor(color), width, style)
    pen.setCosmetic(True)
    return pen


class SectionPage(QWidget):
    """Edits a :class:`Section`. Every change is sent out whole, for the editor's undo history."""

    edited = Signal(object, str)        # the changed section, what was done
    message = Signal(str, int)
    toolChanged = Signal(str)           # the drawing tool in use, "" when none

    def __init__(self, view, snap_action, ortho_action) -> None:
        super().__init__()
        self.view = view
        self.snap_action, self.ortho_action = snap_action, ortho_action
        self.section: Section | None = None
        self.result: SectionResult | None = None
        self.error = ""
        self.role = GROUND
        self.tool = ""
        self._index: UnderlayIndex | None = None
        self._clicks: list = []
        self._tangent = None
        self._preview: SketchElement | None = None
        self._snapped = None
        self._line_items: list = []
        self._grips: list = []
        self._tool_items: list = []
        self._vehicle_items: list = []
        self._result_items: list = []
        self._boxes: list[DimensionBox] = []
        self._dragging: SketchElement | None = None
        self._loading = False

        self._recolor = QTimer(self, interval=0, singleShot=True)
        self._recolor.timeout.connect(lambda: theme.recolor_scene(self.view.scene))
        self._play = QTimer(self, interval=25)
        self._play.timeout.connect(self._advance)

        row = QHBoxLayout(self)
        row.setContentsMargins(0, 0, 0, 0)
        row.setSpacing(0)
        row.addWidget(view, 1)
        row.addWidget(self._build_panel())

        view.sketchClicked.connect(self._clicked)
        view.sketchMoved.connect(self._moved)
        view.sketchFinished.connect(self._finished)
        view.sketchCancelled.connect(self._escape)
        view.pickClicked.connect(self._pick)
        view.pickWindow.connect(self._pick_window)
        view.pickAccepted.connect(self.stop_tool)
        view.pickCancelled.connect(self.stop_tool)
        view.deleteRequested.connect(self.delete_selection)
        view.viewChanged.connect(self._place_dimensions)

    # ---- Panel --------------------------------------------------------------------

    def _build_panel(self) -> QWidget:
        panel = QWidget()
        column = QVBoxLayout(panel)
        column.setContentsMargins(12, 12, 12, 12)
        column.setSpacing(10)

        def heading(text: str) -> None:
            label = QLabel(text)
            theme.set_css(label, "QLabel { font-weight: 600; color: #d8dde3; }")
            column.addWidget(label)

        def length(minimum, maximum, suffix=" m", decimals=3, step=0.05) -> QDoubleSpinBox:
            spin = QDoubleSpinBox()
            spin.setRange(minimum, maximum)
            spin.setDecimals(decimals)
            spin.setSingleStep(step)
            spin.setSuffix(suffix)
            spin.setKeyboardTracking(False)
            spin.setMinimumWidth(90)
            spin.valueChanged.connect(self._profile_edited)
            return spin

        heading("Section drawing")
        form = QFormLayout()
        self.units_combo = QComboBox()
        self.units_combo.setMinimumWidth(90)
        for name, factor in UNITS:
            self.units_combo.addItem(name, factor)
        self.units_combo.setToolTip("Units the section was drawn in")
        self.units_combo.activated.connect(self._units_chosen)
        form.addRow("Drawn in", self.units_combo)
        column.addLayout(form)

        heading("Result")
        self.result_label = QLabel()
        self.result_label.setWordWrap(True)
        self.result_label.setTextFormat(Qt.TextFormat.RichText)
        self.result_label.setTextInteractionFlags(Qt.TextInteractionFlag.TextSelectableByMouse)
        column.addWidget(self.result_label)
        buttons = QHBoxLayout()
        self.lowest_button = QPushButton("Tightest at ground")
        self.lowest_button.clicked.connect(lambda: self.show_position(self.result.under.index))
        self.highest_button = QPushButton("Tightest overhead")
        self.highest_button.clicked.connect(lambda: self.show_position(self.result.overhead.index))
        buttons.addWidget(self.lowest_button)
        buttons.addWidget(self.highest_button)
        column.addLayout(buttons)
        drive = QHBoxLayout()
        self.play_button = QPushButton("Drive")
        self.play_button.clicked.connect(self.toggle_play)
        self.slider = QSlider(Qt.Orientation.Horizontal)
        self.slider.setAccessibleName("Position along the section")
        self.slider.valueChanged.connect(self._render_vehicle)
        self.slider.sliderPressed.connect(self._stop_play)
        drive.addWidget(self.play_button)
        drive.addWidget(self.slider, 1)
        column.addLayout(drive)
        rule = QFrame()
        rule.setFrameShape(QFrame.Shape.HLine)
        column.addWidget(rule)
        heading("Vehicle")
        form = QFormLayout()
        self.vehicle_combo = QComboBox()
        # Long names are cut short rather than widening the panel.
        self.vehicle_combo.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.vehicle_combo.setMinimumContentsLength(9)
        for profile in STANDARD_PROFILES.values():
            self.vehicle_combo.addItem(profile.name, profile.id)
        self.vehicle_combo.activated.connect(self._vehicle_chosen)
        form.addRow("Vehicle", self.vehicle_combo)
        self.facing_combo = QComboBox()
        self.facing_combo.addItem("Right", 1)
        self.facing_combo.addItem("Left", -1)
        self.facing_combo.setToolTip("Which way the front of the vehicle points. Backing out keeps the same facing.")
        self.facing_combo.activated.connect(
            lambda _i: self._edit(replace(self.section, facing=self.facing_combo.currentData()), "Turn section vehicle"))
        form.addRow("Front points", self.facing_combo)
        self.profile_spins = {
            "wheelbase_m": length(0.5, 20), "front_overhang_m": length(0, 10), "rear_overhang_m": length(0, 10),
            "ground_clearance_m": length(0, 2, step=0.01), "approach_deg": length(0, 60, "°", 1, 1),
            "departure_deg": length(0, 60, "°", 1, 1), "headroom_m": length(0.5, 10),
        }
        for (key, spin), text in zip(self.profile_spins.items(), (
                "Wheelbase", "Front overhang", "Rear overhang", "Ground clearance", "Approach angle",
                "Departure angle", "Headroom needed")):
            form.addRow(text, spin)
        column.addLayout(form)
        self.source_label = QLabel()
        self.source_label.setWordWrap(True)
        theme.set_css(self.source_label, "QLabel { color: #838c92; font-size: 11px; }")
        column.addWidget(self.source_label)
        column.addStretch(1)

        scroll = QScrollArea()
        scroll.setWidget(panel)
        scroll.setWidgetResizable(True)
        scroll.setFixedWidth(330)
        scroll.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
        scroll.setFrameShape(QFrame.Shape.NoFrame)
        return scroll

    # ---- Loading ------------------------------------------------------------------

    def load(self, section: Section, shapes, entities) -> None:
        """Show a section drawing that has just been opened."""
        self._drop_drawing()
        scene, bounds = make_scene(shapes, self.view)
        margin = max(bounds.width(), bounds.height(), 1.0) * 20
        scene.setSceneRect(bounds.adjusted(-margin, -margin, margin, margin))
        previous = self.view.scene
        self.view.setScene(scene)
        self.view.scene = scene
        scene.selectionChanged.connect(self._render_grips)
        scene.changed.connect(self._queue_recolor)
        previous.deleteLater()
        self._index = UnderlayIndex(entities) if entities else None
        self.show_section(section)
        self.retheme()

    def retheme(self) -> None:
        """Show everything in the present dark or light mode."""
        self.view.setBackgroundBrush(theme.tone("#1b1d20"))
        theme.recolor_scene(self.view.scene, everything=True)
        if self.section is not None:
            self.result_label.setText(self._summary())

    def _drop_drawing(self) -> None:
        self.stop_tool()
        self._stop_play()
        self._dragging = None
        for items in (self._line_items, self._grips, self._tool_items, self._vehicle_items, self._result_items):
            items.clear()

    def _queue_recolor(self, *_args) -> None:
        if theme.is_light() and not self._recolor.isActive():
            self._recolor.start()

    def show_section(self, section: Section | None) -> None:
        """Show ``section``, whose drawing is already loaded."""
        self.section = section
        self._stop_play()
        if section is None:
            self.stop_tool()
            self.result = None
            return
        self._loading = True
        units = min(range(len(UNITS)), key=lambda i: abs(math.log(UNITS[i][1] / section.units)))
        self.units_combo.setCurrentIndex(units)
        profile = section.profile
        self.vehicle_combo.setCurrentIndex(self.vehicle_combo.findData(profile.id))
        self.facing_combo.setCurrentIndex(self.facing_combo.findData(section.facing))
        for key, spin in self.profile_spins.items():
            spin.setValue(getattr(profile, key))
        standard = STANDARD_PROFILES.get(profile.id)
        self.source_label.setText(profile.source if profile == standard else f"{profile.source}. Sizes edited")
        self._loading = False
        self._render_lines()
        self._analyse()

    def _edit(self, section: Section, label: str) -> None:
        if self._loading or self.section is None or section == self.section:
            return
        self.show_section(section)
        self.edited.emit(section, label)

    def _units_chosen(self, _index: int) -> None:
        self._edit(replace(self.section, units=self.units_combo.currentData()), "Change section units")

    def _vehicle_chosen(self, _index: int) -> None:
        self._edit(replace(self.section, profile=STANDARD_PROFILES[self.vehicle_combo.currentData()]),
                   "Change section vehicle")

    def _profile_edited(self, _value: float) -> None:
        if self._loading or self.section is None:
            return
        try:
            profile = replace(self.section.profile, **{k: spin.value() for k, spin in self.profile_spins.items()})
        except ValueError as error:
            self.message.emit(str(error), 6000)
            self.show_section(self.section)
            return
        self._edit(replace(self.section, profile=profile), "Change section vehicle size")

    # ---- Result -------------------------------------------------------------------

    def _analyse(self) -> None:
        self.result, self.error = None, ""
        try:
            self.result = analyse(self.section)
        except ValueError as error:
            self.error = str(error)
        self.result_label.setText(self._summary())
        ready = self.result is not None
        for widget in (self.play_button, self.slider, self.lowest_button):
            widget.setEnabled(ready)
        self.highest_button.setEnabled(ready and self.result.overhead is not None)
        self._clear(self._result_items)
        self.slider.blockSignals(True)
        self.slider.setMaximum(self.result.count - 1 if ready else 0)
        if ready:
            self.slider.setValue(self.result.under.index)
        self.slider.blockSignals(False)
        if ready:
            self._render_result()
        self._render_vehicle()

    def _summary(self) -> str:
        if self.result is None:
            return self.error
        result = self.result

        def line(passed: bool, text: str) -> str:
            color = theme.tone_hex(PASS if passed else FAIL)
            return f"<p style='margin:0 0 6px 0'><b style='color:{color}'>{'OK' if passed else 'Fails'}</b> · {text}</p>"

        def spare(gap: float, what: str) -> str:
            return f"{gap * 1000:.0f} mm to spare {what}" if gap >= -1e-4 else f"{-gap * 1000:.0f} mm too low {what}"

        under = result.under
        text = [line(under.gap_m >= -1e-4,
                     f"Underside: {spare(under.gap_m, '')}, {under.part}".replace(" ,", ","))]
        if result.overhead is not None:
            over = result.overhead
            needed = self.section.profile.headroom_m
            text.append(line(over.gap_m >= -1e-4,
                             f"Headroom: {needed + over.gap_m:.3f} m at its lowest, {needed:.3f} m needed"))
        else:
            text.append("<p style='margin:0 0 6px 0'>Headroom: mark an overhead line to check it</p>")
        if any(role == BOUNDARY for role, _element in self.section.lines):
            hits = len(result.boundary_hits)
            text.append(line(not hits, "Boundary: clear" if not hits else
                             f"Boundary: touched in {hits} place{'s' if hits > 1 else ''}"))
        sharp = [grade for grade in result.grades if grade.too_sharp]
        text.append(line(not sharp, "Grade changes: none over the limit" if not sharp else
                         f"Grade changes: {len(sharp)} over {SUMMIT_LIMIT:.1%} at a summit or {SAG_LIMIT:.0%} in a sag, "
                         "which need a transition under AS/NZS 2890.1 clause 2.5.3"))
        steepest = abs(result.steepest)
        text.append(f"<p style='margin:0 0 6px 0'>Steepest grade {steepest:.1%}"
                    + (f" (1 in {1 / steepest:.1f})" if steepest > 0.001 else "") + "</p>")
        text += [f"<p style='margin:0 0 6px 0'>{note}</p>" for note in result.notes]
        return "".join(text)

    def _add(self, item: QGraphicsItem, z: float, items: list) -> None:
        item.setZValue(z)
        self.view.scene.addItem(item)
        items.append(item)

    def _clear(self, items: list) -> None:
        for item in items:
            if item.scene() is self.view.scene:
                self.view.scene.removeItem(item)
        items.clear()

    def _drawn(self, points) -> list:
        """Section metres in drawing units."""
        units = self.section.units
        return [(x * units, z * units) for x, z in points]

    def _render_result(self) -> None:
        swept = QPainterPath()
        swept.setFillRule(Qt.FillRule.OddEvenFill)
        for polygon in polygons(self.result.swept):
            for ring in (polygon.exterior, *polygon.interiors):
                swept.addPath(_line_path(self._drawn(ring.coords)[:-1], closed=True))
        item = QGraphicsPathItem(swept)
        item.setPen(_pen("#6dba72", 1.2))
        item.setBrush(QBrush(QColor(109, 186, 114, 50)))
        self._add(item, 30, self._result_items)
        marks = [(grade.x_m, grade.z_m, FAIL if grade.too_sharp else "#838c92",
                  f"{grade.before:+.1%} to {grade.after:+.1%} · changes by {abs(grade.change):.1%}")
                 for grade in self.result.grades]
        marks += [(x, z, FAIL, "The vehicle touches this boundary") for x, z in self.result.boundary_hits]
        for x, z, color, tip in marks:
            dot = QPainterPath()
            dot.addEllipse(QPointF(0, 0), 5, 5)
            item = QGraphicsPathItem(dot)
            item.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
            item.setPen(_pen("#f2f4f5", 1))
            item.setBrush(QColor(color))
            item.setToolTip(tip)
            (x, z), = self._drawn([(x, z)])
            item.setPos(x, -z)
            self._add(item, 90, self._result_items)

    def _render_vehicle(self, *_args) -> None:
        self._clear(self._vehicle_items)
        if self.result is None or self.section is None:
            return
        result, profile, index = self.result, self.section.profile, self.slider.value()
        left, right = (tuple(map(float, wheel[index])) for wheel in (result.left_wheel, result.right_wheel))
        body = QGraphicsPathItem(_line_path(self._drawn(body_points(profile, self.section.facing, left, right)), True))
        body.setPen(_pen("#8fcbb7", 2))
        body.setBrush(QColor(143, 203, 183, 40))
        self._add(body, 60, self._vehicle_items)
        base = math.dist(left, right)
        up = (-(right[1] - left[1]) / base, (right[0] - left[0]) / base)
        radius = profile.wheel_radius_m * self.section.units
        wheels = QPainterPath()
        for x, z in (left, right):
            (x, z), = self._drawn([(x + up[0] * profile.wheel_radius_m, z + up[1] * profile.wheel_radius_m)])
            wheels.addEllipse(QPointF(x, -z), radius, radius)
            wheels.addEllipse(QPointF(x, -z), radius * 0.15, radius * 0.15)
        item = QGraphicsPathItem(wheels)
        item.setPen(_pen("#d8dde3", 1.6))
        self._add(item, 61, self._vehicle_items)
        for tight in (result.under, result.overhead):
            if tight is not None and tight.index == index:
                (x, z), = self._drawn([tight.point])
                ring = QPainterPath()
                ring.addEllipse(QPointF(0, 0), 9, 9)
                item = QGraphicsPathItem(ring)
                item.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
                item.setPen(_pen(PASS if tight.gap_m >= -1e-4 else FAIL, 2.2))
                item.setPos(x, -z)
                item.setToolTip(f"{tight.gap_m * 1000:.0f} mm to spare · {tight.part}")
                self._add(item, 95, self._vehicle_items)

    def show_position(self, index: int) -> None:
        self._stop_play()
        self.slider.setValue(index)
        self._render_vehicle()

    def toggle_play(self) -> None:
        if self._play.isActive():
            self._stop_play()
            return
        if self.result is None:
            return
        if self.slider.value() >= self.slider.maximum():
            self.slider.setValue(0)
        self._play.start()
        self.play_button.setText("Pause")

    def _stop_play(self) -> None:
        self._play.stop()
        self.play_button.setText("Drive")

    def _advance(self) -> None:
        if self.slider.value() >= self.slider.maximum():
            self._stop_play()
            return
        self.slider.setValue(self.slider.value() + max(1, self.slider.maximum() // 400))

    # ---- Marked lines ---------------------------------------------------------------

    def _render_lines(self) -> None:
        keep = self._selected_ids()
        self.view.scene.blockSignals(True)
        self._clear(self._line_items)
        for role, element in self.section.lines:
            item = HitPathItem(_line_path(element.points, element.closed), f"section:{element.id}")
            item.setPen(_pen(ROLE_COLORS[role], 3))
            item.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsSelectable)
            item.setToolTip(f"{ROLES[role]} · click to select, Delete to remove")
            self._add(item, 50, self._line_items)
            item.setSelected(element.id in keep)
        self.view.scene.blockSignals(False)
        self._render_grips()

    def _selected_ids(self) -> set[str]:
        return {item.data(1).split(":", 1)[1] for item in self._line_items if item.isSelected()}

    def _selected(self) -> SketchElement | None:
        ids = self._selected_ids()
        return self.section.find(next(iter(ids))) if self.section and len(ids) == 1 else None

    def delete_selection(self) -> None:
        ids = self._selected_ids()
        if ids:
            self._edit(self.section.without(ids), "Delete section line")

    def set_role(self, role: str) -> None:
        """What the next lines are, and what the selected ones become."""
        self.role = role
        ids = self._selected_ids() if self.section else set()
        if ids:
            self._edit(replace(self.section, lines=tuple(
                (role if element.id in ids else old, element) for old, element in self.section.lines)),
                f"Mark as {ROLES[role].lower()}")
        self._render_preview(None)

    def _render_grips(self) -> None:
        if self._dragging is not None:
            return
        self._clear(self._grips)
        element = None if self.tool else self._selected()
        # A picked outline can have hundreds of points; those are not for stretching.
        if element is not None and len(element.controls) <= 60:
            for role, (x, y) in element.grips():
                centre = role == "centre"
                grip = GripItem(role, "square", QPointF(x, -y), self._grip_dragged,
                                "Drag to move it" if centre else "Drag to stretch this point",
                                45.0 if centre else 0.0, "#ffd166")
                self._add(grip, 140, self._grips)
        self._place_dimensions()

    def _grip_dragged(self, role: str, scene_point: QPointF, live: bool) -> None:
        element = self._dragging or self._selected()
        if element is None:
            return
        original = self.section.find(element.id)
        point = self._place((scene_point.x(), -scene_point.y()), original.anchor_for(role), exclude=element.id)
        changed = original.drag_grip(role, point)
        if live:
            self._dragging = changed
            for item in self._line_items:
                if item.data(1) == f"section:{changed.id}":
                    item.setPath(_line_path(changed.points, changed.closed))
            places = dict(changed.grips())
            for grip in self._grips:
                if grip.role != role and grip.role in places:
                    x, y = places[grip.role]
                    grip.setPos(x, -y)
            self._place_dimensions()
            return
        self._dragging = None
        # Let the grip finish its own release before it is replaced.
        QTimer.singleShot(0, lambda: self._finish_drag(changed))

    def _finish_drag(self, changed: SketchElement) -> None:
        if self.section is None or self.section.find(changed.id) is None:
            return
        if self.section.find(changed.id) == changed:
            self._render_grips()
        else:
            self._edit(self.section.with_element(changed), "Stretch section line")

    def _place_dimensions(self) -> None:
        """Lengths beside the line being drawn, stretched or selected."""
        element = self._preview if self.tool else self._dragging or (self._selected() if self.section else None)
        sizes = element.dimensions() if element is not None else []
        while len(self._boxes) < len(sizes):
            box = DimensionBox(self.view.viewport())
            box.entered.connect(self._dimension_entered)
            self._boxes.append(box)
        for box in self._boxes[len(sizes):]:
            box.hide()
        for box, (name, prefix, length, a, b, editable) in zip(self._boxes, sizes):
            box.show_length(name, prefix, length / self.section.units, editable and not self.tool)
            box.place(*(QPointF(self.view.mapFromScene(QPointF(x, -y))) for x, y in (a, b)))

    def _dimension_entered(self, name: str, metres: float) -> None:
        element = self._selected()
        self.view.setFocus()
        if element is not None:
            self._edit(self.section.with_element(element.with_dimension(name, metres * self.section.units)),
                       "Set section line length")

    # ---- Drawing tools --------------------------------------------------------------

    def start_tool(self, tool: str) -> None:
        if self.section is None:
            return
        self._reset_tool()
        self.tool = tool
        self.view.scene.clearSelection()
        self.view.pick_mode = tool == "pick"
        self.view.sketch_mode = tool != "pick"
        self.view.setCursor(Qt.CursorShape.PointingHandCursor if tool == "pick" else Qt.CursorShape.CrossCursor)
        self.view.setFocus()
        self._prompt()
        self.toolChanged.emit(tool)

    def stop_tool(self) -> None:
        if not self.tool:
            return
        self.tool = ""
        self._reset_tool()
        self.view.pick_mode = self.view.sketch_mode = False
        self.view.setCursor(Qt.CursorShape.ArrowCursor)
        self._render_grips()
        self.toolChanged.emit("")

    def _reset_tool(self) -> None:
        self._clicks, self._tangent = [], None
        self._render_preview(None)

    def _prompt(self) -> None:
        prompts = sketching.PROMPTS[self.tool]
        self.message.emit(f"{ROLES[self.role]} · {sketching.TOOLS[self.tool]}: "
                          f"{prompts[min(len(self._clicks), len(prompts) - 1)]}", 0)

    def _tolerance(self) -> float:
        return 8.0 / max(abs(self.view.transform().m11()), 1e-12)

    def _place(self, point, anchor=None, *, exclude: str | None = None):
        """A clicked or dragged point after Ortho and snapping."""
        shift = bool(QApplication.keyboardModifiers() & Qt.KeyboardModifier.ShiftModifier)
        if anchor is not None and self.ortho_action.isChecked() != shift:
            dx, dy = abs(point[0] - anchor[0]), abs(point[1] - anchor[1])
            point = (point[0], anchor[1]) if dx >= dy else (anchor[0], point[1])
        self._snapped = None
        if self.snap_action.isChecked():
            reach = self._tolerance()
            for target in sketching.snap_targets(e for _role, e in self.section.lines if e.id != exclude):
                if math.dist(target, point) < reach:
                    self._snapped, reach = target, math.dist(target, point)
            hit = self._index.nearest_vertex(QPointF(point[0], -point[1]), reach) if self._index else None
            if hit is not None:
                self._snapped = (hit.x(), -hit.y())
        return self._snapped or point

    def _clicked(self, x: float, y: float) -> None:
        point = self._place((x, y), self._clicks[-1] if self._clicks else None)
        if self.tool == "arc_tangent" and not self._clicks:
            found = next(filter(None, (sketching.end_tangent(element, point, self._tolerance())
                                       for _role, element in reversed(self.section.lines))), None)
            if found is None:
                self.message.emit("Start a tangent arc on the end of a marked line or arc", 5000)
                return
            point, self._tangent = found
        self._clicks.append(point)
        needed = sketching.CLICKS[self.tool]
        if needed is not None and len(self._clicks) >= needed:
            self._finish_element()
        self._prompt()
        self._render_preview(None)

    def _finish_element(self) -> None:
        tool, tangent = self.tool, self._tangent if self.tool == "arc_tangent" else None
        element = SketchElement.build(tool, self._clicks, tangent or ())
        self._clicks = []
        if element is None or element.length() <= 0:
            return
        if tool in ("line", "arc_tangent"):
            # Lines and tangent arcs chain on from the last end.
            before, end = element.points[-2:]
            self._clicks = [end]
            self._tangent = (end[0] - before[0], end[1] - before[1])
        self._edit(self.section.with_line(self.role, element), f"Draw {ROLES[self.role].lower()} line")

    def _moved(self, x: float, y: float) -> None:
        if self.tool:
            self._render_preview(self._place((x, y), self._clicks[-1] if self._clicks else None))

    def _render_preview(self, cursor) -> None:
        self._clear(self._tool_items)
        self._preview = None
        if self.tool and cursor is not None:
            clicks = [*self._clicks, cursor]
            if self._clicks:
                made = sketching.shape(self.tool, clicks, tangent=self._tangent)
                points, closed = made or (clicks, False)
                item = QGraphicsPathItem(_line_path(points, closed))
                item.setPen(_pen(ROLE_COLORS[self.role], 2.4, Qt.PenStyle.DashLine))
                self._add(item, 120, self._tool_items)
                self._preview = SketchElement.build(self.tool, clicks, self._tangent or ())
            if self._snapped is not None:
                mark = QPainterPath()
                mark.addRect(QRectF(-6, -6, 12, 12))
                item = QGraphicsPathItem(mark)
                item.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
                item.setPen(_pen("#ffd166", 1.8))
                item.setPos(self._snapped[0], -self._snapped[1])
                self._add(item, 130, self._tool_items)
        self._place_dimensions()

    def _finished(self) -> None:
        """Enter, a right-click or a double-click: finish the curve, then the chain, then the tool."""
        if self.tool == "spline" and len(self._clicks) >= 2:
            self._finish_element()
            self._render_preview(None)
            self._prompt()
        else:
            self._escape()

    def _escape(self) -> None:
        if self._clicks:
            self._reset_tool()
            self._prompt()
        else:
            self.stop_tool()

    def _pick(self, x: float, y: float) -> None:
        handle = self._index.pick(QPointF(x, y), self._tolerance()) if self._index else None
        if handle is None:
            self.message.emit("No line there", 3000)
            return
        self._mark({handle})

    def _pick_window(self, rect: QRectF) -> None:
        self._mark(self._index.inside(rect) if self._index else set())

    def _mark(self, handles: set[str]) -> None:
        """Copy underlay lines into the section; picking a marked line again takes the mark off."""
        section = self.section
        present = {element.points: element.id for role, element in section.lines if role == self.role}
        added, marked = [], []
        for handle in sorted(handles):
            for polygon in self._index.paths[handle].toSubpathPolygons():
                points = [(p.x(), -p.y()) for p in polygon]
                closed = len(points) > 3 and points[0] == points[-1]
                if len(points) < 2:
                    continue
                element = SketchElement.new("line" if len(points) == 2 else "polyline",
                                            points[:-1] if closed else points, closed)
                if element.points in present:
                    marked.append(present[element.points])
                else:
                    added.append((self.role, element))
        if added:
            self._edit(replace(section, lines=(*section.lines, *added)), f"Mark {ROLES[self.role].lower()}")
        elif marked:
            self._edit(section.without(marked), f"Unmark {ROLES[self.role].lower()}")

    # ---- Output ---------------------------------------------------------------------

    def picture(self, width: int = 2400) -> QImage:
        """The view as it is framed, without the grips and tools."""
        size = self.view.viewport().size()
        image = QImage(width, max(1, round(width * size.height() / max(1, size.width()))), QImage.Format.Format_RGB32)
        image.fill(self.view.backgroundBrush().color())
        for item in (*self._grips, *self._tool_items):
            item.hide()
        painter = QPainter(image)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        # The view's own painting keeps screen-sized marks in place, which the scene's does not.
        self.view.render(painter, QRectF(image.rect()), self.view.viewport().rect())
        painter.end()
        for item in (*self._grips, *self._tool_items):
            item.show()
        return image

    def export_dxf(self, target: str, unit_code: int, source_header) -> None:
        """Write the vehicle, what it sweeps and the marked lines at the section's own coordinates."""
        if self.result is None:
            raise ValueError(self.error or "There is no result to export.")
        output = ezdxf.new("R2010")
        output.units = unit_code
        for name in ("$MEASUREMENT", "$INSBASE"):
            if name in source_header:
                output.header[name] = source_header[name]
        model = output.modelspace()
        for name, color in (("Swept", 3), ("Vehicle", 7), ("Ground", 30), ("Overhead", 4), ("Boundary", 1)):
            output.layers.new(f"OASP-Section-{name}", dxfattribs={"color": color})
        for polygon in polygons(self.result.swept):
            for ring in (polygon.exterior, *polygon.interiors):
                model.add_lwpolyline(self._drawn(ring.coords)[:-1], close=True,
                                     dxfattribs={"layer": "OASP-Section-Swept"})
        profile, layer = self.section.profile, {"layer": "OASP-Section-Vehicle"}
        places = {self.slider.value(), self.result.under.index}
        if self.result.overhead is not None:
            places.add(self.result.overhead.index)
        for index in sorted(places):
            left, right = (tuple(map(float, w[index])) for w in (self.result.left_wheel, self.result.right_wheel))
            model.add_lwpolyline(self._drawn(body_points(profile, self.section.facing, left, right)), close=True,
                                 dxfattribs=layer)
            base = math.dist(left, right)
            up = (-(right[1] - left[1]) / base, (right[0] - left[0]) / base)
            for x, z in (left, right):
                centre, = self._drawn([(x + up[0] * profile.wheel_radius_m, z + up[1] * profile.wheel_radius_m)])
                model.add_circle(centre, profile.wheel_radius_m * self.section.units, dxfattribs=layer)
        for role, element in self.section.lines:
            model.add_lwpolyline(element.points, close=element.closed,
                                 dxfattribs={"layer": f"OASP-Section-{ROLES[role]}"})
        xs, ys = zip(*(self._drawn(self.result.swept.envelope.exterior.coords)))
        model.reset_extents((min(xs), min(ys), 0), (max(xs), max(ys), 0))
        output.saveas(target)
