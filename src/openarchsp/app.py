"""Application entry point for OpenArch Swept Paths."""

from __future__ import annotations

import json
import datetime
import math
import re
import sys
import tempfile
import uuid
from collections.abc import Callable, Sequence
from dataclasses import fields, replace
from html import escape
from urllib.parse import urlsplit
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen

import ezdxf
from ezdxf.bbox import extents as dxf_extents
from PySide6.QtCore import (
    QBuffer, QByteArray, QIODevice, QMimeData, QObject, QPointF, QRect, QRectF, QRunnable, QSettings, QSize,
    QSizeF, QThreadPool, QTimer, QUrl, Qt, Signal,
)
from PySide6.QtGui import (
    QAction,
    QActionGroup,
    QBrush,
    QColor,
    QCursor,
    QDesktopServices,
    QImage,
    QIcon,
    QKeySequence,
    QPainter,
    QPainterPath,
    QPolygonF,
    QFont,
    QTransform,
    QPen,
    QUndoStack,
)
from PySide6.QtSvg import QSvgRenderer
from PySide6.QtWidgets import (
    QApplication,
    QCheckBox,
    QComboBox,
    QCommandLinkButton,
    QDockWidget,
    QDialog,
    QDialogButtonBox,
    QDoubleSpinBox,
    QFileDialog,
    QFormLayout,
    QGridLayout,
    QFrame,
    QGraphicsEllipseItem,
    QGraphicsItem,
    QGraphicsPathItem,
    QGraphicsRectItem,
    QGraphicsPolygonItem,
    QGraphicsSimpleTextItem,
    QGraphicsView,
    QHeaderView,
    QInputDialog,
    QLabel,
    QLineEdit,
    QListWidget,
    QListWidgetItem,
    QMainWindow,
    QMenu,
    QMessageBox,
    QStatusBar,
    QProgressBar,
    QRubberBand,
    QPushButton,
    QStackedWidget,
    QTabWidget,
    QToolButton,
    QScrollArea,
    QSizePolicy,
    QSlider,
    QSplitter,
    QTableWidget,
    QTableWidgetItem,
    QToolBar,
    QTreeWidget,
    QTreeWidgetItem,
    QVBoxLayout,
    QWidget,
    QHBoxLayout,
)

from openarchsp import theme
from openarchsp.report import (
    ENVELOPE_COLOR, FORWARD_COLOR, LIMIT_COLOR, REVERSE_COLOR, VEHICLE_COLOR, PathFindings, ReportDialog, ReportOptions,
)
from openarchsp.logs import AUTOSAVE_DIR, LOG_DIR, log, setup_logging
from openarchsp.playback import (
    PlaybackScale, ScaleMark, angles_at, driven_wheel_angles, interpolated_poses, nearest_on_route, position_on_route,
    route_pose,
)
from openarchsp.parking import (
    ANGLED, LAYOUTS, NINETY, PARALLEL, EnvelopeTemplate, ParkingLot, default_aisle_m,
    default_bay, lot_geometry, snap_direction, snap_lot_end, template_geometry,
)
from openarchsp.start_screen import StartScreen
from openarchsp.analysis import check_envelope_clearance, modelspace_layers
from openarchsp.history import EditCommand, EditorState, PathState, undoable
from openarchsp.dimension import DimensionBox
from openarchsp.drawing import background_pen, batch_paths, make_scene, new_scene, prepare_background, prepare_section, read_dxf
from openarchsp.underlay import UnderlayIndex
from openarchsp.section import BOUNDARY, GROUND, OVERHEAD, ROLES, Section
from openarchsp.section_page import TOOLS as SECTION_TOOLS, SectionPage
from openarchsp.sketch import CLICKS as SKETCH_CLICKS, PROMPTS as SKETCH_PROMPTS, TOOLS as SKETCH_TOOLS, SketchElement
from openarchsp import sketch as sketching
from openarchsp.project_setup import USER_LIBRARY_SOURCE, LocationDialog, VehicleLibraryDialog, format_lot_plan, format_site_address
from openarchsp.project import (
    CHECK_NAMES, PARKING_CHECK, PASSAGE_CHECK, PathPose, PathSettings, Project, SweptPathDocument,
    calculate_path, enforce_gears, save_project, set_gear_from, set_leg_gear, shift_stops_for_delete, shift_stops_for_insert,
)
from openarchsp.placement import (
    END_WAYPOINT_COLOR,
    SELECTED_POSE_COLOR,
    START_WAYPOINT_COLOR,
    VEHICLE_BODY_Z,
    CollapsibleSection,
    GripItem,
    HitPathItem,
    RouteLineItem,
    STOP_WAYPOINT_COLOR,
    ProtractorItem,
    SnapshotFrameItem,
    SteeringControlsPanel,
    combination_items,
    motion_direction,
    WaypointSteering,
    static_vehicle_items,
    vehicle_reach,
    wrap_degrees,
)
from openarchsp.swept_path import polygons
from openarchsp import __version__
from openarchsp.standard_profiles import standard_vehicle_geometries
from openarchsp.vehicles import (
    CUSTOM_RIGID_VEHICLE,
    STANDARD_VEHICLES,
    VehicleDefinition,
)
from openarchsp.vehicle_kinematics import CombinationGeometry, SimulationResult


def asset_path(name: str) -> Path:
    """Resolve a packaged brand asset in development and frozen builds."""
    if getattr(sys, "frozen", False):
        return Path(sys._MEIPASS) / "openarchsp" / "assets" / name
    return Path(__file__).resolve().parent / "assets" / name


def action_icon(name: str) -> QIcon:
    icon_file = asset_path(f"icons/{name}.svg")
    # Importing QtSvg makes PyInstaller include the SVG image plugin used by QIcon.
    if not QSvgRenderer(str(icon_file)).isValid():
        return QIcon()
    # Drawn in the colours of the current dark or light mode.
    return theme.themed_icon(icon_file)


def command_button(label, icon, parent=None):
    button = QToolButton(parent)
    button.setText(label)
    button.setIcon(action_icon(icon))
    button.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextUnderIcon)
    button.setAccessibleName(label)
    return button


SKETCH_COLOR = "#7fc8f8"
BOUNDARY_COLOR = "#e24a4a"
HOVER_COLOR = "#ffd166"
HIDE_COLOR = "#ff8c42"
HIDDEN_COLOR = "#e0409a"
# Line widths on screen, in pixels.
UNDERLAY_PX = 1.0                   # the drawing underlay, and lines drawn with Draw
BOUNDARY_PX = UNDERLAY_PX + 2.0     # site boundaries, picked or drawn
HIDDEN_PX = 3.0                     # hidden lines shown by Reveal Hidden
RECENT_LIMIT = 10
# The Site tools that work until they are finished (tick) or discarded (cross).
SITE_MODES = {"boundary": "Boundary", "draw": "Draw", "hide": "Hide Elements", "reveal": "Reveal Hidden"}


class _RibbonGrid(QWidget):
    """Holds a compact ribbon section's buttons; its actions() are the section's tools."""

    def __init__(self, title: str) -> None:
        super().__init__()
        self.setObjectName("ribbonGrid")
        self.setAccessibleName(title)
        self.widgets: dict[QAction, QWidget] = {}

    def widgetForAction(self, action: QAction):
        return self.widgets.get(action)


class ParkingLotForm(QWidget):
    """Layout and dimensions of a parking lot or a placed design envelope.

    Used in the Parameters sidebar (``changed`` fires on every edit) and in
    the Edit dialog.
    """

    changed = Signal(object)

    def __init__(self, lot, parent=None) -> None:
        super().__init__(parent)
        template = isinstance(lot, EnvelopeTemplate)
        self.lot = lot
        if template:
            # A placed envelope has a bay size but no row or driveway.
            lot = ParkingLot("", (0, 0), (1, 0), NINETY, 90.0, lot.bay_width_m, lot.bay_length_m,
                             5.8, 1, lot.envelope)
        form = QFormLayout(self)
        form.setContentsMargins(0, 0, 0, 0)

        def metres(value, low=0.0, high=50.0):
            spin = QDoubleSpinBox()
            spin.setRange(low, high)
            spin.setDecimals(2)
            spin.setSingleStep(0.05)
            spin.setSuffix(" m")
            spin.setValue(value)
            spin.setKeyboardTracking(False)
            return spin

        self.layout_combo = QComboBox()
        for key, text in LAYOUTS.items():
            self.layout_combo.addItem(text, key)
        self.layout_combo.setCurrentIndex(list(LAYOUTS).index(lot.layout))
        self.angle = QDoubleSpinBox()
        self.angle.setRange(30.0, 75.0)
        self.angle.setDecimals(0)
        self.angle.setSuffix("°")
        self.angle.setKeyboardTracking(False)
        self.angle.setValue(lot.angle_deg if lot.layout == ANGLED else 45.0)
        self.width = metres(lot.bay_width_m, 1.5, 6.0)
        self.length = metres(lot.bay_length_m, 3.0, 12.0)
        self.aisle = metres(lot.aisle_m, 0.0, 20.0)
        self.side = QComboBox()
        self.side.addItems(["Left of the picked line", "Right of the picked line"])
        self.side.setCurrentIndex(0 if lot.side > 0 else 1)
        self.opposite = QCheckBox("Second row across the driveway")
        self.opposite.setChecked(bool(getattr(self.lot, "opposite", False)))
        self.defaults = QPushButton("AS 2890.1 defaults")
        self.defaults.setToolTip("Reset bay and driveway sizes to the B85 defaults for this layout")
        self.defaults.clicked.connect(self._apply_defaults)
        self.heading = QDoubleSpinBox()
        self.heading.setRange(-360.0, 360.0)
        self.heading.setDecimals(1)
        self.heading.setSuffix("°")
        self.heading.setKeyboardTracking(False)
        if template:
            self.heading.setValue(self.lot.heading_deg)
            form.addRow("Facing", self.heading)
        else:
            form.addRow("Layout", self.layout_combo)
            form.addRow("Bay angle", self.angle)
        form.addRow("Bay width", self.width)
        form.addRow("Bay length", self.length)
        if not template:
            form.addRow("Driveway width", self.aisle)
            form.addRow("Bays on", self.side)
            form.addRow("", self.opposite)
            form.addRow("", self.defaults)
        self.parallel_clearance = metres(lot.envelope.parallel_clearance_m, 0.0, 2.0)
        if not template:
            form.addRow("Parallel bay clearance", self.parallel_clearance)
        note = QLabel("Design envelope after AS/NZS 2890.1 Figure 5.2. Check it against the "
                      "standard for your user class.")
        note.setWordWrap(True)
        note.setStyleSheet("color: #838c92;")
        form.addRow(note)
        self.layout_combo.currentIndexChanged.connect(self._layout_changed)
        self._layout_changed()
        for spin in (self.angle, self.width, self.length, self.aisle, self.heading, self.parallel_clearance):
            spin.valueChanged.connect(self._emit)
        self.layout_combo.currentIndexChanged.connect(self._emit)
        self.side.currentIndexChanged.connect(self._emit)
        self.opposite.toggled.connect(self._emit)

    def _layout_changed(self, *_args) -> None:
        self.angle.setEnabled(self.layout_combo.currentData() == ANGLED)

    def _emit(self, *_args) -> None:
        self.changed.emit(self.result_lot())

    def _apply_defaults(self) -> None:
        layout = self.layout_combo.currentData()
        width, length = default_bay(layout)
        angle = 90.0 if layout == NINETY else 0.0 if layout == PARALLEL else self.angle.value()
        for spin, value in ((self.width, width), (self.length, length),
                            (self.aisle, default_aisle_m(layout, angle))):
            spin.blockSignals(True)
            spin.setValue(value)
            spin.blockSignals(False)
        self._emit()

    def result_lot(self):
        envelope = replace(self.lot.envelope, parallel_clearance_m=self.parallel_clearance.value())
        if isinstance(self.lot, EnvelopeTemplate):
            return self.lot.copy(heading_deg=self.heading.value() % 360.0, bay_width_m=self.width.value(),
                                 bay_length_m=self.length.value(), envelope=envelope)
        layout = self.layout_combo.currentData()
        angle = 90.0 if layout == NINETY else 0.0 if layout == PARALLEL else self.angle.value()
        return self.lot.copy(
            layout=layout, angle_deg=angle, bay_width_m=self.width.value(),
            bay_length_m=self.length.value(), aisle_m=self.aisle.value(),
            side=1 if self.side.currentIndex() == 0 else -1, envelope=envelope,
            opposite=self.opposite.isChecked(),
        )


class ParkingLotDialog(QDialog):
    """The parking lot form in a dialog with OK and Cancel."""

    def __init__(self, parent, lot) -> None:
        super().__init__(parent)
        self.setWindowTitle("Design envelope" if isinstance(lot, EnvelopeTemplate) else "Parking lot")
        layout = QVBoxLayout(self)
        self.form = ParkingLotForm(lot, self)
        layout.addWidget(self.form)
        buttons = QDialogButtonBox(QDialogButtonBox.StandardButton.Ok | QDialogButtonBox.StandardButton.Cancel)
        buttons.accepted.connect(self.accept)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    def result_lot(self):
        return self.form.result_lot()


class DrawingView(QGraphicsView):
    worldClicked = Signal(float, float)
    positionClicked = Signal(float, float)
    positionMoved = Signal(float, float)
    worldMoved = Signal(float, float)
    finishRequested = Signal()
    insertWaypointRequested = Signal(float, float)
    deleteRequested = Signal()
    removeLastPointRequested = Signal()
    placementMoved = Signal(float, float)
    placementClicked = Signal(float, float)
    placementCancelled = Signal()
    turnRequested = Signal()
    parkingClicked = Signal(float, float)
    parkingMoved = Signal(float, float)
    parkingCancelled = Signal()
    pickClicked = Signal(float, float)       # scene coordinates
    pickWindow = Signal(QRectF)              # scene rectangle
    pickAccepted = Signal()
    pickCancelled = Signal()
    pickHovered = Signal(float, float)       # scene coordinates
    pickHoverEnded = Signal()
    sketchClicked = Signal(float, float)     # drawing coordinates
    sketchMoved = Signal(float, float)
    sketchFinished = Signal()
    sketchCancelled = Signal()
    contextRequested = Signal(object, object)   # scene item, global position
    viewChanged = Signal()

    def __init__(self) -> None:
        super().__init__()
        self.drawing_mode = False
        self.position_mode = False
        self.parking_mode = False
        self.pick_mode = False
        self.sketch_mode = False
        self._pick_origin = None
        self._pick_band = None
        # While set, the drawing is washed out and these (path, pen) lines are drawn over it.
        self.pale_lines: list[tuple[QPainterPath, QPen]] | None = None
        self.insert_waypoint_mode = False
        # "" when idle, otherwise "position" then "heading" while placing a vehicle.
        self.placement_stage = ""
        self._pan_position = None
        self._pan_cursor = QCursor()
        self.scene = new_scene(self)
        self.setScene(self.scene)
        self.setBackgroundBrush(QColor("#1b1d20"))
        self.setRenderHint(QPainter.RenderHint.Antialiasing)
        self.setMouseTracking(True)
        self.setDragMode(QGraphicsView.DragMode.RubberBandDrag)
        self.setTransformationAnchor(QGraphicsView.ViewportAnchor.AnchorUnderMouse)
        self.setResizeAnchor(QGraphicsView.ViewportAnchor.AnchorViewCenter)

    def show_pale(self, lines: list | None) -> None:
        """Wash out the drawing and draw ``lines`` over it, or stop with None."""
        self.pale_lines = lines
        self.viewport().update()

    def drawForeground(self, painter: QPainter, rect: QRectF) -> None:
        super().drawForeground(painter, rect)
        if self.pale_lines is None:
            return
        painter.fillRect(rect, QColor(255, 255, 255, 175) if theme.is_light() else QColor(150, 160, 168, 165))
        painter.setBrush(Qt.BrushStyle.NoBrush)
        for path, pen in self.pale_lines:
            painter.setPen(pen)
            painter.drawPath(path)

    def leaveEvent(self, event: object) -> None:
        self.pickHoverEnded.emit()
        super().leaveEvent(event)

    def work_bounds(self) -> QRectF:
        """What is drawn: the visible underlay and everything placed or drawn on it."""
        bounds = QRectF()
        # Never ask an item for its parentItem() here: PySide then frees it twice when the window closes.
        for item in self.scene.items():
            if not item.isVisible():
                continue
            if item.flags() & QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations:
                # Screen-sized, so only its position counts.
                # (pos, as scenePos would add its pixel offset as if it were drawing units.)
                rect = QRectF(item.pos(), QSizeF(0, 0))
            elif isinstance(item, QGraphicsPathItem):
                rect = item.sceneTransform().mapRect(item.path().boundingRect())
            else:
                rect = item.sceneBoundingRect()
            # A straight line has no width or height, and would not count.
            bounds = bounds.united(rect.adjusted(-1e-6, -1e-6, 1e-6, 1e-6))
        return bounds

    def zoom_to_extents(self) -> None:
        bounds = self.work_bounds()
        if bounds.isNull():
            return
        margin = max(bounds.width(), bounds.height()) * 0.03
        bounds.adjust(-margin, -margin, margin, margin)
        self.scene.setSceneRect(self.scene.sceneRect().united(bounds))
        self.fitInView(bounds, Qt.AspectRatioMode.KeepAspectRatio)
        self.viewChanged.emit()

    def wheelEvent(self, event: object) -> None:
        factor = 1.2 if event.angleDelta().y() > 0 else 1 / 1.2
        self.scale(factor, factor)
        self.viewChanged.emit()

    def scrollContentsBy(self, dx: int, dy: int) -> None:
        super().scrollContentsBy(dx, dy)
        self.viewChanged.emit()

    def resizeEvent(self, event: object) -> None:
        super().resizeEvent(event)
        self.viewChanged.emit()

    def _protractor_at(self, event: object) -> bool:
        item = self.itemAt(event.position().toPoint())
        return isinstance(item, ProtractorItem) and item.rotated is not None

    def mousePressEvent(self, event: object) -> None:
        if event.button() == Qt.MouseButton.MiddleButton:
            self._pan_position = event.position().toPoint()
            self._pan_cursor = self.cursor()
            self.setCursor(Qt.CursorShape.ClosedHandCursor)
            event.accept()
            return
        if self.placement_stage:
            if event.button() == Qt.MouseButton.LeftButton:
                point = self.mapToScene(event.position().toPoint())
                self.placementClicked.emit(point.x(), -point.y())
            elif event.button() == Qt.MouseButton.RightButton:
                self.placementCancelled.emit()
            event.accept()
            return
        if self.sketch_mode:
            if event.button() == Qt.MouseButton.LeftButton:
                point = self.mapToScene(event.position().toPoint())
                self.sketchClicked.emit(point.x(), -point.y())
            elif event.button() == Qt.MouseButton.RightButton:
                self.sketchFinished.emit()
            event.accept()
            return
        if self.pick_mode:
            if event.button() == Qt.MouseButton.LeftButton:
                self._pick_origin = event.position().toPoint()
            elif event.button() == Qt.MouseButton.RightButton:
                self.pickAccepted.emit()
            event.accept()
            return
        if self.parking_mode:
            if event.button() == Qt.MouseButton.LeftButton:
                point = self.mapToScene(event.position().toPoint())
                self.parkingClicked.emit(point.x(), -point.y())
            elif event.button() == Qt.MouseButton.RightButton:
                self.parkingCancelled.emit()
            event.accept()
            return
        if (self.drawing_mode and event.button() == Qt.MouseButton.LeftButton
                and self._protractor_at(event)):
            # Rotating a placed vehicle takes priority over adding a waypoint.
            super().mousePressEvent(event)
            return
        if self.drawing_mode and event.button() == Qt.MouseButton.LeftButton:
            point = self.mapToScene(event.position().toPoint())
            self.worldClicked.emit(point.x(), -point.y())
            event.accept()
            return
        if self.position_mode and event.button() == Qt.MouseButton.LeftButton:
            point = self.mapToScene(event.position().toPoint())
            self.positionClicked.emit(point.x(), -point.y())
            event.accept()
            return
        if self.insert_waypoint_mode and event.button() == Qt.MouseButton.LeftButton:
            point = self.mapToScene(event.position().toPoint())
            self.insertWaypointRequested.emit(point.x(), -point.y())
            self.insert_waypoint_mode = False
            self.setCursor(Qt.CursorShape.ArrowCursor)
            event.accept()
            return
        if self.drawing_mode and event.button() == Qt.MouseButton.RightButton:
            self.finishRequested.emit()
            event.accept()
            return
        super().mousePressEvent(event)

    def busy(self) -> bool:
        """A tool is taking the clicks."""
        return bool(self.placement_stage or self.pick_mode or self.parking_mode or self.sketch_mode
                    or self.drawing_mode or self.position_mode or self.insert_waypoint_mode)

    def contextMenuEvent(self, event: object) -> None:
        if self.busy():
            event.accept()
            return
        for item in self.items(event.pos()):
            tag = item.data(1)
            if isinstance(tag, str) and tag.split(":", 1)[0] in ("path", "parking", "boundary", "sketch", "station") \
                    or type(item).__name__ == "WaypointItem":
                if not item.isSelected():
                    self.scene.clearSelection()
                    if item.flags() & QGraphicsItem.GraphicsItemFlag.ItemIsSelectable:
                        item.setSelected(True)
                self.contextRequested.emit(item, event.globalPos())
                event.accept()
                return
        self.contextRequested.emit(None, event.globalPos())
        event.accept()

    def mouseDoubleClickEvent(self, event: object) -> None:
        if event.button() == Qt.MouseButton.MiddleButton:
            self.zoom_to_extents()
            event.accept()
            return
        if self.placement_stage or self.pick_mode or self.parking_mode:
            event.accept()
            return
        if self.sketch_mode:
            self.sketchFinished.emit()
            event.accept()
            return
        if self.drawing_mode and event.button() == Qt.MouseButton.LeftButton:
            # Qt already sent the first press, which committed the final waypoint.
            self.finishRequested.emit()
            event.accept()
            return
        super().mouseDoubleClickEvent(event)

    def mouseMoveEvent(self, event: object) -> None:
        if self.placement_stage and self._pan_position is None:
            point = self.mapToScene(event.position().toPoint())
            self.placementMoved.emit(point.x(), -point.y())
        if self.drawing_mode and self._pan_position is None:
            point = self.mapToScene(event.position().toPoint())
            self.worldMoved.emit(point.x(), -point.y())
        if self.parking_mode and self._pan_position is None:
            point = self.mapToScene(event.position().toPoint())
            self.parkingMoved.emit(point.x(), -point.y())
        if self.sketch_mode and self._pan_position is None:
            point = self.mapToScene(event.position().toPoint())
            self.sketchMoved.emit(point.x(), -point.y())
        if self.position_mode and self._pan_position is None:
            point = self.mapToScene(event.position().toPoint())
            self.positionMoved.emit(point.x(), -point.y())
        if self.pick_mode and self._pick_origin is None and self._pan_position is None:
            point = self.mapToScene(event.position().toPoint())
            self.pickHovered.emit(point.x(), point.y())
        if self.pick_mode and self._pick_origin is not None and self._pan_position is None:
            current = event.position().toPoint()
            if (current - self._pick_origin).manhattanLength() > 4:
                if self._pick_band is None:
                    self._pick_band = QRubberBand(QRubberBand.Shape.Rectangle, self.viewport())
                self._pick_band.setGeometry(QRect(self._pick_origin, current).normalized())
                self._pick_band.show()
        if self._pan_position is not None:
            current = event.position().toPoint()
            delta = current - self._pan_position
            self._pan_position = current
            self.horizontalScrollBar().setValue(self.horizontalScrollBar().value() - delta.x())
            self.verticalScrollBar().setValue(self.verticalScrollBar().value() - delta.y())
            event.accept()
            return
        super().mouseMoveEvent(event)

    def mouseReleaseEvent(self, event: object) -> None:
        if self.pick_mode and event.button() == Qt.MouseButton.LeftButton and self._pick_origin is not None:
            origin, current = self._pick_origin, event.position().toPoint()
            self._pick_origin = None
            if self._pick_band is not None:
                self._pick_band.hide()
            if (current - origin).manhattanLength() > 4:
                a, b = self.mapToScene(origin), self.mapToScene(current)
                self.pickWindow.emit(QRectF(a, b).normalized())
            else:
                point = self.mapToScene(current)
                self.pickClicked.emit(point.x(), point.y())
            event.accept()
            return
        if event.button() == Qt.MouseButton.MiddleButton and self._pan_position is not None:
            self._pan_position = None
            self.setCursor(self._pan_cursor)
            event.accept()
            return
        super().mouseReleaseEvent(event)

    def keyPressEvent(self, event: object) -> None:
        if event.key() == Qt.Key.Key_Escape and self.placement_stage:
            self.placementCancelled.emit()
            event.accept()
            return
        if event.key() == Qt.Key.Key_Space and (self.placement_stage or self.parking_mode):
            if not event.isAutoRepeat():
                self.turnRequested.emit()
            event.accept()
            return
        if self.sketch_mode and event.key() in (Qt.Key.Key_Return, Qt.Key.Key_Enter):
            self.sketchFinished.emit()
            event.accept()
            return
        if self.sketch_mode and event.key() == Qt.Key.Key_Escape:
            self.sketchCancelled.emit()
            event.accept()
            return
        if self.pick_mode and event.key() in (Qt.Key.Key_Return, Qt.Key.Key_Enter):
            self.pickAccepted.emit()
            event.accept()
            return
        if self.pick_mode and event.key() == Qt.Key.Key_Escape:
            self.pickCancelled.emit()
            event.accept()
            return
        if event.key() == Qt.Key.Key_Escape and self.parking_mode:
            self.parkingCancelled.emit()
            event.accept()
            return
        if event.key() in (Qt.Key.Key_Delete, Qt.Key.Key_Backspace) and not (
                self.sketch_mode or self.pick_mode or self.parking_mode or self.placement_stage):
            if self.drawing_mode and event.key() == Qt.Key.Key_Backspace:
                self.removeLastPointRequested.emit()
            else:
                self.deleteRequested.emit()
            event.accept()
            return
        if event.key() == Qt.Key.Key_Escape and self.insert_waypoint_mode:
            self.insert_waypoint_mode = False
            self.setCursor(Qt.CursorShape.ArrowCursor)
            event.accept()
            return
        if event.key() == Qt.Key.Key_Escape and self.drawing_mode:
            self.finishRequested.emit()
            event.accept()
            return
        if event.key() == Qt.Key.Key_Escape and self.position_mode:
            self.finishRequested.emit()
            event.accept()
            return
        super().keyPressEvent(event)


class _PreviewSignals(QObject):
    finished = Signal(int, object, str)


class _PreviewWorker(QRunnable):
    """Calculate one drawing preview without blocking mouse interaction."""

    def __init__(self, token, route, geometry, settings, units, fast, reverse_segments=None, pose=None):
        super().__init__()
        self.token = token
        self.arguments = route, geometry, settings, units, fast, reverse_segments, pose
        self.signals = _PreviewSignals()

    def run(self) -> None:
        try:
            payload = calculate_path(*self.arguments)
            self.signals.finished.emit(self.token, payload, "")
        except Exception as error:
            self.signals.finished.emit(self.token, None, str(error))


class _ClearanceSignals(QObject):
    finished = Signal(object, str)


class _ClearanceWorker(QRunnable):
    def __init__(self, envelope, document, layers, scale):
        super().__init__()
        self.envelope, self.document, self.layers, self.scale = envelope, document, layers, scale
        self.signals = _ClearanceSignals()

    def run(self):
        try:
            self.signals.finished.emit(
                check_envelope_clearance(self.envelope, self.document, self.layers, self.scale), ""
            )
        except Exception as error:
            self.signals.finished.emit(None, str(error))


class _UpdateSignals(QObject):
    finished = Signal(object, str)


class _UpdateCheckWorker(QRunnable):
    def __init__(self):
        super().__init__()
        self.signals = _UpdateSignals()

    def run(self):
        request = Request(
            "https://api.github.com/repos/kristiangl/OpenArchSP/releases/latest",
            headers={"Accept": "application/vnd.github+json", "User-Agent": "OpenArch-Swept-Paths-Updater"},
        )
        try:
            with urlopen(request, timeout=8) as response:
                release = json.loads(response.read().decode("utf-8"))
            if not isinstance(release, dict) or release.get("draft") or release.get("prerelease"):
                raise ValueError("GitHub did not return a stable release.")
            if not release.get("tag_name") or not release.get("html_url"):
                raise ValueError("The latest release is missing its version or page URL.")
            self.signals.finished.emit(release, "")
        except HTTPError as error:
            self.signals.finished.emit(None, "No published release was found yet." if error.code == 404 else str(error))
        except (URLError, TimeoutError, OSError, ValueError, json.JSONDecodeError) as error:
            self.signals.finished.emit(None, str(error))


class _LoadSignals(QObject):
    progress = Signal(str, int)
    finished = Signal(object, str)


class _LoadWorker(QRunnable):
    """Runs ``prepare(source, target, progress)`` off the GUI thread."""

    def __init__(self, prepare: Callable, source: Path, target: Path):
        super().__init__()
        self.prepare = prepare
        self.source = source
        self.target = target
        self.signals = _LoadSignals()

    def run(self):
        try:
            payload = self.prepare(self.source, self.target, self.signals.progress.emit)
            self.signals.finished.emit(payload, "")
        except Exception as error:
            self.signals.finished.emit(None, str(error))


class LoadingDialog(QDialog):
    def __init__(self, parent, source):
        super().__init__(parent)
        self.setWindowTitle("Open drawing or project")
        self.setWindowFlag(Qt.WindowType.WindowCloseButtonHint, False)
        self.setMinimumWidth(380)
        layout = QVBoxLayout(self)
        layout.setContentsMargins(22, 18, 22, 18)
        title = QLabel(source.name)
        title.setTextFormat(Qt.TextFormat.PlainText)
        layout.addWidget(title)
        self.stage = QLabel("Opening file…")
        layout.addWidget(self.stage)
        self.bar = QProgressBar()
        self.bar.setRange(0, 0)
        layout.addWidget(self.bar)
        self.payload = None
        self.error = ""

    def update_stage(self, label, percent):
        self.stage.setText(label)
        self.bar.setRange(0, 0 if percent < 0 else 100)
        if percent >= 0:
            self.bar.setValue(percent)

    def finish(self, payload, error):
        self.payload = payload
        self.error = error
        self.accept()

    def reject(self):
        # The converter cannot be interrupted safely halfway through an import.
        pass


class CheckDialog(QDialog):
    """Asks what a new path is for."""

    TEXT = {
        PARKING_CHECK: ("check-parking", "Parking and tight turns. The vehicle drives from waypoint to waypoint on the "
                                         "wheel angles and gears you set there."),
        PASSAGE_CHECK: ("check-passage", "Driving through. The front axle follows the drawn path, with its corners "
                                         "rounded to the waypoint turn radius."),
    }

    def __init__(self, current: str, parent: QWidget | None = None) -> None:
        super().__init__(parent)
        self.setWindowTitle("New path")
        self.choice: str | None = None
        layout = QVBoxLayout(self)
        layout.setContentsMargins(18, 16, 18, 16)
        layout.setSpacing(10)
        layout.addWidget(QLabel("What do you want to check?"))
        for check, (icon, text) in self.TEXT.items():
            button = QCommandLinkButton(CHECK_NAMES[check], text)
            button.setIcon(action_icon(icon))
            button.setIconSize(QSize(30, 30))
            button.setMinimumWidth(430)
            button.clicked.connect(lambda _checked=False, value=check: self._choose(value))
            button.setAutoDefault(True)
            button.setDefault(check == current)
            if check == current:
                button.setFocus()
            layout.addWidget(button)
        note = QLabel("You can change this later in the Path tab.")
        note.setStyleSheet("color: #838c92; font-size: 11px;")
        layout.addWidget(note)

    def _choose(self, check: str) -> None:
        self.choice = check
        self.accept()

    @classmethod
    def ask(cls, current: str, parent: QWidget | None = None) -> str | None:
        dialog = cls(current, parent)
        dialog.exec()
        return dialog.choice


class WaypointItem(QGraphicsEllipseItem):
    """Screen-sized draggable route handle."""

    def __init__(
        self,
        index: int,
        point: tuple[float, float],
        color: str,
        moved_callback: Callable[[int, float, float, bool], None],
    ) -> None:
        super().__init__(-7, -7, 14, 14)
        self.index = index
        self.moved_callback = moved_callback
        self.setPos(point[0], -point[1])
        self.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsMovable)
        self.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsSelectable)
        self.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
        self.setFlag(QGraphicsItem.GraphicsItemFlag.ItemSendsGeometryChanges)
        self.setBrush(QColor(color))
        pen = QPen(QColor("#e7eaed"))
        pen.setCosmetic(True)
        pen.setWidthF(1.4)
        self.setPen(pen)
        self.setZValue(101)
        self.setToolTip(f"Waypoint {index + 1} · drag to move")

    def mouseReleaseEvent(self, event: object) -> None:
        super().mouseReleaseEvent(event)
        index, x, y = self.index, self.pos().x(), -self.pos().y()
        QTimer.singleShot(0, lambda: self.moved_callback(index, x, y, False))

    def mouseMoveEvent(self, event: object) -> None:
        super().mouseMoveEvent(event)
        self.moved_callback(self.index, self.pos().x(), -self.pos().y(), True)


class GeometryDialog(QDialog):
    """Edit a tractor/trailer assembly and its axle and coupling stations."""

    EXAMPLE = {
        "name": "Example combination (edit to match the actual vehicle)",
        "steer_axle_m": 3.8,
        "max_steer_deg": 35.0,
        "max_articulation_deg": 70.0,
        "source_reference": "Illustrative example only; replace with verified vehicle data",
        "units": [
            {
                "name": "Prime mover",
                "width_m": 2.5,
                "front_extent_m": 5.5,
                "rear_extent_m": 0.9,
                "axle_offsets_m": [3.8, 0.65, -0.65],
                "track_m": 2.0,
                "rear_hitch_m": 0.5,
            },
            {
                "name": "Semi-trailer",
                "width_m": 2.5,
                "front_extent_m": 9.6,
                "rear_extent_m": 3.3,
                "axle_offsets_m": [1.3, 0.0, -1.3],
                "track_m": 2.0,
                "front_hitch_m": 9.6,
            },
        ],
    }

    def __init__(
        self,
        vehicle_name: str,
        existing: CombinationGeometry | None,
        parent: QWidget | None = None,
        *,
        save_to_library=None,
    ) -> None:
        super().__init__(parent)
        self.save_to_library = save_to_library
        self.setWindowTitle(f"Vehicle template — {vehicle_name}")
        self.resize(1240, 700)
        self.geometry: CombinationGeometry | None = None
        layout = QVBoxLayout(self)
        help_label = QLabel(
            "Add the lead tractor first, then trailers and dollies in towing order. All "
            "distances are metres from each unit's rearmost axle-group centre; axle "
            "stations are comma-separated and positive forward. Front coupling is "
            "positive forward; rear coupling is positive behind the axle group and "
            "negative ahead. Check every station against the vehicle drawing."
        )
        help_label.setWordWrap(True)
        layout.addWidget(help_label)

        data = existing.to_dict() if existing else self.EXAMPLE
        settings = QFormLayout()
        self.name_edit = QLineEdit(str(data.get("name", vehicle_name)))
        self.steer_axle_spin = self._spin(float(data.get("steer_axle_m", 3.8)), 100.0)
        self.max_steer_spin = self._spin(float(data.get("max_steer_deg", 35.0)), 89.0)
        self.max_articulation_spin = self._spin(
            float(data.get("max_articulation_deg", 70.0)), 179.0
        )
        self.source_edit = QLineEdit(str(data.get("source_reference", "User-defined")))
        settings.addRow("Combination", self.name_edit)
        settings.addRow("Lead steer axle station (m)", self.steer_axle_spin)
        settings.addRow("Maximum centre road-wheel angle (°)", self.max_steer_spin)
        settings.addRow("Maximum articulation (°)", self.max_articulation_spin)
        settings.addRow("Source / notes", self.source_edit)
        layout.addLayout(settings)

        self.units_table = QTableWidget(0, 9)
        self.units_table.setHorizontalHeaderLabels(
            (
                "Component",
                "Width (m)",
                "Front extent (m)",
                "Rear extent (m)",
                "Axle stations from group centre (m, CSV)",
                "Track (m)",
                "Front coupling (m)",
                "Rear coupling (m)",
                "Hitch width (m)",
            )
        )
        self.units_table.setSelectionBehavior(
            QTableWidget.SelectionBehavior.SelectRows
        )
        self.units_table.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
        self.units_table.horizontalHeader().setSectionResizeMode(
            QHeaderView.ResizeMode.ResizeToContents
        )
        self.units_table.horizontalHeader().setSectionResizeMode(
            4, QHeaderView.ResizeMode.Stretch
        )
        layout.addWidget(self.units_table, 1)
        raw_units = data.get("units", [])
        if isinstance(raw_units, (list, tuple)):
            for unit in raw_units:
                if isinstance(unit, dict):
                    self._append_unit(unit)

        unit_actions = QHBoxLayout()
        for label, icon, callback in (
            ("Add tractor", "add", self._add_tractor),
            ("Add trailer", "add", self._add_trailer),
            ("Add converter dolly", "add", self._add_dolly),
            ("Add axle station", "add", self._add_axle),
            ("Remove axle station", "remove", self._remove_axle),
            ("Remove component", "remove", self._remove_unit),
            ("Move up", "up", lambda: self._move_unit(-1)),
            ("Move down", "down", lambda: self._move_unit(1)),
        ):
            button = command_button(label, icon)
            button.clicked.connect(callback)
            unit_actions.addWidget(button)
        unit_actions.addStretch(1)
        layout.addLayout(unit_actions)
        buttons = QDialogButtonBox(
            QDialogButtonBox.StandardButton.Save | QDialogButtonBox.StandardButton.Cancel
        )
        if self.save_to_library is not None:
            library = buttons.addButton("Save to library…", QDialogButtonBox.ButtonRole.ActionRole)
            library.setToolTip("Save this template as a new vehicle in the vehicle library")
            library.clicked.connect(self._save_to_library)
        buttons.accepted.connect(self._accept_geometry)
        buttons.rejected.connect(self.reject)
        layout.addWidget(buttons)

    @staticmethod
    def _spin(value: float, maximum: float) -> QDoubleSpinBox:
        spin = QDoubleSpinBox()
        spin.setRange(0.01, maximum)
        spin.setDecimals(2)
        spin.setSingleStep(0.1)
        spin.setValue(value)
        return spin

    def _append_unit(self, data: dict[str, object], row: int | None = None) -> None:
        row = self.units_table.rowCount() if row is None else row
        self.units_table.insertRow(row)
        values = (
            data.get("name", "Vehicle unit"),
            data.get("width_m", 2.5),
            data.get("front_extent_m", 5.0),
            data.get("rear_extent_m", 1.0),
            ", ".join(str(value) for value in data.get("axle_offsets_m", [0.0])),
            data.get("track_m", 2.0),
            data.get("front_hitch_m", 0.0),
            data.get("rear_hitch_m", 0.0),
            data.get("hitch_width_m", 0.25),
        )
        for column, value in enumerate(values):
            self.units_table.setItem(row, column, QTableWidgetItem(str(value)))

    def _add_tractor(self) -> None:
        self._append_unit(
            {
                "name": "Prime mover",
                "width_m": 2.5,
                "front_extent_m": 5.5,
                "rear_extent_m": 0.9,
                "axle_offsets_m": [3.8, 0.65, -0.65],
                "track_m": 2.0,
                "rear_hitch_m": 0.5,
            },
            0,
        )
        self.units_table.selectRow(0)

    def _add_trailer(self) -> None:
        row = self.units_table.rowCount()
        self._append_unit(
            {
                "name": f"Trailer {max(1, row)}",
                "width_m": 2.5,
                "front_extent_m": 9.6,
                "rear_extent_m": 3.3,
                "axle_offsets_m": [1.3, 0.0, -1.3],
                "track_m": 2.0,
                "front_hitch_m": 9.6,
            }
        )
        self.units_table.selectRow(self.units_table.rowCount() - 1)

    def _add_dolly(self) -> None:
        self._append_unit(
            {
                "name": "Converter dolly",
                "width_m": 2.5,
                "front_extent_m": 1.4,
                "rear_extent_m": 0.7,
                "axle_offsets_m": [0.65, -0.65],
                "track_m": 2.0,
                "front_hitch_m": 1.4,
                "rear_hitch_m": 5.0,
                "hitch_width_m": 0.3,
            }
        )
        self.units_table.selectRow(self.units_table.rowCount() - 1)

    def _add_axle(self) -> None:
        row = self.units_table.currentRow()
        if row < 0:
            QMessageBox.information(self, "Select a component", "Select a tractor, trailer or dolly first.")
            return
        station, accepted = QInputDialog.getDouble(
            self,
            "Add axle station",
            "Distance from rearmost axle-group centre (m; positive forward):",
            0.0,
            -100.0,
            100.0,
            2,
        )
        if not accepted:
            return
        stations = self.units_table.item(row, 4).text().strip()
        self.units_table.item(row, 4).setText(
            f"{stations}, {station:.2f}" if stations else f"{station:.2f}"
        )

    def _remove_axle(self) -> None:
        row = self.units_table.currentRow()
        if row < 0:
            QMessageBox.information(self, "Select a component", "Select a component before removing an axle.")
            return
        stations = [
            value.strip()
            for value in self.units_table.item(row, 4).text().split(",")
            if value.strip()
        ]
        if not stations:
            return
        selected, accepted = QInputDialog.getItem(
            self, "Remove axle station", "Choose station to remove:", stations, 0, False
        )
        if accepted:
            stations.remove(selected)
            self.units_table.item(row, 4).setText(", ".join(stations))

    def _remove_unit(self) -> None:
        row = self.units_table.currentRow()
        if row >= 0:
            self.units_table.removeRow(row)

    def _move_unit(self, delta: int) -> None:
        row = self.units_table.currentRow()
        target = row + delta
        if row < 0 or not 0 <= target < self.units_table.rowCount():
            return
        values = [
            self.units_table.item(row, column).text()
            for column in range(self.units_table.columnCount())
        ]
        self.units_table.removeRow(row)
        self.units_table.insertRow(target)
        for column, value in enumerate(values):
            self.units_table.setItem(target, column, QTableWidgetItem(value))
        self.units_table.selectRow(target)

    def _save_to_library(self) -> None:
        geometry = self._read_geometry()
        if geometry is None:
            return
        name, accepted = QInputDialog.getText(
            self, "Save to library", "Vehicle name:", text=self.name_edit.text().strip()
        )
        if accepted and name.strip():
            self.save_to_library(name.strip(), geometry)

    def _accept_geometry(self) -> None:
        geometry = self._read_geometry()
        if geometry is not None:
            self.geometry = geometry
            self.accept()

    def _read_geometry(self):
        try:
            units: list[dict[str, object]] = []
            for row in range(self.units_table.rowCount()):
                item = lambda column: self.units_table.item(row, column).text().strip()
                axle_offsets = tuple(
                    float(value.strip())
                    for value in item(4).split(",")
                    if value.strip()
                )
                units.append(
                    {
                        "name": item(0),
                        "width_m": float(item(1)),
                        "front_extent_m": float(item(2)),
                        "rear_extent_m": float(item(3)),
                        "axle_offsets_m": axle_offsets,
                        "track_m": float(item(5)),
                        "front_hitch_m": float(item(6)),
                        "rear_hitch_m": float(item(7)),
                        "hitch_width_m": float(item(8)),
                    }
                )
            data = {
                "name": self.name_edit.text().strip(),
                "steer_axle_m": self.steer_axle_spin.value(),
                "max_steer_deg": self.max_steer_spin.value(),
                "max_articulation_deg": self.max_articulation_spin.value(),
                "source_reference": self.source_edit.text().strip(),
                "units": units,
            }
            return CombinationGeometry.from_dict(data)
        except (ValueError, TypeError, KeyError, AttributeError, IndexError) as error:
            QMessageBox.warning(self, "Invalid vehicle geometry", str(error))
            return None


class MainWindow(QMainWindow):
    def __init__(self) -> None:
        super().__init__()
        self.setWindowTitle("OpenArch Swept Paths")
        self.resize(1280, 820)
        self.setWindowIcon(QIcon(str(asset_path("app-icon.svg"))))
        self.setStyleSheet(
            "QWidget { background: #24272b; color: #d8dde3; }"
            "QMainWindow { background: #1b1d20; }"
            "QMenuBar, QMenu { background: #24272b; color: #d8dde3; }"
            "QMenuBar::item:selected, QMenu::item:selected { background: #3a4148; }"
            "QToolBar { background: #24272b; border: 0; border-bottom: 1px solid #111315; "
            "spacing: 6px; padding: 5px; }"
            "QToolButton { color: #d8dde3; padding: 5px 8px; border-radius: 4px; }"
            "QToolButton:hover { background: #3a4148; }"
            "QToolButton:checked { background: #3d7165; color: #f1f4f2; }"
            "QDockWidget { color: #d8dde3; }"
            "QDockWidget::title { background: #30363c; color: #e5e8eb; "
            "padding: 7px; font-weight: 600; }"
            "QComboBox, QAbstractSpinBox, QLineEdit, QTableWidget { background: #181a1d; "
            "color: #e1e5e9; border: 1px solid #454b52; border-radius: 3px; padding: 5px; }"
            # Styling a spin box drops its own arrows, so they are drawn here.
            "QAbstractSpinBox { padding-right: 20px; }"
            "QAbstractSpinBox::up-button, QAbstractSpinBox::down-button { subcontrol-origin: border; width: 18px; "
            "background: #30363c; border-left: 1px solid #454b52; }"
            "QAbstractSpinBox::up-button { subcontrol-position: top right; border-top-right-radius: 3px; }"
            "QAbstractSpinBox::down-button { subcontrol-position: bottom right; border-bottom-right-radius: 3px; }"
            "QAbstractSpinBox::up-button:hover, QAbstractSpinBox::down-button:hover { background: #48515a; }"
            f"QAbstractSpinBox::up-arrow {{ image: url('{asset_path('icons/spin-up.svg').as_posix()}'); "
            "width: 10px; height: 10px; }"
            f"QAbstractSpinBox::down-arrow {{ image: url('{asset_path('icons/spin-down.svg').as_posix()}'); "
            "width: 10px; height: 10px; }"
            "QPushButton { background: #383e45; color: #e1e5e9; border: 1px solid #515860; "
            "border-radius: 4px; padding: 6px 9px; }"
            "QPushButton:hover { background: #48515a; }"
            "QHeaderView::section { background: #30363c; color: #d8dde3; padding: 5px; "
            "border: 1px solid #454b52; }"
            "QStatusBar { background: #20282c; color: #bbcbcf; border-top: 1px solid #38454b; }"
            "QToolBar::separator { background: #475359; width: 1px; margin: 7px 4px; }"
            "QToolButton:disabled, QPushButton:disabled { color: #838c92; }"
            "QToolButton:focus, QPushButton:focus, QComboBox:focus, QAbstractSpinBox:focus {"
            "border: 1px solid #8fcbb7; }"
            "QTabBar::tab { padding: 8px 14px; background: #272e32; color: #bbc4ca; }"
            "QTabBar::tab:selected { color: #e9f2ee; border-top: 2px solid #89beae; }"
            "QListWidget { background: #1b2023; border: 1px solid #455158; }"
            "QProgressBar { background: #181e20; border: 1px solid #46545a; text-align: center; }"
            "QProgressBar::chunk { background: #47796c; }"
            "QScrollArea { border: 0; }"
            "QScrollBar:vertical, QScrollBar:horizontal { background: #1b1d20; width: 12px; height: 12px; }"
            "QScrollBar::handle { background: #4b535b; border-radius: 5px; min-height: 22px; }"
        )
        self.undo_stack = QUndoStack(self)
        self.undo_stack.setUndoLimit(100)
        self._history_depth = 0
        self._history_restoring = False
        self._history_current = None
        self.snapshot_frame: tuple[float, float, float, float] | None = None
        self.snapshot_item: SnapshotFrameItem | None = None
        self.parking_lots: list[ParkingLot] = []
        self.envelope_templates: list[EnvelopeTemplate] = []
        # Which parking tool owns clicks: "lot" or "envelope"; envelope placing
        # goes "position" then "heading", like placing the design vehicle.
        self._parking_tool = ""
        self._envelope_stage = ""
        self._envelope_point: tuple[float, float] | None = None
        self._envelope_heading = 90.0
        self.parking_items: list[object] = []
        # Site: its location, boundary lines and hidden underlay lines.
        self.site: dict | None = None
        self.background_entities: list = []
        self.background_items: list[object] = []
        self.underlay_index: UnderlayIndex | None = None
        self.boundary_handles: set[str] = set()
        self.hidden_handles: set[str] = set()
        self.underlay_items: list[object] = []
        self._pick_tool = ""
        self._pick_selection: set[str] = set()
        self._pick_hover: tuple[str, str] | None = None
        self._pick_hover_item: QGraphicsPathItem | None = None
        # The Site tool that is open ("" when none), and the lines as they were before it.
        self.site_mode = ""
        self._site_mode_base: tuple | None = None
        # Linework drawn with the Site › Boundary and Draw tools.
        self.sketch_elements: list[SketchElement] = []
        self._sketch_preview_element: SketchElement | None = None
        self.dimension_boxes: list[DimensionBox] = []
        self.sketch_items: list[object] = []
        self.sketch_preview_items: list[object] = []
        self._sketch_tool = ""
        self._sketch_clicks: list = []
        self._sketch_tangent = None
        self._sketch_cursor = None
        self._fillet_lines: list[str] = []
        self.parking_grip_items: list[object] = []
        self.sketch_grip_items: list[object] = []
        self._snap_hit = None
        self._properties_shown = None
        self._parking_start: tuple[float, float] | None = None
        self._snap_marker: QGraphicsRectItem | None = None
        # A stretch point is being dragged: on a drawn line, or on a parking lot.
        self._sketch_grip_drag = False
        self._grip_sketch_id: str | None = None
        self._grip_drag = False
        self._selected_lot_id: str | None = None
        # Playback, cached for the current simulation result.
        self._playback_position = 0
        self._playback_wheel_cache: tuple | None = None
        self._timeline_cache: tuple | None = None
        # The report's details and findings, kept while the drawing stays open.
        self._report_options: ReportOptions | None = None
        self._report_defaults: tuple[str, str] = ("", "")
        self._report_findings: list[PathFindings] = []
        self._report_lines_cache: tuple | None = None
        self.project_path: Path | None = None
        self._saved_state = None
        self.document = None
        self.drawing_path: Path | None = None
        self._background_tempdir: tempfile.TemporaryDirectory[str] | None = None
        self._background_file: Path | None = None
        self.vehicle_definitions = self._load_vehicle_definitions()
        first_vehicle_id = next(iter(self.vehicle_definitions))
        self.swept_paths = [
            SweptPathDocument(
                uuid.uuid4().hex,
                "Swept path 1",
                first_vehicle_id,
                "#f28583",
                [],
            )
        ]
        self.active_path_id = self.swept_paths[0].id
        self._path_switching = False
        self.route_items: list[object] = []
        self.route_line_item: RouteLineItem | None = None
        self._selected_leg: int | None = None       # segment picked on the active path
        self._route_drag_from: list | None = None   # waypoints before a drag of the path
        self._placement_check: str | None = None
        self.other_path_items: list[object] = []
        self.hover_items: list[object] = []
        self.trace_items: list[object] = []
        self.position_items: list[object] = []
        # Vehicle on route: the vehicle under the pointer, and the positions before the tool opened.
        self.station_preview_items: list[object] = []
        self._stations_base: list[float] | None = None
        self.envelope_items: list[object] = []
        self.envelope_geometry = None
        self.simulation_result: SimulationResult | None = None
        self.simulation_scale = 1.0
        self._hover_point: tuple[float, float] | None = None
        self._preview_validity = "pending"
        self._preview_generation = 0
        self._preview_running = False
        self._preview_show_errors = False
        self._preview_fast = True
        self.preview_pool = QThreadPool(self)
        self.preview_pool.setMaxThreadCount(1)
        self.clearance_pool = QThreadPool(self)
        self.clearance_pool.setMaxThreadCount(1)
        self._clearance_pending = False
        self._clearance_running = False
        self._clearance_worker = None
        self.update_pool = QThreadPool(self)
        self.update_pool.setMaxThreadCount(1)
        self._update_check_running = False
        self._update_check_manual = False
        self.vehicle_geometries = self._load_vehicle_geometries()
        self._last_vehicle_geometry_mode: bool | None = None
        # Place-vehicle tool and start/end waypoint controls.
        self.placement_items: list[object] = []
        self.start_pose_items: list[object] = []
        # The vehicle drawn at the selected waypoint.
        self.waypoint_pose_items: list[object] = []
        self._waypoint_pose_cache: tuple | None = None
        self.protractor_item: ProtractorItem | None = None
        self._placement_anchor: tuple[float, float] | None = None
        self._placement_last_point: tuple[float, float] | None = None
        self._placement_heading = 0.0
        # Pointer position a Space turn is held at, until the pointer moves away.
        self._turn_held_at: tuple[float, float] | None = None
        self._turn_pointer: tuple[float, float] | None = None
        self._placement_vehicle_id = ""
        self._focused_waypoint: int | None = None
        self._selection_syncing = False
        self._tree_syncing = False
        self._expanded_paths: set[str] = set()

        self.view = DrawingView()
        self.start_screen = StartScreen(asset_path(""))
        self.pages = QStackedWidget()
        self.pages.addWidget(self.start_screen)
        self.pages.addWidget(self.view)
        # The Vertical tab's drawing, and which section file it is showing.
        self.section: Section | None = None
        self._section_shown = ""
        self._section_header: object = {}
        self.setCentralWidget(self.pages)
        self.start_screen.openRequested.connect(self.open_dxf)
        self.start_screen.returnRequested.connect(self._show_editor)
        self.start_screen.openRecent.connect(self.open_recent)
        self.start_screen.clearRecent.connect(self._clear_recent_files)
        self._editor_dock_state = (True, True, True)
        self.view.worldClicked.connect(self.add_route_point)
        self.view.positionClicked.connect(self.add_vehicle_station)
        self.view.positionMoved.connect(self._station_hovered)
        self.view.worldMoved.connect(self.update_hover_point)
        self.view.finishRequested.connect(self.finish_route)
        self.view.insertWaypointRequested.connect(self.insert_route_point)
        self.view.deleteRequested.connect(self.delete_selection)
        self.view.removeLastPointRequested.connect(self.undo_route_point)
        self.view.placementMoved.connect(self._placement_moved)
        self.view.placementClicked.connect(self._placement_clicked)
        self.view.placementCancelled.connect(self.cancel_vehicle_placement)
        self.view.turnRequested.connect(self._turn_placement)
        self.view.parkingClicked.connect(self._parking_clicked)
        self.view.parkingMoved.connect(self._parking_moved)
        self.view.parkingCancelled.connect(self.cancel_parking_lot)
        self.view.pickClicked.connect(self._picked_at)
        self.view.pickWindow.connect(self._picked_in)
        self.view.pickAccepted.connect(self.accept_pick_tool)
        self.view.pickCancelled.connect(self._pick_escape)
        self.view.pickHovered.connect(self._pick_hovered)
        self.view.pickHoverEnded.connect(self._clear_pick_hover)
        self.view.pickHoverEnded.connect(self._clear_station_preview)
        self.view.sketchClicked.connect(self._sketch_clicked)
        self.view.sketchMoved.connect(self._sketch_moved)
        self.view.sketchFinished.connect(self._sketch_finished)
        self.view.sketchCancelled.connect(self._sketch_escape)
        self.view.contextRequested.connect(self.show_context_menu)
        self.view.viewChanged.connect(self._update_dimensions)
        self.view.scene.selectionChanged.connect(self._waypoint_selection_changed)
        self.view.scene.selectionChanged.connect(self._update_properties)
        self.view.scene.changed.connect(self._queue_scene_recolor)

        # In the status bar: what the open Site tool is doing. Its tick and cross are in the ribbon.
        self.pick_label = QLabel()
        self.pick_label.setContentsMargins(0, 0, 8, 0)

        self._build_vehicle_panel()
        self._build_display_panel()
        self._build_steering_dock()
        self._build_actions()
        self._update_site_mode_ribbon()
        self._update_station_ribbon()
        self._scene_recolor_timer = QTimer(self)
        self._scene_recolor_timer.setSingleShot(True)
        self._scene_recolor_timer.setInterval(40)
        self._scene_recolor_timer.timeout.connect(self._recolor_scene)
        # Autosave every two minutes, and a few seconds after each completed action.
        self._autosave_timer = QTimer(self)
        self._autosave_timer.setInterval(120_000)
        self._autosave_timer.timeout.connect(self.autosave)
        self._autosave_timer.start()
        self._autosave_soon = QTimer(self)
        self._autosave_soon.setSingleShot(True)
        self._autosave_soon.setInterval(4_000)
        self._autosave_soon.timeout.connect(self.autosave)
        saved_theme = QSettings("OpenArch", "OpenArchSweptPaths").value("theme", theme.DARK)
        self.apply_theme(saved_theme if saved_theme in (theme.DARK, theme.LIGHT) else theme.DARK,
                         remember=False)
        self.vehicle_combo.currentIndexChanged.connect(self._vehicle_selected)
        self.length_spin.valueChanged.connect(self._vehicle_dimensions_changed)
        self.width_spin.valueChanged.connect(self._vehicle_dimensions_changed)
        self.units_spin.valueChanged.connect(self._drawing_scale_changed)
        self.corner_radius_spin.valueChanged.connect(self._vehicle_dimensions_changed)
        self.speed_spin.valueChanged.connect(self._vehicle_dimensions_changed)
        self.steering_limit_spin.valueChanged.connect(self._vehicle_dimensions_changed)
        self.lock_to_lock_spin.valueChanged.connect(self._vehicle_dimensions_changed)
        self.dry_steering_check.toggled.connect(self._vehicle_dimensions_changed)
        self.check_combo.currentIndexChanged.connect(self._check_changed)
        self.preview_timer = QTimer(self)
        self.preview_timer.setSingleShot(True)
        self.preview_timer.setInterval(100)
        self.preview_timer.timeout.connect(self._preview_current_route)
        self.playback_timer = QTimer(self)
        self.playback_timer.setInterval(50)
        self.playback_timer.timeout.connect(self._advance_playback)

        self.status = QStatusBar()
        self.status.showMessage("Open a DXF or DWG site drawing to begin")
        self.setStatusBar(self.status)
        self.status.addPermanentWidget(self.pick_label)
        if QSettings("OpenArch", "OpenArchSweptPaths").value("pin_steering", False, type=bool):
            self.pin_steering_action.setChecked(True)
        self._vehicle_selected()
        self._show_start_screen()
        QTimer.singleShot(1800, self._automatic_update_check)

    def _leave_plan(self) -> None:
        """Finish what is under way on the plan and put its panels away."""
        if self.pages.currentWidget() is not self.view:
            return
        self._editor_dock_state = tuple(
            not dock.isHidden() for dock in (self.vehicle_dock, self.display_dock, self.steering_dock)
        )
        self.cancel_vehicle_placement()
        if self.view.drawing_mode or self.view.position_mode:
            self.finish_route()
        self.finish_site_mode()
        self._hide_docks()

    def _hide_docks(self) -> None:
        self.pin_steering_action.setEnabled(False)
        for dock in (self.vehicle_dock, self.display_dock, self.steering_dock):
            dock.hide()
            dock.toggleViewAction().setEnabled(False)

    def _show_start_screen(self):
        self._leave_plan()
        self.section_page.stop_tool()
        self.start_screen.set_recent(self._recent_files())
        self.pages.setCurrentWidget(self.start_screen)
        self._hide_docks()
        self.start_screen.return_button.setVisible(self.document is not None)
        for toolbar in self.editor_toolbars:
            toolbar.hide()
        self.edit_menu.setEnabled(False)
        self.status.hide()
        self.start_screen.open_button.setFocus()

    def _show_editor(self):
        if self.document is None:
            return
        for toolbar in self.editor_toolbars:
            toolbar.show()
        self.edit_menu.setEnabled(True)
        self.status.show()
        if self.section is not None and self.ribbon.currentWidget() is self.ribbon_tabs["Vertical"]:
            self._show_section_page()
            return
        self.pages.setCurrentWidget(self.view)
        for dock, visible in zip((self.vehicle_dock, self.display_dock, self.steering_dock),
                                 self._editor_dock_state):
            dock.setVisible(visible)
            dock.toggleViewAction().setEnabled(True)
        self.pin_steering_action.setEnabled(True)
        if self.steering_dock.isVisible():
            QTimer.singleShot(0, self._show_steering_dock)
        self.view.setFocus()

    # Vertical tab: the section drawing ----------------------------------------------

    def _ribbon_tab_changed(self, _index: int) -> None:
        """The Vertical tab shows the section; every other tab shows the plan."""
        if self.document is None or self.pages.currentWidget() is self.start_screen:
            return
        vertical = self.ribbon.currentWidget() is self.ribbon_tabs["Vertical"]
        if vertical and self.section is not None:
            self._show_section_page()
        elif self.pages.currentWidget() is self.section_page:
            self.section_page.stop_tool()
            self._show_editor()
        elif vertical:
            self.status.showMessage("Add a section drawing to check ramps and headroom", 6000)

    def _section_path(self, section: Section) -> Path:
        return self._background_file.with_name(section.file)

    def _show_section_page(self) -> None:
        if self._section_shown != self.section.file:
            target = self._section_path(self.section)
            payload, error = self._run_loading(prepare_section, target, target)
            if payload is None:
                QMessageBox.critical(self, "Could not open the section", error)
                self.ribbon.setCurrentWidget(self.ribbon_tabs["Path"])
                return
            self._load_section(payload)
        self._leave_plan()
        self.pages.setCurrentWidget(self.section_page)
        self.section_page.view.setFocus()

    def _load_section(self, payload) -> None:
        self._section_header, shapes, entities = payload
        self._section_shown = self.section.file
        self.section_page.load(self.section, shapes, entities)
        # The view has its size only once the page is on screen.
        QTimer.singleShot(0, self.section_page.view.zoom_to_extents)

    def _set_section(self, section: Section | None) -> None:
        """Take over a section from a project or the undo history."""
        self.section = section
        for action in (*self.section_role_actions.values(), *self.section_tool_actions.values(),
                       self.remove_section_action, self.copy_section_action, self.export_section_action):
            action.setEnabled(section is not None)
        self.add_section_action.setText("Replace section" if section else "Add section")
        if section is None or self._section_shown == section.file:
            self.section_page.show_section(section)
        showing = self.pages.currentWidget() is self.section_page
        if showing and section is None:
            self._show_editor()
        elif self.ribbon.currentWidget() is self.ribbon_tabs["Vertical"] and section is not None and (
                not showing or self._section_shown != section.file) and \
                self.pages.currentWidget() is not self.start_screen:
            self._show_section_page()

    def add_section(self, *_args) -> None:
        filename, _ = QFileDialog.getOpenFileName(
            self, "Add section drawing", str(self.drawing_path.parent if self.drawing_path else ""),
            "Drawings (*.dwg *.dxf);;All files (*)")
        if filename:
            self.open_section(filename)

    def open_section(self, filename: str) -> None:
        """Add a section drawing to the project, or replace the present one."""
        source = Path(filename)
        target = self._background_file.with_name(f"section-{uuid.uuid4().hex[:8]}.dxf")
        payload, error = self._run_loading(prepare_section, source, target)
        if payload is None:
            QMessageBox.critical(self, "Could not open the section", error)
            return
        units = self._units_per_metre(int(payload[0].get("$INSUNITS", 0) or 0))
        keep = {} if self.section is None else dict(profile=self.section.profile, facing=self.section.facing)
        self.section = Section(source.name, target.name, units, **keep)
        self._load_section(payload)
        self._set_section(self.section)
        self.ribbon.setCurrentWidget(self.ribbon_tabs["Vertical"])
        self._show_section_page()
        self._record_edit("Add section drawing")
        self.status.showMessage(f"{source.name} · pick or draw the ground the vehicle drives on")
        self.section_tool_actions["pick"].setChecked(True)

    def remove_section(self, *_args) -> None:
        self._set_section(None)
        self._record_edit("Remove section drawing")
        self.status.showMessage("Section removed · Undo brings it back", 5000)

    def _section_edited(self, section: Section, label: str) -> None:
        self.section = section
        self._record_edit(label)

    def _section_tool_toggled(self, tool: str, on: bool) -> None:
        if on:
            self.section_page.start_tool(tool)
        elif self.section_page.tool == tool:
            self.section_page.stop_tool()

    def _section_tool_changed(self, tool: str) -> None:
        for key, action in self.section_tool_actions.items():
            action.setChecked(key == tool)
        if not tool:
            self.status.clearMessage()

    def copy_section(self, *_args) -> None:
        image = self.section_page.picture()
        self._copy_image(image)
        self.status.showMessage(f"Section copied as PNG · {image.width()} × {image.height()} px", 6000)

    def export_section(self, *_args) -> None:
        folder = self.project_path or self.drawing_path
        filename, _ = QFileDialog.getSaveFileName(
            self, "Export section as DXF", str(folder.with_name(f"{folder.stem}-vertical.dxf")), "DXF drawings (*.dxf)")
        if not filename:
            return
        code = int(self._section_header.get("$INSUNITS", 0) or 0)
        if not code or not math.isclose(self._units_per_metre(code), self.section.units, rel_tol=1e-4):
            code = self._unit_code(self.section.units)
        try:
            self.section_page.export_dxf(filename, code, self._section_header)
        except (OSError, ValueError) as error:
            QMessageBox.critical(self, "Could not export the section", str(error))
            return
        self.status.showMessage(f"Section exported to {filename}", 6000)

    def zoom_to_extents(self, *_args) -> None:
        view = self.section_page.view if self.pages.currentWidget() is self.section_page else self.view
        view.zoom_to_extents()

    @property
    def active_path(self) -> SweptPathDocument:
        return next(path for path in self.swept_paths if path.id == self.active_path_id)

    @staticmethod
    def _version_key(value: str):
        match = re.fullmatch(
            r"v?(\d+)\.(\d+)\.(\d+)(?:-([0-9A-Za-z.-]+))?(?:\+[0-9A-Za-z.-]+)?", value.strip()
        )
        if not match:
            return None
        major, minor, patch = (int(match.group(i)) for i in (1, 2, 3))
        prerelease = match.group(4) or ""
        return major, minor, patch, 0 if prerelease else 1, prerelease

    def _automatic_update_check(self) -> None:
        if QSettings("OpenArch", "OpenArchSweptPaths").value("checkForUpdatesAutomatically", True, type=bool):
            self.check_for_updates(manual=False)

    def check_for_updates(self, *, manual: bool = True) -> None:
        if self._update_check_running:
            self._update_check_manual |= manual
            return
        self._update_check_running = True
        self._update_check_manual = manual
        self.update_action.setEnabled(False)
        worker = _UpdateCheckWorker()
        worker.signals.finished.connect(self._update_check_finished)
        self._update_worker = worker
        self.update_pool.start(worker)

    def _update_check_finished(self, release, error: str) -> None:
        self._update_check_running = False
        self.update_action.setEnabled(True)
        manual = self._update_check_manual
        self._update_check_manual = False
        self._update_worker = None
        if error or not isinstance(release, dict):
            if manual:
                QMessageBox.warning(self, "Update check failed", error or "The release response was invalid.")
            return
        tag = str(release.get("tag_name", ""))
        latest, current = self._version_key(tag), self._version_key(__version__)
        if latest is None or current is None:
            if manual:
                QMessageBox.warning(self, "Update check failed", "Could not compare the release version.")
            return
        if latest <= current:
            if manual:
                QMessageBox.information(self, "No updates available", f"OpenArch Swept Paths {__version__} is current.")
            return
        settings = QSettings("OpenArch", "OpenArchSweptPaths")
        if not manual and settings.value("lastNotifiedRelease", "") == tag:
            return
        settings.setValue("lastNotifiedRelease", tag)
        url = str(release.get("html_url", ""))
        if not url.startswith("https://github.com/kristiangl/OpenArchSP/releases/"):
            url = "https://github.com/kristiangl/OpenArchSP/releases/latest"
        message = QMessageBox(self)
        message.setWindowTitle("OpenArch Swept Paths update available")
        message.setText(f"Version {tag.removeprefix('v')} is available. You are using {__version__}.")
        message.setInformativeText("Open the release page to download the installer for this computer.")
        message.setDetailedText(str(release.get("body") or "No release notes were provided.")[:5000])
        open_button = message.addButton("Open release page", QMessageBox.ButtonRole.AcceptRole)
        message.addButton("Later", QMessageBox.ButtonRole.RejectRole)
        message.exec()
        if message.clickedButton() == open_button:
            QDesktopServices.openUrl(QUrl(url))

    def _automatic_updates_toggled(self, enabled: bool) -> None:
        QSettings("OpenArch", "OpenArchSweptPaths").setValue("checkForUpdatesAutomatically", enabled)

    @property
    def route_points(self) -> list[tuple[float, float]]:
        return self.active_path.points

    def _refresh_path_picker(self) -> None:
        self.path_combo.blockSignals(True)
        self.path_combo.clear()
        for path in self.swept_paths:
            self.path_combo.addItem(path.name, path.id)
        index = self.path_combo.findData(self.active_path_id)
        if index >= 0:
            self.path_combo.setCurrentIndex(index)
        self.path_combo.blockSignals(False)
        self._refresh_path_tree()

    @undoable("New path")
    def new_swept_path(self) -> None:
        number = len(self.swept_paths) + 1
        colors = ("#f28583", "#70b7d3", "#d0a45b", "#a590cf", "#7fbd91", "#da7da8")
        path = SweptPathDocument(
            uuid.uuid4().hex,
            f"Swept path {number}",
            str(self.vehicle_combo.currentData()),
            colors[(number - 1) % len(colors)],
            [],
        )
        path.settings = self._settings()
        self.swept_paths.append(path)
        self._refresh_path_picker()
        self.path_combo.setCurrentIndex(self.path_combo.findData(path.id))

    @undoable("Copy path")
    def copy_swept_path(self) -> None:
        """Duplicate the active path with its vehicle, waypoints, stops and settings."""
        source = self.active_path
        source.settings = self._settings()
        colors = ("#f28583", "#70b7d3", "#d0a45b", "#a590cf", "#7fbd91", "#da7da8")
        names = {path.name for path in self.swept_paths}
        name = f"{source.name} copy"
        suffix = 2
        while name in names:
            name = f"{source.name} copy {suffix}"
            suffix += 1
        path = SweptPathDocument(
            uuid.uuid4().hex, name, source.vehicle_id,
            colors[len(self.swept_paths) % len(colors)], list(source.points),
            reverse_segments=list(source.reverse_segments),
            vehicle_stations=list(source.vehicle_stations),
            settings=source.settings,
            start_heading_deg=source.start_heading_deg,
            start_steer_deg=source.start_steer_deg,
            end_steer_deg=source.end_steer_deg,
            full_stops=dict(source.full_stops),
            pass_steer=dict(source.pass_steer),
        )
        self.swept_paths.append(path)
        self._refresh_path_picker()
        self.path_combo.setCurrentIndex(self.path_combo.findData(path.id))
        self.status.showMessage(f"Copied {source.name} to {name}")

    @undoable("Rename path")
    def rename_swept_path(self) -> None:
        path = self.active_path
        name, accepted = QInputDialog.getText(
            self, "Rename swept path", "Path name:", text=path.name
        )
        if not accepted or not name.strip():
            return
        path.name = name.strip()
        self._refresh_path_picker()
        self._render_other_paths()

    @undoable("Remove path")
    def remove_swept_path(self) -> None:
        if len(self.swept_paths) == 1:
            self.clear_route()
            return
        self.swept_paths = [path for path in self.swept_paths if path.id != self.active_path_id]
        self._refresh_path_picker()
        self._path_selection_changed(0)

    def _path_selection_changed(self, index: int) -> None:
        if index < 0:
            return
        path_id = str(self.path_combo.itemData(index))
        if not path_id or path_id == self.active_path_id:
            return
        for previous in self.swept_paths:
            if previous.id == self.active_path_id:
                previous.settings = self._settings()
                if not previous.detailed:
                    previous.simulation_result = None
                    previous.envelope_geometry = None
        self.preview_timer.stop()
        self._preview_generation += 1
        self._hover_point = None
        self._stop_vehicle_station_mode()
        self._focused_waypoint = self._selected_leg = None
        self.view.drawing_mode = False
        self.finish_action.setEnabled(False)
        self.draw_action.setChecked(False)
        self._render_hover_cursor()
        for item in self.route_items:
            self.view.scene.removeItem(item)
        self.route_items.clear()
        self.route_line_item = None
        self._clear_envelope(clear_record=False)
        self.active_path_id = path_id
        self._path_switching = True
        vehicle_index = self.vehicle_combo.findData(self.active_path.vehicle_id)
        if vehicle_index >= 0:
            self.vehicle_combo.setCurrentIndex(vehicle_index)
        self._vehicle_selected()
        self._apply_settings(self.active_path.settings)
        self._sync_direction_action()
        self._path_switching = False
        self._refresh_vehicle_station_list()
        self._render_route()
        self._render_other_paths()
        if self.active_path.simulation_result and self.active_path.envelope_geometry is not None:
            self.simulation_result = self.active_path.simulation_result
            self.playback_slider.setEnabled(True)
            self.playback_slider.setValue(0)
            self.envelope_geometry = self.active_path.envelope_geometry
            self.simulation_scale = self.active_path.simulation_scale
            self._render_envelope(self.envelope_geometry)
            self._render_simulation_traces(
                self.simulation_result,
                self.vehicle_geometries[self.active_path.vehicle_id],
                self.simulation_scale,
            )
            self._render_current_vehicle(
                self.simulation_result,
                self.vehicle_geometries[self.active_path.vehicle_id],
                self.simulation_scale,
            )
        elif self.active_path.envelope_geometry is not None:
            self.playback_slider.setEnabled(False)
            self.envelope_geometry = self.active_path.envelope_geometry
            self._render_envelope(self.envelope_geometry)
        elif len(self.route_points) >= 2 and self.document is not None:
            self.calculate_envelope(show_errors=False)
        self._render_start_pose()
        self._render_waypoint_pose()
        self._update_waypoint_focus()
        self._refresh_path_tree()
        self._update_export_state()
        if not self._history_depth and not self._history_restoring:
            self._history_current = self._capture_history()

    def _load_vehicle_definitions(self) -> dict[str, VehicleDefinition]:
        definitions = {vehicle.id: vehicle for vehicle in STANDARD_VEHICLES}
        definitions[CUSTOM_RIGID_VEHICLE.id] = CUSTOM_RIGID_VEHICLE
        settings = QSettings("OpenArch", "OpenArchSweptPaths")
        try:
            saved = json.loads(settings.value("customVehicles", "[]"))
            for entry in saved:
                vehicle = VehicleDefinition.from_dict(entry)
                if vehicle.id not in definitions:
                    definitions[vehicle.id] = vehicle
        except (TypeError, ValueError, KeyError):
            pass
        return definitions

    def _load_vehicle_geometries(self) -> dict[str, CombinationGeometry]:
        settings = QSettings("OpenArch", "OpenArchSweptPaths")
        profiles = standard_vehicle_geometries()
        try:
            saved = json.loads(settings.value("vehicleGeometries", "{}"))
            for vehicle_id, entry in saved.items():
                profiles[str(vehicle_id)] = CombinationGeometry.from_dict(entry)
        except (TypeError, ValueError, KeyError, AttributeError):
            pass
        return profiles

    def _build_vehicle_panel(self) -> None:
        dock = QDockWidget("Parameters", self)
        panel = QWidget()
        form = QFormLayout(panel)
        form.setContentsMargins(14, 16, 14, 16)
        form.setVerticalSpacing(9)
        form.setFieldGrowthPolicy(QFormLayout.FieldGrowthPolicy.AllNonFixedFieldsGrow)

        def section_title(text):
            label = QLabel(text)
            label.setStyleSheet("color: #9ac4b6; font-weight: 600; padding-top: 5px;")
            form.addRow(label)

        section_title("Vehicle profile")
        self.vehicle_combo = QComboBox()
        self.vehicle_combo.setSizeAdjustPolicy(QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon)
        self.vehicle_combo.setMinimumContentsLength(16)
        for vehicle in self.vehicle_definitions.values():
            self.vehicle_combo.addItem(vehicle.name, vehicle.id)
        form.addRow("Design vehicle", self.vehicle_combo)

        self.length_spin = self._dimension_spin(100.0, 5.2)
        self.width_spin = self._dimension_spin(20.0, 1.9)
        self.units_spin = QDoubleSpinBox()
        self.units_spin.setKeyboardTracking(False)
        self.units_spin.setRange(0.000001, 1_000_000_000)
        self.units_spin.setDecimals(6)
        self.units_spin.setSingleStep(1)
        self.units_spin.setValue(1)
        self.units_spin.setToolTip(
            "Drawing units corresponding to one metre. DXF $INSUNITS is used when available."
        )

        form.addRow("Length (m)", self.length_spin)
        form.addRow("Width (m)", self.width_spin)
        section_title("Path settings")
        self.check_combo = QComboBox()
        for check, name in CHECK_NAMES.items():
            self.check_combo.addItem(name, check)
        self.check_combo.setCurrentIndex(self.check_combo.findData(PASSAGE_CHECK))
        self.check_combo.setToolTip("\n".join(f"{CHECK_NAMES[check]}: {text}"
                                              for check, (_icon, text) in CheckDialog.TEXT.items()))
        form.addRow("Check", self.check_combo)
        self.corner_radius_spin = self._dimension_spin(100.0, 12.5)
        self.corner_radius_spin.setToolTip(
            "Radius used to round path waypoints into tangential turns."
        )
        form.addRow("Waypoint turn radius (m)", self.corner_radius_spin)
        self.minimum_radius_button = QPushButton("Use minimum steer-axle radius")
        self.minimum_radius_button.setToolTip(
            "Uses the lead vehicle's bicycle-model wheelbase and steering limit. "
            "Articulated trailer limits still need checking."
        )
        self.minimum_radius_button.clicked.connect(self._use_minimum_turn_radius)
        form.addRow(self.minimum_radius_button)
        self.speed_spin = self._dimension_spin(100.0, 5.0)
        form.addRow("Travel speed (km/h)", self.speed_spin)
        self.steering_limit_spin = self._dimension_spin(60.0, 35.0)
        self.steering_limit_spin.setToolTip(
            "Maximum centre road-wheel angle used by the live steering simulation. "
            "This overrides the vehicle profile for the current run."
        )
        form.addRow("Road-wheel limit (°)", self.steering_limit_spin)
        self.lock_to_lock_spin = self._dimension_spin(30.0, 6.0)
        self.lock_to_lock_spin.setToolTip(
            "Time for the road wheels to move from full lock one way to full lock the other."
        )
        form.addRow("Steering lock-to-lock (s)", self.lock_to_lock_spin)
        self.dry_steering_check = QCheckBox("Allow dry steering")
        self.dry_steering_check.setToolTip(
            "Allows steering adjustment while stopped and removes lock-to-lock timing "
            "from the spatial solution. Stop duration and position are not modelled."
        )
        form.addRow(self.dry_steering_check)

        form.addRow("Drawing units per metre", self.units_spin)
        section_title("Profile details")
        self.vehicle_source_label = QLabel()
        self.vehicle_source_label.setWordWrap(True)
        form.addRow("Source / model", self.vehicle_source_label)

        self.vehicle_note_label = QLabel()
        self.vehicle_note_label.setWordWrap(True)
        self.vehicle_note_label.setTextFormat(Qt.TextFormat.PlainText)
        self.vehicle_note_label.setStyleSheet("color: #d0c4aa;")
        notes_button = QToolButton()
        notes_button.setCheckable(True)
        notes_button.setText("Dimensions and assumptions")
        notes_button.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        notes_button.setArrowType(Qt.ArrowType.RightArrow)
        notes_button.toggled.connect(self.vehicle_note_label.setVisible)
        notes_button.toggled.connect(lambda opened: notes_button.setArrowType(
            Qt.ArrowType.DownArrow if opened else Qt.ArrowType.RightArrow))
        form.addRow(notes_button)
        form.addRow(self.vehicle_note_label)
        self.vehicle_note_label.hide()

        self.save_vehicle_button = command_button("Save custom vehicle", "project")
        self.save_vehicle_button.clicked.connect(self.save_custom_vehicle)
        vehicle_buttons = QHBoxLayout()
        vehicle_buttons.addWidget(self.save_vehicle_button)

        self.edit_geometry_button = command_button("Edit template", "geometry")
        self.edit_geometry_button.clicked.connect(self.edit_vehicle_geometry)
        vehicle_buttons.addWidget(self.edit_geometry_button)
        form.addRow(vehicle_buttons)

        self.calculate_action = QAction("Detailed swept path", self)
        self.calculate_action.triggered.connect(lambda: self.calculate_envelope())
        self.calculate_action.setEnabled(False)

        scroll = QScrollArea()
        scroll.setWidgetResizable(True)
        scroll.setWidget(panel)
        # Vehicle parameters above, path parameters below; both fold away.
        self.vehicle_section = CollapsibleSection("Vehicle parameters", scroll)
        self.path_section = CollapsibleSection("Path parameters", self._build_path_tree())
        self.parameter_splitter = QSplitter(Qt.Orientation.Vertical)
        self.parameter_splitter.setChildrenCollapsible(False)
        self.parameter_splitter.setHandleWidth(5)
        self.parameter_splitter.setStyleSheet("QSplitter::handle { background: #111315; }")
        self.parameter_splitter.addWidget(self.vehicle_section)
        self.parameter_splitter.addWidget(self.path_section)
        self.parameter_splitter.setStretchFactor(0, 3)
        self.parameter_splitter.setStretchFactor(1, 2)
        self.parameter_splitter.setMinimumWidth(320)
        # The sidebar shows what is selected: a path's parameters, a parking
        # lot's or envelope's form, a boundary or a drawn line; else nothing.
        self.properties_stack = self._build_properties_pages(self.parameter_splitter)
        dock.setWidget(self.properties_stack)
        self.vehicle_dock = dock
        self.addDockWidget(Qt.DockWidgetArea.RightDockWidgetArea, dock)

    def _build_display_panel(self) -> None:
        settings = QSettings("OpenArch", "OpenArchSweptPaths")
        dock = QDockWidget("Display", self)
        panel = QWidget()
        layout = QVBoxLayout(panel)
        self.outside_visible = QCheckBox("OASP-Outside · swept envelope", panel)
        self.vehicle_visible = QCheckBox("OASP-Vehicle · body and axle lines", panel)
        self.wheels_visible = QCheckBox("OASP-Wheel · wheel tracks and blocks", panel)
        for key, checkbox in (
            ("showOutside", self.outside_visible),
            ("showVehicle", self.vehicle_visible),
            ("showWheels", self.wheels_visible),
        ):
            checkbox.setChecked(settings.value(key, True, type=bool))
            layout.addWidget(checkbox)

        layout.addSpacing(8)
        self.show_start_position = QCheckBox("Show start position", panel)
        self.show_end_position = QCheckBox("Show end position", panel)
        self.show_start_position.setChecked(settings.value("showStartPosition", True, type=bool))
        self.show_end_position.setChecked(settings.value("showEndPosition", True, type=bool))
        layout.addWidget(self.show_start_position)
        layout.addWidget(self.show_end_position)
        layout.addWidget(QLabel("Additional vehicle positions", panel))
        self.vehicle_station_list = QListWidget(panel)
        self.vehicle_station_list.setMaximumHeight(160)
        layout.addWidget(self.vehicle_station_list)
        station_buttons = QHBoxLayout()
        self.add_station_button = command_button("Place on route", "add", panel)
        self.remove_station_button = command_button("Remove", "remove", panel)
        self.add_station_button.clicked.connect(self._begin_vehicle_station_mode)
        self.remove_station_button.clicked.connect(lambda: self.remove_vehicle_station())
        self.vehicle_station_list.currentRowChanged.connect(self._select_station)
        station_buttons.addWidget(self.add_station_button)
        station_buttons.addWidget(self.remove_station_button)
        layout.addLayout(station_buttons)
        playback_row = QHBoxLayout()
        self.playback_button = QPushButton("Play route", panel)
        self.playback_button.clicked.connect(self._toggle_playback)
        self.playback_slider = QSlider(Qt.Orientation.Horizontal, panel)
        self.playback_slider.setRange(0, 1000)
        self.playback_slider.setEnabled(False)
        self.playback_slider.valueChanged.connect(self._playback_slider_changed)
        playback_row.addWidget(self.playback_button)
        playback_row.addWidget(self.playback_slider, 1)
        layout.addLayout(playback_row)
        layout.addWidget(QLabel("Site layers for clearance check", panel))
        self.clearance_layer_list = QListWidget(panel)
        self.clearance_layer_list.setMaximumHeight(120)
        layout.addWidget(self.clearance_layer_list)
        clearance_buttons = QHBoxLayout()
        self.select_clearance_layers_button = QPushButton("Select all", panel)
        self.select_clearance_layers_button.clicked.connect(self._toggle_clearance_layers)
        self.check_clearance_button = QPushButton("Check clearance", panel)
        self.check_clearance_button.clicked.connect(self.check_clearance)
        clearance_buttons.addWidget(self.select_clearance_layers_button)
        clearance_buttons.addWidget(self.check_clearance_button)
        layout.addLayout(clearance_buttons)
        self.clearance_status_label = QLabel("No clearance check has been run", panel)
        self.clearance_status_label.setWordWrap(True)
        layout.addWidget(self.clearance_status_label)
        layout.addStretch(1)
        dock.setWidget(panel)
        self.addDockWidget(Qt.DockWidgetArea.RightDockWidgetArea, dock)

        self.tabifyDockWidget(self.vehicle_dock, dock)
        self.vehicle_dock.raise_()
        self.display_dock = dock
        self.resizeDocks([self.vehicle_dock], [360], Qt.Orientation.Horizontal)
        self.outside_visible.toggled.connect(
            lambda visible: self._set_display_option("showOutside", visible, "outside")
        )
        self.vehicle_visible.toggled.connect(
            lambda visible: self._set_display_option("showVehicle", visible, "vehicle")
        )
        self.wheels_visible.toggled.connect(
            lambda visible: self._set_display_option("showWheels", visible, "wheel")
        )
        self.show_start_position.toggled.connect(
            lambda visible: self._set_position_option("showStartPosition", visible)
        )
        self.show_end_position.toggled.connect(
            lambda visible: self._set_position_option("showEndPosition", visible)
        )

    @undoable("Change display")
    def _set_display_option(self, key: str, visible: bool, group: str) -> None:
        QSettings("OpenArch", "OpenArchSweptPaths").setValue(key, visible)
        for item in self.view.scene.items():
            if item.data(0) == group:
                item.setVisible(visible)

    @undoable("Change vehicle display")
    def _set_position_option(self, key: str, visible: bool) -> None:
        QSettings("OpenArch", "OpenArchSweptPaths").setValue(key, visible)
        if self.simulation_result is not None:
            self._render_travel_positions(
                self.simulation_result,
                self.vehicle_geometries[self.active_path.vehicle_id],
                self.simulation_scale,
            )

    # ---- Playback ------------------------------------------------------------------

    PLAYBACK_STOP_HOLD = 8      # frames stopped before the wheels turn
    PLAYBACK_STEER_FRAMES = 18  # frames turning the wheels while stopped
    PLAYBACK_SET_OFF_HOLD = 6   # frames with the wheels set, before moving off

    PLAYBACK_FRAMES = 420       # frames for the moving part of a route, roughly

    def _playback_wheels(self) -> list[tuple[float, float]]:
        """Road-wheel angles for each pose of the active result."""
        result = self.simulation_result
        cached = self._playback_wheel_cache
        if cached is not None and cached[0] is result:
            return cached[1]
        wheels = driven_wheel_angles(result)
        self._playback_wheel_cache = (result, wheels)
        return wheels

    def _wheels_at(self, u: float) -> tuple[float, float]:
        return angles_at(self._playback_wheels(), u)

    def _playback_timeline(self) -> list[tuple[float, tuple[float, float]]]:
        """Frames of (pose position, wheel angles) for the active result.

        The pose position is fractional: the vehicle moves an even distance
        each frame, between the simulated poses, so playback is smooth however
        coarse the calculation was. Wheels follow the curvature of the driven
        path. At each full stop the vehicle holds, turns its wheels to the
        angle it sets off with, then drives on.
        """
        result = self.simulation_result
        if result is None or not result.steer_axle_path:
            return []
        cached = self._timeline_cache
        if cached is not None and cached[0] is result:
            return cached[1]
        path = result.steer_axle_path
        count = len(path)
        stops = sorted(i for i in range(count - 1) if math.dist(path[i], path[i + 1]) < 1e-9)
        cumulative = [0.0]
        for i in range(1, count):
            cumulative.append(cumulative[-1] + math.dist(path[i - 1], path[i]))
        step = max(cumulative[-1] / self.PLAYBACK_FRAMES, 1e-6)
        frames: list[tuple[float, tuple[float, float]]] = []

        def hold(u: float, n: int) -> None:
            frames.extend([(u, self._wheels_at(u))] * n)

        def drive(a: int, b: int) -> None:
            """Even steps from pose a to pose b (one leg, no stop inside)."""
            distance, cursor = cumulative[a], a
            while distance < cumulative[b] - 1e-9:
                while cursor < b and cumulative[cursor + 1] < distance:
                    cursor += 1
                span = cumulative[cursor + 1] - cumulative[cursor]
                t = (distance - cumulative[cursor]) / span if span > 1e-12 else 0.0
                u = cursor + t
                frames.append((u, self._wheels_at(u)))
                distance += step
            frames.append((float(b), self._wheels_at(float(b))))

        hold(0.0, self.PLAYBACK_SET_OFF_HOLD)
        start = 0
        for stop in stops:
            drive(start, stop)
            hold(float(stop), self.PLAYBACK_STOP_HOLD)
            arrive, leave = self._wheels_at(float(stop)), self._wheels_at(float(stop + 1))
            for k in range(1, self.PLAYBACK_STEER_FRAMES + 1):
                t = k / self.PLAYBACK_STEER_FRAMES
                eased = t * t * (3 - 2 * t)
                frames.append((float(stop), (arrive[0] + (leave[0] - arrive[0]) * eased,
                                             arrive[1] + (leave[1] - arrive[1]) * eased)))
            hold(float(stop + 1), self.PLAYBACK_SET_OFF_HOLD)
            start = stop + 1
        drive(start, count - 1)
        self._timeline_cache = (result, frames)
        return frames

    def _playback_marks(self) -> list[ScaleMark]:
        """A scale mark at the frame where the vehicle reaches each waypoint."""
        frames = self._playback_timeline()
        if not frames:
            return []
        indices = self._waypoint_pose_indices()
        path = self.active_path
        marks, cursor = [], 0
        last = len(self.route_points) - 1
        for order, pose in enumerate(indices):
            while cursor < len(frames) - 1 and frames[cursor][0] < pose - 1e-9:
                cursor += 1
            if order == 0:
                kind, frame = "start", 0
            elif order == last:
                kind, frame = "end", len(frames) - 1
            else:
                kind = "stop" if order in path.full_stops else "through"
                frame = cursor
            label = {"start": "Start", "end": "End", "stop": "Full stop"}.get(kind, "Waypoint")
            marks.append(ScaleMark(frame, f"{label} · waypoint {order + 1}", kind))
        return marks

    def _refresh_playback_scale(self) -> None:
        if not hasattr(self, "playback_scale"):
            return
        frames = self._playback_timeline() if self.simulation_result is not None else []
        self.playback_scale.set_timeline(len(frames), self._playback_marks() if frames else [])
        self.playback_scale.set_position(self._playback_position)

    def _playback_scale_seek(self, frame: int) -> None:
        if not self._playback_timeline():
            return
        self.pause_playback()
        self._render_playback_frame(frame)
        self._set_playback_slider(frame)

    def _render_playback_frame(self, position: int) -> None:
        frames = self._playback_timeline()
        if not frames or self.simulation_result is None:
            return
        position = max(0, min(position, len(frames) - 1))
        self._playback_position = position
        if hasattr(self, "playback_scale"):
            self.playback_scale.set_position(position)
        self._render_travel_positions(
            self.simulation_result,
            self.vehicle_geometries[self.active_path.vehicle_id],
            self.simulation_scale,
            playback=frames[position],
        )

    def _set_playback_slider(self, position: int) -> None:
        frames = self._playback_timeline()
        if hasattr(self, "playback_scale"):
            self.playback_scale.set_position(position)
        self.playback_slider.blockSignals(True)
        self.playback_slider.setValue(
            round(position / max(1, len(frames) - 1) * self.playback_slider.maximum())
        )
        self.playback_slider.blockSignals(False)

    def play_playback(self) -> None:
        frames = self._playback_timeline()
        if not frames:
            self.status.showMessage("Calculate a vehicle path before playback")
            return
        position = self._playback_position
        if position >= len(frames) - 1:
            position = 0
        self._render_playback_frame(position)
        self.playback_timer.start()
        self.playback_button.setText("Pause")
        self.status.showMessage("Playing the route · the vehicle holds and turns its wheels at each full stop")

    def pause_playback(self) -> None:
        self.playback_timer.stop()
        self.playback_button.setText("Play route")

    def stop_playback(self) -> None:
        self.playback_timer.stop()
        self.playback_button.setText("Play route")
        self._playback_position = 0
        self._set_playback_slider(0)
        if self.simulation_result is not None:
            self._render_current_vehicle(
                self.simulation_result,
                self.vehicle_geometries[self.active_path.vehicle_id],
                self.simulation_scale,
            )

    def _toggle_playback(self) -> None:
        if self.playback_timer.isActive():
            self.pause_playback()
        else:
            self.play_playback()

    def _advance_playback(self) -> None:
        frames = self._playback_timeline()
        if not frames:
            self.pause_playback()
            return
        position = self._playback_position + 1
        if position >= len(frames) - 1:
            position = len(frames) - 1
            self.pause_playback()
        self._render_playback_frame(position)
        self._set_playback_slider(position)

    def _playback_slider_changed(self, value: int) -> None:
        frames = self._playback_timeline()
        if frames:
            self._render_playback_frame(round(value / self.playback_slider.maximum() * (len(frames) - 1)))

    def _begin_vehicle_station_mode(self) -> None:
        """Vehicle on route: place vehicles until it is finished or discarded."""
        if self.simulation_result is None or len(self.simulation_result.steer_axle_path) < 2:
            self.place_station_action.setChecked(False)
            self.status.showMessage("Draw a path before placing vehicles on it", 5000)
            return
        if self.view.position_mode:
            return
        self.finish_site_mode()
        self._cancel_other_tools()
        self._stations_base = list(self.active_path.vehicle_stations)
        self.view.position_mode = True
        self.ribbon.setCurrentWidget(self.ribbon_tabs["Visualisation"])
        self._update_station_ribbon()
        self.view.setFocus()
        self.view.setCursor(Qt.CursorShape.CrossCursor)
        self._update_properties()
        self.status.showMessage("Point at the route and click to place a vehicle, or click a placed one to select it "
                                "· Delete removes it · Esc finishes")

    def _stop_vehicle_station_mode(self, *_args) -> None:
        """The tick: keep the placed vehicles."""
        if not self.view.position_mode:
            return
        self.view.position_mode = False
        self._stations_base = None
        self.view.setCursor(Qt.CursorShape.ArrowCursor)
        self._clear_station_preview()
        self._update_station_ribbon()
        self._update_properties()

    def discard_vehicle_stations(self, *_args) -> None:
        """The cross: put the placed vehicles back as they were when the tool opened."""
        base = self._stations_base
        self._stop_vehicle_station_mode()
        if base is not None and base != self.active_path.vehicle_stations:
            self.active_path.vehicle_stations[:] = base
            self._stations_changed()
            self._record_edit("Discard vehicle positions")
        self.status.showMessage("Vehicle on route: changes discarded", 4000)

    def _update_station_ribbon(self) -> None:
        self.place_station_action.setChecked(self.view.position_mode)
        # Playback and Analysis make room for the tick and cross.
        for title, shown in (("Mode", True), ("Playback", False), ("Analysis", False)):
            for widget in self.ribbon_group_widgets["Visualisation", title]:
                widget.setVisible(self.view.position_mode == shown)

    def _station_under(self, x: float, y: float) -> float | None:
        """Share of the way along the route nearest a drawing point, if it is over the route."""
        result = self.simulation_result
        if result is None or len(result.steer_axle_path) < 2:
            return None
        scale = self.simulation_scale
        fraction, away = nearest_on_route(result.steer_axle_path, (x / scale, y / scale))
        # Over the vehicle's own width, or within 30 px when zoomed out.
        reach = max(self.width_spin.value() / 2, 30.0 / max(abs(self.view.transform().m11()), 1e-12) / scale)
        return fraction if away <= reach else None

    def _clear_station_preview(self) -> None:
        for item in self.station_preview_items:
            if item.scene() is self.view.scene:
                self.view.scene.removeItem(item)
        self.station_preview_items.clear()

    def _station_hovered(self, x: float, y: float) -> None:
        """Show the vehicle as it would stand where the pointer is on the route."""
        self._clear_station_preview()
        if self._station_at(QPointF(x, -y)) is not None:
            return
        fraction = self._station_under(x, y)
        geometry = self.vehicle_geometries.get(self.active_path.vehicle_id)
        if fraction is None or geometry is None:
            return
        pose = route_pose(self.simulation_result, fraction)
        for item, _kind in combination_items(
            geometry, pose.poses, pose.wheel_angles, self.simulation_scale, direction=pose.direction,
            ghost=True, outline="#ffd166", z=103,
        ):
            self.view.scene.addItem(item)
            self.station_preview_items.append(item)
        self.status.showMessage(f"{pose.distance_m:.2f} m along the route · heading {pose.heading_deg:.1f}° · "
                                f"wheels {pose.steer_deg:+.1f}° · click to place")

    @undoable("Place vehicle")
    def add_vehicle_station(self, scene_x: float, scene_y: float) -> None:
        placed = self._station_at(QPointF(scene_x, -scene_y))
        if placed is not None:
            self._select_station(placed)
            self.status.showMessage(f"Position {placed + 1} selected · Delete removes it", 5000)
            return
        fraction = self._station_under(scene_x, scene_y)
        if fraction is None:
            self.status.showMessage("Click on the route to place a vehicle", 4000)
            return
        stations = self.active_path.vehicle_stations
        if any(abs(existing - fraction) < 0.005 for existing in stations):
            self.status.showMessage("A vehicle position is already set at this route location")
            return
        self.view.scene.clearSelection()
        stations.append(fraction)
        stations.sort()
        self._clear_station_preview()
        self._stations_changed()
        self.status.showMessage(f"Position {stations.index(fraction) + 1} placed", 4000)

    @undoable("Remove vehicle position")
    def remove_vehicle_station(self, index: int | None = None) -> None:
        """Remove a placed vehicle: ``index``, or the one chosen in the Display panel."""
        row = self.vehicle_station_list.currentRow() if index is None else index
        if not 0 <= row < len(self.active_path.vehicle_stations):
            return
        self.active_path.vehicle_stations.pop(row)
        self.view.scene.clearSelection()
        self._stations_changed()
        self.status.showMessage("Vehicle position removed", 4000)

    def _stations_changed(self) -> None:
        self._refresh_vehicle_station_list()
        if self.simulation_result is not None:
            self._render_travel_positions(
                self.simulation_result,
                self.vehicle_geometries[self.active_path.vehicle_id],
                self.simulation_scale,
            )
        self._update_properties()

    def _station_at(self, point: QPointF) -> int | None:
        """The placed vehicle whose body covers a scene point."""
        for item in self.position_items:
            tag = item.data(1)
            if isinstance(item, HitPathItem) and isinstance(tag, str) and item.path().contains(point):
                return int(tag.split(":", 1)[1])
        return None

    def _select_station(self, index: int) -> None:
        """Select a placed vehicle in the drawing."""
        for item in self.position_items:
            if isinstance(item, HitPathItem) and item.data(1) == f"station:{index}" and not item.isSelected():
                self.view.scene.clearSelection()
                item.setSelected(True)
                return

    def _refresh_vehicle_station_list(self) -> None:
        self.vehicle_station_list.blockSignals(True)
        self.vehicle_station_list.clear()
        for fraction in self.active_path.vehicle_stations:
            self.vehicle_station_list.addItem(f"{fraction * 100:.1f}% along route")
        self.vehicle_station_list.setCurrentRow(-1)
        self.vehicle_station_list.blockSignals(False)

    def _populate_clearance_layers(self) -> None:
        self.clearance_layer_list.clear()
        if self.document is not None:
            for layer in modelspace_layers(self.document):
                item = QListWidgetItem(layer, self.clearance_layer_list)
                item.setFlags(item.flags() | Qt.ItemFlag.ItemIsUserCheckable)
                item.setCheckState(Qt.CheckState.Unchecked)

    def _toggle_clearance_layers(self) -> None:
        items = [self.clearance_layer_list.item(i) for i in range(self.clearance_layer_list.count())]
        checked = bool(items) and all(item.checkState() == Qt.CheckState.Checked for item in items)
        state = Qt.CheckState.Unchecked if checked else Qt.CheckState.Checked
        for item in items:
            item.setCheckState(state)
        self.select_clearance_layers_button.setText("Select all" if checked else "Clear selection")

    def check_clearance(self) -> None:
        selected = any(
            self.clearance_layer_list.item(i).checkState() == Qt.CheckState.Checked
            for i in range(self.clearance_layer_list.count())
        )
        if self.document is None or len(self.route_points) < 2:
            self.clearance_status_label.setText("Open a drawing and define a path first.")
        elif not selected:
            self.clearance_status_label.setText("Select one or more site layers to check.")
        elif self.envelope_geometry is None:
            self._clearance_pending = True
            self.clearance_status_label.setText("Calculating swept envelope before clearance check…")
            self.calculate_envelope(show_errors=False)
        else:
            self._run_clearance_check()

    def _run_clearance_check(self) -> None:
        if self._clearance_running or self.document is None or self.envelope_geometry is None:
            return
        selected = [
            self.clearance_layer_list.item(i).text()
            for i in range(self.clearance_layer_list.count())
            if self.clearance_layer_list.item(i).checkState() == Qt.CheckState.Checked
        ]
        self._clearance_pending = False
        if not selected:
            return
        self._clearance_running = True
        self.check_clearance_button.setEnabled(False)
        self.clearance_status_label.setText("Checking selected site layers…")
        worker = _ClearanceWorker(self.envelope_geometry, self.document, selected, self.units_spin.value())
        worker.signals.finished.connect(self._clearance_completed)
        self._clearance_worker = worker
        self.clearance_pool.start(worker)

    def _clearance_completed(self, summary, error: str) -> None:
        self._clearance_running = False
        self._clearance_worker = None
        self.check_clearance_button.setEnabled(True)
        if error or not isinstance(summary, dict):
            self.clearance_status_label.setText(f"Clearance check failed: {error or 'invalid result'}")
            return
        collisions, minimum = summary["collision_layers"], summary["minimum_clearance_m"]
        if collisions:
            text = "Envelope intersects: " + ", ".join(collisions)
        elif minimum is None:
            text = "No supported geometry was found on selected layers."
        else:
            closest = min(summary["per_layer"].items(), key=lambda pair: pair[1]["clearance_m"])[0]
            text = f"Minimum clearance: {minimum:.2f} m to {closest}"
        self.active_path.clearance_summary = summary
        self.clearance_status_label.setText(text)

    @staticmethod
    def _dimension_spin(maximum: float, value: float) -> QDoubleSpinBox:
        spin = QDoubleSpinBox()
        spin.setKeyboardTracking(False)
        spin.setRange(0.1, maximum)
        spin.setDecimals(3)
        spin.setSingleStep(0.1)
        spin.setValue(value)
        return spin

    def _build_actions(self) -> None:
        file_menu = self.menuBar().addMenu("&File")
        self.open_action = QAction("&Open drawing or project…", self)
        self.open_action.setIcon(action_icon("open"))
        self.open_action.setShortcut(QKeySequence.StandardKey.Open)
        self.open_action.triggered.connect(self.open_dxf)
        file_menu.addAction(self.open_action)

        self.project_action = QAction(action_icon("project"), "Save project", self)
        self.project_action.setShortcut(QKeySequence.StandardKey.Save)
        self.project_action.triggered.connect(self.save_editable_project)
        file_menu.addAction(self.project_action)
        self.project_as_action = file_menu.addAction("Save project as…")
        self.project_as_action.setShortcut(QKeySequence.StandardKey.SaveAs)
        self.project_as_action.triggered.connect(lambda: self.save_editable_project(save_as=True))
        file_menu.addSeparator()

        self.export_action = QAction("Export swept paths as DXF…", self)
        self.export_action.setIcon(action_icon("export"))
        self.export_action.triggered.connect(self.export_path)
        self.export_action.setEnabled(False)
        file_menu.addAction(self.export_action)

        self.save_copy_action = QAction("Save drawing copy with swept paths as…", self)
        self.save_copy_action.setIcon(action_icon("save-copy"))
        self.save_copy_action.triggered.connect(self.save_drawing_copy)
        self.save_copy_action.setEnabled(False)
        file_menu.addAction(self.save_copy_action)
        self.report_action = QAction("Export path analysis report…", self)
        self.report_action.triggered.connect(self.export_analysis_report)
        file_menu.addAction(self.report_action)

        view_menu = self.menuBar().addMenu("&View")
        fit_action = QAction("Zoom to &Extents", self)
        fit_action.setIcon(action_icon("zoom-extents"))
        fit_action.setShortcut("Z")
        fit_action.triggered.connect(self.zoom_to_extents)
        view_menu.addAction(fit_action)
        view_menu.addSeparator()
        view_menu.addAction(self.vehicle_dock.toggleViewAction())
        view_menu.addAction(self.display_dock.toggleViewAction())
        view_menu.addAction(self.steering_dock.toggleViewAction())
        self.vehicle_dock.toggleViewAction().setText("&Parameters panel")
        self.display_dock.toggleViewAction().setText("&Display panel")
        self.steering_dock.toggleViewAction().setText("&Steering controls")
        self.pin_steering_action = QAction(action_icon("pin"), "Pin s&teering controls", self)
        self.pin_steering_action.setIconText("Pin steering")
        self.pin_steering_action.setCheckable(True)
        self.pin_steering_action.setToolTip("Fix the Steering controls at the top of the Parameters sidebar")
        self.pin_steering_action.toggled.connect(self._pin_steering_toggled)
        view_menu.addAction(self.pin_steering_action)
        self.view_menu = view_menu
        view_menu.addSeparator()
        appearance_menu = view_menu.addMenu(action_icon("theme"), "&Appearance")
        appearance_group = QActionGroup(self)
        appearance_group.setExclusive(True)
        self.theme_actions: dict[str, QAction] = {}
        for key, text in ((theme.DARK, "&Dark mode"), (theme.LIGHT, "&Light mode")):
            action = QAction(text, self)
            action.setCheckable(True)
            action.triggered.connect(lambda _checked=False, k=key: self.apply_theme(k))
            appearance_group.addAction(action)
            appearance_menu.addAction(action)
            self.theme_actions[key] = action

        vehicle_menu = self.menuBar().addMenu("&Vehicle")
        self.reverse_action = QAction("Next segment: Forward", self)
        self.reverse_action.setCheckable(True)
        self.reverse_action.setIcon(action_icon("direction-forward"))
        self.reverse_action.setToolTip("Choose the travel direction for the next route segment")
        self.reverse_action.toggled.connect(self._direction_toggled)
        vehicle_menu.addAction(self.reverse_action)
        vehicle_menu.addSeparator()
        self.save_vehicle_action = QAction(action_icon("project"), "Save custom vehicle", self)
        self.save_vehicle_action.triggered.connect(self.save_custom_vehicle)
        vehicle_menu.addAction(self.save_vehicle_action)
        self.minimum_radius_action = QAction(action_icon("radius"), "Use minimum steer-axle radius", self)
        self.minimum_radius_action.triggered.connect(self._use_minimum_turn_radius)
        vehicle_menu.addAction(self.minimum_radius_action)

        self.draw_action = QAction("Draw reference path", self)
        self.draw_action.setIcon(action_icon("draw-path"))
        self.draw_action.setCheckable(True)
        self.draw_action.setEnabled(False)
        self.draw_action.triggered.connect(self._draw_triggered)

        self.finish_action = QAction("Finish path", self)
        self.finish_action.setIcon(action_icon("finish-path"))
        self.finish_action.setShortcut(QKeySequence("Return"))
        self.finish_action.setEnabled(False)
        self.finish_action.triggered.connect(self.finish_route)

        edit_menu = QMenu("&Edit", self)
        self.edit_menu = edit_menu
        self.menuBar().insertMenu(view_menu.menuAction(), edit_menu)
        self.undo_action = self.undo_stack.createUndoAction(self, "Undo")
        self.undo_action.setIcon(action_icon("undo"))
        self.undo_action.setShortcuts(QKeySequence.keyBindings(QKeySequence.StandardKey.Undo))
        self.redo_action = self.undo_stack.createRedoAction(self, "Redo")
        self.redo_action.setIcon(action_icon("redo"))
        self.redo_action.setShortcuts(QKeySequence.keyBindings(QKeySequence.StandardKey.Redo))
        for action in (self.undo_action, self.redo_action):
            edit_menu.addAction(action)
        self.undo_action.setIconText("Undo")
        self.redo_action.setIconText("Redo")
        edit_menu.addSeparator()
        self.delete_action = edit_menu.addAction("Delete selection")
        self.delete_action.setShortcut(QKeySequence.StandardKey.Delete)
        self.delete_action.triggered.connect(self._delete_pressed)
        # Backspace does this while a path is being drawn (see DrawingView.keyPressEvent).
        remove_point = edit_menu.addAction("Remove last waypoint")
        remove_point.triggered.connect(self.undo_route_point)

        clear_action = QAction(action_icon("clear-path"), "Clear path", self)
        clear_action.triggered.connect(self.clear_route)
        insert_action = QAction(action_icon("insert-waypoint"), "Insert waypoint", self)
        insert_action.triggered.connect(self.arm_waypoint_insert)
        delete_waypoints_action = QAction(action_icon("delete-waypoint"), "Delete selected waypoints", self)
        delete_waypoints_action.setIconText("Delete waypoints")
        delete_waypoints_action.triggered.connect(self.delete_selected_waypoints)
        self.calculate_action.setIcon(action_icon("calculate"))
        self.calculate_action.setIconText("Calculate")
        self.export_action.setIconText("Paths DXF")
        self.save_copy_action.setIconText("Drawing DXF")
        self.report_action.setIcon(action_icon("report"))
        self.report_action.setIconText("Analysis report")
        self.project_as_action.setIcon(action_icon("save-as"))
        self.project_as_action.setIconText("Save as")
        fit_action.setIconText("Fit view")
        self.fit_action = fit_action

        # One ribbon: a tab per stage of the study, each a row of named tool groups.
        ribbon_bar = QToolBar("Ribbon")
        ribbon_bar.setObjectName("ribbonBar")
        ribbon_bar.setMovable(False)
        ribbon_bar.setFloatable(False)
        ribbon_bar.setStyleSheet("#ribbonBar { padding: 0; spacing: 0; }")
        self.addToolBar(ribbon_bar)
        self.editor_toolbars = [ribbon_bar]
        self.ribbon = QTabWidget()
        self.ribbon.setObjectName("ribbon")
        self.ribbon.setDocumentMode(True)
        self.ribbon.setStyleSheet(
            "#ribbon::pane { border: 0; border-top: 1px solid #111315; }"
            "#ribbon > QTabBar::tab { padding: 6px 16px; }"
            "#ribbonGroupCaption { color: #838c92; font-size: 11px; padding: 0 0 3px 0; }"
            "#ribbonGroupRule { background: #475359; }"
        )
        self.ribbon.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
        self.ribbon.tabBar().setDrawBase(False)
        ribbon_bar.addWidget(self.ribbon)
        self.ribbon_tabs: dict[str, QWidget] = {}
        self.ribbon_groups: dict[str, list[tuple[str, QToolBar]]] = {}
        self.ribbon_group_widgets: dict[tuple[str, str], list[QWidget]] = {}

        def ribbon_tab(name: str) -> QWidget:
            page = QWidget()
            row = QHBoxLayout(page)
            row.setContentsMargins(4, 2, 4, 0)
            row.setSpacing(0)
            row.addStretch(1)
            self.ribbon.addTab(page, name)
            self.ribbon_tabs[name] = page
            self.ribbon_groups[name] = []
            return page

        def ribbon_group(page: QWidget, title: str) -> QToolBar:
            """A named section of a ribbon tab: its tools above, its name below."""
            row = page.layout()
            name = next(tab for tab, widget in self.ribbon_tabs.items() if widget is page)
            shown = self.ribbon_group_widgets[name, title] = []
            if self.ribbon_groups[name]:
                rule = QFrame()
                rule.setObjectName("ribbonGroupRule")
                rule.setFixedWidth(1)
                rule.setContentsMargins(0, 6, 0, 6)
                row.insertWidget(row.count() - 1, rule)
                shown.append(rule)
            group = QWidget()
            column = QVBoxLayout(group)
            column.setContentsMargins(4, 0, 4, 0)
            column.setSpacing(0)
            tools = QToolBar(title)
            tools.setMovable(False)
            tools.setIconSize(QSize(22, 22))
            tools.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextUnderIcon)
            tools.setStyleSheet("QToolBar { border: 0; padding: 3px 2px 0 2px; }")
            caption = QLabel(title)
            caption.setObjectName("ribbonGroupCaption")
            caption.setAlignment(Qt.AlignmentFlag.AlignHCenter)
            column.addWidget(tools)
            column.addStretch(1)
            column.addWidget(caption)
            row.insertWidget(row.count() - 1, group)
            shown.append(group)
            self.ribbon_groups[name].append((title, tools))
            return tools

        def ribbon_grid(page: QWidget, title: str, items, *, rows: int = 2, labels: bool = True,
                        columns_first: bool = True, columns: int = 0) -> QWidget:
            """A compact ribbon section: small buttons in rows, as in Revit's Draw panel."""
            name = next(tab for tab, widget in self.ribbon_tabs.items() if widget is page)
            row_layout = page.layout()
            shown = self.ribbon_group_widgets[name, title] = []
            if self.ribbon_groups[name]:
                rule = QFrame()
                rule.setObjectName("ribbonGroupRule")
                rule.setFixedWidth(1)
                row_layout.insertWidget(row_layout.count() - 1, rule)
                shown.append(rule)
            group = QWidget()
            column = QVBoxLayout(group)
            column.setContentsMargins(4, 3, 4, 0)
            column.setSpacing(0)
            tools = _RibbonGrid(title)
            grid = QGridLayout(tools)
            grid.setContentsMargins(0, 0, 0, 0)
            grid.setHorizontalSpacing(2)
            grid.setVerticalSpacing(1)
            for index, entry in enumerate(items):
                r, c = (index % rows, index // rows) if columns_first else divmod(index, columns or rows)
                if isinstance(entry, QAction):
                    button = QToolButton()
                    button.setDefaultAction(entry)
                    button.setAutoRaise(True)
                    button.setIconSize(QSize(18, 18))
                    button.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon if labels
                                              else Qt.ToolButtonStyle.ToolButtonIconOnly)
                    if labels:
                        button.setSizePolicy(QSizePolicy.Policy.Expanding, QSizePolicy.Policy.Fixed)
                    else:
                        button.setIconSize(QSize(17, 17))
                        button.setFixedSize(28, 24)
                    tools.addAction(entry)
                    tools.widgets[entry] = button
                    grid.addWidget(button, r, c)
                elif not labels:
                    entry.setMaximumWidth(58)
                    grid.addWidget(entry, r, c, 1, 2)
                else:
                    grid.addWidget(entry, r, c)
            caption = QLabel(title)
            caption.setObjectName("ribbonGroupCaption")
            caption.setAlignment(Qt.AlignmentFlag.AlignHCenter)
            column.addWidget(tools)
            column.addStretch(1)
            column.addWidget(caption)
            row_layout.insertWidget(row_layout.count() - 1, group)
            shown.append(group)
            self.ribbon_groups[name].append((title, tools))
            return tools

        # Also used by builds that add tabs of their own (see ``main``).
        self.add_ribbon_tab, self.add_ribbon_group = ribbon_tab, ribbon_group

        def panel_action(dock: QDockWidget, icon: str, text: str) -> QAction:
            action = dock.toggleViewAction()
            action.setIcon(action_icon(icon))
            action.setIconText(text)
            return action

        # Undo and redo stay on every tab.
        quick = QToolBar("Quick access")
        quick.setIconSize(QSize(18, 18))
        quick.setToolButtonStyle(Qt.ToolButtonStyle.ToolButtonTextBesideIcon)
        quick.setStyleSheet("QToolBar { padding: 0 4px; border: 0; }")
        quick.addAction(self.undo_action)
        quick.addAction(self.redo_action)
        self.ribbon.setCornerWidget(quick, Qt.Corner.TopRightCorner)

        # Settings: where the site is, and the design vehicles.
        settings_tab = ribbon_tab("Settings")
        group = ribbon_group(settings_tab, "Project")
        self.location_action = QAction(action_icon("location"), "Location", self)
        self.location_action.setToolTip("Country (Australia or New Zealand), site address, lot and DP, used in reports")
        self.location_action.triggered.connect(self.edit_location)
        group.addAction(self.location_action)
        group = ribbon_group(settings_tab, "Vehicle")
        self.vehicle_library_action = QAction(action_icon("library"), "Vehicle library", self)
        self.vehicle_library_action.setToolTip("All vehicles loaded in the system")
        self.vehicle_library_action.triggered.connect(self.show_vehicle_library)
        group.addAction(self.vehicle_library_action)
        self.edit_geometry_action = QAction(action_icon("geometry"), "Edit template", self)
        self.edit_geometry_action.setToolTip("Edit the selected vehicle's template (units, axles and couplings)")
        self.edit_geometry_action.triggered.connect(self.edit_vehicle_geometry)
        group.addAction(self.edit_geometry_action)

        # Path: place the vehicle, manage paths, draw and edit waypoints, steering.
        path_tab = ribbon_tab("Path")
        self.ribbon_vehicle_combo = QComboBox()
        self.ribbon_vehicle_combo.setModel(self.vehicle_combo.model())
        self.ribbon_vehicle_combo.setSizeAdjustPolicy(
            QComboBox.SizeAdjustPolicy.AdjustToMinimumContentsLengthWithIcon
        )
        self.ribbon_vehicle_combo.setMinimumContentsLength(11)
        self.ribbon_vehicle_combo.setAccessibleName("Design vehicle")
        self.ribbon_vehicle_combo.setToolTip(
            "Design vehicle to place. Changing it also changes an empty active path."
        )
        self.ribbon_vehicle_combo.setCurrentIndex(self.vehicle_combo.currentIndex())
        self.ribbon_vehicle_combo.activated.connect(self._ribbon_vehicle_chosen)
        self.place_vehicle_action = QAction(action_icon("place-vehicle"), "Place vehicle", self)
        self.place_vehicle_action.setCheckable(True)
        self.place_vehicle_action.setEnabled(False)
        self.place_vehicle_action.setToolTip(
            "Click to place the design vehicle, move the pointer to turn it, click again to fix the start"
        )
        self.place_vehicle_action.triggered.connect(self._place_vehicle_triggered)
        self.check_actions: dict[str, QAction] = {}
        check_group = QActionGroup(self)
        for check, (icon, text) in CheckDialog.TEXT.items():
            action = QAction(action_icon(icon), CHECK_NAMES[check].removesuffix(" check"), self)
            action.setCheckable(True)
            action.setChecked(check == self._path_check())
            action.setToolTip(f"{CHECK_NAMES[check]}: {text}")
            action.triggered.connect(lambda _checked=False, value=check: self._set_check(value))
            check_group.addAction(action)
            self.check_actions[check] = action
        ribbon_grid(path_tab, "Check", list(self.check_actions.values()))
        ribbon_grid(path_tab, "Vehicle", [self.ribbon_vehicle_combo, self.place_vehicle_action])

        # Draw path: by clicking a line of waypoints, or along a picked line.
        self.draw_action.setText("Draw path")
        self.draw_action.setIconText("Line")
        self.draw_action.setIcon(action_icon("path-line"))
        self.draw_action.setToolTip("Draw path by line: click waypoints one after another")
        self.pick_path_action = QAction(action_icon("path-pick"), "Pick line", self)
        self.pick_path_action.setCheckable(True)
        self.pick_path_action.setEnabled(False)
        self.pick_path_action.setToolTip(
            "Draw path along a picked line: click a drawn or underlay line, and the path follows it "
            "from the end nearer the click"
        )
        self.pick_path_action.toggled.connect(lambda on: self._pick_tool_toggled("path", on))
        ribbon_grid(path_tab, "Draw path", [self.draw_action, self.pick_path_action,
                                           self.finish_action, self.reverse_action])

        insert_action.setIconText("Insert")
        delete_waypoints_action.setIconText("Delete")
        clear_action.setIconText("Clear")
        self.add_next_point_action = QAction(action_icon("add-point"), "Add next point", self)
        self.add_next_point_action.setIconText("Add next")
        self.add_next_point_action.setToolTip("Continue a finished path: click to add waypoints after its last one")
        self.add_next_point_action.triggered.connect(self.continue_path)
        ribbon_grid(path_tab, "Waypoints", [self.add_next_point_action, insert_action,
                                            delete_waypoints_action, clear_action])

        self.path_combo = QComboBox()
        self.path_combo.setMinimumContentsLength(12)
        self.path_combo.setAccessibleName("Active swept path")
        self.path_combo.setToolTip("Active swept path")
        self._refresh_path_picker()
        self.path_combo.currentIndexChanged.connect(self._path_selection_changed)
        new_path_action = QAction(action_icon("add"), "New", self)
        new_path_action.setToolTip("New swept path")
        new_path_action.triggered.connect(self.new_swept_path)
        self.copy_path_action = QAction(action_icon("copy-path"), "Copy", self)
        self.copy_path_action.setToolTip("Duplicate the active path with its vehicle, waypoints and steering")
        self.copy_path_action.triggered.connect(self.copy_swept_path)
        rename_path_action = QAction(action_icon("rename"), "Rename", self)
        rename_path_action.triggered.connect(self.rename_swept_path)
        self.remove_path_action = QAction(action_icon("remove"), "Remove", self)
        self.remove_path_action.triggered.connect(self.remove_swept_path)
        ribbon_grid(path_tab, "Paths", [self.path_combo, new_path_action, self.copy_path_action,
                                       rename_path_action, self.remove_path_action],
                    rows=2, columns_first=False, columns=3)

        steering_action = panel_action(self.steering_dock, "steering", "Steering controls")
        steering_action.setIconText("Steering")
        self.calculate_action.setIconText("Detailed")
        ribbon_grid(path_tab, "Steering & analysis", [steering_action, self.calculate_action])

        # Site: boundaries, linework, hiding underlay lines, and parking.
        parking = ribbon_tab("Site")
        group = ribbon_group(parking, "Site lines")
        self.site_mode_actions: dict[str, QAction] = {}
        for mode, icon, tip in (
            ("boundary", "boundary", "Mark the site boundary: select underlay lines or draw them. "
                                     "Only crossing a boundary makes a path non-conforming in the report."),
            ("draw", "draw-lines", "Draw lines over the site, or copy underlay lines"),
            ("hide", "hide-elements", "Pick underlay lines to hide: click lines or drag a window round them"),
            ("reveal", "reveal", "Show the hidden lines and click the ones to bring back"),
        ):
            action = QAction(action_icon(icon), SITE_MODES[mode], self)
            action.setCheckable(True)
            action.setEnabled(False)
            action.setToolTip(tip)
            action.toggled.connect(lambda on, m=mode: self._site_mode_toggled(m, on))
            group.addAction(action)
            self.site_mode_actions[mode] = action
        self.boundary_action = self.site_mode_actions["boundary"]
        self.draw_lines_action = self.site_mode_actions["draw"]
        self.hide_elements_action = self.site_mode_actions["hide"]
        self.reveal_hidden_action = self.site_mode_actions["reveal"]

        # Shown only while one of those tools is open, as in Revit.
        self.discard_mode_action = QAction(action_icon("mode-discard"), "Discard", self)
        self.discard_mode_action.triggered.connect(self.discard_site_mode)
        self.finish_mode_action = QAction(action_icon("mode-finish"), "Finish", self)
        self.finish_mode_action.triggered.connect(self.finish_site_mode)
        ribbon_grid(parking, "Mode", [self.discard_mode_action, self.finish_mode_action])
        self.sketch_actions: dict[str, QAction] = {}
        sketch_group = QActionGroup(self)
        sketch_group.setExclusionPolicy(QActionGroup.ExclusionPolicy.ExclusiveOptional)
        icons = {"line": "sketch-line", "rect": "sketch-rect", "circle": "sketch-circle", "arc_3pt": "sketch-arc-3pt",
                 "arc_centre": "sketch-arc-centre", "arc_tangent": "sketch-arc-tangent",
                 "fillet": "sketch-fillet", "spline": "sketch-spline", "ellipse": "sketch-ellipse",
                 "ellipse_partial": "sketch-ellipse-partial", "pick": "sketch-pick"}
        for key, label in SKETCH_TOOLS.items():
            action = QAction(action_icon(icons[key]), label, self)
            action.setCheckable(True)
            action.setEnabled(False)
            action.setToolTip(f"{label} · {SKETCH_PROMPTS[key][0]}")
            action.toggled.connect(lambda on, k=key: self._sketch_tool_toggled(k, on))
            sketch_group.addAction(action)
            self.sketch_actions[key] = action
        self.snap_action = QAction(action_icon("snap"), "Snap to points", self)
        self.snap_action.setCheckable(True)
        self.snap_action.setChecked(True)
        self.snap_action.setToolTip("Snap to the ends, vertices and centres of sketch and underlay lines")
        self.ortho_action = QAction(action_icon("ortho"), "Ortho", self)
        self.ortho_action.setCheckable(True)
        self.ortho_action.setToolTip("Draw and stretch only horizontally or vertically · hold Shift to switch "
                                     "Ortho on or off while drawing")
        ribbon_grid(parking, "Draw", [*self.sketch_actions.values(), self.snap_action, self.ortho_action],
                    rows=3, labels=False, columns_first=False, columns=5)
        # The three rows of Draw are the tallest; keep that height while they are hidden.
        parking.layout().activate()
        parking.setMinimumHeight(parking.sizeHint().height())

        group = ribbon_group(parking, "Parking lot")
        self.parking_layout_combo = QComboBox()
        for key, text in LAYOUTS.items():
            self.parking_layout_combo.addItem(text, key)
        self.parking_layout_combo.setAccessibleName("Parking layout")
        self.parking_layout_combo.setToolTip("Bay layout for the next parking lot")
        group.addWidget(self.parking_layout_combo)
        self.parking_angle_spin = QDoubleSpinBox()
        self.parking_angle_spin.setRange(30.0, 75.0)
        self.parking_angle_spin.setDecimals(0)
        self.parking_angle_spin.setSingleStep(5.0)
        self.parking_angle_spin.setValue(45.0)
        self.parking_angle_spin.setSuffix("°")
        self.parking_angle_spin.setAccessibleName("Bay angle")
        self.parking_angle_spin.setToolTip("Angle between the bays and the aisle, for angled bays")
        self.parking_angle_spin.setEnabled(False)
        group.addWidget(self.parking_angle_spin)
        self.parking_layout_combo.currentIndexChanged.connect(
            lambda _i: self.parking_angle_spin.setEnabled(self.parking_layout_combo.currentData() == ANGLED)
        )
        self.parking_lot_action = QAction(action_icon("parking"), "Parking lot", self)
        self.parking_lot_action.setCheckable(True)
        self.parking_lot_action.setEnabled(False)
        self.parking_lot_action.setToolTip(
            "Click the start and end of the bays' aisle edge. Bays fill the line on its left; "
            "edit the lot to flip the side or change dimensions."
        )
        self.parking_lot_action.toggled.connect(self._parking_lot_toggled)
        group.addAction(self.parking_lot_action)
        self.edit_parking_action = QAction(action_icon("geometry"), "Edit lot", self)
        self.edit_parking_action.setToolTip("Change the selected parking lot's layout and dimensions")
        self.edit_parking_action.triggered.connect(self.edit_parking_lot)
        group.addAction(self.edit_parking_action)
        self.remove_parking_action = QAction(action_icon("remove"), "Remove lot", self)
        self.remove_parking_action.triggered.connect(self.remove_parking_lot)
        group.addAction(self.remove_parking_action)
        group = ribbon_group(parking, "AS 2890.1")
        self.design_envelope_action = QAction(action_icon("design-envelope"), "Place envelope", self)
        self.design_envelope_action.setCheckable(True)
        self.design_envelope_action.setEnabled(False)
        self.design_envelope_action.setToolTip(
            "Place the parked-vehicle design envelope (AS/NZS 2890.1 Figure 5.2): click to place, "
            "move the pointer round the protractor to turn it, click again to fix"
        )
        self.design_envelope_action.toggled.connect(self._design_envelope_toggled)
        group.addAction(self.design_envelope_action)
        self.lot_envelopes_action = QAction(action_icon("layer"), "Lot envelopes", self)
        self.lot_envelopes_action.setCheckable(True)
        self.lot_envelopes_action.setToolTip(
            "Show the Figure 5.2 design envelope in every bay of every parking lot"
        )
        self.lot_envelopes_action.setChecked(
            QSettings("OpenArch", "OpenArchSweptPaths").value("parking_envelope", False, type=bool)
        )
        self.lot_envelopes_action.toggled.connect(self._lot_envelopes_toggled)
        group.addAction(self.lot_envelopes_action)

        # Vertical: a section drawing with its own view, shown while this tab is open.
        vertical = ribbon_tab("Vertical")
        self.section_page = SectionPage(DrawingView(), self.snap_action, self.ortho_action)
        self.section_page.edited.connect(self._section_edited)
        self.section_page.message.connect(lambda text, ms: self.status.showMessage(text, ms))
        self.section_page.toolChanged.connect(self._section_tool_changed)
        self.pages.addWidget(self.section_page)
        group = ribbon_group(vertical, "Section")
        self.add_section_action = QAction(action_icon("section"), "Add section", self)
        self.add_section_action.setToolTip("Open a section drawing (DWG or DXF) to check ramps and headroom along it")
        self.add_section_action.triggered.connect(self.add_section)
        self.remove_section_action = QAction(action_icon("remove"), "Remove", self)
        self.remove_section_action.triggered.connect(self.remove_section)
        group.addAction(self.add_section_action)
        group.addAction(self.remove_section_action)
        group = ribbon_group(vertical, "Mark as")
        roles = QActionGroup(self)
        self.section_role_actions: dict[str, QAction] = {}
        for role, icon, tip in (
            (GROUND, "ground", "Lines the vehicle drives on"),
            (OVERHEAD, "overhead", "Lines the vehicle must pass under: slabs, beams, doors and services"),
            (BOUNDARY, "boundary", "Lines the vehicle must not touch anywhere"),
        ):
            action = QAction(action_icon(icon), ROLES[role], self)
            action.setCheckable(True)
            action.setToolTip(f"{tip}. Applies to the next lines and to the selected ones.")
            action.triggered.connect(lambda _checked=False, r=role: self.section_page.set_role(r))
            roles.addAction(action)
            group.addAction(action)
            self.section_role_actions[role] = action
        self.section_role_actions[GROUND].setChecked(True)
        self.section_tool_actions: dict[str, QAction] = {}
        for key in SECTION_TOOLS:
            action = QAction(action_icon(icons[key]), SKETCH_TOOLS[key], self)
            action.setCheckable(True)
            action.setToolTip(f"{SKETCH_TOOLS[key]} · {SKETCH_PROMPTS[key][0]}")
            action.toggled.connect(lambda on, k=key: self._section_tool_toggled(k, on))
            self.section_tool_actions[key] = action
        ribbon_grid(vertical, "Draw", list(self.section_tool_actions.values()), rows=2, labels=False)
        ribbon_grid(vertical, "Aids", [self.snap_action, self.ortho_action])
        group = ribbon_group(vertical, "Export")
        self.copy_section_action = QAction(action_icon("copy-image"), "Copy image", self)
        self.copy_section_action.setToolTip("Copy the section as it is framed to the clipboard as a PNG image")
        self.copy_section_action.triggered.connect(self.copy_section)
        self.export_section_action = QAction(action_icon("export"), "Section DXF", self)
        self.export_section_action.setToolTip(
            "Save the vehicle, its swept area and the marked lines at the section's own position and scale")
        self.export_section_action.triggered.connect(self.export_section)
        group.addAction(self.copy_section_action)
        group.addAction(self.export_section_action)
        self.add_section_action.setEnabled(False)
        self._set_section(None)
        self.ribbon.currentChanged.connect(self._ribbon_tab_changed)

        # Visualisation: the view, what is drawn, playback and clearance.
        visualisation = ribbon_tab("Visualisation")
        group = ribbon_group(visualisation, "View")
        group.addAction(fit_action)
        group = ribbon_group(visualisation, "Layers")
        toggles = [
            (self.outside_visible, "envelope", "Envelope"),
            (self.vehicle_visible, "layer", "Vehicle"),
            (self.wheels_visible, "wheels", "Wheels"),
        ]
        for checkbox, icon, text in toggles:
            group.addAction(self._mirror_checkbox(checkbox, icon, text))
        group = ribbon_group(visualisation, "Positions")
        for checkbox, icon, text in (
            (self.show_start_position, "start-position", "Start position"),
            (self.show_end_position, "end-position", "End position"),
        ):
            group.addAction(self._mirror_checkbox(checkbox, icon, text))
        self.place_station_action = QAction(action_icon("positions"), "Place vehicle on route", self)
        self.place_station_action.setIconText("Vehicle on route")
        self.place_station_action.setCheckable(True)
        self.place_station_action.setToolTip("Point at the route to see the vehicle there, and click to place it")
        self.place_station_action.triggered.connect(
            lambda on: self._begin_vehicle_station_mode() if on else self._stop_vehicle_station_mode())
        group.addAction(self.place_station_action)
        self.discard_stations_action = QAction(action_icon("mode-discard"), "Discard", self)
        self.discard_stations_action.setToolTip("Leave Vehicle on route and put the positions back as they were")
        self.discard_stations_action.triggered.connect(self.discard_vehicle_stations)
        self.finish_stations_action = QAction(action_icon("mode-finish"), "Finish", self)
        self.finish_stations_action.setToolTip("Finish Vehicle on route and keep the positions")
        self.finish_stations_action.triggered.connect(self._stop_vehicle_station_mode)
        ribbon_grid(visualisation, "Mode", [self.discard_stations_action, self.finish_stations_action])
        group = ribbon_group(visualisation, "Playback")
        self.play_action = QAction(action_icon("play"), "Play", self)
        self.play_action.setToolTip("Drive the vehicle along the route; it holds and turns its wheels at full stops")
        self.play_action.triggered.connect(self.play_playback)
        group.addAction(self.play_action)
        self.pause_action = QAction(action_icon("pause"), "Pause", self)
        self.pause_action.triggered.connect(self.pause_playback)
        group.addAction(self.pause_action)
        self.stop_action = QAction(action_icon("stop"), "Stop", self)
        self.stop_action.setToolTip("Stop playback and return to the start")
        self.stop_action.triggered.connect(self.stop_playback)
        group.addAction(self.stop_action)
        self.playback_scale = PlaybackScale()
        self.playback_scale.seek.connect(self._playback_scale_seek)
        group.addWidget(self.playback_scale)
        group = ribbon_group(visualisation, "Analysis")
        self.clearance_action = QAction(action_icon("clearance"), "Check clearance", self)
        self.clearance_action.setToolTip("Check the swept envelope against the site layers ticked in the Display panel")
        self.clearance_action.triggered.connect(self.check_clearance)
        group.addAction(self.clearance_action)
        group = ribbon_group(visualisation, "Panels")
        group.addAction(panel_action(self.display_dock, "panel", "Display panel"))

        # Export: drawings, the report and the snapshot frame.
        export = ribbon_tab("Export")
        group = ribbon_group(export, "Drawings")
        group.addAction(self.export_action)
        group.addAction(self.save_copy_action)
        group = ribbon_group(export, "Report")
        group.addAction(self.report_action)
        group = ribbon_group(export, "Snapshot")
        self.snapshot_action = QAction(action_icon("snapshot"), "Snapshot frame", self)
        self.snapshot_action.setIconText("Snapshot")
        self.snapshot_action.setCheckable(True)
        self.snapshot_action.setToolTip(
            "Show a frame marking the area to copy. Drag it to move it and drag a handle to resize it."
        )
        self.snapshot_action.toggled.connect(self._snapshot_toggled)
        group.addAction(self.snapshot_action)
        self.copy_snapshot_action = QAction(action_icon("copy-image"), "Copy snapshot", self)
        self.copy_snapshot_action.setIconText("Copy image")
        self.copy_snapshot_action.setToolTip("Copy the framed area to the clipboard as a PNG image")
        self.copy_snapshot_action.triggered.connect(self.copy_snapshot)
        self.copy_snapshot_action.setVisible(False)
        group.addAction(self.copy_snapshot_action)
        self.ribbon.setCurrentWidget(path_tab)

        help_menu = self.menuBar().addMenu("&Help")
        self.update_action = help_menu.addAction("Check for Updates…")
        self.update_action.triggered.connect(lambda: self.check_for_updates(manual=True))
        self.auto_update_action = QAction("Automatically check for updates", self)
        self.auto_update_action.setCheckable(True)
        self.auto_update_action.setChecked(
            QSettings("OpenArch", "OpenArchSweptPaths").value("checkForUpdatesAutomatically", True, type=bool)
        )
        self.auto_update_action.toggled.connect(self._automatic_updates_toggled)
        help_menu.addAction(self.auto_update_action)
        start_action = help_menu.addAction("Getting started")
        start_action.triggered.connect(self._show_start_screen)
        help_menu.addSeparator()
        logs_action = help_menu.addAction("Open log folder")
        logs_action.setToolTip("Session logs, kept in the temp folder to help develop the app")
        logs_action.triggered.connect(lambda: self._open_folder(LOG_DIR))
        autosave_action = help_menu.addAction("Open autosave folder")
        autosave_action.triggered.connect(lambda: self._open_folder(AUTOSAVE_DIR))

    def _open_folder(self, folder: Path) -> None:
        folder.mkdir(parents=True, exist_ok=True)
        QDesktopServices.openUrl(QUrl.fromLocalFile(str(folder)))

    def _mirror_checkbox(self, checkbox: QCheckBox, icon: str, text: str) -> QAction:
        """A ribbon toggle that stays in step with a Display panel checkbox."""
        action = QAction(action_icon(icon), checkbox.text(), self)
        action.setIconText(text)
        action.setCheckable(True)
        action.setChecked(checkbox.isChecked())
        action.toggled.connect(checkbox.setChecked)
        checkbox.toggled.connect(action.setChecked)
        return action

    def open_dxf(self) -> None:
        filename, _ = QFileDialog.getOpenFileName(
            self,
            "Open drawing or project",
            "",
            "Drawings and projects (*.dwg *.dxf *.oasp);;OpenArch projects (*.oasp);;DXF drawings (*.dxf);;DWG drawings (*.dwg);;All files (*)",
        )
        if filename:
            self.load_drawing(filename)

    def _run_loading(self, prepare: Callable, source: Path, target: Path) -> tuple[object, str]:
        """Read a drawing behind a progress dialog: (what ``prepare`` returned or None, error)."""
        dialog = LoadingDialog(self, source)
        worker = _LoadWorker(prepare, source, target)
        worker.signals.progress.connect(dialog.update_stage)
        worker.signals.finished.connect(dialog.finish)
        QThreadPool.globalInstance().start(worker)
        dialog.exec()
        payload, error = dialog.payload, dialog.error
        dialog.deleteLater()
        return payload, error

    def load_drawing(self, filename: str) -> None:
        log.info("Open %s", filename)
        path = Path(filename)
        if not self._confirm_replace():
            return
        new_tempdir = tempfile.TemporaryDirectory(prefix="openarchsp-")
        payload, error = self._run_loading(prepare_background, path, Path(new_tempdir.name))
        if payload is None:
            new_tempdir.cleanup()
            QMessageBox.critical(self, "Could not open file", error)
            return
        document, project, shapes, count, warnings, entities = payload
        self.ribbon.setCurrentWidget(self.ribbon_tabs["Path"])
        scene, drawing_bounds = make_scene(shapes, self.view)
        self.background_entities = entities
        self.background_items = list(scene.items())
        self.underlay_index = None
        self.preview_timer.stop()
        self._preview_generation += 1
        previous_scene = self.view.scene
        self.cancel_vehicle_placement()
        self.steering_panel.show_empty()
        self._focused_waypoint = None
        self.view.setScene(scene)
        self.view.scene = scene
        scene.selectionChanged.connect(self._waypoint_selection_changed)
        scene.selectionChanged.connect(self._update_properties)
        scene.changed.connect(self._queue_scene_recolor)
        previous_scene.deleteLater()
        if self._background_tempdir:
            self._background_tempdir.cleanup()
        self._background_tempdir = new_tempdir
        self._background_file = Path(new_tempdir.name) / "background.dxf"
        self.document = document
        self.drawing_path = path
        self._populate_clearance_layers()
        self.project_path = path if project else None
        margin = max(drawing_bounds.width(), drawing_bounds.height(), 1000.0) * 20
        self.view.scene.setSceneRect(
            drawing_bounds.adjusted(-margin, -margin, margin, margin)
        )
        # All overlay references below belong to the previous scene.
        self.route_items.clear()
        self.route_line_item = None
        self.other_path_items.clear()
        self.hover_items.clear()
        self.trace_items.clear()
        self.position_items.clear()
        self.station_preview_items.clear()
        self._stop_vehicle_station_mode()
        self.envelope_items.clear()
        self.placement_items.clear()
        self.start_pose_items.clear()
        self.waypoint_pose_items.clear()
        self.protractor_item = None
        self.snapshot_item = None
        self.snapshot_frame = project.snapshot_frame if project else None
        self.parking_items.clear()
        self.parking_grip_items.clear()
        self.underlay_items.clear()
        self.sketch_items.clear()
        self.sketch_preview_items.clear()
        self.sketch_grip_items = []
        self._snap_marker = None
        self._pick_hover_item = None
        self._close_site_mode()
        self.cancel_pick_tool()
        self.cancel_sketch_tool()
        self.sketch_elements = list(project.sketch) if project else []
        self._section_shown = ""
        self._set_section(project.section if project else None)
        self.add_section_action.setEnabled(True)
        self.site = dict(project.site) if project and project.site else None
        self._report_options, self._report_defaults, self._report_findings = None, ("", ""), []
        self.boundary_handles = set(project.boundary_handles) if project else set()
        self.hidden_handles = set(project.hidden_handles) if project else set()
        self.parking_lots = list(project.parking_lots) if project else []
        self.envelope_templates = list(project.envelope_templates) if project else []
        self.cancel_parking_lot()
        self.snapshot_action.blockSignals(True)
        self.snapshot_action.setChecked(self.snapshot_frame is not None)
        self.snapshot_action.blockSignals(False)
        self.envelope_geometry = None
        self.simulation_result = None
        self._path_switching = True
        selected = self.vehicle_combo.currentData()
        self.vehicle_definitions = self._load_vehicle_definitions()
        self.vehicle_geometries = self._load_vehicle_geometries()
        if project:
            self.vehicle_definitions.update(project.vehicles)
            for vehicle_id in project.vehicles:
                self.vehicle_geometries.pop(vehicle_id, None)
            self.vehicle_geometries.update(project.geometries)
        self.vehicle_combo.blockSignals(True)
        self.vehicle_combo.clear()
        for vehicle in self.vehicle_definitions.values():
            self.vehicle_combo.addItem(vehicle.name, vehicle.id)
        self.vehicle_combo.blockSignals(False)
        if selected not in self.vehicle_definitions:
            selected = self.vehicle_combo.itemData(0)
        self.swept_paths = project.paths if project else [
            SweptPathDocument(uuid.uuid4().hex, "Swept path 1", selected, "#f28583", [])
        ]
        chosen = project.active_id if project else self.swept_paths[0].id
        self.active_path_id = chosen
        self._refresh_path_picker()
        self._hover_point = None
        self.view.drawing_mode = False
        self.draw_action.setChecked(False)
        self.finish_action.setEnabled(False)
        unit_code = int(document.header.get("$INSUNITS", 0) or 0)
        self.units_spin.setValue(project.units if project else self._units_per_metre(unit_code))
        if project:
            for key, checkbox in self._display_controls().items():
                checkbox.blockSignals(True)
                checkbox.setChecked(project.display.get(key, True))
                checkbox.blockSignals(False)
            saved_layers = set(project.clearance_layers)
            for i in range(self.clearance_layer_list.count()):
                item = self.clearance_layer_list.item(i)
                item.setCheckState(
                    Qt.CheckState.Checked if item.text() in saved_layers else Qt.CheckState.Unchecked
                )
        self.active_path_id = ""
        self._path_selection_changed(self.path_combo.currentIndex())
        self._render_snapshot_frame()
        self.draw_action.setEnabled(True)
        self.place_vehicle_action.setEnabled(True)
        self.parking_lot_action.setEnabled(True)
        self.design_envelope_action.setEnabled(True)
        for mode in ("boundary", "draw", "hide"):
            self.site_mode_actions[mode].setEnabled(True)
        self.pick_path_action.setEnabled(True)
        for action in self.sketch_actions.values():
            action.setEnabled(True)
        self._render_sketch()
        self._update_properties()
        if self.hidden_handles:
            self._rebuild_background()
        self._render_underlay_marks()
        self._render_parking()
        self.setWindowTitle(f"{path.name} | OpenArch Swept Paths")
        path_count = len(self.swept_paths)
        path_label = "path" if path_count == 1 else "paths"
        self.status.showMessage(f"{path.name} · {count:,} drawing entities · {path_count} {path_label}")
        self._show_editor()
        self.view.zoom_to_extents()
        self._remember_recent(path)
        self._saved_state = self._edit_state()
        self.undo_stack.clear()
        self._history_current = self._capture_history()
        if warnings:
            QMessageBox.warning(self, "Paths requiring review", "\n".join(warnings))

    # Recent files -------------------------------------------------------------

    def _recent_files(self) -> list[dict]:
        raw = QSettings("OpenArch", "OpenArchSweptPaths").value("recentFiles", "[]")
        try:
            entries = json.loads(raw)
            return [e for e in entries if isinstance(e, dict) and isinstance(e.get("path"), str)][:RECENT_LIMIT]
        except (TypeError, ValueError):
            return []

    def _store_recent_files(self, entries: list[dict]) -> None:
        QSettings("OpenArch", "OpenArchSweptPaths").setValue("recentFiles", json.dumps(entries[:RECENT_LIMIT]))
        self.start_screen.set_recent(entries[:RECENT_LIMIT])

    def _remember_recent(self, path: Path) -> None:
        full = str(Path(path).absolute())
        opened = datetime.datetime.now().isoformat(timespec="seconds")
        self._store_recent_files([{"path": full, "opened": opened},
                                  *(e for e in self._recent_files() if e["path"].casefold() != full.casefold())])

    def _clear_recent_files(self) -> None:
        self._store_recent_files([])

    def open_recent(self, filename: str) -> None:
        if not Path(filename).is_file():
            QMessageBox.information(self, "File not found",
                                    f"{filename}\n\nThis file has been moved, renamed or deleted, or its drive is "
                                    "not connected. It has been taken off the list.")
            self._store_recent_files([e for e in self._recent_files() if e["path"] != filename])
            return
        self.load_drawing(filename)

    def _capture_history(self):
        return EditorState(
            tuple(PathState(
                p.id, p.name, p.vehicle_id, p.color, tuple(p.points),
                tuple(p.reverse_segments),
                tuple(p.vehicle_stations),
                self._settings() if p.id == self.active_path_id else p.settings,
                p.start_heading_deg, p.start_steer_deg, p.end_steer_deg,
                tuple(sorted(p.full_stops.items())), tuple(sorted(p.pass_steer.items())),
            ) for p in self.swept_paths),
            self.active_path_id, self.units_spin.value(),
            dict(self.vehicle_definitions), dict(self.vehicle_geometries),
            tuple(c.isChecked() for c in self._display_controls().values()),
            self.snapshot_frame,
            tuple(lot.frozen() for lot in self.parking_lots),
            tuple(t.frozen() for t in self.envelope_templates),
            tuple(sorted(self.site.items())) if self.site else None,
            frozenset(self.boundary_handles),
            frozenset(self.hidden_handles),
            tuple(self.sketch_elements),
            self.section,
        )

    def _record_edit(self, label):
        if self.document is None or self._history_restoring:
            return
        after = self._capture_history()
        before = self._history_current
        self._history_current = after
        if before is not None and before != after:
            self.undo_stack.push(EditCommand(self, label, before, after))
            log.info("Edit: %s", label)
            # Autosave shortly after each completed action.
            if hasattr(self, "_autosave_soon"):
                self._autosave_soon.start()

    def _restore_history(self, state):
        drawing = self.view.drawing_mode and state.active_id == self.active_path_id
        previous_paths = {p.id: p for p in self.swept_paths}
        previous_geometry = self.vehicle_geometries
        previous_units = self.units_spin.value()
        self.active_path.settings = self._settings()
        self._history_restoring = True
        self.preview_timer.stop()
        self._preview_generation += 1
        self._path_switching = True
        self.vehicle_definitions = dict(state.vehicles)
        self.vehicle_geometries = dict(state.geometries)
        self.vehicle_combo.blockSignals(True)
        self.vehicle_combo.clear()
        for vehicle in self.vehicle_definitions.values():
            self.vehicle_combo.addItem(vehicle.name, vehicle.id)
        self.vehicle_combo.blockSignals(False)
        self.units_spin.setValue(state.units)
        for checkbox, visible in zip(self._display_controls().values(), state.display):
            checkbox.blockSignals(True)
            checkbox.setChecked(visible)
            checkbox.blockSignals(False)
        self.cancel_vehicle_placement()
        self.swept_paths = [
            SweptPathDocument(p.id, p.name, p.vehicle_id, p.color, list(p.points),
                              reverse_segments=list(p.reverse_segments),
                              simulation_scale=state.units, vehicle_stations=list(p.stations),
                              settings=p.settings, start_heading_deg=p.start_heading_deg,
                              start_steer_deg=p.start_steer_deg,
                              end_steer_deg=p.end_steer_deg,
                              full_stops=dict(p.full_stops), pass_steer=dict(p.pass_steer)) for p in state.paths
        ]
        for index, restored in enumerate(self.swept_paths):
            previous = previous_paths.get(restored.id)
            if (previous is not None and previous_units == state.units
                    and previous.points == restored.points
                    and previous.reverse_segments == restored.reverse_segments
                    and previous.settings == restored.settings
                    and previous.vehicle_id == restored.vehicle_id
                    and PathPose.of(previous) == PathPose.of(restored)
                    and previous_geometry.get(previous.vehicle_id) == state.geometries.get(restored.vehicle_id)):
                self.swept_paths[index] = replace(
                    restored, simulation_result=previous.simulation_result,
                    envelope_geometry=previous.envelope_geometry,
                    detailed=previous.detailed
                )
        self.active_path_id = state.active_id
        self._refresh_path_picker()
        self.active_path_id = ""
        self._path_selection_changed(self.path_combo.currentIndex())
        # Background items are never recreated by an edit.
        for item in self.view.scene.items():
            group = item.data(0)
            checkbox = {"outside": self.outside_visible, "vehicle": self.vehicle_visible,
                        "wheel": self.wheels_visible}.get(group)
            if checkbox is not None:
                item.setVisible(checkbox.isChecked())
        self.snapshot_frame = state.snapshot_frame
        self._render_snapshot_frame()
        self.parking_lots = [ParkingLot.thaw(lot) for lot in state.parking]
        self.envelope_templates = [EnvelopeTemplate.thaw(t) for t in state.templates]
        self.site = dict(state.site) if state.site else None
        hidden_changed = set(state.hidden) != self.hidden_handles
        self.boundary_handles = set(state.boundaries)
        self.hidden_handles = set(state.hidden)
        if hidden_changed:
            self._rebuild_background()
        self._render_underlay_marks()
        self.sketch_elements = list(state.sketch)
        self._render_sketch()
        self.section = state.section
        self._properties_shown = None
        self._update_properties()
        self._render_parking()
        if drawing:
            self.draw_action.setChecked(True)
            self.set_drawing_mode(True)
        self._history_current = self._capture_history()
        self._history_restoring = False
        self._set_section(state.section)

    def ribbon_actions(self, tab: str) -> list[QAction]:
        """Every action of a ribbon tab, group by group, left to right."""
        return [action for _title, tools in self.ribbon_groups[tab] for action in tools.actions()]

    # Dark and light mode ----------------------------------------------------

    def apply_theme(self, name: str, *, remember: bool = True) -> None:
        theme.set_current(name)
        if remember:
            QSettings("OpenArch", "OpenArchSweptPaths").setValue("theme", theme.current())
        for key, action in getattr(self, "theme_actions", {}).items():
            action.setChecked(key == theme.current())
        theme.restyle_widgets(QApplication.allWidgets())
        self.view.setBackgroundBrush(theme.tone("#1b1d20"))
        theme.recolor_scene(self.view.scene, everything=True)
        self.section_page.retheme()
        for widget in QApplication.allWidgets():
            widget.update()
        self.view.viewport().update()

    def _queue_scene_recolor(self, *_args) -> None:
        # Dark items are drawn as designed; only light mode needs a pass.
        if theme.is_light() and not self._scene_recolor_timer.isActive():
            self._scene_recolor_timer.start()

    def _recolor_scene(self) -> None:
        theme.recolor_scene(self.view.scene)

    # Settings and underlay ----------------------------------------------------------

    def edit_location(self) -> None:
        dialog = LocationDialog(self, self.site)
        if dialog.exec() != QDialog.DialogCode.Accepted:
            return
        self.site = dialog.site()
        self._record_edit("Set site location")
        self.status.showMessage(f"Site: {format_site_address(self.site)}", 6000)

    def _ensure_underlay_index(self) -> UnderlayIndex:
        if self.underlay_index is None:
            self.underlay_index = UnderlayIndex(self.background_entities)
        return self.underlay_index

    # Site modes: Boundary, Draw, Hide Elements and Reveal Hidden -----------------

    def _site_mode_toggled(self, mode: str, on: bool) -> None:
        if on:
            self.begin_site_mode(mode)
        elif self.site_mode == mode:
            self.finish_site_mode()

    def begin_site_mode(self, mode: str, *, tool: str | None = None) -> None:
        """Open a Site tool. It stays open until it is finished or discarded."""
        if self.document is None:
            self._close_site_mode()
            return
        if self.site_mode == mode:
            if tool:
                self.begin_sketch_tool(tool)
            return
        self.finish_site_mode()
        if mode == "reveal" and not self.hidden_handles:
            self._close_site_mode()
            self.status.showMessage("No underlay lines are hidden", 4000)
            return
        log.debug("Site mode: %s", mode)
        self._cancel_other_tools()
        self.view.scene.clearSelection()
        self.site_mode = mode
        self._site_mode_base = (list(self.sketch_elements), set(self.boundary_handles))
        self._update_site_mode_ribbon()
        self.ribbon.setCurrentWidget(self.ribbon_tabs["Site"])
        if mode in ("boundary", "draw"):
            self.begin_sketch_tool(tool or ("pick" if mode == "boundary" else "line"))
        else:
            self._begin_picking(mode)
        self._render_underlay_marks()

    def finish_site_mode(self, *_args) -> None:
        """The tick: keep what was drawn, selected, hidden or revealed."""
        mode = self.site_mode
        if not mode:
            return
        if self._sketch_tool == "spline" and len(self._sketch_clicks) >= 2:
            self._sketch_finished()
        selection = set(self._pick_selection)
        self._close_site_mode()
        if mode in ("hide", "reveal"):
            count = len(selection)
            lines = f"{count} line{'s' if count != 1 else ''}"
            if selection:
                self.hidden_handles = (self.hidden_handles | selection if mode == "hide"
                                       else self.hidden_handles - selection)
                self._rebuild_background()
                self._render_underlay_marks()
                self._record_edit("Hide elements" if mode == "hide" else "Reveal hidden")
            self.status.showMessage(f"{lines} {'hidden' if mode == 'hide' else 'brought back'}", 5000)
            return
        if mode == "boundary":
            count = self._boundary_count()
            self.status.showMessage(f"{count} boundary line{'s' if count != 1 else ''}", 5000)
        else:
            self.status.showMessage("Lines kept", 3000)

    def discard_site_mode(self, *_args) -> None:
        """The cross: put everything back as it was when the tool was opened."""
        mode, base = self.site_mode, self._site_mode_base
        if not mode:
            return
        self._close_site_mode()
        if base is not None and mode in ("boundary", "draw"):
            self.sketch_elements, self.boundary_handles = list(base[0]), set(base[1])
            self._render_sketch()
            self._render_underlay_marks()
            self._update_properties()
            self._record_edit(f"Discard {SITE_MODES[mode]} changes")
        self.status.showMessage(f"{SITE_MODES[mode]}: changes discarded", 4000)

    def _close_site_mode(self) -> None:
        self.site_mode = ""
        self._site_mode_base = None
        self.cancel_pick_tool()
        self.cancel_sketch_tool()
        self._update_site_mode_ribbon()

    def _cancel_other_tools(self) -> None:
        self.cancel_pick_tool()
        self.cancel_sketch_tool()
        self.cancel_parking_lot()
        self.cancel_vehicle_placement()
        self._stop_vehicle_station_mode()
        self.view.insert_waypoint_mode = False
        if self.view.drawing_mode:
            self.draw_action.setChecked(False)
            self.set_drawing_mode(False)

    def _update_site_mode_ribbon(self) -> None:
        """Show the tick and cross, and the Draw tools, only while they apply."""
        mode = self.site_mode
        for key, action in self.site_mode_actions.items():
            action.blockSignals(True)
            action.setChecked(key == mode)
            action.blockSignals(False)
        shown = {"Mode": bool(mode), "Draw": mode in ("boundary", "draw"),
                 "Parking lot": not mode, "AS 2890.1": not mode}
        for title, visible in shown.items():
            for widget in self.ribbon_group_widgets["Site", title]:
                widget.setVisible(visible)
        if mode:
            name = SITE_MODES[mode]
            self.finish_mode_action.setToolTip(f"Finish {name} and keep the changes")
            self.discard_mode_action.setToolTip(f"Leave {name} and discard the changes")
        self.pick_label.setVisible(bool(mode))
        self._update_pick_bar()

    def _boundary_count(self) -> int:
        return len(self.boundary_handles) + sum(e.boundary for e in self.sketch_elements)

    # Picking lines ------------------------------------------------------------

    def _pick_tool_toggled(self, tool: str, on: bool) -> None:
        if on:
            self.begin_pick_tool(tool)
        elif self._pick_tool == tool:
            self.cancel_pick_tool()

    def begin_pick_tool(self, tool: str) -> None:
        """Pick a line for a path to follow."""
        if self.document is None:
            self.cancel_pick_tool()
            return
        self.finish_site_mode()
        self._cancel_other_tools()
        self._begin_picking(tool)
        self.pick_path_action.blockSignals(True)
        self.pick_path_action.setChecked(True)
        self.pick_path_action.blockSignals(False)
        self.status.showMessage("Draw path: click a drawn or underlay line to follow it · Esc cancels")

    def _begin_picking(self, tool: str) -> None:
        """Clicks and drags now pick lines, for: path, boundary, copy, hide or reveal."""
        log.debug("Pick tool: %s", tool)
        self._ensure_underlay_index()
        self._pick_tool = tool
        self._pick_selection = set()
        self.view.pick_mode = True
        self.view.setCursor(Qt.CursorShape.CrossCursor)
        self.view.setFocus()
        self._update_pick_bar()

    def cancel_pick_tool(self) -> None:
        self._pick_tool = ""
        self._pick_selection = set()
        self._clear_pick_hover()
        self.view.pick_mode = False
        self.view.setCursor(Qt.CursorShape.ArrowCursor)
        self.pick_path_action.blockSignals(True)
        self.pick_path_action.setChecked(False)
        self.pick_path_action.blockSignals(False)
        self._render_underlay_marks()

    def _pick_escape(self) -> None:
        if self._pick_tool in ("boundary", "copy"):
            # Stop selecting; the mode stays open for its tick or cross.
            self.cancel_sketch_tool()
        elif self.site_mode:
            self.discard_site_mode()
        else:
            self.cancel_pick_tool()

    def accept_pick_tool(self) -> None:
        """Enter or a right-click while picking."""
        if self.site_mode:
            self.finish_site_mode()
        else:
            self.cancel_pick_tool()

    def _update_pick_bar(self) -> None:
        count = len(self._pick_selection)
        text = {
            "boundary": f"Boundary · {self._boundary_count()} marked · select or draw lines, then Finish or Discard",
            "draw": "Draw · draw or copy lines, then Finish or Discard",
            "hide": f"Hide Elements · {count} to hide · click lines or drag a window, then Finish or Discard",
            "reveal": f"Reveal Hidden · {count} to bring back · click lines or drag a window, then Finish or Discard",
        }.get(self.site_mode, "")
        self.pick_label.setText(text)

    def _pick_target(self, x: float, y: float) -> tuple[str, str] | None:
        """("sketch", id) or ("underlay", handle) of the line at a scene point the tool can pick."""
        tool = self._pick_tool
        if tool in ("path", "boundary"):
            element = self._sketch_element_at((x, -y))
            if element is not None:
                return "sketch", element.id
        scale = max(abs(self.view.transform().m11()), 1e-12)
        limits = {"only": self.hidden_handles} if tool == "reveal" else {"exclude": self.hidden_handles}
        handle = self._ensure_underlay_index().pick(QPointF(x, y), 6.0 / scale, **limits)
        return None if handle is None else ("underlay", handle)

    def _pick_hovered(self, x: float, y: float) -> None:
        target = self._pick_target(x, y) if self._pick_tool else None
        if target == self._pick_hover:
            return
        self._clear_pick_hover()
        if target is None:
            return
        self._pick_hover = target
        if self.site_mode == "reveal":
            self._render_underlay_marks()
            return
        kind, key = target
        if kind == "sketch":
            element = self._sketch_by_id(key)
            shape = self._polyline_path(element.points, element.closed)
        else:
            shape = self._ensure_underlay_index().paths[key]
        pen = QPen(QColor(HOVER_COLOR), BOUNDARY_PX + 1.0)
        pen.setCosmetic(True)
        item = self.view.scene.addPath(shape, pen)
        item.setZValue(150)
        self._pick_hover_item = item

    def _clear_pick_hover(self) -> None:
        had, item = self._pick_hover, self._pick_hover_item
        self._pick_hover = self._pick_hover_item = None
        if item is not None:
            try:
                if item.scene() is self.view.scene:
                    self.view.scene.removeItem(item)
            except RuntimeError:
                pass
        if had is not None and self.site_mode == "reveal":
            self._render_underlay_marks()

    def _pick_toggle(self, handles: set[str], add_only: bool = False) -> None:
        """Select or unselect underlay lines for the running tool."""
        tool = self._pick_tool
        if tool == "reveal":
            handles = handles & self.hidden_handles
        else:
            handles = handles - self.hidden_handles
        if not handles or tool in ("", "path"):
            return
        if tool == "copy":
            self._copy_underlay_lines(handles)
            return
        chosen = self.boundary_handles if tool == "boundary" else self._pick_selection
        if add_only or not handles <= chosen:
            chosen |= handles
        else:
            chosen -= handles
        self._render_underlay_marks()
        if tool == "boundary":
            self._record_edit("Select boundary")
        self._update_pick_bar()

    def _picked_at(self, x: float, y: float) -> None:
        if self._pick_tool == "path":
            if self.follow_line_with_path(x, -y):
                self.cancel_pick_tool()
            return
        target = self._pick_target(x, y)
        if target is None:
            return
        kind, key = target
        if kind == "sketch":
            self._set_sketch_boundary(key, not self._sketch_by_id(key).boundary)
        else:
            self._pick_toggle({key})

    def _picked_in(self, rect: QRectF) -> None:
        if self._pick_tool == "path":
            return
        self._pick_toggle(self._ensure_underlay_index().inside(rect), add_only=True)

    def _copy_underlay_lines(self, handles: set[str]) -> None:
        paths = self._ensure_underlay_index().paths
        elements = []
        for handle in sorted(handles):
            for polygon in paths[handle].toSubpathPolygons():
                points = [(p.x(), -p.y()) for p in polygon]
                if len(points) >= 2:
                    closed = len(points) > 2 and math.dist(points[0], points[-1]) < 1e-9
                    elements.append(SketchElement.new("pick", points[:-1] if closed else points, closed))
        if elements:
            self._add_sketch(elements, "Pick lines")
            self.status.showMessage(f"Copied {len(elements)} line{'s' if len(elements) != 1 else ''}", 4000)

    def _set_sketch_boundary(self, element_id: str, boundary: bool) -> None:
        """Make a drawn line a site boundary, or an ordinary line again."""
        self.sketch_elements = [replace(e, boundary=boundary) if e.id == element_id else e
                                for e in self.sketch_elements]
        self._render_sketch()
        if not self._pick_tool:
            for item in self.sketch_items:
                if item.data(1) == f"sketch:{element_id}":
                    item.setSelected(True)
        self._record_edit("Mark boundary" if boundary else "Unmark boundary")
        self._update_pick_bar()
        self._update_properties()

    def _rebuild_background(self) -> None:
        for item in self.background_items:
            try:
                if item.scene() is self.view.scene:
                    self.view.scene.removeItem(item)
            except RuntimeError:
                pass
        self.background_items = []
        pen = background_pen()
        for shape in batch_paths(self.background_entities, frozenset(self.hidden_handles)):
            item = self.view.scene.addPath(shape, pen)
            item.setZValue(-10)
            self.background_items.append(item)
        if theme.is_light():
            theme.recolor_scene(self.view.scene)

    def _render_underlay_marks(self) -> None:
        for item in self.underlay_items:
            try:
                if item.scene() is self.view.scene:
                    self.view.scene.removeItem(item)
            except RuntimeError:
                pass
        self.underlay_items = []
        if self.document is None or not self.background_entities:
            return
        paths = dict(self.background_entities)

        def mark(handles, color, width, z):
            outline = QPainterPath()
            for handle in handles:
                shape = paths.get(handle)
                if shape is not None:
                    outline.addPath(shape)
            if outline.isEmpty():
                return
            pen = QPen(QColor(color), width)
            pen.setCosmetic(True)
            item = self.view.scene.addPath(outline, pen)
            item.setZValue(z)
            self.underlay_items.append(item)

        # Each boundary line is its own item, so it can be selected and deleted.
        for handle in sorted(self.boundary_handles):
            shape = paths.get(handle)
            if shape is None:
                continue
            pen = QPen(QColor(BOUNDARY_COLOR), BOUNDARY_PX)
            pen.setCosmetic(True)
            item = HitPathItem(shape, f"boundary:{handle}")
            item.setPen(pen)
            item.setZValue(5.0)
            item.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsSelectable, not self._pick_tool)
            item.setToolTip("Site boundary · right-click for options")
            self.view.scene.addItem(item)
            self.underlay_items.append(item)
        if self.site_mode == "hide":
            mark(self._pick_selection, HIDE_COLOR, BOUNDARY_PX, 6.0)
        self._render_revealed(paths)
        self.reveal_hidden_action.setEnabled(bool(self.hidden_handles) or self.site_mode == "reveal")

    def _render_revealed(self, paths: dict) -> None:
        """Reveal Hidden: a pale drawing with the hidden lines standing out."""
        if self.site_mode != "reveal":
            if self.view.pale_lines is not None:
                self.view.show_pale(None)
            return

        def line(handles, color, width):
            outline = QPainterPath()
            for handle in handles:
                if handle in paths:
                    outline.addPath(paths[handle])
            pen = QPen(QColor(color), width)
            pen.setCosmetic(True)
            return outline, pen

        lines = [
            # Lines already clicked look like the rest of the drawing again.
            line(self._pick_selection, "#3c464c", UNDERLAY_PX),
            line(self.hidden_handles - self._pick_selection, HIDDEN_COLOR, HIDDEN_PX),
        ]
        if self._pick_hover is not None:
            lines.append(line({self._pick_hover[1]}, "#ff9f1c" if theme.is_light() else HOVER_COLOR, HIDDEN_PX + 2.0))
        self.view.show_pale(lines)

    # Vehicle library and steering pin ----------------------------------------

    def show_vehicle_library(self) -> None:
        dialog = VehicleLibraryDialog(self, self.vehicle_definitions, self.vehicle_geometries,
                                      self.vehicle_combo.currentData())
        if dialog.exec() == QDialog.DialogCode.Accepted and dialog.chosen_id:
            index = self.vehicle_combo.findData(dialog.chosen_id)
            if index >= 0:
                self.vehicle_combo.setCurrentIndex(index)
                self._sync_ribbon_vehicle()
                self.status.showMessage(f"Design vehicle: {self.vehicle_definitions[dialog.chosen_id].name}", 4000)

    def _save_template_to_library(self, name: str, geometry: CombinationGeometry) -> str:
        """Add a vehicle built on ``geometry`` to the library; returns its id."""
        source = self._selected_vehicle()
        vehicle_id = f"custom-{uuid.uuid4().hex[:12]}"
        vehicle = VehicleDefinition(
            vehicle_id, name, source.length_m, source.width_m, source.model,
            USER_LIBRARY_SOURCE, "", f"Saved from the {source.name} template.",
        )
        self.vehicle_definitions[vehicle_id] = vehicle
        self.vehicle_geometries[vehicle_id] = replace(geometry, name=name) if hasattr(geometry, "name") else geometry
        self.vehicle_combo.addItem(vehicle.name, vehicle.id)
        self._persist_custom_vehicles()
        self.status.showMessage(f"Saved {name} to the vehicle library", 5000)
        return vehicle_id

    def _persist_custom_vehicles(self) -> None:
        settings = QSettings("OpenArch", "OpenArchSweptPaths")
        custom = [item.to_dict() for item in self.vehicle_definitions.values()
                  if item.source in ("User-defined custom rigid vehicle", USER_LIBRARY_SOURCE)]
        settings.setValue("customVehicles", json.dumps(custom))
        settings.setValue("vehicleGeometries", json.dumps(
            {key: value.to_dict() for key, value in self.vehicle_geometries.items()}
        ))

    def _fit_pinned_steering(self) -> None:
        """A pinned Steering controls panel is exactly as tall as its contents."""
        if not getattr(self, "pin_steering_action", None) or not self.pin_steering_action.isChecked():
            return
        dock = self.steering_dock
        content = dock.widget()
        content.adjustSize()
        title = dock.titleBarWidget().sizeHint().height() if dock.titleBarWidget() else \
            dock.style().pixelMetric(dock.style().PixelMetric.PM_TitleBarHeight) + 6
        height = content.sizeHint().height() + title
        dock.setMinimumHeight(height)
        dock.setMaximumHeight(height)

    def _pin_steering_toggled(self, pinned: bool) -> None:
        dock = self.steering_dock
        QSettings("OpenArch", "OpenArchSweptPaths").setValue("pin_steering", pinned)
        if pinned:
            # Steering controls on top, the Parameters and Display tabs below.
            current = self.display_dock if not self.display_dock.visibleRegion().isEmpty() else self.vehicle_dock
            dock.setFloating(False)
            self.addDockWidget(Qt.DockWidgetArea.RightDockWidgetArea, dock)
            self.splitDockWidget(dock, self.vehicle_dock, Qt.Orientation.Vertical)
            self.tabifyDockWidget(self.vehicle_dock, self.display_dock)
            current.raise_()
            dock.setFeatures(QDockWidget.DockWidgetFeature.NoDockWidgetFeatures)
            dock.show()
            self._fit_pinned_steering()
        else:
            dock.setMinimumHeight(0)
            dock.setMaximumHeight(16777215)
            dock.setFeatures(
                QDockWidget.DockWidgetFeature.DockWidgetMovable
                | QDockWidget.DockWidgetFeature.DockWidgetFloatable
                | QDockWidget.DockWidgetFeature.DockWidgetClosable
            )
            dock.setFloating(True)
            self._steering_dock_placed = False
            if self.pages.currentWidget() is self.view:
                self._show_steering_dock()

    # Drawn lines (Site › Boundary and Draw) --------------------------------

    def _sketch_tolerance(self) -> float:
        return 8.0 / max(abs(self.view.transform().m11()), 1e-12)

    def _sketch_snap(self, point, *, exclude: str | None = None):
        """Snap to the nearest point of a sketch or underlay line, if within reach."""
        self._snap_hit = None
        if not self.snap_action.isChecked():
            return point
        tol = self._sketch_tolerance()
        best, best_d = point, tol
        for target in sketching.snap_targets(e for e in self.sketch_elements if e.id != exclude):
            d = math.dist(target, point)
            if d < best_d:
                best, best_d = target, d
        if self.background_entities:
            hit = self._ensure_underlay_index().nearest_vertex(
                QPointF(point[0], -point[1]), best_d, exclude=self.hidden_handles)
            if hit is not None:
                best = (hit.x(), -hit.y())
        if best is not point:
            self._snap_hit = best
        return best

    def _ortho(self, point, anchor):
        """Square ``point`` up to ``anchor`` when Ortho is on (Shift swaps it)."""
        if anchor is None:
            return point
        shift = bool(QApplication.keyboardModifiers() & Qt.KeyboardModifier.ShiftModifier)
        if self.ortho_action.isChecked() == shift:
            return point
        dx, dy = point[0] - anchor[0], point[1] - anchor[1]
        return (point[0], anchor[1]) if abs(dx) >= abs(dy) else (anchor[0], point[1])

    def _place_point(self, point, anchor=None, *, exclude=None):
        """A clicked or dragged point after Ortho and snapping."""
        squared = self._ortho(point, anchor)
        snapped = self._sketch_snap(squared, exclude=exclude)
        if snapped is not squared and anchor is not None and squared is not point:
            # Keep the square direction: only snap along it.
            if abs(squared[1] - anchor[1]) < 1e-12:
                snapped = (snapped[0], anchor[1])
            elif abs(squared[0] - anchor[0]) < 1e-12:
                snapped = (anchor[0], snapped[1])
        return snapped

    def _sketch_tool_toggled(self, tool: str, on: bool) -> None:
        if on:
            self.begin_sketch_tool(tool)
        elif self._sketch_tool == tool:
            self.cancel_sketch_tool()

    def begin_sketch_tool(self, tool: str) -> None:
        log.debug("Tool: %s", tool)
        if self.document is None:
            self.cancel_sketch_tool()
            return
        if self.site_mode not in ("boundary", "draw"):
            self.begin_site_mode("draw", tool=tool)
            return
        self.cancel_sketch_tool()
        self.view.scene.clearSelection()
        self._sketch_tool = tool
        self._sketch_clicks = []
        self._sketch_tangent = None
        self._fillet_lines = []
        self._sketch_cursor = None
        if tool == "pick":
            # In Boundary the picked lines become boundaries; in Draw they are copied.
            self._begin_picking("boundary" if self.site_mode == "boundary" else "copy")
            self._render_underlay_marks()
        else:
            self.view.sketch_mode = True
            self.view.setCursor(Qt.CursorShape.CrossCursor)
            self.view.setFocus()
        action = self.sketch_actions[tool]
        if not action.isChecked():
            action.blockSignals(True)
            action.setChecked(True)
            action.blockSignals(False)
        self._sketch_prompt()

    def cancel_sketch_tool(self) -> None:
        tool = self._sketch_tool
        self._sketch_tool = ""
        self._sketch_clicks = []
        self._fillet_lines = []
        self._sketch_tangent = None
        self.view.sketch_mode = False
        self.view.setCursor(Qt.CursorShape.ArrowCursor)
        if tool == "pick":
            self.cancel_pick_tool()
        if tool and tool in getattr(self, "sketch_actions", {}):
            action = self.sketch_actions[tool]
            action.blockSignals(True)
            action.setChecked(False)
            action.blockSignals(False)
        if hasattr(self, "sketch_preview_items"):
            self._render_sketch_preview()

    def _sketch_prompt(self) -> None:
        tool = self._sketch_tool
        if not tool:
            return
        prompts = SKETCH_PROMPTS[tool]
        stage = len(self._fillet_lines) if tool == "fillet" else len(self._sketch_clicks)
        text = prompts[min(stage, len(prompts) - 1)]
        self.status.showMessage(f"{SKETCH_TOOLS[tool]}: {text} · Esc cancels")

    def _add_sketch(self, elements, label: str, *, stamp: bool = True) -> None:
        if stamp and self.site_mode == "boundary":
            elements = [replace(e, boundary=True) for e in elements]
        self.sketch_elements.extend(elements)
        self._render_sketch()
        self._record_edit(label)
        self._update_pick_bar()

    def _sketch_clicked(self, x: float, y: float) -> None:
        tool = self._sketch_tool
        if not tool:
            return
        point = (x, y)
        if tool == "fillet":
            if len(self._fillet_lines) < 2:
                element = self._sketch_element_at(point, lines_only=True)
                if element is None:
                    self.status.showMessage("Click a straight drawn line", 4000)
                    return
                if element.id not in self._fillet_lines:
                    self._fillet_lines.append(element.id)
                self._sketch_prompt()
                self._render_sketch_preview()
                return
            a, b = (self._sketch_by_id(i) for i in self._fillet_lines)
            result = sketching.fillet(a, b, point) if a and b else None
            if result is None:
                self.status.showMessage("Those lines cannot be filleted (parallel or too short)", 5000)
                self._fillet_lines = []
                return
            trimmed_a, trimmed_b, arc = result
            self.sketch_elements = [e for e in self.sketch_elements if e.id not in self._fillet_lines]
            self._fillet_lines = []
            middle = arc[len(arc) // 2]
            # The trimmed lines stay what they were; the arc joins them.
            joins = self.site_mode == "boundary" or (a.boundary and b.boundary)
            self._add_sketch([replace(SketchElement.build("line", trimmed_a), boundary=a.boundary),
                              replace(SketchElement.build("line", trimmed_b), boundary=b.boundary),
                              replace(SketchElement.build("fillet", [arc[0], arc[-1], middle]), boundary=joins)],
                             "Fillet arc", stamp=False)
            self._sketch_prompt()
            return
        anchor = self._sketch_clicks[-1] if self._sketch_clicks else None
        point = self._place_point(point, anchor)
        if tool == "arc_tangent" and not self._sketch_clicks:
            tol = self._sketch_tolerance()
            for element in reversed(self.sketch_elements):
                found = sketching.end_tangent(element, point, tol)
                if found:
                    self._sketch_clicks = [found[0]]
                    self._sketch_tangent = found[1]
                    self._sketch_prompt()
                    return
            self.status.showMessage("Start a tangent arc on the end of a drawn line or arc", 5000)
            return
        self._sketch_clicks.append(point)
        needed = SKETCH_CLICKS.get(tool)
        if needed is not None and len(self._sketch_clicks) >= needed:
            params = tuple(self._sketch_tangent) if tool == "arc_tangent" and self._sketch_tangent else ()
            element = SketchElement.build(tool, self._sketch_clicks, params)
            if element is not None and len(element.points) >= 2:
                points = element.points
                self._add_sketch([element], SKETCH_TOOLS[tool])
                if tool in ("line", "arc_tangent"):
                    # Lines and tangent arcs chain on from the last end.
                    end = points[-1]
                    self._sketch_tangent = (end[0] - points[-2][0], end[1] - points[-2][1])
                    self._sketch_clicks = [end]
                else:
                    self._sketch_clicks = []
        self._sketch_prompt()
        self._render_sketch_preview()

    def _sketch_moved(self, x: float, y: float) -> None:
        if self._sketch_tool:
            anchor = self._sketch_clicks[-1] if self._sketch_clicks else None
            self._sketch_cursor = (x, y) if self._sketch_tool == "fillet" else \
                self._place_point((x, y), anchor)
            self._render_sketch_preview()

    def _sketch_finished(self) -> None:
        tool = self._sketch_tool
        if tool == "spline" and len(self._sketch_clicks) >= 2:
            element = SketchElement.build("spline", self._sketch_clicks)
            self._sketch_clicks = []
            self._add_sketch([element], "Spline")
            self._sketch_prompt()
            self._render_sketch_preview()
            return
        if self._sketch_clicks or self._fillet_lines:
            self._sketch_clicks = []
            self._fillet_lines = []
            self._sketch_tangent = None
            self._sketch_prompt()
            self._render_sketch_preview()
            return
        self.cancel_sketch_tool()
        self.status.clearMessage()

    def _sketch_escape(self) -> None:
        if self._sketch_clicks or self._fillet_lines:
            self._sketch_clicks = []
            self._fillet_lines = []
            self._sketch_tangent = None
            self._sketch_prompt()
            self._render_sketch_preview()
        else:
            self.cancel_sketch_tool()
            self.status.clearMessage()

    def _sketch_by_id(self, element_id: str):
        return next((e for e in self.sketch_elements if e.id == element_id), None)

    def _sketch_element_at(self, point, *, lines_only: bool = False):
        tol = self._sketch_tolerance()
        best, best_d = None, tol
        for element in self.sketch_elements:
            if lines_only and len(element.points) != 2:
                continue
            d = sketching.nearest_on(element, point)
            if d <= best_d:
                best, best_d = element, d
        return best

    @staticmethod
    def _polyline_path(points, closed: bool = False) -> QPainterPath:
        path = QPainterPath()
        path.moveTo(points[0][0], -points[0][1])
        for x, y in points[1:]:
            path.lineTo(x, -y)
        if closed:
            path.closeSubpath()
        return path

    def _render_sketch(self) -> None:
        for item in self.sketch_items:
            try:
                if item.scene() is self.view.scene:
                    self.view.scene.removeItem(item)
            except RuntimeError:
                pass
        self.sketch_items = []
        if self.document is None:
            return
        for element in self.sketch_elements:
            pen = QPen(QColor(BOUNDARY_COLOR if element.boundary else SKETCH_COLOR),
                       BOUNDARY_PX if element.boundary else UNDERLAY_PX)
            pen.setCosmetic(True)
            item = HitPathItem(self._polyline_path(element.points, element.closed), f"sketch:{element.id}")
            item.setPen(pen)
            item.setZValue(30)
            item.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsSelectable)
            item.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsMovable)
            item.on_moved = self._sketch_body_moved
            item.setToolTip(f"{'Site boundary · ' if element.boundary else ''}"
                            f"{SKETCH_TOOLS.get(element.kind, 'Line')} · drag to move, "
                            "select to stretch its points")
            self.view.scene.addItem(item)
            self.sketch_items.append(item)
        self._render_sketch_preview()
        self._render_sketch_grips()

    def _selected_sketch(self):
        kind, value = self._selection_target()
        return self._sketch_by_id(value) if kind == "sketch" else None

    def _render_sketch_grips(self) -> None:
        """Stretch points on the selected sketch element: ends, vertices, spline points, centres."""
        if self._sketch_grip_drag:
            return
        for item in self.sketch_grip_items:
            try:
                if item.scene() is self.view.scene:
                    self.view.scene.removeItem(item)
            except RuntimeError:
                pass
        self.sketch_grip_items = []
        element = self._selected_sketch() if self.document is not None else None
        if element is None or self._sketch_tool:
            return
        for role, (x, y) in element.grips():
            centre = role == "centre"
            grip = GripItem(role, "square", QPointF(x, -y), self._sketch_grip,
                            "Drag to move it" if centre else "Drag to stretch this point",
                            45.0 if centre else 0.0, "#ffd166" if centre else SKETCH_COLOR)
            grip.setData(1, f"sketch:{element.id}")
            self.view.scene.addItem(grip)
            self.sketch_grip_items.append(grip)

    def _replace_sketch(self, element) -> None:
        for index, existing in enumerate(self.sketch_elements):
            if existing.id == element.id:
                self.sketch_elements[index] = element
                break
        for item in self.sketch_items:
            if item.data(1) == f"sketch:{element.id}":
                item.setPath(self._polyline_path(element.points, element.closed))

    def _sketch_grip(self, role: str, scene_point: QPointF, live: bool) -> None:
        element = self._sketch_by_id(self._grip_sketch_id or "") or self._selected_sketch()
        if element is None:
            return
        self._grip_sketch_id = element.id
        point = self._place_point((scene_point.x(), -scene_point.y()), element.anchor_for(role),
                                  exclude=element.id)
        changed = element.drag_grip(role, point)
        self._replace_sketch(changed)
        if live:
            self._sketch_grip_drag = True
            # Keep the other grips on the reshaped element as it moves.
            positions = dict(changed.grips())
            for grip in self.sketch_grip_items:
                if grip.role != role and grip.role in positions:
                    x, y = positions[grip.role]
                    grip.setPos(x, -y)
            self._render_snap_marker()
            self._update_dimensions()
            return
        self._sketch_grip_drag = False
        self._grip_sketch_id = None
        self._snap_hit = None
        self._render_snap_marker()
        self._commit_sketch(changed, "Stretch line")

    def _sketch_body_moved(self, item) -> None:
        tag = item.data(1)
        element = self._sketch_by_id(tag.split(":", 1)[1]) if isinstance(tag, str) else None
        if element is None:
            return
        dx, dy = item.pos().x(), -item.pos().y()
        item.setPos(0, 0)
        self._commit_sketch(element.moved(dx, dy), "Move line")

    def _render_sketch_preview(self) -> None:
        for item in self.sketch_preview_items:
            try:
                if item.scene() is self.view.scene:
                    self.view.scene.removeItem(item)
            except RuntimeError:
                pass
        self.sketch_preview_items = []
        self._sketch_preview_element = None
        tool = self._sketch_tool
        if not tool or self.document is None:
            self._update_dimensions()
            return
        color = BOUNDARY_COLOR if self.site_mode == "boundary" else SKETCH_COLOR
        pen = QPen(QColor(color), BOUNDARY_PX if self.site_mode == "boundary" else UNDERLAY_PX,
                   Qt.PenStyle.DashLine)
        pen.setCosmetic(True)
        shapes = []
        cursor = self._sketch_cursor
        if tool == "fillet":
            for element_id in self._fillet_lines:
                element = self._sketch_by_id(element_id)
                if element:
                    shapes.append((element.points, False, "#ffd166"))
            if len(self._fillet_lines) == 2 and cursor is not None:
                a, b = (self._sketch_by_id(i) for i in self._fillet_lines)
                result = sketching.fillet(a, b, cursor) if a and b else None
                if result:
                    shapes += [(line, False, color) for line in result]
                    arc = result[2]
                    self._sketch_preview_element = SketchElement.build("fillet", [arc[0], arc[-1], arc[len(arc) // 2]])
        elif self._sketch_clicks and cursor is not None:
            clicks = self._sketch_clicks + [cursor]
            made = sketching.shape(tool, clicks, tangent=self._sketch_tangent)
            if made is not None:
                shapes.append((made[0], made[1], color))
                self._sketch_preview_element = SketchElement.build(tool, clicks, self._sketch_tangent or ())
            elif len(clicks) >= 2:
                shapes.append((clicks, False, color))
        for points, closed, line_color in shapes:
            if len(points) < 2:
                continue
            item = QGraphicsPathItem(self._polyline_path(points, closed))
            item_pen = QPen(pen)
            item_pen.setColor(QColor(line_color))
            item.setPen(item_pen)
            item.setZValue(120)
            self.view.scene.addItem(item)
            self.sketch_preview_items.append(item)
        self._render_snap_marker()
        self._update_dimensions()

    def _update_dimensions(self) -> None:
        """Show the length of the line being drawn, or of the selected one, beside it."""
        element = None
        if self.document is not None:
            element = self._sketch_preview_element if self._sketch_tool else self._selected_sketch()
        sizes = element.dimensions() if element is not None else []
        while len(self.dimension_boxes) < len(sizes):
            box = DimensionBox(self.view.viewport())
            box.entered.connect(self._dimension_entered)
            self.dimension_boxes.append(box)
        for box in self.dimension_boxes[len(sizes):]:
            box.hide()
        units = max(self.units_spin.value(), 1e-12)
        centre = None
        if element is not None and element.kind == "rect":
            xs, ys = zip(*element.points)
            centre = self._to_viewport((sum(xs) / 4, sum(ys) / 4))
        for box, (name, prefix, length, a, b, editable) in zip(self.dimension_boxes, sizes):
            if length <= 0:
                box.hide()
                continue
            box.show_length(name, prefix, length / units, editable and not self._sketch_tool)
            box.place(self._to_viewport(a), self._to_viewport(b), centre)

    def _to_viewport(self, point) -> QPointF:
        return self.view.viewportTransform().map(QPointF(point[0], -point[1]))

    def _dimension_entered(self, name: str, metres: float) -> None:
        element = self._selected_sketch()
        if element is None:
            return
        self.view.setFocus()
        self._commit_sketch(element.with_dimension(name, metres * self.units_spin.value()), "Change length")

    def _commit_sketch(self, element, label: str) -> None:
        """Keep a reshaped element, still selected, as one undo step."""
        self._replace_sketch(element)
        self._render_sketch()
        for item in self.sketch_items:
            if item.data(1) == f"sketch:{element.id}":
                item.setSelected(True)
        self._record_edit(label)

    def _render_snap_marker(self) -> None:
        """A small square on the point the cursor has snapped to."""
        marker = self._snap_marker
        hit = self._snap_hit
        if hit is None or (not self._sketch_tool and not self._sketch_grip_drag):
            if marker is not None:
                marker.hide()
            return
        if marker is None or marker.scene() is not self.view.scene:
            marker = QGraphicsRectItem(-5, -5, 10, 10)
            pen = QPen(QColor("#ffd166"), 1.6)
            pen.setCosmetic(True)
            marker.setPen(pen)
            marker.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
            marker.setZValue(160)
            self.view.scene.addItem(marker)
            self._snap_marker = marker
        marker.setPos(hit[0], -hit[1])
        marker.show()

    # Path along a picked line ------------------------------------------------

    def _line_for_path(self, x: float, y: float):
        """Points of the sketch or underlay line under (x, y), from the end nearer the click."""
        point = (x, y)
        element = self._sketch_element_at(point)
        if element is not None:
            points = list(element.points) + ([element.points[0]] if element.closed else [])
        else:
            scale = max(abs(self.view.transform().m11()), 1e-12)
            handle = self._ensure_underlay_index().pick(QPointF(x, -y), 6.0 / scale, exclude=self.hidden_handles)
            if handle is None:
                return None
            polygons = dict(self.background_entities)[handle].toSubpathPolygons()
            if not polygons:
                return None
            points = [(p.x(), -p.y()) for p in polygons[0]]
        if len(points) < 2:
            return None
        if math.dist(points[-1], point) < math.dist(points[0], point):
            points.reverse()
        tolerance = 0.15 * self.units_spin.value()
        return sketching.simplify(points, tolerance)

    def follow_line_with_path(self, x: float, y: float) -> bool:
        points = self._line_for_path(x, y)
        if not points:
            self.status.showMessage("No line there · click a drawn or underlay line", 4000)
            return False
        path = self.active_path
        if self.route_points:
            if math.dist(self.route_points[-1], points[0]) < 1e-6:
                points = points[1:]
            for point in points:
                path.reverse_segments.append(False)
                self.route_points.append(point)
        else:
            self.route_points.extend(points)
            path.reverse_segments[:] = [False] * (len(points) - 1)
            (x0, y0), (x1, y1) = points[0], points[1]
            path.start_heading_deg = math.degrees(math.atan2(y1 - y0, x1 - x0)) % 360.0
            path.start_steer_deg = 0.0
        path.clearance_summary = None
        enforce_gears(path)
        self._clear_envelope()
        self._render_route()
        self._update_export_state()
        self._queue_live_preview()
        self._record_edit("Draw path along line")
        self.status.showMessage(f"Path follows the picked line · {len(self.route_points)} waypoints", 5000)
        return True

    # Selection, properties, context menus and delete ----------------------------

    def _selection_target(self):
        """(kind, value) of what is selected in the drawing, or (None, None)."""
        try:
            items = self.view.scene.selectedItems()
        except RuntimeError:
            return None, None
        if any(isinstance(item, WaypointItem) for item in items):
            return "waypoint", sorted(i.index for i in items if isinstance(i, WaypointItem))
        for item in items:
            tag = item.data(1)
            if isinstance(tag, str) and ":" in tag:
                kind, value = tag.split(":", 1)
                if kind in ("path", "parking", "boundary", "sketch", "station"):
                    return kind, value
        return None, None

    def _build_properties_pages(self, path_page: QWidget) -> QStackedWidget:
        stack = QStackedWidget()
        empty = QLabel("Nothing selected.\n\nSelect a path, waypoint, placed vehicle, parking lot, design envelope, "
                       "boundary or drawn line in the drawing to see its parameters here.")
        empty.setWordWrap(True)
        empty.setAlignment(Qt.AlignmentFlag.AlignTop | Qt.AlignmentFlag.AlignLeft)
        empty.setStyleSheet("color: #838c92; padding: 18px 14px;")
        stack.addWidget(empty)
        stack.addWidget(path_page)
        self.element_page = QScrollArea()
        self.element_page.setWidgetResizable(True)
        stack.addWidget(self.element_page)
        self.properties_empty, self.properties_path = empty, path_page
        return stack

    def _show_element_properties(self, title: str, body: QWidget) -> None:
        holder = QWidget()
        layout = QVBoxLayout(holder)
        layout.setContentsMargins(14, 12, 14, 12)
        heading = QLabel(title)
        heading.setStyleSheet("font-weight: 600; font-size: 13px; color: #9ac4b6;")
        layout.addWidget(heading)
        layout.addWidget(body)
        layout.addStretch(1)
        self.element_page.setWidget(holder)
        self.properties_stack.setCurrentWidget(self.element_page)

    def _update_properties(self) -> None:
        if not hasattr(self, "properties_stack"):
            return
        self._render_sketch_grips()
        self._update_dimensions()
        kind, value = self._selection_target()
        editing_path = bool(self.view.drawing_mode or self.view.placement_stage
                            or self._focused_waypoint is not None)
        if self.view.position_mode or kind == "station":
            self._show_station_properties(int(value) if kind == "station" else None)
            return
        if kind in ("path", "waypoint") or (kind is None and editing_path):
            self.properties_stack.setCurrentWidget(self.properties_path)
            return
        if kind == "parking":
            item = next((l for l in self._parking_objects() if l.id == value), None)
            if item is None:
                self.properties_stack.setCurrentWidget(self.properties_empty)
                return
            if self._properties_shown == ("parking", value, item):
                return
            form = ParkingLotForm(item)
            form.changed.connect(lambda lot: self._replace_parking(lot, "Edit parking lot"))
            info = QWidget()
            column = QVBoxLayout(info)
            column.setContentsMargins(0, 0, 0, 0)
            if isinstance(item, ParkingLot):
                geometry = lot_geometry(item, self.units_spin.value())
                summary = QLabel(geometry.label if geometry else "")
                summary.setStyleSheet("color: #c9d0d5; padding-bottom: 6px;")
                column.addWidget(summary)
            column.addWidget(form)
            delete = QPushButton("Delete")
            delete.clicked.connect(self.delete_selection)
            column.addWidget(delete)
            self._show_element_properties("Parking lot" if isinstance(item, ParkingLot) else "Design envelope", info)
            self._properties_shown = ("parking", value, item)
            return
        self._properties_shown = None
        if kind == "boundary":
            body = QWidget()
            column = QVBoxLayout(body)
            column.setContentsMargins(0, 0, 0, 0)
            shape = dict(self.background_entities).get(value)
            length = shape.length() / max(self.units_spin.value(), 1e-12) if shape is not None else 0.0
            text = QLabel(f"Underlay line {value}\nLength {length:.2f} m\n"
                          f"{self._boundary_count()} boundary line{'s' if self._boundary_count() != 1 else ''} in all")
            text.setStyleSheet("color: #c9d0d5;")
            column.addWidget(text)
            remove = QPushButton("Remove from boundaries")
            remove.clicked.connect(self.delete_selection)
            column.addWidget(remove)
            edit = QPushButton("Boundary tool…")
            edit.clicked.connect(lambda: self.begin_site_mode("boundary"))
            column.addWidget(edit)
            self._show_element_properties("Boundary", body)
            return
        if kind == "sketch":
            element = self._sketch_by_id(value)
            if element is None:
                self.properties_stack.setCurrentWidget(self.properties_empty)
                return
            body = QWidget()
            column = QVBoxLayout(body)
            column.setContentsMargins(0, 0, 0, 0)
            scale = max(self.units_spin.value(), 1e-12)
            text = QLabel(f"{SKETCH_TOOLS.get(element.kind, 'Line')}\n"
                          f"Length {element.length() / scale:.2f} m · {len(element.points)} points"
                          f"{' · closed' if element.closed else ''}")
            text.setStyleSheet("color: #c9d0d5;")
            column.addWidget(text)
            mark = QPushButton("Make an ordinary line" if element.boundary else "Make site boundary")
            # Later, as this rebuilds the panel the button is on.
            mark.clicked.connect(lambda: QTimer.singleShot(
                0, lambda: self._set_sketch_boundary(element.id, not element.boundary)))
            column.addWidget(mark)
            follow = QPushButton("Draw path along this line")
            follow.clicked.connect(lambda: self.follow_line_with_path(*self._sketch_point_for_path(element)))
            column.addWidget(follow)
            delete = QPushButton("Delete")
            delete.clicked.connect(self.delete_selection)
            column.addWidget(delete)
            self._show_element_properties("Boundary" if element.boundary else "Drawn line", body)
            return
        self.properties_stack.setCurrentWidget(self.properties_empty)

    def _show_station_properties(self, selected: int | None) -> None:
        """Every vehicle placed on the active route, with how it stands there."""
        stations = self.active_path.vehicle_stations
        self.vehicle_station_list.blockSignals(True)
        self.vehicle_station_list.setCurrentRow(-1 if selected is None else selected)
        self.vehicle_station_list.blockSignals(False)
        body = QWidget()
        column = QVBoxLayout(body)
        column.setContentsMargins(0, 0, 0, 0)
        result = self.simulation_result
        length = f" · route {result.path_length_m:.2f} m" if result is not None else ""
        vehicle = self.vehicle_definitions[self.active_path.vehicle_id].name
        text = QLabel(f"{self.active_path.name}{length}\n{vehicle}")
        text.setStyleSheet("color: #c9d0d5; padding-bottom: 4px;")
        text.setWordWrap(True)
        column.addWidget(text)
        if stations and result is not None and result.units:
            table = QTableWidget(len(stations), 5)
            table.setObjectName("stationTable")
            table.setHorizontalHeaderLabels(["ID", "Along m", "Heading", "Wheels", "Gear"])
            for column_index, tip in enumerate((
                "Position number, as labelled in the drawing", "Distance along the route from the start",
                "Direction the vehicle faces, anticlockwise from the drawing's X axis",
                "Average angle of the steered wheels, + to the left", "D driving forward, R reversing",
            )):
                table.horizontalHeaderItem(column_index).setToolTip(tip)
            for row, fraction in enumerate(stations):
                pose = route_pose(result, fraction)
                for column_index, value in enumerate((
                    str(row + 1), f"{pose.distance_m:.2f}", f"{pose.heading_deg:.1f}°", f"{pose.steer_deg:+.1f}°",
                    "D" if pose.direction >= 0 else "R",
                )):
                    item = QTableWidgetItem(value)
                    item.setTextAlignment(Qt.AlignmentFlag.AlignCenter)
                    table.setItem(row, column_index, item)
            table.verticalHeader().hide()
            table.setEditTriggers(QTableWidget.EditTrigger.NoEditTriggers)
            table.setSelectionBehavior(QTableWidget.SelectionBehavior.SelectRows)
            table.setSelectionMode(QTableWidget.SelectionMode.SingleSelection)
            table.setFocusPolicy(Qt.FocusPolicy.NoFocus)
            table.horizontalHeader().setSectionResizeMode(QHeaderView.ResizeMode.Stretch)
            table.setHorizontalScrollBarPolicy(Qt.ScrollBarPolicy.ScrollBarAlwaysOff)
            table.setFixedHeight(min(420, 50 + sum(table.rowHeight(r) for r in range(len(stations)))))
            if selected is not None and selected < len(stations):
                table.selectRow(selected)
            # Later, as selecting rebuilds this panel.
            table.cellClicked.connect(lambda row, _c: QTimer.singleShot(0, lambda: self._select_station(row)))
            column.addWidget(table)
            delete = QPushButton("Delete selected")
            delete.setEnabled(selected is not None)
            delete.clicked.connect(lambda: QTimer.singleShot(0, self.delete_selection))
            column.addWidget(delete)
        else:
            hint = QLabel("No vehicles placed yet. Point at the route and click to place one.")
            hint.setWordWrap(True)
            hint.setStyleSheet("color: #838c92;")
            column.addWidget(hint)
        self._show_element_properties("Vehicles on route", body)

    def _sketch_point_for_path(self, element):
        return element.points[0]

    def _replace_parking(self, item, label: str, *, record: bool = True) -> None:
        collection = self.parking_lots if isinstance(item, ParkingLot) else self.envelope_templates
        for index, existing in enumerate(collection):
            if existing.id == item.id:
                collection[index] = item
                break
        self._properties_shown = ("parking", item.id, item)
        self._render_parking()
        if record:
            self._record_edit(label)

    def _delete_pressed(self) -> None:
        if self.pages.currentWidget() is self.section_page:
            self.section_page.delete_selection()
            return
        if not self.view.busy() or self.view.drawing_mode or self.view.position_mode:
            self.delete_selection()

    def delete_selection(self) -> None:
        kind, value = self._selection_target()
        if kind == "waypoint":
            self.delete_selected_waypoints()
            return
        if kind == "path":
            if value != self.active_path_id:
                self._activate_path(value)
            self.remove_swept_path()
            self._record_edit("Remove path")
            return
        if kind == "parking":
            before = len(self.parking_lots) + len(self.envelope_templates)
            self.parking_lots = [l for l in self.parking_lots if l.id != value]
            self.envelope_templates = [t for t in self.envelope_templates if t.id != value]
            if before != len(self.parking_lots) + len(self.envelope_templates):
                self._selected_lot_id = None
                self._render_parking()
                self._record_edit("Delete parking")
        elif kind == "boundary":
            self.boundary_handles.discard(value)
            self._render_underlay_marks()
            self._record_edit("Remove boundary")
        elif kind == "station":
            self.remove_vehicle_station(int(value))
        elif kind == "sketch":
            self.sketch_elements = [e for e in self.sketch_elements if e.id != value]
            self._render_sketch()
            self._record_edit("Delete line")
        self._update_properties()

    def _activate_path(self, path_id: str) -> None:
        index = self.path_combo.findData(path_id)
        if index >= 0 and index != self.path_combo.currentIndex():
            self.path_combo.setCurrentIndex(index)

    def _select_active_route(self) -> None:
        item = self.route_line_item
        if item is not None:
            self._selection_syncing = True
            try:
                self.view.scene.clearSelection()
            finally:
                self._selection_syncing = False
            item.setSelected(True)

    def show_context_menu(self, item, global_pos, *, run: bool = True):
        menu = QMenu(self)
        tag = item.data(1) if item is not None else None
        kind, value = (tag.split(":", 1) if isinstance(tag, str) and ":" in tag else (None, None))
        if isinstance(item, WaypointItem):
            index = item.index
            self._set_waypoint_focus(index)
            stop = menu.addAction("Full stop")
            stop.setCheckable(True)
            stop.setChecked(index in self.active_path.full_stops)
            stop.setEnabled(0 < index < len(self.route_points) - 1)
            stop.toggled.connect(lambda on: self._full_stop_toggled(on))
            if index < len(self.active_path.reverse_segments):
                self._add_gear_actions(menu, "from here", self.active_path.reverse_segments[index])
            menu.addAction(action_icon("steering"), "Steering controls…", self._show_steering_dock)
            menu.addAction(action_icon("insert-waypoint"), "Insert waypoint", self.arm_waypoint_insert)
            menu.addSeparator()
            menu.addAction(action_icon("delete-waypoint"), "Delete waypoint", self.delete_selected_waypoints)
        elif kind == "path":
            if value != self.active_path_id:
                self._activate_path(value)
            line = self.route_line_item
            leg = line.leg_at(self.view.mapToScene(self.view.mapFromGlobal(global_pos))) if line is not None else None
            if leg is not None and leg < len(self.active_path.reverse_segments):
                self._add_gear_actions(menu, f"in segment {leg + 1} to {leg + 2}",
                                       self.active_path.reverse_segments[leg], leg)
                menu.addSeparator()
            menu.addAction(action_icon("rename"), "Rename…", self.rename_swept_path)
            menu.addAction(action_icon("copy-path"), "Copy path", self.copy_swept_path)
            menu.addAction(action_icon("path-line"), "Continue drawing", lambda: (
                self.draw_action.setChecked(True), self.set_drawing_mode(True)))
            menu.addAction(action_icon("envelope"), "Detailed swept path", lambda: self.calculate_envelope())
            menu.addAction(action_icon("play"), "Play", self.play_playback)
            menu.addSeparator()
            menu.addAction(action_icon("remove"), "Delete path", self.delete_selection)
        elif kind == "parking":
            lot = next((l for l in self._parking_objects() if l.id == value), None)
            self._selected_lot_id = value
            menu.addAction(action_icon("geometry"), "Edit…", self.edit_parking_lot)
            if isinstance(lot, ParkingLot):
                if lot.opposite:
                    menu.addAction("Remove opposite row", lambda: self._replace_parking(
                        lot.copy(opposite=False), "Remove opposite row"))
                else:
                    menu.addAction(action_icon("add"), "Add row across the driveway", lambda: self._replace_parking(
                        lot.copy(opposite=True), "Add opposite row"))
                menu.addAction("Flip side", lambda: self._replace_parking(
                    lot.copy(side=-lot.side), "Flip parking side"))
                if lot.drive_start_m or lot.drive_end_m:
                    menu.addAction("Fit driveway to bays", lambda: self._replace_parking(
                        lot.copy(drive_start_m=0.0, drive_end_m=0.0), "Fit driveway"))
            elif lot is not None:
                menu.addAction("Rotate 90°", lambda: self._replace_parking(
                    lot.copy(heading_deg=(lot.heading_deg + 90.0) % 360.0), "Rotate design envelope"))
            menu.addSeparator()
            menu.addAction(action_icon("remove"), "Delete", self.delete_selection)
        elif kind == "station":
            menu.addAction(action_icon("remove"), "Delete vehicle position", self.delete_selection)
        elif kind == "boundary":
            menu.addAction(action_icon("boundary"), "Boundary tool…", lambda: self.begin_site_mode("boundary"))
            menu.addSeparator()
            menu.addAction(action_icon("remove"), "Remove from boundaries", self.delete_selection)
        elif kind == "sketch":
            element = self._sketch_by_id(value)
            if element is not None:
                menu.addAction(action_icon("path-pick"), "Draw path along this line",
                               lambda: self.follow_line_with_path(*element.points[0]))
                menu.addAction(action_icon("boundary"),
                               "Make an ordinary line" if element.boundary else "Make site boundary",
                               lambda: self._set_sketch_boundary(element.id, not element.boundary))
            menu.addSeparator()
            menu.addAction(action_icon("remove"), "Delete line", self.delete_selection)
        else:
            if self.document is None:
                return
            menu.addAction(action_icon("zoom-extents"), "Fit view", self.view.zoom_to_extents)
            menu.addAction(action_icon("place-vehicle"), "Place vehicle", lambda: self.place_vehicle_action.trigger())
            menu.addAction(action_icon("parking"), "Parking lot", lambda: self.parking_lot_action.trigger())
        self._update_properties()
        if run:
            menu.exec(global_pos)
        return menu

    def _add_gear_actions(self, menu: QMenu, where: str, current: bool, leg: int | None = None) -> None:
        def choose(reverse: bool) -> None:
            if leg is not None:
                self._set_waypoint_focus(None)
                self._select_active_route()
                self._set_selected_leg(leg)
            self._waypoint_gear_changed(reverse)

        for reverse, name, icon in ((False, "Forward", "direction-forward"), (True, "Reverse", "direction-reverse")):
            action = menu.addAction(action_icon(icon), f"{name} {where}", lambda r=reverse: choose(r))
            action.setCheckable(True)
            action.setChecked(reverse == current)

    # Parking ----------------------------------------------------------------

    def _begin_parking_tool(self, tool: str) -> bool:
        log.debug("Tool: %s", tool)
        if self.document is None:
            return False
        self.finish_site_mode()
        self._stop_vehicle_station_mode()
        self.cancel_parking_lot()
        if self.view.drawing_mode:
            self.draw_action.setChecked(False)
            self.set_drawing_mode(False)
        self.cancel_vehicle_placement()
        self.view.parking_mode = True
        self._parking_tool = tool
        self.view.setCursor(Qt.CursorShape.CrossCursor)
        self.view.setFocus()
        action = self.parking_lot_action if tool == "lot" else self.design_envelope_action
        action.blockSignals(True)
        action.setChecked(True)
        action.blockSignals(False)
        return True

    def _parking_lot_toggled(self, on: bool) -> None:
        if on and self._begin_parking_tool("lot"):
            self.status.showMessage("Parking lot: click the start of the bays' aisle edge · Esc or right-click cancels")
        else:
            self.cancel_parking_lot()

    def _design_envelope_toggled(self, on: bool) -> None:
        if on and self._begin_parking_tool("envelope"):
            self._envelope_stage = "position"
            self._envelope_point = None
            self._turn_held_at = self._turn_pointer = None
            self.status.showMessage(
                "Design envelope: click to place it · Space turns it 45° · Esc or right-click cancels"
            )
        else:
            self.cancel_parking_lot()

    def cancel_parking_lot(self) -> None:
        self.view.parking_mode = False
        self._parking_start = None
        self._parking_tool = ""
        self._envelope_stage = ""
        self._envelope_point = None
        self.view.setCursor(Qt.CursorShape.ArrowCursor)
        for name in ("parking_lot_action", "design_envelope_action"):
            action = getattr(self, name, None)
            if action is not None and action.isChecked():
                action.blockSignals(True)
                action.setChecked(False)
                action.blockSignals(False)
        if hasattr(self, "parking_items"):
            self._render_parking()

    @staticmethod
    def _row_direction(origin, point, keep_deg: float | None = None):
        """Turn a parking row in 5° steps; Shift makes it 90° steps and Alt turns it freely."""
        keys = QApplication.keyboardModifiers()
        if keys & Qt.KeyboardModifier.AltModifier:
            return point
        if keys & Qt.KeyboardModifier.ShiftModifier:
            return snap_direction(origin, point, 90.0)
        return snap_direction(origin, point, 5.0, keep_deg)

    def _new_lot(self, start, end) -> ParkingLot:
        layout = self.parking_layout_combo.currentData()
        return ParkingLot.new(start, end, layout, self.parking_angle_spin.value())

    def _parking_moved(self, x: float, y: float) -> None:
        if self._parking_tool == "envelope":
            self._envelope_moved(x, y)
            return
        if self._parking_start is not None:
            end = self._row_direction(self._parking_start, (x, y))
            self._render_parking(preview=self._new_lot(self._parking_start, end))
            angle = math.degrees(math.atan2(end[1] - self._parking_start[1], end[0] - self._parking_start[0])) % 360.0
            self.status.showMessage(f"Parking lot at {angle:.1f}° · click the end of the row · snaps to 5° · "
                                    "Shift snaps to 90° · Alt turns freely")

    def _parking_clicked(self, x: float, y: float) -> None:
        if self._parking_tool == "envelope":
            self._envelope_clicked(x, y)
            return
        if self._parking_start is None:
            self._parking_start = (x, y)
            self.status.showMessage("Parking lot: click the end of the row · snaps to 5° · Shift snaps to 90° · "
                                    "Alt turns freely")
            return
        lot = self._new_lot(self._parking_start, self._row_direction(self._parking_start, (x, y)))
        geometry = lot_geometry(lot, self.units_spin.value())
        if geometry is None or not geometry.bays:
            self.status.showMessage("The row is too short for one bay; click a further end point", 5000)
            return
        lot = snap_lot_end(lot, self.units_spin.value())
        self.parking_lots.append(lot)
        self._selected_lot_id = lot.id
        self.cancel_parking_lot()
        self._record_edit("Add parking lot")
        self.status.showMessage(geometry.label, 6000)

    def _selected_lot(self) -> ParkingLot | None:
        try:
            for item in self.view.scene.selectedItems():
                lot_id = item.data(1)
                if isinstance(lot_id, str) and lot_id.startswith("parking:"):
                    found = next((l for l in self._parking_objects() if l.id == lot_id[8:]), None)
                    if found is not None:
                        return found
        except RuntimeError:
            pass
        lot_id = self._selected_lot_id
        lot = next((l for l in self._parking_objects() if l.id == lot_id), None)
        if lot is None and len(self._parking_objects()) == 1:
            lot = self._parking_objects()[0]
        return lot

    def _parking_objects(self) -> list:
        return [*self.parking_lots, *self.envelope_templates]

    def edit_parking_lot(self) -> None:
        lot = self._selected_lot()
        if lot is None:
            self.status.showMessage("Select a parking lot (click its aisle or bays) to edit it", 5000)
            return
        dialog = ParkingLotDialog(self, lot)
        if dialog.exec() != QDialog.DialogCode.Accepted:
            return
        collection = self.parking_lots if isinstance(lot, ParkingLot) else self.envelope_templates
        index = next(i for i, l in enumerate(collection) if l.id == lot.id)
        collection[index] = dialog.result_lot()
        self._render_parking()
        self._record_edit("Edit parking lot" if isinstance(lot, ParkingLot) else "Edit design envelope")

    def remove_parking_lot(self) -> None:
        lot = self._selected_lot()
        if lot is None:
            self.status.showMessage("Select a parking lot to remove it", 5000)
            return
        self.parking_lots = [l for l in self.parking_lots if l.id != lot.id]
        self.envelope_templates = [t for t in self.envelope_templates if t.id != lot.id]
        self._render_parking()
        self._record_edit("Remove parking lot" if isinstance(lot, ParkingLot) else "Remove design envelope")

    def _lot_envelopes_toggled(self, shown: bool) -> None:
        QSettings("OpenArch", "OpenArchSweptPaths").setValue("parking_envelope", shown)
        self._render_parking()

    def _envelope_moved(self, x: float, y: float) -> None:
        self._turn_pointer = (x, y)
        if self._envelope_stage == "position":
            self._envelope_point = (x, y)
        elif self._envelope_stage == "heading" and self._envelope_point is not None:
            ax, ay = self._envelope_point
            if math.hypot(x - ax, y - ay) < 1e-9 or self._turn_held(x, y):
                return
            heading = wrap_degrees(math.degrees(math.atan2(y - ay, x - ax)))
            if QApplication.keyboardModifiers() & Qt.KeyboardModifier.ShiftModifier:
                heading = round(heading / 15.0) * 15.0 % 360.0
            self._envelope_heading = heading
            self.status.showMessage(
                f"Envelope facing {heading:.1f}° · click to fix · Space turns 45° · Shift snaps to 15° · Esc cancels"
            )
        self._render_parking()

    def _envelope_clicked(self, x: float, y: float) -> None:
        if self._envelope_stage == "position":
            self._envelope_point = (x, y)
            if self._turn_held_at is not None:
                self._turn_held_at = (x, y)
            self._envelope_stage = "heading"
            self.view.setCursor(Qt.CursorShape.SizeAllCursor)
            self.status.showMessage(
                "Move the pointer around the envelope to turn it, or press Space for 45° · click to fix it"
            )
            self._render_parking()
        elif self._envelope_stage == "heading" and self._envelope_point is not None:
            template = EnvelopeTemplate.new(self._envelope_point, self._envelope_heading)
            self.envelope_templates.append(template)
            self._selected_lot_id = template.id
            self.cancel_parking_lot()
            self._record_edit("Place design envelope")
            self.status.showMessage("Design envelope placed · AS/NZS 2890.1 Figure 5.2", 5000)

    def _envelope_preview(self) -> EnvelopeTemplate | None:
        if self._parking_tool != "envelope" or self._envelope_point is None:
            return None
        return EnvelopeTemplate("preview", self._envelope_point, self._envelope_heading)

    def _render_parking(self, preview: ParkingLot | None = None) -> None:
        try:
            reselect = next((item.data(1) for item in self.view.scene.selectedItems()
                             if isinstance(item.data(1), str) and item.data(1).startswith("parking:")), None)
        except RuntimeError:
            reselect = None
        for item in self.parking_items:
            try:
                if item.scene() is self.view.scene:
                    self.view.scene.removeItem(item)
            except RuntimeError:
                pass
        self.parking_items.clear()
        if self.document is None:
            self._render_parking_grips(None)
            return
        scale = self.units_spin.value()
        envelopes = self.lot_envelopes_action.isChecked()
        lots = [(lot, False) for lot in self.parking_lots]
        if preview is not None:
            lots.append((preview, True))
        selected = self._selected_lot_id

        def polygon(points):
            return QPolygonF([QPointF(x, -y) for x, y in points])

        for lot, ghost in lots:
            geometry = lot_geometry(lot, scale)
            if geometry is None:
                continue
            tag = f"parking:{lot.id}"
            aisle = QGraphicsPolygonItem(polygon(geometry.aisle))
            pen = QPen(QColor("#8a949b"), 0, Qt.PenStyle.DashLine)
            aisle.setPen(pen)
            aisle.setBrush(QColor(138, 148, 155, 26))
            aisle.setZValue(40)
            aisle.setToolTip(geometry.label)
            items = [aisle]
            line = QColor("#e8ecef" if not ghost else "#9fd3c3")
            for bay in geometry.bays:
                item = QGraphicsPolygonItem(polygon(bay))
                item.setPen(QPen(line, 0))
                item.setBrush(QColor(232, 236, 239, 14))
                item.setZValue(41)
                item.setToolTip(geometry.label)
                items.append(item)
            if envelopes:
                for outline in geometry.envelopes:
                    item = QGraphicsPolygonItem(polygon(outline))
                    item.setPen(QPen(QColor("#e8a33d"), 0, Qt.PenStyle.DashLine))
                    item.setBrush(QColor(232, 163, 61, 34))
                    item.setZValue(42)
                    item.setToolTip("AS/NZS 2890.1 Fig 5.2 design envelope · keep clear of columns and walls")
                    items.append(item)
            label = QGraphicsSimpleTextItem(geometry.label)
            label.setBrush(QColor("#c9d0d5"))
            label.setFont(QFont("Segoe UI", 8))
            label.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
            bounds = label.boundingRect()
            label.setTransform(QTransform.fromTranslate(-bounds.width() / 2, -bounds.height() / 2))
            label.setPos(geometry.label_at[0], -geometry.label_at[1])
            label.setZValue(43)
            items.append(label)
            for item in items:
                item.setData(1, tag)
                if ghost:
                    item.setOpacity(0.7)
                elif item is not label:
                    item.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsSelectable)
                if lot.id == selected and not ghost and item is aisle:
                    highlight = QPen(QColor("#ffd166"), 0)
                    highlight.setCosmetic(True)
                    highlight.setWidthF(2.0)
                    item.setPen(highlight)
                self.view.scene.addItem(item)
                self.parking_items.append(item)

        templates = [(t, False) for t in self.envelope_templates]
        preview_template = self._envelope_preview()
        if preview_template is not None:
            templates.append((preview_template, True))
        for template, ghost in templates:
            bay, outline, arrow = template_geometry(template, scale)
            tag = f"parking:{template.id}"
            bay_item = QGraphicsPolygonItem(polygon(bay))
            bay_item.setPen(QPen(QColor("#e8ecef"), 0))
            bay_item.setBrush(QColor(232, 236, 239, 14))
            envelope_item = QGraphicsPolygonItem(polygon(outline))
            envelope_pen = QPen(QColor("#e8a33d"), 0, Qt.PenStyle.DashLine)
            if template.id == selected and not ghost:
                envelope_pen = QPen(QColor("#ffd166"), 0)
                envelope_pen.setCosmetic(True)
                envelope_pen.setWidthF(2.0)
            envelope_item.setPen(envelope_pen)
            envelope_item.setBrush(QColor(232, 163, 61, 40))
            arrow_item = QGraphicsPolygonItem(polygon(arrow))
            arrow_item.setPen(QPen(Qt.PenStyle.NoPen))
            arrow_item.setBrush(QColor("#8fcbb7"))
            items = [bay_item, envelope_item, arrow_item]
            for z, item in enumerate(items):
                item.setZValue(44 + z)
                item.setToolTip("AS/NZS 2890.1 Fig 5.2 design envelope · keep clear of columns and walls")
                item.setData(1, tag)
                if ghost:
                    item.setOpacity(0.6 if self._envelope_stage == "position" else 0.85)
                else:
                    item.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsSelectable)
            if ghost and self._envelope_stage == "heading":
                reach = math.hypot(template.bay_width_m, template.bay_length_m) / 2
                items.append(ProtractorItem(template.centre, (reach * 1.12 + 0.8) * scale,
                                            template.heading_deg))
            for item in items:
                self.view.scene.addItem(item)
                self.parking_items.append(item)

        # Keep the lot or envelope selected across the redraw.
        if reselect is not None:
            for item in self.parking_items:
                if item.data(1) == reselect and item.flags() & QGraphicsItem.GraphicsItemFlag.ItemIsSelectable:
                    item.setSelected(True)
                    break
        lot = next((l for l in self.parking_lots if l.id == selected), None)
        self._render_parking_grips(lot)

    def _render_parking_grips(self, lot: ParkingLot | None) -> None:
        """Stretch points at the ends of the selected lot's row and driveway, and its + button."""
        geometry = lot_geometry(lot, self.units_spin.value()) if lot is not None else None
        if self._grip_drag and geometry is not None:
            for grip in self.parking_grip_items:
                point = geometry.grips.get(grip.role)
                if point is not None and not grip.isUnderMouse():
                    grip.setPos(point[0], -point[1])
            return
        for item in self.parking_grip_items:
            try:
                if item.scene() is self.view.scene:
                    self.view.scene.removeItem(item)
            except RuntimeError:
                pass
        self.parking_grip_items = []
        if geometry is None or self._parking_tool:
            return
        (x0, y0), (x1, y1) = lot.start, lot.end
        angle = -math.degrees(math.atan2(y1 - y0, x1 - x0))
        specs = [
            ("start", "square", "Drag to stretch the row from this end"),
            ("end", "square", "Drag to stretch the row; it snaps to whole bays"),
            ("drive_start", "arrow", "Drag to run the driveway past the first bay"),
            ("drive_end", "arrow", "Drag to run the driveway past the last bay"),
        ]
        if not lot.opposite:
            specs.append(("plus", "plus", "Add a row of bays across the driveway"))
        for role, kind, tip in specs:
            x, y = geometry.grips[role]
            grip = GripItem(role, kind, QPointF(x, -y), self._lot_grip, tip, angle,
                            "#e8a33d" if kind == "arrow" else "#70b7d3")
            grip.setData(1, f"parking:{lot.id}")
            self.view.scene.addItem(grip)
            self.parking_grip_items.append(grip)

    def _lot_grip(self, role: str, scene_point: QPointF, live: bool) -> None:
        lot = next((l for l in self.parking_lots if l.id == self._selected_lot_id), None)
        if lot is None:
            return
        scale = self.units_spin.value()
        point = (scene_point.x(), -scene_point.y())
        if role == "plus":
            if not live:
                self._replace_parking(lot.copy(opposite=True), "Add opposite row")
            return
        (x0, y0), (x1, y1) = lot.start, lot.end
        length = math.hypot(x1 - x0, y1 - y0) or 1.0
        ux, uy = (x1 - x0) / length, (y1 - y0) / length
        along = ((point[0] - x0) * ux + (point[1] - y0) * uy) / scale
        snap = 0.3
        if role == "start":
            if math.dist(point, lot.end) < lot.pitch_m() * scale:
                return
            # Stretching keeps the row's direction unless it is clearly turned.
            changed = lot.copy(start=self._row_direction(lot.end, point, math.degrees(math.atan2(-uy, -ux))))
        elif role == "end":
            if math.dist(point, lot.start) < lot.pitch_m() * scale:
                return
            changed = lot.copy(end=self._row_direction(lot.start, point, math.degrees(math.atan2(uy, ux))))
        else:
            geometry = lot_geometry(lot, scale)
            run = geometry.count * lot.pitch_m() if geometry else 0.0
            if role == "drive_start":
                extra = max(0.0, -along)
                changed = lot.copy(drive_start_m=0.0 if extra < snap else round(extra, 2))
            else:
                extra = max(0.0, along - run)
                changed = lot.copy(drive_end_m=0.0 if extra < snap else round(extra, 2))
        if live:
            self._grip_drag = True
            self._replace_parking(changed, "", record=False)
            return
        self._grip_drag = False
        if role in ("start", "end"):
            changed = snap_lot_end(changed, scale)
        self._replace_parking(changed, "Stretch parking lot")

    # Snapshot frame ---------------------------------------------------------

    def _snapshot_toggled(self, shown: bool) -> None:
        if shown and self.document is None:
            self.snapshot_action.blockSignals(True)
            self.snapshot_action.setChecked(False)
            self.snapshot_action.blockSignals(False)
            self.statusBar().showMessage("Open a drawing before framing a snapshot.", 4000)
            return
        if shown and self.snapshot_frame is None:
            visible = self.view.mapToScene(self.view.viewport().rect()).boundingRect()
            inset = visible.adjusted(visible.width() * 0.15, visible.height() * 0.15,
                                     -visible.width() * 0.15, -visible.height() * 0.15)
            self.snapshot_frame = (inset.left(), -inset.bottom(), inset.right(), -inset.top())
            self._render_snapshot_frame()
            self._record_edit("Snapshot frame")
        else:
            self._render_snapshot_frame()
        if shown:
            self.statusBar().showMessage(
                "Drag the snapshot frame to move it, drag a handle to resize it, then click Copy image.", 8000
            )

    def _render_snapshot_frame(self) -> None:
        item = self.snapshot_item
        if item is not None and item.scene() is not self.view.scene:
            item = self.snapshot_item = None
        show = self.snapshot_frame is not None and self.snapshot_action.isChecked()
        self.copy_snapshot_action.setVisible(show)
        if not show:
            if item is not None:
                self.view.scene.removeItem(item)
                self.snapshot_item = None
            return
        if item is None:
            self.snapshot_item = SnapshotFrameItem(self.snapshot_frame, self._snapshot_changed)
            self.view.scene.addItem(self.snapshot_item)
        elif item.drawing_rect() != self.snapshot_frame:
            item.set_drawing_rect(self.snapshot_frame)

    def snapshot_image(self) -> QImage | None:
        """The framed area as it looks on screen, at twice the screen's sharpness."""
        if self.snapshot_frame is None:
            return None
        x0, y0, x1, y1 = self.snapshot_frame
        source = QRectF(QPointF(x0, -y1), QPointF(x1, -y0)).normalized()
        if source.width() <= 0 or source.height() <= 0:
            return None
        longest = max(source.width(), source.height())
        on_screen = longest * abs(self.view.transform().m11())
        scale = min(max(on_screen, 900.0), 2400.0) / longest
        width, height = max(1, round(source.width() * scale)), max(1, round(source.height() * scale))
        ratio = 2
        image = QImage(width * ratio, height * ratio, QImage.Format.Format_ARGB32)
        image.setDevicePixelRatio(ratio)
        image.fill(theme.tone("#1b1d20"))
        # Leave out what is only there for editing.
        if theme.is_light():
            self._recolor_scene()
        selected = list(self.view.scene.selectedItems())
        self._selection_syncing = True
        blocked = self.view.scene.blockSignals(True)
        for item in selected:
            item.setSelected(False)
        aids = [self.snapshot_item, self.protractor_item, self._snap_marker, self._pick_hover_item,
                *self.sketch_grip_items, *self.parking_grip_items, *self.station_preview_items]
        hidden = [item for item in aids if item is not None and item.scene() is self.view.scene and item.isVisible()]
        labels = [item for item in self.view.scene.items() if isinstance(item, QGraphicsSimpleTextItem)
                  and item.isVisible() and (self.snapshot_item is None or item is not self.snapshot_item.label)]
        hidden += labels
        for item in hidden:
            item.setVisible(False)
        painter = QPainter(image)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        try:
            self.view.scene.render(painter, QRectF(0, 0, width, height), source, Qt.AspectRatioMode.IgnoreAspectRatio)
            # Qt leaves out labels whose pixel offset puts them outside the frame in drawing units.
            for label in labels:
                painter.save()
                painter.translate((label.pos().x() - source.left()) * scale, (label.pos().y() - source.top()) * scale)
                painter.setTransform(label.transform(), True)
                painter.setFont(label.font())
                painter.setPen(label.brush().color())
                painter.drawText(label.boundingRect(), Qt.AlignmentFlag.AlignCenter, label.text())
                painter.restore()
        finally:
            painter.end()
            for item in hidden:
                item.setVisible(True)
            for item in selected:
                item.setSelected(True)
            self.view.scene.blockSignals(blocked)
            self._selection_syncing = False
        image.setDevicePixelRatio(1)
        return image

    def copy_snapshot(self) -> None:
        image = self.snapshot_image()
        if image is None:
            self.status.showMessage("Frame an area to copy first", 4000)
            return
        self._copy_image(image)
        self.status.showMessage(f"Snapshot copied as PNG · {image.width()} × {image.height()} px", 6000)

    @staticmethod
    def _copy_image(image: QImage) -> None:
        png = QByteArray()
        buffer = QBuffer(png)
        buffer.open(QIODevice.OpenModeFlag.WriteOnly)
        image.save(buffer, "PNG")
        buffer.close()
        data = QMimeData()
        data.setImageData(image)
        data.setData("image/png", png)
        QApplication.clipboard().setMimeData(data)

    def _snapshot_changed(self, rect: tuple[float, float, float, float], live: bool) -> None:
        self.snapshot_frame = tuple(float(v) for v in rect)
        if not live:
            self._record_edit("Adjust snapshot frame")

    def _display_controls(self):
        return {name: getattr(self, name) for name in (
            "outside_visible", "vehicle_visible", "wheels_visible", "show_start_position", "show_end_position"
        )}

    def _edit_state(self):
        active = self._settings()
        extras = (self.snapshot_frame, tuple(l.frozen() for l in self.parking_lots),
                  tuple(t.frozen() for t in self.envelope_templates),
                  tuple(sorted(self.site.items())) if self.site else None,
                  frozenset(self.boundary_handles), frozenset(self.hidden_handles), tuple(self.sketch_elements), self.section)
        return (extras, self.units_spin.value(), tuple(
            (p.id, p.name, p.vehicle_id, p.color, tuple(p.points), tuple(p.reverse_segments), tuple(p.vehicle_stations),
             active if p.id == self.active_path_id else p.settings, PathPose.of(p),
             self.vehicle_geometries.get(p.vehicle_id)) for p in self.swept_paths
        ), tuple(c.isChecked() for c in self._display_controls().values()))

    def _confirm_replace(self):
        self.finish_site_mode()
        if self.document is None or self._edit_state() == self._saved_state:
            return True
        buttons = QMessageBox.StandardButton
        choice = QMessageBox.question(self, "Save project changes?", "Save changes before closing this drawing?",
                                      buttons.Save | buttons.Discard | buttons.Cancel, buttons.Save)
        return choice == buttons.Discard or (choice == buttons.Save and self.save_editable_project())

    def save_editable_project(self, _checked=False, *, save_as=False):
        if self.document is None:
            return False
        self.finish_site_mode()
        target = self.project_path
        if target is None or save_as:
            filename, _ = QFileDialog.getSaveFileName(self, "Save editable project",
                str((target or self.drawing_path).with_suffix(".oasp")), "OpenArch projects (*.oasp)")
            if not filename:
                return False
            target = Path(filename)
            if target.suffix.lower() != ".oasp":
                target = target.with_suffix(".oasp")
        if not self._write_project(target):
            return False
        self.project_path = target
        self.undo_stack.setClean()
        self._saved_state = self._edit_state()
        self.setWindowTitle(f"{target.name} | OpenArch Swept Paths")
        self.status.showMessage(f"Project saved to {target}")
        log.info("Saved project %s", target)
        self._remember_recent(target)
        return True

    def _current_project(self) -> Project:
        self.active_path.settings = self._settings()
        return Project(self.swept_paths, self.active_path_id, self.units_spin.value(),
                          self.vehicle_definitions, self.vehicle_geometries,
                          {k: c.isChecked() for k, c in self._display_controls().items()},
                          [self.clearance_layer_list.item(i).text() for i in range(self.clearance_layer_list.count())
                           if self.clearance_layer_list.item(i).checkState() == Qt.CheckState.Checked],
                          self.snapshot_frame, list(self.parking_lots),
                          list(self.envelope_templates), dict(self.site) if self.site else None,
                          sorted(self.boundary_handles), sorted(self.hidden_handles),
                          list(self.sketch_elements), self.section)

    def _write_project(self, target: Path, *, quiet: bool = False) -> bool:
        try:
            save_project(target, self._background_file, self._current_project())
        except Exception as error:
            log.exception("Saving %s failed", target)
            if not quiet:
                QMessageBox.critical(self, "Could not save project", str(error))
            return False
        return True

    def autosave(self) -> None:
        """Save unsaved work: into the project file once it has one, else to the autosave folder."""
        if self.document is None or self._history_restoring or self._edit_state() == self._saved_state:
            return
        if self.view.busy() and not self.view.drawing_mode:
            # Wait for the tool to finish its action.
            self._autosave_soon.start()
            return
        if self.project_path is not None:
            if self._write_project(self.project_path, quiet=True):
                self.undo_stack.setClean()
                self._saved_state = self._edit_state()
                stamp = datetime.datetime.now().strftime("%H:%M")
                self.status.showMessage(f"Autosaved {self.project_path.name} at {stamp}", 4000)
                log.info("Autosaved %s", self.project_path)
            return
        try:
            AUTOSAVE_DIR.mkdir(parents=True, exist_ok=True)
        except OSError:
            return
        stem = self.drawing_path.stem if self.drawing_path else "drawing"
        target = AUTOSAVE_DIR / f"{stem}-autosave.oasp"
        if self._write_project(target, quiet=True):
            stamp = datetime.datetime.now().strftime("%H:%M")
            self.status.showMessage(f"Autosaved a recovery copy at {stamp} · save the project to keep it", 4000)
            log.info("Autosaved recovery copy %s", target)

    @staticmethod
    def _units_per_metre(unit_code: int) -> float:
        return {
            0: 1.0,
            1: 39.37007874015748,  # inches
            2: 3.280839895013123,  # feet
            4: 1000.0,  # millimetres
            5: 100.0,  # centimetres
            6: 1.0,  # metres
            7: 0.001,  # kilometres
            10: 1.093613298337708,  # yards
        }.get(unit_code, 1.0)

    @classmethod
    def _unit_code(cls, units_per_metre: float) -> int:
        """The $INSUNITS code for a drawing scale, or 0 when it is not a standard unit."""
        return next((code for code in (4, 6, 5, 1, 2, 10, 7)
                     if math.isclose(cls._units_per_metre(code), units_per_metre, rel_tol=1e-4)), 0)

    def _selected_vehicle(self) -> VehicleDefinition:
        vehicle_id = str(self.vehicle_combo.currentData())
        return self.vehicle_definitions[vehicle_id]

    @undoable("Change vehicle")
    def _vehicle_selected(self, _index: int = 0) -> None:
        vehicle = self._selected_vehicle()
        if not self._path_switching:
            self.active_path.vehicle_id = vehicle.id
        has_geometry = vehicle.id in self.vehicle_geometries
        self.minimum_radius_button.setEnabled(has_geometry)
        if (
            not self._path_switching
            and self._last_vehicle_geometry_mode is not None
            and self._last_vehicle_geometry_mode != has_geometry
            and self.route_points
        ):
            self.clear_route()
        self._last_vehicle_geometry_mode = has_geometry
        if hasattr(self, "draw_action"):
            self.draw_action.setText(
                "Draw steer-axle path" if has_geometry else "Draw reference path"
            )
        self.draw_action.setIconText("Draw path")
        self.length_spin.setEnabled(not has_geometry)
        self.width_spin.setEnabled(not has_geometry)
        if has_geometry:
            profile = self.vehicle_geometries[vehicle.id]
            self.length_spin.setValue(profile.overall_length_m)
            self.width_spin.setValue(profile.overall_width_m)
            self.steering_limit_spin.setValue(profile.max_steer_deg)
        else:
            self.length_spin.setValue(vehicle.length_m)
            self.width_spin.setValue(vehicle.width_m)
        self.steering_limit_spin.setEnabled(has_geometry)
        if urlsplit(vehicle.source_url).scheme in ("http", "https"):
            source = f'<a style="color:#9bcdbd" href="{escape(vehicle.source_url)}">{escape(vehicle.source)}</a>'
            self.vehicle_source_label.setText(source)
            self.vehicle_source_label.setOpenExternalLinks(True)
        else:
            self.vehicle_source_label.setText(escape(vehicle.source))

        self.save_vehicle_button.setEnabled(vehicle.supports_preview)
        self.edit_geometry_button.setEnabled(True)
        if has_geometry:
            self.vehicle_note_label.setText(
                "Simulation uses this explicit axle and coupling geometry. "
                "Review the source notes and verify all dimensions, steering limits "
                "and coupling stations for the project vehicle. "
                f"Source: {self.vehicle_geometries[vehicle.id].source_reference}. "
                "The solver rate-limits steering; compare the target and actual paths "
                "and watch for saturation."
            )
        elif vehicle.supports_preview:
            self.vehicle_note_label.setText(
                "Legacy preview: a rigid rectangle follows the drawn body-centre path. "
                "Edit axle geometry to simulate steer angle, wheel paths and off-tracking. "
                "Confirm all dimensions against the project vehicle source."
            )
        else:
            self.vehicle_note_label.setText(
                "This combination needs verified tractor, trailer, axle and coupling geometry. "
                "Edit the geometry profile to enable articulated simulation. " + vehicle.notes
            )
        self._clear_envelope(clear_record=not self._path_switching)
        self._update_export_state()
        self._sync_ribbon_vehicle()
        self._refresh_path_tree()
        if not self._path_switching:
            self._queue_live_preview()
            self._update_waypoint_focus()

    @undoable("Change path settings")
    def _vehicle_dimensions_changed(self, _value: float = 0.0) -> None:
        if self._path_switching:
            return
        self.active_path.settings = self._settings()
        self.active_path.clearance_summary = None
        self._clear_envelope()
        self._render_other_paths()
        self._update_export_state()
        self._queue_live_preview()

    @undoable("Change drawing scale")
    def _drawing_scale_changed(self) -> None:
        if not self._path_switching:
            for path in self.swept_paths:
                path.simulation_result = None
                path.envelope_geometry = None
                path.simulation_scale = self.units_spin.value()
            self._vehicle_dimensions_changed()

    def _settings(self) -> PathSettings:
        return PathSettings(**{
            field.name: (
                self.dry_steering_check.isChecked() if field.name == "dry_steering"
                else self.reverse_action.isChecked() if field.name == "reverse"
                else self._path_check() if field.name == "check"
                else getattr(self, field.name + "_spin").value()
            ) for field in fields(PathSettings)
        })

    def _apply_settings(self, settings):
        if settings is not None:
            for field in fields(settings):
                if field.name == "dry_steering":
                    self.dry_steering_check.setChecked(settings.dry_steering)
                elif field.name == "reverse":
                    self.reverse_action.setChecked(settings.reverse)
                elif field.name == "check":
                    self._set_check(settings.check)
                else:
                    getattr(self, field.name + "_spin").setValue(getattr(settings, field.name))

    def _path_check(self) -> str:
        return str(self.check_combo.currentData())

    def _set_check(self, check: str) -> None:
        self.check_combo.setCurrentIndex(self.check_combo.findData(check))

    @undoable("Change path check")
    def _check_changed(self, _index: int) -> None:
        check = self._path_check()
        self.check_actions[check].setChecked(True)
        # A parking manoeuvre has no line with rounded corners to follow.
        rounded = check == PASSAGE_CHECK
        self.corner_radius_spin.setEnabled(rounded)
        self.minimum_radius_button.setEnabled(rounded)
        self.minimum_radius_action.setEnabled(rounded)
        self._vehicle_dimensions_changed()
        if not self._path_switching:
            self._load_steering_panel()
            message = f"{self.active_path.name}: {CHECK_NAMES[check].lower()}"
            if not rounded and any(self.active_path.reverse_segments):
                message += " · waypoints reached in reverse now mark the rear axle, so check where they are"
            self.status.showMessage(message)

    def _draw_triggered(self, on: bool) -> None:
        if on and self.document is not None and not self.route_points:
            check = CheckDialog.ask(self._path_check(), self)
            if check is None:
                self.draw_action.setChecked(False)
                return
            self._set_check(check)
        self.set_drawing_mode(on)

    def _sync_direction_action(self) -> None:
        self.reverse_action.blockSignals(True)
        reverse = bool(self.active_path.settings and self.active_path.settings.reverse)
        self.reverse_action.setChecked(reverse)
        self.reverse_action.setText("Next segment: Reverse" if reverse else "Next segment: Forward")
        self.reverse_action.setIcon(action_icon("direction-reverse" if reverse else "direction-forward"))
        self.reverse_action.blockSignals(False)

    @undoable("Change travel direction")
    def _direction_toggled(self, reverse: bool) -> None:
        self.reverse_action.setText("Next segment: Reverse" if reverse else "Next segment: Forward")
        self.reverse_action.setIcon(action_icon("direction-reverse" if reverse else "direction-forward"))
        if self._path_switching:
            return
        self.active_path.settings = replace(self._settings(), reverse=reverse)
        self._queue_live_preview()
        self.status.showMessage(f"Next route segment will be {'reverse' if reverse else 'forward'}")

    @undoable("Use minimum turn radius")
    def _use_minimum_turn_radius(self) -> None:
        geometry = self.vehicle_geometries.get(self._selected_vehicle().id)
        angle = math.radians(self.steering_limit_spin.value())
        if geometry is None or angle <= 0:
            self.status.showMessage("Minimum radius needs axle geometry and a positive steering angle")
            return
        radius = geometry.steer_axle_m / math.tan(angle)
        self.dry_steering_check.setChecked(True)
        self.corner_radius_spin.setValue(min(100.0, max(0.1, radius)))
        self.status.showMessage(f"Dry steering enabled · waypoint radius set to {radius:.2f} m")

    def _queue_live_preview(self) -> None:
        self._preview_generation += 1
        self._preview_show_errors = False
        self._preview_fast = self.view.drawing_mode
        if len(self._current_preview_route()) >= 2 and self.document is not None:
            self.preview_timer.start()
        else:
            self.preview_timer.stop()
        self._update_export_state()

    def _preview_current_route(self) -> None:
        route = self._current_preview_route()
        if len(route) >= 2 and not self._preview_running:
            self._start_preview(
                route, self._preview_generation, fast_preview=self._preview_fast
            )

    def _current_preview_route(self) -> list[tuple[float, float]]:
        route = list(self.route_points)
        if (
            self.view.drawing_mode
            and self._hover_point is not None
            and (not route or math.dist(route[-1], self._hover_point) > 1e-6)
        ):
            route.append(self._hover_point)
        return route

    def update_hover_point(self, scene_x: float, scene_y: float) -> None:
        if not self.view.drawing_mode:
            return
        point = (scene_x, scene_y)
        if self._hover_point is not None and math.dist(self._hover_point, point) < 1e-5:
            return
        self._hover_point = point
        self._preview_validity = "pending"
        self._render_hover_cursor()
        self._queue_live_preview()

    def _route_label(self) -> str:
        if self._selected_vehicle().id in self.vehicle_geometries:
            return "Steer-axle path"
        return "Reference path"

    @undoable("Edit vehicle geometry")
    def edit_vehicle_geometry(self) -> None:
        vehicle = self._selected_vehicle()
        dialog = GeometryDialog(
            vehicle.name,
            self.vehicle_geometries.get(vehicle.id),
            self,
            save_to_library=self._save_template_to_library,
        )
        if dialog.exec() != QDialog.DialogCode.Accepted or dialog.geometry is None:
            return
        self.vehicle_geometries[vehicle.id] = dialog.geometry
        for path in self.swept_paths:
            if path.vehicle_id == vehicle.id:
                path.simulation_result = None
                path.envelope_geometry = None
        settings = QSettings("OpenArch", "OpenArchSweptPaths")
        settings.setValue(
            "vehicleGeometries",
            json.dumps(
                {key: value.to_dict() for key, value in self.vehicle_geometries.items()}
            ),
        )
        self._clear_envelope()
        self._vehicle_selected()
        self._render_other_paths()
        self.status.showMessage(f"Saved kinematic geometry for {vehicle.name}")

    @undoable("Save custom vehicle")
    def save_custom_vehicle(self) -> None:
        name, accepted = QInputDialog.getText(
            self, "Save custom vehicle", "Vehicle profile name:"
        )
        if not accepted or not name.strip():
            return
        vehicle_id = f"custom-{uuid.uuid4().hex[:12]}"
        vehicle = VehicleDefinition(
            vehicle_id,
            name.strip(),
            self.length_spin.value(),
            self.width_spin.value(),
            "rigid",
            "User-defined custom rigid vehicle",
            "",
            "Rigid-body preview only.",
        )
        self.vehicle_definitions[vehicle.id] = vehicle
        self.vehicle_combo.addItem(vehicle.name, vehicle.id)
        self.vehicle_combo.setCurrentIndex(self.vehicle_combo.count() - 1)
        settings = QSettings("OpenArch", "OpenArchSweptPaths")
        custom = [
            item.to_dict()
            for item in self.vehicle_definitions.values()
            if item.source in ("User-defined custom rigid vehicle", USER_LIBRARY_SOURCE)
        ]
        settings.setValue("customVehicles", json.dumps(custom))
        self.status.showMessage(f"Saved custom vehicle: {vehicle.name}")

    # ---- Vehicle section in the ribbon ------------------------------------------------

    def _sync_ribbon_vehicle(self) -> None:
        if hasattr(self, "ribbon_vehicle_combo"):
            self.ribbon_vehicle_combo.blockSignals(True)
            self.ribbon_vehicle_combo.setCurrentIndex(self.vehicle_combo.currentIndex())
            self.ribbon_vehicle_combo.blockSignals(False)

    def _ribbon_vehicle_chosen(self, index: int) -> None:
        if index < 0:
            return
        vehicle_id = str(self.ribbon_vehicle_combo.itemData(index))
        if not self.route_points and index != self.vehicle_combo.currentIndex():
            # An empty path simply takes the chosen vehicle.
            self.vehicle_combo.setCurrentIndex(index)
        if self.view.placement_stage:
            self._placement_vehicle_id = vehicle_id
            self._refresh_placement_preview()
        name = self.vehicle_definitions[vehicle_id].name
        self.status.showMessage(f"Design vehicle to place: {name} · choose Place vehicle to position it")

    # ---- Place vehicle tool -------------------------------------------------------------

    def _place_vehicle_triggered(self, checked: bool) -> None:
        if checked:
            check = CheckDialog.ask(self._path_check(), self) if self.document is not None else None
            if check is None:
                self.place_vehicle_action.setChecked(False)
                return
            self._placement_check = check
            self.begin_vehicle_placement()
        else:
            self.cancel_vehicle_placement()

    def begin_vehicle_placement(self) -> None:
        if self.document is None:
            self.place_vehicle_action.setChecked(False)
            return
        self.finish_site_mode()
        self.cancel_pick_tool()
        if self.view.drawing_mode:
            self.finish_route()
        self._stop_vehicle_station_mode()
        self.view.insert_waypoint_mode = False
        self._set_waypoint_focus(None)
        self._placement_vehicle_id = str(self.ribbon_vehicle_combo.currentData())
        self._placement_anchor = None
        self._placement_last_point = None
        self._turn_held_at = self._turn_pointer = None
        self.view.placement_stage = "position"
        self.place_vehicle_action.setChecked(True)
        self.view.setCursor(Qt.CursorShape.CrossCursor)
        self.view.setFocus()
        name = self.vehicle_definitions[self._placement_vehicle_id].name
        self.status.showMessage(f"Click to place the {name} · Space turns it 45° · Esc or right-click to cancel")

    def cancel_vehicle_placement(self) -> None:
        active = bool(self.view.placement_stage)
        self.view.placement_stage = ""
        self._placement_anchor = self._placement_check = None
        self.place_vehicle_action.setChecked(False)
        self.view.setCursor(Qt.CursorShape.ArrowCursor)
        self._clear_placement_items()
        if active:
            self.status.showMessage("Vehicle placement cancelled")

    def _clear_placement_items(self) -> None:
        for item in self.placement_items:
            if item.scene() is self.view.scene:
                self.view.scene.removeItem(item)
        self.placement_items.clear()

    def _vehicle_shape(self, vehicle_id: str, *, active: bool = False):
        """Geometry and rigid body size used to draw a stationary vehicle."""
        geometry = self.vehicle_geometries.get(vehicle_id)
        vehicle = self.vehicle_definitions.get(vehicle_id)
        if active:
            size = (self.length_spin.value(), self.width_spin.value())
        else:
            size = (vehicle.length_m, vehicle.width_m) if vehicle else (5.2, 1.9)
        return geometry, size

    def _protractor_radius(self, geometry, size) -> float:
        return (vehicle_reach(geometry, size) * 1.12 + 0.8) * self.units_spin.value()

    def _refresh_placement_preview(self) -> None:
        stage = self.view.placement_stage
        point = self._placement_anchor if stage == "heading" else self._placement_last_point
        self._clear_placement_items()
        if not stage or point is None:
            return
        geometry, size = self._vehicle_shape(self._placement_vehicle_id)
        items = static_vehicle_items(
            geometry, point, self._placement_heading, 0.0, self.units_spin.value(),
            rigid_size=size, ghost=stage == "position",
        )
        if stage == "heading":
            items.append(ProtractorItem(point, self._protractor_radius(geometry, size), self._placement_heading))
        for item in items:
            self.view.scene.addItem(item)
            self.placement_items.append(item)

    def _turn_placement(self) -> None:
        """Space: turn the vehicle or envelope being placed 45° anticlockwise."""
        if self.view.placement_stage:
            self._placement_heading = heading = (self._placement_heading + 45.0) % 360.0
            self._refresh_placement_preview()
        elif self._parking_tool == "envelope":
            self._envelope_heading = heading = (self._envelope_heading + 45.0) % 360.0
            self._render_parking()
        else:
            return
        self._turn_held_at = self._turn_pointer
        self.status.showMessage(f"Heading {heading:.1f}° · click to fix · Space turns 45° · Esc cancels")

    def _turn_held(self, x: float, y: float) -> bool:
        """Whether a Space turn still stands: the pointer has moved under 25 px since."""
        if self._turn_held_at is None:
            return False
        moved = math.dist((x, y), self._turn_held_at) * abs(self.view.transform().m11())
        if moved < 25.0:
            return True
        self._turn_held_at = None
        return False

    def _placement_moved(self, x: float, y: float) -> None:
        self._turn_pointer = (x, y)
        stage = self.view.placement_stage
        if stage == "position":
            self._placement_last_point = (x, y)
        elif stage == "heading" and self._placement_anchor is not None:
            ax, ay = self._placement_anchor
            if math.hypot(x - ax, y - ay) < 1e-9 or self._turn_held(x, y):
                return
            heading = wrap_degrees(math.degrees(math.atan2(y - ay, x - ax)))
            if QApplication.keyboardModifiers() & Qt.KeyboardModifier.ShiftModifier:
                heading = round(heading / 15.0) * 15.0 % 360.0
            self._placement_heading = heading
            self.status.showMessage(
                f"Heading {heading:.1f}° · click to fix the starting position · Space turns 45° · Shift snaps to 15° · Esc cancels"
            )
        self._refresh_placement_preview()

    def _placement_clicked(self, x: float, y: float) -> None:
        if self.view.placement_stage == "position":
            self._placement_anchor = (x, y)
            if self._turn_held_at is not None:
                self._turn_held_at = (x, y)
            self.view.placement_stage = "heading"
            self.view.setCursor(Qt.CursorShape.SizeAllCursor)
            self._refresh_placement_preview()
            self.status.showMessage(
                "Move the pointer around the vehicle to turn it, or press Space for 45° · click to fix the starting position"
            )
        elif self.view.placement_stage == "heading" and self._placement_anchor is not None:
            self._commit_vehicle_placement()

    @undoable("Place design vehicle")
    def _commit_vehicle_placement(self) -> None:
        anchor, heading, vehicle_id = self._placement_anchor, self._placement_heading, self._placement_vehicle_id
        check = self._placement_check
        self.cancel_vehicle_placement()
        self.status.clearMessage()
        if anchor is None:
            return
        if self.route_points:
            # Keep the existing route: each placed vehicle starts its own path.
            self.new_swept_path()
        if check is not None:
            self._set_check(check)
        index = self.vehicle_combo.findData(vehicle_id)
        if index >= 0 and index != self.vehicle_combo.currentIndex():
            self.vehicle_combo.setCurrentIndex(index)
        path = self.active_path
        path.points.append(anchor)
        path.reverse_segments.clear()
        path.vehicle_stations.clear()
        path.start_heading_deg = heading
        path.start_steer_deg = 0.0
        path.end_steer_deg = None
        path.full_stops.clear()
        path.pass_steer.clear()
        path.clearance_summary = None
        self._clear_envelope()
        self._focused_waypoint = 0
        self._render_route()
        self.draw_action.setChecked(True)
        self.set_drawing_mode(True)
        self._update_waypoint_focus()
        name = self.vehicle_definitions[vehicle_id].name
        self.status.showMessage(
            f"{name} placed at {heading:.1f}° · set the starting wheel turn, then click to add waypoints · "
            "Enter or double-click to finish"
        )

    # ---- Start pose, protractor and waypoint panels -------------------------------------

    def _effective_start_heading(self) -> float:
        path = self.active_path
        if path.start_heading_deg is not None:
            return path.start_heading_deg
        if len(path.points) >= 2:
            (x1, y1), (x2, y2) = path.points[0], path.points[1]
            travel = math.degrees(math.atan2(y2 - y1, x2 - x1))
            reverse = bool(path.reverse_segments and path.reverse_segments[0])
            return wrap_degrees(travel + (180.0 if reverse else 0.0))
        return 0.0

    def _render_start_pose(self) -> None:
        if not hasattr(self, "start_pose_items"):
            return
        for item in self.start_pose_items:
            if item.scene() is self.view.scene:
                self.view.scene.removeItem(item)
        self.start_pose_items.clear()
        path = next((p for p in self.swept_paths if p.id == self.active_path_id), None)
        if path is None or not path.points or path.start_heading_deg is None or self.simulation_result is not None:
            return
        geometry, size = self._vehicle_shape(path.vehicle_id, active=True)
        vehicle_name = self.vehicle_definitions[path.vehicle_id].name
        items = static_vehicle_items(
            geometry, path.points[0], path.start_heading_deg, path.start_steer_deg,
            self.units_spin.value(), rigid_size=size, label=f"Start · {vehicle_name}",
            direction=-1.0 if path.reverse_segments and path.reverse_segments[0] else 1.0,
        )
        # Label the body centre like the simulated start pose does.
        units = self.units_spin.value()
        heading = math.radians(path.start_heading_deg)
        if geometry is not None:
            lead = geometry.units[0]
            along = -geometry.steer_axle_m + (lead.front_extent_m - lead.rear_extent_m) / 2
        else:
            along = 0.0
        label = QGraphicsSimpleTextItem(f"Start · {vehicle_name}")
        label.setBrush(QColor("#f2f4f5"))
        label.setFont(QFont("Segoe UI", 8, QFont.Weight.DemiBold))
        label.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
        bounds = label.boundingRect()
        label.setTransform(QTransform.fromTranslate(-bounds.width() / 2, -bounds.height() / 2))
        label.setPos(path.points[0][0] + math.cos(heading) * along * units,
                     -(path.points[0][1] + math.sin(heading) * along * units))
        label.setZValue(69)
        items.append(label)
        for item in items:
            self.view.scene.addItem(item)
            self.start_pose_items.append(item)

    def _render_protractor(self) -> None:
        if self.protractor_item is not None:
            if self.protractor_item.scene() is self.view.scene:
                self.view.scene.removeItem(self.protractor_item)
            self.protractor_item = None
        if self._focused_waypoint != 0 or not self.route_points:
            return
        geometry, size = self._vehicle_shape(self.active_path.vehicle_id, active=True)
        self.protractor_item = ProtractorItem(
            self.route_points[0], self._protractor_radius(geometry, size),
            self._effective_start_heading(), self._start_heading_dragged,
        )
        self.view.scene.addItem(self.protractor_item)

    def _set_waypoint_focus(self, index: int | None) -> None:
        """Select one waypoint marker (or none) and show its controls."""
        self._focused_waypoint = index
        self._set_selected_leg(None)
        self._selection_syncing = True
        try:
            for item in self.route_items:
                if isinstance(item, WaypointItem):
                    item.setSelected(item.index == index)
        finally:
            self._selection_syncing = False
        self._update_waypoint_focus()

    def _set_selected_leg(self, leg: int | None) -> None:
        self._selected_leg = leg
        if self.route_line_item is not None:
            self.route_line_item.leg = leg
            self.route_line_item.update()

    def _leg_picked(self, leg: int | None) -> None:
        """The path was selected already, so this click is for the segment under it."""
        if leg is None or not 0 <= leg < len(self.route_points) - 1:
            return
        self._set_selected_leg(leg)
        self._load_steering_panel()
        self._show_steering_dock()
        self.status.showMessage(
            f"{self.active_path.name}: segment {leg + 1} to {leg + 2} selected · set its gear, or drag to move it", 6000)

    def _drag_route(self, leg: int | None, dx: float, dy: float, live: bool) -> None:
        """Move the whole path, or one segment with the waypoints at its ends."""
        if self._route_drag_from is None:
            self._route_drag_from = list(self.route_points)
        before = self._route_drag_from
        moving = range(len(before)) if leg is None else (leg, leg + 1)
        if len(before) != len(self.route_points) or max(moving) >= len(before):
            self._route_drag_from = None
            return
        for index in moving:
            x, y = before[index]
            self.route_points[index] = (x + dx, y + dy)
        self.active_path.clearance_summary = None
        self._clear_envelope()
        if live:
            # Keep the line that holds the mouse; redraw the rest when it is let go.
            self.route_line_item.set_points(self.route_points)
            for item in self.route_items:
                if isinstance(item, WaypointItem):
                    x, y = self.route_points[item.index]
                    item.setPos(x, -y)
                elif item is not self.route_line_item:
                    item.hide()
        else:
            self._route_drag_from = None
            self._render_route()
        self._queue_live_preview()
        self._preview_fast = live
        if not live:
            self._record_edit("Move path" if leg is None else "Move path segment")

    def _has_active_path(self) -> bool:
        return any(path.id == self.active_path_id for path in self.swept_paths)

    def _waypoint_selection_changed(self) -> None:
        try:
            tags = [item.data(1) for item in self.view.scene.selectedItems()]
        except RuntimeError:
            tags = []
        path_tag = next((t for t in tags if isinstance(t, str) and t.startswith("path:")), None)
        if path_tag is not None and path_tag[5:] != self.active_path_id:
            path_id = path_tag[5:]
            QTimer.singleShot(0, lambda: (self._activate_path(path_id), self._select_active_route()))
            return
        lot_tag = next((t for t in tags if isinstance(t, str) and t.startswith("parking:")), None)
        if lot_tag is not None and lot_tag[8:] != self._selected_lot_id:
            self._selected_lot_id = lot_tag[8:]
            QTimer.singleShot(0, self._render_parking)
        if self._selection_syncing or not self._has_active_path():
            return
        try:
            selected = [item for item in self.view.scene.selectedItems() if isinstance(item, WaypointItem)]
        except RuntimeError:
            return
        self._focused_waypoint = selected[0].index if len(selected) == 1 else None
        if path_tag is None or selected:
            self._set_selected_leg(None)
        self._update_waypoint_focus()

    def _build_steering_dock(self) -> None:
        self.steering_panel = SteeringControlsPanel(
            action_icon("direction-forward"), action_icon("direction-reverse")
        )
        self.steering_panel.fullStopToggled.connect(self._full_stop_toggled)
        self.steering_panel.gearChanged.connect(self._waypoint_gear_changed)
        self.steering_panel.steeringChanged.connect(self._waypoint_steering_changed)
        self.steering_panel.steeringReset.connect(self._waypoint_steering_reset)
        self.steering_panel.headingChanged.connect(lambda value: self._start_heading_changed(value, False))
        dock = QDockWidget("Steering controls", self)
        dock.setObjectName("steeringControlsDock")
        dock.setWidget(self.steering_panel)
        dock.setAllowedAreas(Qt.DockWidgetArea.LeftDockWidgetArea | Qt.DockWidgetArea.RightDockWidgetArea)
        dock.setFeatures(
            QDockWidget.DockWidgetFeature.DockWidgetMovable
            | QDockWidget.DockWidgetFeature.DockWidgetFloatable
            | QDockWidget.DockWidgetFeature.DockWidgetClosable
        )
        dock.setToolTip("Drag the title bar to move it · drop it on the right-hand column to dock it there")
        self.addDockWidget(Qt.DockWidgetArea.RightDockWidgetArea, dock)
        # Starts floating over the drawing; drag it onto the right column to dock it.
        dock.setFloating(True)
        dock.resize(330, 330)
        self.steering_dock = dock
        self._steering_dock_placed = False

    def _show_steering_dock(self) -> None:
        dock = self.steering_dock
        if dock.isFloating() and not self._steering_dock_placed and self.isVisible():
            corner = self.view.mapToGlobal(self.view.rect().topRight())
            dock.move(corner.x() - dock.width() - 24, corner.y() + 24)
            self._steering_dock_placed = True
        if not dock.isVisible() and self.pages.currentWidget() is self.view:
            dock.show()
        dock.raise_()

    def _driven_steer_at(self, index: int) -> float | None:
        """Road-wheel angle the simulation has when passing waypoint ``index``."""
        result = self.simulation_result
        if result is None or not result.steer_axle_path or not 0 <= index < len(self.route_points):
            return None
        if result.waypoint_poses:
            poses = self._waypoint_pose_indices()
            return result.steering_angles_deg[poses[index]] if index < len(poses) else None
        if index == len(self.route_points) - 1:
            return result.steering_angles_deg[-1]
        scale = self.units_spin.value()
        x, y = self.route_points[index]
        target = (x / scale, y / scale)
        nearest = min(range(len(result.steer_axle_path)),
                      key=lambda i: math.dist(result.steer_axle_path[i], target))
        return result.steering_angles_deg[nearest]

    def _load_steering_panel(self) -> None:
        index, count = self._focused_waypoint, len(self.route_points)
        leg = self._selected_leg
        if leg is not None and leg < len(self.active_path.reverse_segments):
            self.steering_panel.load_segment(leg, self.active_path.name, self.active_path.reverse_segments[leg])
            QTimer.singleShot(0, self._fit_pinned_steering)
            return
        if index is None or not 0 <= index < count:
            self.steering_panel.show_empty()
            QTimer.singleShot(0, self._fit_pinned_steering)
            return
        path = self.active_path
        if index == 0:
            role = "start"
        elif index == count - 1:
            role = "end"
        elif index in path.full_stops:
            role = "stop"
        else:
            role = "through"
        if index < len(path.reverse_segments):
            reverse = path.reverse_segments[index]
        else:
            reverse = bool(path.settings and path.settings.reverse)
        steer = {"start": path.start_steer_deg, "end": path.end_steer_deg,
                 "stop": path.full_stops.get(index), "through": path.pass_steer.get(index)}[role]
        self.steering_panel.load(WaypointSteering(
            index, count, path.name, role, reverse, steer, self._driven_steer_at(index),
            self.steering_limit_spin.value(),
            self._effective_start_heading() if role == "start" else None,
            parking=self._path_check() == PARKING_CHECK,
            arrives_reverse=index > 0 and path.reverse_segments[index - 1],
        ))
        QTimer.singleShot(0, self._fit_pinned_steering)

    def _update_waypoint_focus(self) -> None:
        if not hasattr(self, "steering_panel") or not self._has_active_path():
            return
        index, count = self._focused_waypoint, len(self.route_points)
        if index is not None and not 0 <= index < count:
            self._focused_waypoint = index = None
        self._render_protractor()
        self._render_waypoint_pose()
        self._load_steering_panel()
        if index is not None:
            self._show_steering_dock()
        self._select_tree_waypoint(index)

    def _apply_start_change(self, label: str, live: bool) -> None:
        self.active_path.clearance_summary = None
        self._clear_envelope()
        self._render_start_pose()
        self._render_waypoint_pose()
        self._queue_live_preview()
        self._preview_fast = live or self.view.drawing_mode
        if not live:
            self._record_edit(label)
            self._refresh_path_tree()

    def _start_heading_dragged(self, heading: float, live: bool) -> None:
        self.active_path.start_heading_deg = wrap_degrees(heading)
        self.steering_panel.set_heading(heading)
        self._apply_start_change("Rotate start vehicle", live)
        if live:
            self.status.showMessage(f"Start heading {wrap_degrees(heading):.1f}° · release to set")

    def _start_heading_changed(self, heading: float, live: bool) -> None:
        if not self.route_points:
            return
        self.active_path.start_heading_deg = wrap_degrees(heading)
        if self.protractor_item is not None:
            self.protractor_item.set_heading(heading)
        self._apply_start_change("Rotate start vehicle", live)

    def _start_steering_changed(self, value: float, live: bool) -> None:
        if not self.route_points:
            return
        path = self.active_path
        if path.start_heading_deg is None:
            path.start_heading_deg = self._effective_start_heading()
        path.start_steer_deg = value
        self._apply_start_change("Change start wheel turn", live)

    def _apply_waypoint_change(self, label: str, live: bool) -> None:
        self.active_path.clearance_summary = None
        self._clear_envelope()
        self._queue_live_preview()
        self._preview_fast = live or self.view.drawing_mode
        if not live:
            self._record_edit(label)
            self._refresh_path_tree()

    def _full_stop_toggled(self, stopped: bool) -> None:
        index, path = self._focused_waypoint, self.active_path
        if index is None or not 0 < index < len(path.points) - 1:
            self._load_steering_panel()
            return
        if stopped:
            path.full_stops.setdefault(index, path.pass_steer.pop(index, None))
        else:
            angle = path.full_stops.pop(index, None)
            if angle is not None and self._path_check() == PARKING_CHECK:
                path.pass_steer[index] = angle
        enforce_gears(path)
        self._render_route()
        self._apply_waypoint_change("Set full stop" if stopped else "Remove full stop", False)
        self.status.showMessage(
            f"Waypoint {index + 1}: full stop · choose the gear to set off in" if stopped
            else f"Waypoint {index + 1}: driven through in {'reverse' if path.reverse_segments[index] else 'forward'}"
        )

    def _waypoint_gear_changed(self, reverse: bool) -> None:
        """Set the gear of the selected segment, or from the selected waypoint on."""
        index, leg, path = self._focused_waypoint, self._selected_leg, self.active_path
        last = len(path.points) - 1
        if leg is not None and leg < len(path.reverse_segments):
            set_leg_gear(path, leg, reverse)
            message = f"Segment {leg + 1} to {leg + 2}: {'reverse' if reverse else 'forward'}"
        elif index is not None and (index < last or index == 0):
            if index < last:
                set_gear_from(path, index, reverse)
            message = f"Waypoint {index + 1}: sets off in {'reverse' if reverse else 'forward'}"
        else:
            return
        # The gear of the last segment is also the gear for the next one drawn.
        path.settings = replace(self._settings(), reverse=path.reverse_segments[-1] if path.reverse_segments else reverse)
        self._sync_direction_action()
        self._render_route()
        self._apply_waypoint_change("Change gear", False)
        self.status.showMessage(message)

    def _waypoint_steering_changed(self, value: float, live: bool) -> None:
        index, path = self._focused_waypoint, self.active_path
        if index is None or not path.points:
            return
        if index == 0:
            self._start_steering_changed(value, live)
            return
        if index == len(path.points) - 1:
            path.end_steer_deg = value
        elif index in path.full_stops:
            path.full_stops[index] = value
        elif self._path_check() == PARKING_CHECK:
            path.pass_steer[index] = value
        else:
            return
        self.steering_panel.steer_status.setText("Set by you")
        self.steering_panel.reset_button.setEnabled(True)
        self._apply_waypoint_change("Change wheel turn", live)

    def _waypoint_steering_reset(self) -> None:
        index, path = self._focused_waypoint, self.active_path
        if index is None:
            return
        if index == len(path.points) - 1 and index > 0:
            if path.end_steer_deg is None:
                return
            path.end_steer_deg = None
        elif path.full_stops.get(index) is not None:
            path.full_stops[index] = None
        elif index in path.pass_steer:
            del path.pass_steer[index]
        else:
            return
        self._apply_waypoint_change("Change wheel turn", False)
        self._load_steering_panel()

    # ---- Path parameters panel ----------------------------------------------------------

    def _build_path_tree(self) -> QWidget:
        panel = QWidget()
        layout = QVBoxLayout(panel)
        layout.setContentsMargins(10, 8, 10, 10)
        layout.setSpacing(6)
        self.path_tree = QTreeWidget()
        self.path_tree.setColumnCount(2)
        self.path_tree.setHeaderLabels(["Path / waypoint", "Details"])
        self.path_tree.setRootIsDecorated(True)
        self.path_tree.setUniformRowHeights(True)
        self.path_tree.setAlternatingRowColors(False)
        self.path_tree.setEditTriggers(
            QTreeWidget.EditTrigger.DoubleClicked | QTreeWidget.EditTrigger.EditKeyPressed
        )
        self.path_tree.header().setSectionResizeMode(0, QHeaderView.ResizeMode.ResizeToContents)
        self.path_tree.header().setStretchLastSection(True)
        self.path_tree.setStyleSheet(
            "QTreeWidget { background: #1b2023; border: 1px solid #455158; }"
            "QTreeWidget::item { padding: 3px 2px; }"
            "QTreeWidget::item:selected { background: #3d7165; color: #f1f4f2; }"
        )
        self.path_tree.setAccessibleName("Path waypoints")
        self.path_tree.itemChanged.connect(self._path_tree_item_changed)
        self.path_tree.currentItemChanged.connect(self._path_tree_current_changed)
        self.path_tree.itemExpanded.connect(lambda item: self._path_tree_expanded(item, True))
        self.path_tree.itemCollapsed.connect(lambda item: self._path_tree_expanded(item, False))
        layout.addWidget(self.path_tree, 1)
        hint = QLabel("Select a path to show its vehicle · double-click a name to rename it")
        hint.setWordWrap(True)
        hint.setStyleSheet("color: #838c92; font-size: 11px;")
        layout.addWidget(hint)
        return panel

    def _refresh_path_tree(self) -> None:
        if not hasattr(self, "path_tree"):
            return
        self._tree_syncing = True
        try:
            self.path_tree.clear()
            current = None
            for path in self.swept_paths:
                vehicle = self.vehicle_definitions.get(path.vehicle_id)
                item = QTreeWidgetItem([path.name, vehicle.name if vehicle else path.vehicle_id])
                item.setData(0, Qt.ItemDataRole.UserRole, ("path", path.id, -1))
                item.setFlags(item.flags() | Qt.ItemFlag.ItemIsEditable)
                item.setForeground(0, QColor(path.color))
                item.setToolTip(0, "Double-click to rename")
                item.setToolTip(1, vehicle.name if vehicle else "")
                if path.id == self.active_path_id:
                    font = item.font(0)
                    font.setBold(True)
                    item.setFont(0, font)
                    current = item
                count = len(path.points)
                for index, (x, y) in enumerate(path.points):
                    is_end = index == count - 1 and count >= 2
                    is_full_stop = index in path.full_stops
                    role = ("Start" if index == 0 else "End" if is_end
                            else "Full stop" if is_full_stop else "Waypoint")
                    details = [f"{x:.2f}, {y:.2f}"]
                    if index > 0 and index - 1 < len(path.reverse_segments):
                        details.insert(0, "Reverse" if path.reverse_segments[index - 1] else "Forward")
                    if index == 0 and path.start_heading_deg is not None:
                        details.append(f"{path.start_heading_deg:.1f}°")
                        details.append(f"wheels {path.start_steer_deg:+.1f}°")
                    if is_end and path.end_steer_deg is not None:
                        details.append(f"wheels {path.end_steer_deg:+.1f}°")
                    if is_full_stop:
                        if index < len(path.reverse_segments):
                            details.append("then " + ("reverse" if path.reverse_segments[index] else "forward"))
                        if path.full_stops[index] is not None:
                            details.append(f"wheels {path.full_stops[index]:+.1f}°")
                    elif index in path.pass_steer:
                        details.append(f"wheels {path.pass_steer[index]:+.1f}°")
                    child = QTreeWidgetItem([f"{index + 1} · {role}", " · ".join(details)])
                    child.setData(0, Qt.ItemDataRole.UserRole, ("waypoint", path.id, index))
                    if index == 0:
                        child.setForeground(0, QColor(START_WAYPOINT_COLOR))
                    elif is_end:
                        child.setForeground(0, QColor(END_WAYPOINT_COLOR))
                    elif is_full_stop:
                        child.setForeground(0, QColor(STOP_WAYPOINT_COLOR))
                    item.addChild(child)
                    if (path.id == self.active_path_id and index == self._focused_waypoint):
                        current = child
                self.path_tree.addTopLevelItem(item)
                item.setExpanded(path.id in self._expanded_paths or path.id == self.active_path_id)
            if current is not None:
                self.path_tree.setCurrentItem(current)
        finally:
            self._tree_syncing = False

    def _select_tree_waypoint(self, index: int | None) -> None:
        if not hasattr(self, "path_tree") or self._tree_syncing:
            return
        for row in range(self.path_tree.topLevelItemCount()):
            item = self.path_tree.topLevelItem(row)
            if item.data(0, Qt.ItemDataRole.UserRole)[1] != self.active_path_id:
                continue
            target = item.child(index) if index is not None and index < item.childCount() else item
            self._tree_syncing = True
            try:
                if index is not None:
                    item.setExpanded(True)
                self.path_tree.setCurrentItem(target)
            finally:
                self._tree_syncing = False
            return

    def _path_tree_expanded(self, item: QTreeWidgetItem, expanded: bool) -> None:
        if self._tree_syncing:
            return
        data = item.data(0, Qt.ItemDataRole.UserRole)
        if data and data[0] == "path":
            (self._expanded_paths.add if expanded else self._expanded_paths.discard)(data[1])

    def _path_tree_item_changed(self, item: QTreeWidgetItem, column: int) -> None:
        if self._tree_syncing or column != 0:
            return
        data = item.data(0, Qt.ItemDataRole.UserRole)
        if not data or data[0] != "path":
            return
        path = next((p for p in self.swept_paths if p.id == data[1]), None)
        name = item.text(0).strip()
        if path is None:
            return
        if not name or name == path.name:
            QTimer.singleShot(0, self._refresh_path_tree)
            return
        QTimer.singleShot(0, lambda: self._rename_path(path.id, name))

    @undoable("Rename path")
    def _rename_path(self, path_id: str, name: str) -> None:
        path = next((p for p in self.swept_paths if p.id == path_id), None)
        if path is None:
            return
        path.name = name
        self._refresh_path_picker()
        self._render_other_paths()
        self._update_waypoint_focus()

    def _path_tree_current_changed(self, current: QTreeWidgetItem | None, _previous: object) -> None:
        if self._tree_syncing or current is None:
            return
        data = current.data(0, Qt.ItemDataRole.UserRole)
        if not data:
            return
        kind, path_id, index = data
        QTimer.singleShot(0, lambda: self._activate_tree_entry(path_id, index if kind == "waypoint" else None))

    def _activate_tree_entry(self, path_id: str, index: int | None) -> None:
        if path_id != self.active_path_id:
            combo_index = self.path_combo.findData(path_id)
            if combo_index < 0:
                return
            self.path_combo.setCurrentIndex(combo_index)
        if index is not None and 0 <= index < len(self.route_points) and not self.view.drawing_mode:
            self._set_waypoint_focus(index)
            x, y = self.route_points[index]
            if not self.view.viewport().rect().contains(self.view.mapFromScene(QPointF(x, -y))):
                self.view.centerOn(QPointF(x, -y))
        elif index is None:
            self._set_waypoint_focus(None)


    def set_drawing_mode(self, enabled: bool) -> None:
        if enabled:
            self.finish_site_mode()
            self.cancel_pick_tool()
            self._stop_vehicle_station_mode()
            if self.view.placement_stage:
                self.cancel_vehicle_placement()
        self.view.drawing_mode = enabled
        self.finish_action.setEnabled(enabled)
        if enabled:
            self.view.setDragMode(QGraphicsView.DragMode.NoDrag)
            self.view.setFocus()
            path_name = (
                "steer-axle path"
                if self._selected_vehicle().id in self.vehicle_geometries
                else "body-centre path"
            )
            self.status.showMessage(
                f"Move the cursor to preview the next {path_name} point, then click to add it · "
                "Direction sets the gear for the next segment · Esc, double-click or Finish path to finish"
            )
        else:
            self._preview_generation += 1
            self._hover_point = None
            self._render_hover_cursor()
            self.view.setDragMode(QGraphicsView.DragMode.RubberBandDrag)
            self.status.showMessage("Path edit mode off · Drag nodes to edit · Middle-drag pans · Wheel zooms")
        self._update_export_state()
        if not enabled:
            self._queue_live_preview()

    @undoable("Add waypoint")
    def add_route_point(self, scene_x: float, scene_y: float) -> None:
        self._focused_waypoint = None
        self._hover_point = None
        self._render_hover_cursor()
        if self.route_points and math.dist(self.route_points[-1], (scene_x, scene_y)) < 1e-6:
            return
        if self.route_points:
            next_gear = bool(self.active_path.settings and self.active_path.settings.reverse)
            segments = self.active_path.reverse_segments
            if segments and segments[-1] != next_gear:
                # A gear change needs the vehicle to stop at the current last waypoint.
                self.active_path.full_stops.setdefault(
                    len(self.route_points) - 1, self.active_path.pass_steer.pop(len(self.route_points) - 1, None))
            segments.append(next_gear)
        self.route_points.append((scene_x, scene_y))
        self.active_path.clearance_summary = None
        self._clear_envelope()
        self._render_route()
        self._update_export_state()
        self.status.showMessage(f"{self._route_label()}: {len(self.route_points)} points")
        self._queue_live_preview()

    def continue_path(self) -> None:
        """Pick up a stopped path again: new clicks add waypoints after the last one."""
        if self.document is None or not self._has_active_path():
            return
        if not self.route_points:
            self.status.showMessage("Place the vehicle first (Path › Place vehicle), then add points", 5000)
            return
        if self.view.drawing_mode:
            self.status.showMessage("Already adding points · click to add the next waypoint", 4000)
            return
        self.cancel_sketch_tool()
        self.cancel_pick_tool()
        self.cancel_parking_lot()
        self._set_waypoint_focus(len(self.route_points) - 1)
        self.draw_action.setChecked(True)
        self.set_drawing_mode(True)
        log.info("Continue path %s from waypoint %d", self.active_path.name, len(self.route_points))
        self.status.showMessage(
            f"{self.active_path.name}: click to add the next waypoint after waypoint "
            f"{len(self.route_points)} · Enter or double-click to finish"
        )

    def arm_waypoint_insert(self) -> None:
        if self.view.drawing_mode or self.view.position_mode:
            self.status.showMessage("Finish the current drawing or position tool before inserting a waypoint")
            return
        if len(self.route_points) < 2:
            self.status.showMessage("Define a route before inserting a waypoint")
            return
        self.finish_site_mode()
        self.view.insert_waypoint_mode = True
        self.view.setCursor(Qt.CursorShape.CrossCursor)
        self.status.showMessage("Click a route segment to insert a waypoint · Esc to cancel")

    @undoable("Insert waypoint")
    def insert_route_point(self, x: float, y: float) -> None:
        points = self.route_points
        if len(points) < 2:
            return
        best_index, best_distance = 1, float("inf")
        for index, (start, end) in enumerate(zip(points, points[1:]), start=1):
            dx, dy = end[0] - start[0], end[1] - start[1]
            length_squared = dx * dx + dy * dy
            fraction = 0.0 if length_squared <= 1e-15 else max(
                0.0, min(1.0, ((x - start[0]) * dx + (y - start[1]) * dy) / length_squared)
            )
            projected = (start[0] + fraction * dx, start[1] + fraction * dy)
            distance = (x - projected[0]) ** 2 + (y - projected[1]) ** 2
            if distance < best_distance:
                best_index, best_distance = index, distance
        self.route_points.insert(best_index, (x, y))
        direction = (self.active_path.reverse_segments[best_index - 1]
                     if best_index - 1 < len(self.active_path.reverse_segments)
                     else bool(self.active_path.settings and self.active_path.settings.reverse))
        self.active_path.reverse_segments.insert(best_index - 1, direction)
        self.active_path.full_stops = shift_stops_for_insert(self.active_path.full_stops, best_index)
        self.active_path.pass_steer = shift_stops_for_insert(self.active_path.pass_steer, best_index)
        enforce_gears(self.active_path)
        self.active_path.clearance_summary = None
        self._clear_envelope()
        self._render_route()
        self._queue_live_preview()

    @undoable("Delete waypoints")
    def delete_selected_waypoints(self) -> None:
        selected = {
            item.index for item in self.view.scene.selectedItems()
            if isinstance(item, WaypointItem)
        }
        if not selected:
            return
        if len(self.route_points) - len(selected) < 2:
            self.status.showMessage("A route must retain at least two waypoints")
            return
        retained = [index for index in range(len(self.route_points)) if index not in selected]
        if 0 in selected:
            # The placed start pose belonged to the deleted first waypoint.
            self.active_path.start_heading_deg = None
            self.active_path.start_steer_deg = 0.0
        if len(self.route_points) - 1 in selected:
            self.active_path.end_steer_deg = None
        self._focused_waypoint = None
        old_directions = list(self.active_path.reverse_segments)
        self.route_points[:] = [self.route_points[index] for index in retained]
        self.active_path.reverse_segments[:] = [
            old_directions[start] if start < len(old_directions) else False
            for start, _end in zip(retained, retained[1:])
        ]
        self.active_path.full_stops = shift_stops_for_delete(self.active_path.full_stops, selected)
        self.active_path.pass_steer = shift_stops_for_delete(self.active_path.pass_steer, selected)
        enforce_gears(self.active_path)
        self.active_path.clearance_summary = None
        self._clear_envelope()
        self._render_route()
        self._queue_live_preview()

    def finish_route(self) -> None:
        if self.view.position_mode:
            self._stop_vehicle_station_mode()
            self.status.showMessage("Vehicle position placement finished")
            return
        self.preview_timer.stop()
        self.draw_action.setChecked(False)
        self.set_drawing_mode(False)
        if len(self.route_points) < 2:
            self.status.showMessage("Add at least two points to define a path")
        else:
            self._preview_generation += 1
            self._preview_show_errors = False
            self.calculate_envelope(show_errors=False)
            if self.simulation_result is None and self.envelope_geometry is None:
                self.status.showMessage(
                    f"{self._route_label()} complete · {len(self.route_points)} points"
                )

    @undoable("Remove last waypoint")
    def undo_route_point(self) -> None:
        if not self.route_points:
            return
        self.route_points.pop()
        if self.active_path.reverse_segments:
            self.active_path.reverse_segments.pop()
        if not self.route_points:
            self.active_path.start_heading_deg = None
            self.active_path.start_steer_deg = 0.0
        self.active_path.end_steer_deg = None
        enforce_gears(self.active_path)
        self._focused_waypoint = None
        self.active_path.clearance_summary = None
        self._clear_envelope()
        self._render_route()
        self._update_export_state()
        self.status.showMessage(f"{self._route_label()}: {len(self.route_points)} points")
        self._queue_live_preview()

    @undoable("Clear path")
    def clear_route(self) -> None:
        self.preview_timer.stop()
        self._preview_generation += 1
        self._hover_point = None
        self._render_hover_cursor()
        self.route_points.clear()
        self.active_path.reverse_segments.clear()
        self.active_path.clearance_summary = None
        self.active_path.vehicle_stations.clear()
        self.active_path.start_heading_deg = None
        self.active_path.start_steer_deg = 0.0
        self.active_path.end_steer_deg = None
        self.active_path.full_stops.clear()
        self.active_path.pass_steer.clear()
        self._focused_waypoint = None
        self._refresh_vehicle_station_list()
        self._clear_envelope()
        self.draw_action.setChecked(False)
        self.set_drawing_mode(False)
        self.preview_timer.stop()
        self._preview_generation += 1
        self._render_route()
        self._update_export_state()
        self.status.showMessage("Reference path cleared")

    def _clear_envelope(self, *, clear_record: bool = True) -> None:
        self.playback_timer.stop()
        self._playback_position = 0
        if hasattr(self, "playback_button"):
            self.playback_button.setText("Play route")
            self.playback_slider.setEnabled(False)
        for item in self.trace_items:
            self.view.scene.removeItem(item)
        self.trace_items.clear()
        self.position_items.clear()
        for item in self.envelope_items:
            self.view.scene.removeItem(item)
        self.envelope_items.clear()
        self.envelope_geometry = None
        self.simulation_result = None
        self._refresh_playback_scale()
        if clear_record:
            self.active_path.simulation_result = None
            self.active_path.envelope_geometry = None
        self._render_start_pose()
        self._render_waypoint_pose()

    def _render_route(self) -> None:
        line = self.route_line_item
        selected = (line is not None and line.isSelected() and line.data(1) == f"path:{self.active_path_id}")
        self._selection_syncing = True
        try:
            for item in self.route_items:
                self.view.scene.removeItem(item)
            self.route_items.clear()
            self.route_line_item = None
            if self._selected_leg is not None and self._selected_leg >= len(self.route_points) - 1:
                self._selected_leg = None
            if self.route_points:
                self._render_route_line()
                self.route_line_item.setSelected(selected)
                last = len(self.route_points) - 1
                for index, (x, y) in enumerate(self.route_points):
                    stop = index in self.active_path.full_stops
                    color = (START_WAYPOINT_COLOR if index == 0
                             else END_WAYPOINT_COLOR if index == last
                             else STOP_WAYPOINT_COLOR if stop
                             else self.active_path.color)
                    marker = WaypointItem(index, (x, y), color, self._move_waypoint)
                    if index == 0:
                        marker.setToolTip("Start waypoint · drag to move · select to rotate the vehicle")
                    elif index == last:
                        marker.setToolTip("End waypoint · drag to move · select for steering controls")
                    elif stop:
                        marker.setRect(-8, -8, 16, 16)
                        marker.setToolTip(f"Waypoint {index + 1} · full stop · select for steering controls")
                    else:
                        marker.setToolTip(f"Waypoint {index + 1} · drag to move · select for steering controls")
                    self.view.scene.addItem(marker)
                    self.route_items.append(marker)
                    if index == self._focused_waypoint:
                        marker.setSelected(True)
        finally:
            self._selection_syncing = False
        self._render_start_pose()
        self._render_waypoint_pose()
        self._update_waypoint_focus()
        self._refresh_path_tree()

    def _render_route_line(self) -> None:
        if self.route_line_item is not None:
            self.view.scene.removeItem(self.route_line_item)
            if self.route_line_item in self.route_items:
                self.route_items.remove(self.route_line_item)
        if not self.route_points:
            self.route_line_item = None
            return
        pen = QPen(QColor(self.active_path.color))
        pen.setCosmetic(True)
        pen.setWidthF(2.5)
        line_item = RouteLineItem(self.route_points, f"path:{self.active_path_id}", self._selected_leg,
                                  self._leg_picked, self._drag_route)
        line_item.setPen(pen)
        line_item.setZValue(100)
        line_item.setToolTip(f"{self.active_path.name} · click to select it, click again for one segment · "
                             "drag what is selected · right-click for options")
        self.view.scene.addItem(line_item)
        self.route_items.append(line_item)
        self.route_line_item = line_item
        for index, (start, end) in enumerate(zip(self.route_points, self.route_points[1:])):
            dx, dy = end[0] - start[0], end[1] - start[1]
            length = math.hypot(dx, dy)
            if length <= 1e-9:
                continue
            reverse = index < len(self.active_path.reverse_segments) and self.active_path.reverse_segments[index]
            # Gear arrows sit at each leg midpoint; the reverse arrow points
            # opposite the chronological route direction.
            sign = 1.0
            ux, uy = sign * dx / length, -sign * dy / length
            nx, ny = -uy, ux
            size = min(length * 0.16, max(0.35, length * 0.035))
            mx, my = (start[0] + end[0]) / 2, -(start[1] + end[1]) / 2
            triangle = QPolygonF([
                QPointF(mx + ux * size, my + uy * size),
                QPointF(mx - ux * size * 0.6 + nx * size * 0.55,
                        my - uy * size * 0.6 + ny * size * 0.55),
                QPointF(mx - ux * size * 0.6 - nx * size * 0.55,
                        my - uy * size * 0.6 - ny * size * 0.55),
            ])
            arrow = QGraphicsPolygonItem(triangle)
            arrow.setPen(QPen(QColor("#f0b64f" if reverse else self.active_path.color), 0))
            arrow.setBrush(QBrush(QColor("#f0b64f" if reverse else self.active_path.color)))
            arrow.setZValue(101)
            arrow.setToolTip("Reverse travel" if reverse else "Forward travel")
            self.view.scene.addItem(arrow)
            self.route_items.append(arrow)

    def _move_waypoint(self, index: int, x: float, y: float, live: bool) -> None:
        if not 0 <= index < len(self.route_points):
            return
        self.route_points[index] = (x, y)
        self.active_path.clearance_summary = None
        self._clear_envelope()
        if live:
            self._render_route_line()
            if index == 0 and self.protractor_item is not None:
                self.protractor_item.setPos(x, -y)
        else:
            self._render_route()
        self._queue_live_preview()
        self._preview_fast = live
        if not live:
            self._record_edit("Move waypoint")

    def _render_other_paths(self) -> None:
        for item in self.other_path_items:
            self.view.scene.removeItem(item)
        self.other_path_items.clear()
        for path_document in self.swept_paths:
            if path_document.id == self.active_path_id:
                continue
            if path_document.envelope_geometry is not None:
                swept_shape = QPainterPath()
                for polygon in polygons(path_document.envelope_geometry):
                    self._add_ring(swept_shape, polygon.exterior.coords)
                    for interior in polygon.interiors:
                        self._add_ring(swept_shape, interior.coords)
                color = QColor(109, 186, 114, 42)
                envelope_item = QGraphicsPathItem(swept_shape)
                envelope_item.setPen(QPen(QColor("#6dba72"), 0))
                envelope_item.setBrush(QBrush(color))
                envelope_item.setZValue(15)
                self.view.scene.addItem(envelope_item)
                self._tag_display_item(envelope_item, "outside")
                self.other_path_items.append(envelope_item)
            if path_document.points:
                path = QPainterPath()
                path.moveTo(path_document.points[0][0], -path_document.points[0][1])
                for x, y in path_document.points[1:]:
                    path.lineTo(x, -y)
                pen = QPen(QColor(path_document.color))
                pen.setCosmetic(True)
                pen.setWidthF(1.8)
                pen.setStyle(Qt.PenStyle.DashLine)
                route_item = HitPathItem(path, f"path:{path_document.id}")
                route_item.setPen(pen)
                route_item.setZValue(25)
                route_item.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsSelectable)
                route_item.setToolTip(f"{path_document.name} · click to make it the active path")
                self.view.scene.addItem(route_item)
                self.other_path_items.append(route_item)
                for point_index, (x, y) in enumerate(path_document.points):
                    node = QGraphicsEllipseItem(-4, -4, 8, 8)
                    node.setPos(x, -y)
                    node.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
                    node.setBrush(QColor(path_document.color))
                    node.setPen(QPen(QColor("#202326"), 1))
                    node.setZValue(26)
                    node.setToolTip(f"{path_document.name} · node {point_index + 1}")
                    self.view.scene.addItem(node)
                    self.other_path_items.append(node)
                label = QGraphicsSimpleTextItem(
                    self.vehicle_definitions[path_document.vehicle_id].name
                )
                label.setBrush(QColor(path_document.color))
                label.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
                label.setPos(path_document.points[0][0], -path_document.points[0][1])
                label.setZValue(27)
                label.setToolTip(path_document.name)
                self.view.scene.addItem(label)
                self.other_path_items.append(label)

    def _render_hover_cursor(self) -> None:
        for item in self.hover_items:
            self.view.scene.removeItem(item)
        self.hover_items.clear()
        if not self.view.drawing_mode or self._hover_point is None:
            return

        x, y = self._hover_point
        if self.route_points:
            path = QPainterPath()
            last_x, last_y = self.route_points[-1]
            path.moveTo(last_x, -last_y)
            path.lineTo(x, -y)
            next_reverse = bool(self.active_path.settings and self.active_path.settings.reverse)
            pen = QPen(QColor("#f0b64f" if next_reverse else "#9eaaa6"))
            pen.setCosmetic(True)
            pen.setWidthF(1.4)
            pen.setStyle(Qt.PenStyle.DashLine)
            segment = QGraphicsPathItem(path)
            segment.setPen(pen)
            segment.setZValue(102)
            self.view.scene.addItem(segment)
            self.hover_items.append(segment)

        half = 9.0
        cross = QPainterPath()
        cross.moveTo(-half, -half)
        cross.lineTo(half, half)
        cross.moveTo(-half, half)
        cross.lineTo(half, -half)
        color = {
            "valid": "#238b70",
            "invalid": "#d94740",
            "pending": "#c69332",
        }.get(self._preview_validity, "#c69332")
        pen = QPen(QColor(color))
        pen.setCosmetic(True)
        pen.setWidthF(2.6)
        marker = QGraphicsPathItem(cross)
        marker.setPos(x, -y)
        marker.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
        marker.setPen(pen)
        marker.setZValue(110)
        marker.setToolTip(
            "Candidate path point · "
            + ("physically unreachable" if self._preview_validity == "invalid" else self._preview_validity)
        )
        self.view.scene.addItem(marker)
        self.hover_items.append(marker)

    def calculate_envelope(
        self, _checked: bool = False, *, show_errors: bool = True
    ) -> None:
        route = self._current_preview_route()
        if len(route) < 2:
            return
        vehicle = self._selected_vehicle()
        geometry = self.vehicle_geometries.get(vehicle.id)
        if geometry is None and not vehicle.supports_preview:
            message = "Configure the unit, axle and coupling geometry for this combination first."
            if show_errors:
                QMessageBox.information(self, "Vehicle geometry needed", message)
            else:
                self.status.showMessage(f"Preview unavailable · {message}")
            return
        self.preview_timer.stop()
        self._preview_generation += 1
        self._preview_show_errors = show_errors
        self._preview_fast = False
        self._start_preview(route, self._preview_generation, fast_preview=False)

    def _start_preview(
        self,
        route: list[tuple[float, float]],
        token: int,
        *,
        fast_preview: bool,
    ) -> None:
        if self._preview_running:
            return
        vehicle = self._selected_vehicle()
        geometry = self.vehicle_geometries.get(vehicle.id)
        if geometry is None and not vehicle.supports_preview:
            self._preview_validity = "invalid"
            self._render_hover_cursor()
            self.status.showMessage("Preview unavailable · vehicle geometry is required")
            return
        scale = self.units_spin.value()
        self._clear_envelope()
        directions = list(self.active_path.reverse_segments)
        pose = PathPose.of(self.active_path)
        if len(route) > len(self.route_points):
            next_gear = bool(self.active_path.settings and self.active_path.settings.reverse)
            last = len(self.route_points) - 1
            if directions and directions[-1] != next_gear and last > 0:
                # Changing gear for the next leg stops the vehicle at the last waypoint.
                stops = dict(self.active_path.full_stops)
                stops.setdefault(last, None)
                pose = replace(pose, full_stops=tuple(sorted(stops.items())))
            directions.append(next_gear)
        worker = _PreviewWorker(
            token, route, geometry, self._settings(), scale, fast_preview, directions, pose,
        )
        worker.signals.finished.connect(self._preview_completed)
        self._preview_running = True
        self._update_export_state()
        self.preview_pool.start(worker)

    def _preview_completed(self, token: int, payload: object, error: str) -> None:
        self._preview_running = False
        self._update_export_state()
        if token != self._preview_generation:
            if len(self._current_preview_route()) >= 2:
                self.preview_timer.start(0)
                self._update_export_state()
            return

        if error:
            self._clearance_pending = False
            self._clear_envelope()
            self._preview_validity = "invalid"
            self._render_hover_cursor()
            self.status.showMessage(f"Candidate path is unreachable · {error}")
            if self._preview_show_errors:
                QMessageBox.warning(self, "Could not calculate preview", error)
        else:
            result, envelope = payload
            self.envelope_geometry = envelope
            self.active_path.detailed = not self._preview_fast
            self.active_path.simulation_result = result
            self.active_path.envelope_geometry = envelope
            self.active_path.simulation_scale = self.units_spin.value()
            self._render_envelope(envelope)
            if result is None:
                self.simulation_result = None
                self.playback_slider.setEnabled(False)
                vehicle = self._selected_vehicle()
                self.status.showMessage(
                    f"Rigid-body footprint preview · {vehicle.name} · "
                    f"{self.length_spin.value():.2f} m × {self.width_spin.value():.2f} m"
                )
                self._preview_validity = "valid"
            else:
                self.simulation_result = result
                self.playback_slider.setEnabled(True)
                self.playback_slider.setValue(0)
                self.simulation_scale = self.units_spin.value()
                geometry = self.vehicle_geometries[self._selected_vehicle().id]
                self._render_simulation_traces(result, geometry, self.simulation_scale)
                self._render_current_vehicle(result, geometry, self.simulation_scale)
                max_steer = max(abs(value) for value in result.steering_angles_deg)
                max_wheel_steer = max(
                    (abs(angle) for pair in result.front_wheel_angles_deg for angle in pair),
                    default=0.0,
                )
                max_offtracking = max(result.offtracking_by_axle_m.values(), default=0.0)
                reachable = (
                    result.path_complete
                    and not result.steering_rate_saturated
                    and result.maximum_articulation_deg <= geometry.max_articulation_deg
                    and result.maximum_path_error_m <= max(0.5, self.corner_radius_spin.value() * 0.1)
                )
                self._preview_validity = "valid" if reachable else "invalid"
                state = "" if reachable else " · candidate exceeds steering/path limits"
                if result.note:
                    state = f" · {result.note}"
                elif not result.path_complete and any(self.active_path.reverse_segments):
                    state = (" · the vehicle lost the path on a reverse leg: reversing is only "
                             "tracked on straight or gently curved legs")
                elif not result.path_complete:
                    missed = math.dist(result.steer_axle_path[-1], result.target_steer_axle_path[-1])
                    state = (f" · the vehicle misses a stop by {missed:.2f} m and ends there: "
                             "give it a longer leg or a wider turn")
                route_gears = list(self.active_path.reverse_segments)
                if self.view.drawing_mode:
                    route_gears.append(bool(self.active_path.settings and self.active_path.settings.reverse))
                gear_label = (
                    "Mixed travel directions" if len(set(route_gears)) > 1
                    else "Reverse" if route_gears and route_gears[0]
                    else "Forward"
                )
                self.status.showMessage(
                    f"{'Fast live preview' if self._preview_fast else 'Detailed preview'} · {geometry.name} · "
                    f"{gear_label} · "
                    f"max wheel steer {max_wheel_steer:.1f}° (centre {max_steer:.1f}°) · "
                    f"axle off-tracking {max_offtracking:.2f} m · "
                    f"articulation {result.maximum_articulation_deg:.1f}° · "
                    f"{'dry steering' if result.dry_steering else f'steering rate {result.max_steering_rate_deg_s:.1f}°/s'} · "
                    f"target path error {result.maximum_path_error_m:.2f} m{state}"
                )
            self._render_hover_cursor()
            self._render_start_pose()
            self._render_waypoint_pose()
            if self._focused_waypoint is not None and not self.steering_panel.steering.slider.isSliderDown():
                # Refresh the as-driven wheel angle shown for the selected waypoint.
                self._load_steering_panel()
            if self._clearance_pending:
                self._run_clearance_check()

        if token != self._preview_generation and len(self._current_preview_route()) >= 2:
            self.preview_timer.start(0)
            self._update_export_state()

    def _render_simulation_traces(
        self, result: SimulationResult, geometry: CombinationGeometry, scale: float
    ) -> None:
        colors = ("#f2f4f5", "#c9d0d5", "#aeb7be", "#e3e7eb")

        def add_trace(
            points: Sequence[tuple[float, float]],
            color: str,
            width: float,
            *,
            dashed: bool = False,
            group: str = "vehicle",
        ) -> None:
            if len(points) < 2:
                return
            if len(points) > 1000:
                stride = math.ceil((len(points) - 1) / 999)
                reduced = list(points[::stride])
                if reduced[-1] != points[-1]:
                    reduced.append(points[-1])
                points = reduced
            path = QPainterPath()
            path.moveTo(points[0][0] * scale, -points[0][1] * scale)
            for x, y in points[1:]:
                path.lineTo(x * scale, -y * scale)
            pen = QPen(QColor(color))
            pen.setCosmetic(True)
            pen.setWidthF(width)
            if dashed:
                pen.setStyle(Qt.PenStyle.DashLine)
            item = QGraphicsPathItem(path)
            item.setPen(pen)
            item.setZValue(40)
            self.view.scene.addItem(item)
            self._tag_display_item(item, group)
            self.trace_items.append(item)

        # Show the target path in coral and the rate-limited actual path in a bright neutral.
        add_trace(result.target_steer_axle_path, "#f28583", 2.0, dashed=True)
        add_trace(result.steer_axle_path, "#e3e7eb", 2.4)
        for unit_index, unit in enumerate(result.units):
            color = colors[unit_index % len(colors)]
            unit_geometry = geometry.units[unit_index]
            for longitudinal in (
                unit_geometry.front_extent_m,
                -unit_geometry.rear_extent_m,
            ):
                for side in (-1, 1):
                    edge = []
                    for reference, heading in zip(
                        unit.reference_points, unit.headings_rad
                    ):
                        forward = (math.cos(heading), math.sin(heading))
                        normal = (-math.sin(heading), math.cos(heading))
                        edge.append(
                            (
                                reference[0] + forward[0] * longitudinal + normal[0] * side * unit_geometry.width_m / 2,
                                reference[1] + forward[1] * longitudinal + normal[1] * side * unit_geometry.width_m / 2,
                            )
                        )
                    add_trace(edge, color, 1.0)
            for axle_path in unit.axle_traces.values():
                add_trace(axle_path, color, 1.3)
            for wheel_path in unit.wheel_traces.values():
                add_trace(wheel_path, "#e24a4a", 0.8, group="wheel")

    def _tag_display_item(self, item: QGraphicsItem, group: str) -> None:
        item.setData(0, group)
        checkbox = {
            "outside": self.outside_visible,
            "vehicle": self.vehicle_visible,
            "wheel": self.wheels_visible,
        }[group]
        item.setVisible(checkbox.isChecked())

    def _render_current_vehicle(
        self, result: SimulationResult, geometry: CombinationGeometry, scale: float
    ) -> None:
        self._render_travel_positions(result, geometry, scale)

    def _render_travel_positions(
        self, result: SimulationResult, geometry: CombinationGeometry, scale: float,
        *, playback: tuple[float, tuple[float, float] | None] | None = None,
    ) -> None:
        kind, selected_station = self._selection_target()
        if kind != "station":
            selected_station = None
        self._selection_syncing = True
        for item in self.position_items:
            self.view.scene.removeItem(item)
            if item in self.trace_items:
                self.trace_items.remove(item)
        self.position_items.clear()
        self._selection_syncing = False
        if not result.units or not result.steer_axle_path:
            return

        last_index = len(result.steer_axle_path) - 1
        positions: list[tuple[float, str, tuple[float, float] | None, int | None]] = []
        if self.show_start_position.isChecked():
            positions.append((0, "Start", None, None))
        if self.show_end_position.isChecked():
            positions.append((last_index, "End", None, None))
        for station_index, fraction in enumerate(self.active_path.vehicle_stations, start=1):
            positions.append((position_on_route(result, fraction), f"Position {station_index}",
                              route_pose(result, fraction).wheel_angles, station_index - 1))
        if playback is not None:
            positions.append((min(float(last_index), playback[0]), "Playback", playback[1], None))

        vehicle_name = self.vehicle_definitions[self.active_path.vehicle_id].name
        lead_trajectory = result.units[0]
        for pose_index, position_name, wheel_override, station in positions:
            if isinstance(pose_index, float):
                # Playback and placed vehicles stand between two poses.
                poses = interpolated_poses(result, pose_index)
                pose_index = min(last_index, int(round(pose_index)))
            else:
                poses = [
                    (trajectory.reference_points[pose_index], trajectory.headings_rad[pose_index])
                    for trajectory in result.units
                ]
            direction = motion_direction(
                lead_trajectory.reference_points, lead_trajectory.headings_rad, pose_index
            )
            wheel_angles = wheel_override or result.front_wheel_angles_deg[pose_index]
            pairs = combination_items(
                geometry, poses, wheel_angles, scale, direction=direction,
                tooltip=position_name,
            )
            if station is not None:
                bodies = [item for item, _kind in pairs if item.zValue() == VEHICLE_BODY_Z]
                pairs += [(self._station_hit_area(body, station), "vehicle") for body in bodies]
            for item, kind in pairs:
                self.view.scene.addItem(item)
                self._tag_display_item(item, kind)
                self.trace_items.append(item)
                self.position_items.append(item)

            lead, (start_reference, start_heading) = geometry.units[0], poses[0]
            center_offset = (lead.front_extent_m - lead.rear_extent_m) / 2
            label_x = (start_reference[0] + math.cos(start_heading) * center_offset) * scale
            label_y = -(start_reference[1] + math.sin(start_heading) * center_offset) * scale
            label_text = f"{position_name} · {vehicle_name}" if position_name == "Start" else position_name
            label = QGraphicsSimpleTextItem(label_text)
            label.setBrush(QColor("#f2f4f5"))
            label.setFont(QFont("Segoe UI", 8, QFont.Weight.DemiBold))
            label.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIgnoresTransformations)
            bounds = label.boundingRect()
            # The label ignores zoom, so offset it in screen pixels, beside the body.
            label.setTransform(QTransform.fromTranslate(-bounds.width() / 2, bounds.height() * 0.9))
            label.setPos(label_x, label_y)
            label.setZValue(65)
            label.setToolTip(f"{self.active_path.name} · {label_text}")
            self.view.scene.addItem(label)
            self._tag_display_item(label, "vehicle")
            self.trace_items.append(label)
            self.position_items.append(label)
        self._render_waypoint_pose(hidden=playback is not None)
        if selected_station is not None:
            self._select_station(int(selected_station))
        if playback is None:
            self._refresh_playback_scale()

    @staticmethod
    def _station_hit_area(body: QGraphicsPathItem, index: int) -> HitPathItem:
        """A clear shape over a vehicle placed on the route, to click and select it.

        It lies above the route line, which would otherwise take the clicks.
        """
        item = HitPathItem(body.path(), f"station:{index}")
        item.setPen(QPen(Qt.PenStyle.NoPen))
        item.setBrush(QColor(0, 0, 0, 1))
        item.setZValue(100.5)
        item.setFlag(QGraphicsItem.GraphicsItemFlag.ItemIsSelectable)
        item.setToolTip(f"{body.toolTip()} · click to select, Delete to remove")
        return item

    # ---- Vehicle at the selected waypoint ------------------------------------------

    def _waypoint_pose_indices(self) -> list[int]:
        """Simulation pose index where the vehicle stands at each waypoint.

        Waypoints are matched to the steer-axle path in route order. At a full
        stop the path holds the same point twice; the later one is the pose the
        vehicle sets off with, wheels already turned for the next leg.
        """
        result = self.simulation_result
        key = (id(result), tuple(self.route_points), self.units_spin.value(),
               tuple(sorted(self.active_path.full_stops)))
        if self._waypoint_pose_cache and self._waypoint_pose_cache[0] == key:
            return self._waypoint_pose_cache[1]
        path_points = result.steer_axle_path if result is not None else []
        if result is not None and result.waypoint_poses:
            indices = []
            for pose in result.waypoint_poses[:len(self.route_points)]:
                standing = pose + 1 < len(path_points) and math.dist(path_points[pose], path_points[pose + 1]) < 1e-9
                indices.append(pose + 1 if standing and pose else pose)
            self._waypoint_pose_cache = (key, indices)
            return indices
        scale = self.units_spin.value()
        indices: list[int] = []
        cursor = 0
        last = len(path_points) - 1
        # Full stops are where the steer-axle path repeats a point; match them
        # to the stop waypoints in order (the pose after is the one it sets off with).
        repeats = [i + 1 for i in range(last) if math.dist(path_points[i], path_points[i + 1]) < 1e-9]
        stop_orders = sorted(i for i in self.active_path.full_stops if 0 < i < len(self.route_points) - 1)
        stop_pose = dict(zip(stop_orders, repeats)) if len(repeats) == len(stop_orders) else {}
        for order, (x, y) in enumerate(self.route_points):
            if last < 0:
                break
            if order == 0:
                best = 0
            elif order == len(self.route_points) - 1:
                best = last
            elif order in stop_pose:
                best = stop_pose[order]
            else:
                target = (x / scale, y / scale)
                distances = [math.dist(path_points[i], target) for i in range(cursor, last + 1)]
                nearest = min(distances)
                best = cursor + distances.index(nearest)
                while best + 1 <= last and math.dist(path_points[best + 1], target) <= nearest + 1e-6:
                    best += 1
            indices.append(best)
            cursor = best
        self._waypoint_pose_cache = (key, indices)
        return indices

    def _render_waypoint_pose(self, *, hidden: bool = False) -> None:
        if not hasattr(self, "waypoint_pose_items"):
            return
        for item in self.waypoint_pose_items:
            if item.scene() is self.view.scene:
                self.view.scene.removeItem(item)
        self.waypoint_pose_items.clear()
        index = self._focused_waypoint
        if hidden or index is None or not self._has_active_path() or not 0 <= index < len(self.route_points):
            return
        path = self.active_path
        result = self.simulation_result
        geometry = self.vehicle_geometries.get(path.vehicle_id)
        name = f"Waypoint {index + 1}"
        if result is not None and result.units and geometry is not None:
            indices = self._waypoint_pose_indices()
            if index >= len(indices):
                return
            pose_index = indices[index]
            poses = [(unit.reference_points[pose_index], unit.headings_rad[pose_index]) for unit in result.units]
            lead = result.units[0]
            direction = motion_direction(lead.reference_points, lead.headings_rad, pose_index)
            pairs = combination_items(
                geometry, poses, result.front_wheel_angles_deg[pose_index], self.simulation_scale,
                direction=direction, outline=SELECTED_POSE_COLOR, tooltip=name, z=66,
            )
            for item, kind in pairs:
                self.view.scene.addItem(item)
                self._tag_display_item(item, kind)
                self.waypoint_pose_items.append(item)
            return
        if index == 0:
            return  # The placed start vehicle is already drawn.
        # Before the route has been driven: stand on the incoming segment.
        (x0, y0), (x1, y1) = self.route_points[index - 1], self.route_points[index]
        if math.hypot(x1 - x0, y1 - y0) < 1e-9:
            return
        reverse = index - 1 < len(path.reverse_segments) and path.reverse_segments[index - 1]
        heading = math.degrees(math.atan2(y1 - y0, x1 - x0)) + (180.0 if reverse else 0.0)
        steer = path.full_stops.get(index) or 0.0
        _, size = self._vehicle_shape(path.vehicle_id, active=True)
        if reverse and geometry is not None and self._path_check() == PARKING_CHECK:
            # Reversing, the rear axle stands on the waypoint.
            reach = geometry.steer_axle_m * self.units_spin.value()
            x1 += reach * math.cos(math.radians(heading))
            y1 += reach * math.sin(math.radians(heading))
        for item in static_vehicle_items(
            geometry, (x1, y1), heading, steer, self.units_spin.value(), rigid_size=size,
            direction=-1.0 if reverse else 1.0, outline=SELECTED_POSE_COLOR,
        ):
            self.view.scene.addItem(item)
            self.waypoint_pose_items.append(item)

    def _render_envelope(self, geometry: object) -> None:
        path = QPainterPath()
        path.setFillRule(Qt.FillRule.OddEvenFill)
        for polygon in polygons(geometry):
            self._add_ring(path, polygon.exterior.coords)
            for interior in polygon.interiors:
                self._add_ring(path, interior.coords)

        envelope = QGraphicsPathItem(path)
        envelope.setPen(QPen(QColor("#6dba72"), 0))
        envelope.setBrush(QBrush(QColor(109, 186, 114, 76)))
        envelope.setZValue(50)
        self.view.scene.addItem(envelope)
        self._tag_display_item(envelope, "outside")
        self.envelope_items.append(envelope)

    @staticmethod
    def _add_ring(path: QPainterPath, coordinates: object) -> None:
        points = list(coordinates)
        if len(points) < 4:
            return
        first = points[0]
        path.moveTo(float(first[0]), -float(first[1]))
        for point in points[1:-1]:
            path.lineTo(float(point[0]), -float(point[1]))
        path.closeSubpath()

    def _update_export_state(self) -> None:
        has_path = (
            self.document is not None
            and any(len(path.points) >= 2 for path in self.swept_paths)
            and not self.view.drawing_mode
            and not self._preview_running
            and not self.preview_timer.isActive()
        )
        self.project_action.setEnabled(self.document is not None)
        self.project_as_action.setEnabled(self.document is not None)
        self.export_action.setEnabled(has_path)
        self.save_copy_action.setEnabled(has_path)
        vehicle = self._selected_vehicle()
        can_calculate = (
            self.document is not None
            and len(self.route_points) >= 2
            and not self.view.drawing_mode
            and not self._preview_running
            and not self.preview_timer.isActive()
            and (
                vehicle.supports_preview or vehicle.id in self.vehicle_geometries
            )
        )
        self.calculate_action.setEnabled(can_calculate)

    def _save_route(self, target: str, include_base: bool) -> None:
        if self.drawing_path and Path(target).resolve() == self.drawing_path.resolve():
            raise ValueError("Choose a new output file so the source drawing is preserved.")
        if include_base and self.drawing_path:
            output = read_dxf(self._background_file or self.drawing_path)
        else:
            output = ezdxf.new("R2010")
            if self.document is not None:
                # Same units and origin as the underlay, so it lands on it when imported.
                source = self.document.header
                output.units = int(source.get("$INSUNITS", 0) or 0) or self._unit_code(self.units_spin.value())
                for name in ("$MEASUREMENT", "$INSBASE"):
                    if name in source:
                        output.header[name] = source[name]

        modelspace = output.modelspace()
        for path_index, path_document in enumerate(self.swept_paths, start=1):
            if len(path_document.points) >= 2:
                vehicle = self.vehicle_definitions[path_document.vehicle_id]
                geometry = self.vehicle_geometries.get(vehicle.id)
                if (path_document.envelope_geometry is None or not path_document.detailed) and (
                    geometry or vehicle.supports_preview
                ):
                    settings = self._settings() if path_document is self.active_path else path_document.settings
                    path_document.simulation_result, path_document.envelope_geometry = calculate_path(
                        path_document.points, geometry, settings, self.units_spin.value(), False,
                        path_document.reverse_segments, PathPose.of(path_document),
                    )
                    path_document.simulation_scale = self.units_spin.value()
                    path_document.detailed = True
                self._write_path_dxf(modelspace, output, path_document, path_index)
        if not (include_base and self.drawing_path):
            # A new file has no extents of its own, and importers read them.
            extents = dxf_extents(modelspace, fast=True)
            if extents.has_data:
                modelspace.reset_extents(extents.extmin, extents.extmax)
        output.saveas(target)

    def _write_path_dxf(
        self, modelspace: object, output: object, path_document: SweptPathDocument, index: int
    ) -> None:
        scale = path_document.simulation_scale
        prefix = f"OASP_P{index}"
        path_layer = f"OASP-Vehicle-P{index}-Steer"
        node_layer = f"{prefix}_NODES"
        outside_layer = f"OASP-Outside-P{index}"
        colors = (1, 4, 30, 6, 3, 5)
        layer_color = colors[(index - 1) % len(colors)]

        def ensure_layer(
            name: str,
            color: int,
            lineweight: int | None = None,
            visibility_group: str | None = None,
        ) -> None:
            if name not in output.layers:
                attrs: dict[str, object] = {"color": color}
                if lineweight is not None:
                    attrs["lineweight"] = lineweight
                output.layers.new(name, dxfattribs=attrs)
            if visibility_group is not None:
                checkbox = {
                    "outside": self.outside_visible,
                    "vehicle": self.vehicle_visible,
                    "wheel": self.wheels_visible,
                }[visibility_group]
                layer = output.layers.get(name)
                layer.on() if checkbox.isChecked() else layer.off()

        ensure_layer(path_layer, 7, 35, "vehicle")
        ensure_layer(node_layer, layer_color)
        ensure_layer(outside_layer, 3, 25, "outside")
        result = path_document.simulation_result
        steer_points = (
            [(x * scale, y * scale) for x, y in result.target_steer_axle_path]
            if result is not None
            else path_document.points
        )
        modelspace.add_lwpolyline(steer_points, dxfattribs={"layer": path_layer})
        if result is not None:
            actual_layer = f"OASP-Vehicle-P{index}-Actual-Steer"
            ensure_layer(actual_layer, 7, visibility_group="vehicle")
            modelspace.add_lwpolyline(
                [(x * scale, y * scale) for x, y in result.steer_axle_path],
                dxfattribs={"layer": actual_layer},
            )
        for x, y in path_document.points:
            modelspace.add_circle(
                (x, y), radius=max(0.15 * scale, 0.05), dxfattribs={"layer": node_layer}
            )
        direction_layers = {False: f"{prefix}_DIRECTION_FORWARD", True: f"{prefix}_DIRECTION_REVERSE"}
        ensure_layer(direction_layers[False], 4)
        ensure_layer(direction_layers[True], 30)
        for segment_index, (start, end) in enumerate(zip(path_document.points, path_document.points[1:])):
            dx, dy = end[0] - start[0], end[1] - start[1]
            length = math.hypot(dx, dy)
            if length <= 1e-9:
                continue
            gear_reverse = (
                path_document.reverse_segments[segment_index]
                if segment_index < len(path_document.reverse_segments)
                else bool(path_document.settings and path_document.settings.reverse)
            )
            ux, uy = dx / length, dy / length
            nx, ny = -uy, ux
            size = min(length * 0.16, max(0.6 * scale, length * 0.04))
            midpoint = ((start[0] + end[0]) / 2, (start[1] + end[1]) / 2)
            tip = (midpoint[0] + ux * size, midpoint[1] + uy * size)
            back = (midpoint[0] - ux * size * 0.6, midpoint[1] - uy * size * 0.6)
            modelspace.add_solid(
                [
                    # Waypoints are in drawing units already.
                    tip,
                    (back[0] + nx * size * 0.55, back[1] + ny * size * 0.55),
                    (back[0] - nx * size * 0.55, back[1] - ny * size * 0.55),
                ],
                dxfattribs={"layer": direction_layers[gear_reverse]},
            )

        if path_document.envelope_geometry is not None:
            for polygon in polygons(path_document.envelope_geometry):
                for coordinates in (
                    polygon.exterior.coords,
                    *(interior.coords for interior in polygon.interiors),
                ):
                    vertices = [(float(x), float(y)) for x, y in list(coordinates)[:-1]]
                    if len(vertices) >= 3:
                        modelspace.add_lwpolyline(
                            vertices,
                            close=True,
                            dxfattribs={"layer": outside_layer},
                        )

        vehicle = self.vehicle_definitions[path_document.vehicle_id]
        geometry = self.vehicle_geometries.get(path_document.vehicle_id)
        if result is None or geometry is None:
            return

        unit_layers: list[tuple[str, str]] = []
        for unit_index, (trajectory, unit_geometry) in enumerate(
            zip(result.units, geometry.units), start=1
        ):
            axle_layer = f"OASP-Vehicle-P{index}-Axle-U{unit_index}"
            wheel_layer = f"OASP-Wheel-P{index}-U{unit_index}"
            edge_layer = f"OASP-Vehicle-P{index}-Body-U{unit_index}"
            ensure_layer(axle_layer, 7, visibility_group="vehicle")
            ensure_layer(wheel_layer, 1, visibility_group="wheel")
            ensure_layer(edge_layer, 7, visibility_group="vehicle")
            unit_layers.append((wheel_layer, edge_layer))
            for points in trajectory.axle_traces.values():
                modelspace.add_lwpolyline(
                    [(x * scale, y * scale) for x, y in points],
                    dxfattribs={"layer": axle_layer},
                )
            for points in trajectory.wheel_traces.values():
                modelspace.add_lwpolyline(
                    [(x * scale, y * scale) for x, y in points],
                    dxfattribs={"layer": wheel_layer},
                )
            for longitudinal in (
                unit_geometry.front_extent_m,
                -unit_geometry.rear_extent_m,
            ):
                for side in (-1, 1):
                    edge = []
                    for (x, y), heading in zip(
                        trajectory.reference_points, trajectory.headings_rad
                    ):
                        edge.append(
                            (
                                (x - math.sin(heading) * side * unit_geometry.width_m / 2
                                 + math.cos(heading) * longitudinal) * scale,
                                (y + math.cos(heading) * side * unit_geometry.width_m / 2
                                 + math.sin(heading) * longitudinal) * scale,
                            )
                        )
                    modelspace.add_lwpolyline(edge, dxfattribs={"layer": edge_layer})

        pose_count = len(result.steer_axle_path)
        last_pose = pose_count - 1
        positions: list[tuple[float, str]] = []
        if self.show_start_position.isChecked():
            positions.append((0, "Start"))
        if self.show_end_position.isChecked():
            positions.append((last_pose, "End"))
        for station_index, fraction in enumerate(path_document.vehicle_stations, start=1):
            positions.append((position_on_route(result, fraction), f"Position {station_index}"))
        unique_positions: list[tuple[float, str]] = []
        seen_pose_indices: set[float] = set()
        for pose_index, label in positions:
            if pose_index not in seen_pose_indices:
                unique_positions.append((pose_index, label))
                seen_pose_indices.add(pose_index)

        coupling_layer = f"OASP-Vehicle-P{index}-Coupling"
        if len(result.units) > 1:
            ensure_layer(coupling_layer, 7, visibility_group="vehicle")
        for position_number, (pose_index, label) in enumerate(unique_positions, start=1):
            block_name = f"OASP_VEHICLE_P{index}_{position_number}_{path_document.id[:8].upper()}"
            vehicle_block = output.blocks.new(block_name)
            vehicle_block.units = output.units
            poses = interpolated_poses(result, pose_index)
            lead_reference, lead_heading = poses[0]

            def block_point(point: tuple[float, float]) -> tuple[float, float]:
                dx = point[0] - lead_reference[0]
                dy = point[1] - lead_reference[1]
                return (
                    (math.cos(lead_heading) * dx + math.sin(lead_heading) * dy) * scale,
                    (-math.sin(lead_heading) * dx + math.cos(lead_heading) * dy) * scale,
                )

            for unit_index, ((reference, heading), unit_geometry) in enumerate(zip(poses, geometry.units)):
                forward = (math.cos(heading), math.sin(heading))
                normal = (-math.sin(heading), math.cos(heading))

                def world(longitudinal: float, lateral: float) -> tuple[float, float]:
                    return (
                        reference[0] + forward[0] * longitudinal + normal[0] * lateral,
                        reference[1] + forward[1] * longitudinal + normal[1] * lateral,
                    )

                body_layer = unit_layers[unit_index][1]
                wheel_layer = unit_layers[unit_index][0]
                corners = [
                    world(unit_geometry.front_extent_m, unit_geometry.width_m / 2),
                    world(unit_geometry.front_extent_m, -unit_geometry.width_m / 2),
                    world(-unit_geometry.rear_extent_m, -unit_geometry.width_m / 2),
                    world(-unit_geometry.rear_extent_m, unit_geometry.width_m / 2),
                ]
                vehicle_block.add_lwpolyline(
                    [block_point(point) for point in corners],
                    close=True,
                    dxfattribs={"layer": body_layer},
                )
                steer_angles = (
                    angles_at(result.front_wheel_angles_deg, pose_index)
                    if unit_index == 0 and result.front_wheel_angles_deg
                    else (0.0, 0.0)
                )
                for axle_offset in unit_geometry.axle_offsets_m:
                    for side, angle in zip((1, -1), steer_angles):
                        is_steer = unit_index == 0 and math.isclose(
                            axle_offset, geometry.steer_axle_m, abs_tol=1e-6
                        )
                        wheel_heading = heading + (math.radians(angle) if is_steer else 0.0)
                        wf = (math.cos(wheel_heading), math.sin(wheel_heading))
                        wn = (-wf[1], wf[0])
                        center = world(axle_offset, side * unit_geometry.track_m / 2)
                        wheel_corners = [
                            (
                                center[0] + wf[0] * along + wn[0] * across,
                                center[1] + wf[1] * along + wn[1] * across,
                            )
                            for along, across in (
                                (0.48, 0.12),
                                (0.48, -0.12),
                                (-0.48, -0.12),
                                (-0.48, 0.12),
                            )
                        ]
                        vehicle_block.add_lwpolyline(
                            [block_point(point) for point in wheel_corners],
                            close=True,
                            dxfattribs={"layer": wheel_layer},
                        )
                if unit_index == 0:
                    center = world(
                        (unit_geometry.front_extent_m - unit_geometry.rear_extent_m) / 2,
                        0,
                    )
                    text = vehicle.name if label == "Start" else label
                    vehicle_block.add_text(
                        text,
                        dxfattribs={"height": max(1.0 * scale, 0.2), "layer": body_layer},
                    ).set_placement(block_point(center))

            for unit_index in range(1, len(poses)):
                towing_reference, towing_heading = poses[unit_index - 1]
                trailer_reference, trailer_heading = poses[unit_index]
                towing_geometry = geometry.units[unit_index - 1]
                trailer_geometry = geometry.units[unit_index]
                coupling_points = (
                    (
                        towing_reference[0] - math.cos(towing_heading) * towing_geometry.rear_hitch_m,
                        towing_reference[1] - math.sin(towing_heading) * towing_geometry.rear_hitch_m,
                    ),
                    (
                        trailer_reference[0] + math.cos(trailer_heading) * trailer_geometry.front_hitch_m,
                        trailer_reference[1] + math.sin(trailer_heading) * trailer_geometry.front_hitch_m,
                    ),
                )
                vehicle_block.add_lwpolyline(
                    [block_point(point) for point in coupling_points],
                    dxfattribs={"layer": coupling_layer},
                )

            modelspace.add_blockref(
                block_name,
                (lead_reference[0] * scale, lead_reference[1] * scale, 0),
                dxfattribs={
                    # Keep the insert on layer 0 so its vehicle and wheel geometry
                    # can be toggled independently through their own block layers.
                    "layer": "0",
                    "rotation": math.degrees(lead_heading),
                },
            )

    def export_path(self) -> None:
        if not any(len(path.points) >= 2 for path in self.swept_paths):
            return
        target, _ = QFileDialog.getSaveFileName(
            self, "Export swept paths and envelopes", "swept_paths.dxf", "DXF drawings (*.dxf)"
        )
        if not target:
            return
        if Path(target).suffix.lower() != ".dxf":
            target = str(Path(target).with_suffix(".dxf"))
        try:
            self._save_route(target, include_base=False)
        except Exception as error:
            QMessageBox.critical(self, "Could not export DXF", str(error))
            return
        self.status.showMessage(f"Exported {len([p for p in self.swept_paths if len(p.points) >= 2])} swept paths to {target}")

    def save_drawing_copy(self) -> None:
        if not any(len(path.points) >= 2 for path in self.swept_paths):
            return
        default_name = (
            f"{self.drawing_path.stem}_with_swept_paths.dxf"
            if self.drawing_path
            else "site_with_swept_paths.dxf"
        )
        target, _ = QFileDialog.getSaveFileName(
            self,
            "Save drawing copy with swept paths",
            default_name,
            "DXF drawings (*.dxf)",
        )
        if not target:
            return
        if Path(target).suffix.lower() != ".dxf":
            target = str(Path(target).with_suffix(".dxf"))
        try:
            self._save_route(target, include_base=True)
        except Exception as error:
            QMessageBox.critical(self, "Could not save drawing copy", str(error))
            return
        self.status.showMessage(f"Saved drawing copy with swept paths to {target}")

    def export_analysis_report(self) -> None:
        """Open the report dialog: one page per path, editable Word or PDF, or print."""
        if self.document is None or not any(len(p.points) >= 2 for p in self.swept_paths):
            QMessageBox.information(self, "Analysis report", "Open a drawing and define a path first.")
            return
        self.finish_site_mode()
        self.active_path.settings = self._settings()
        QApplication.setOverrideCursor(Qt.CursorShape.WaitCursor)
        try:
            options = self._report_options or ReportOptions()
            # Suggested from the location, until the user types their own.
            street = (self.site or {}).get("street", "")
            title = f"{street} | Swept path analysis" if street else "Swept path analysis"
            subtitle = "  ·  ".join(v for v in (self.drawing_path.stem if self.drawing_path else "",
                                                format_site_address(self.site), format_lot_plan(self.site)) if v)
            if options.title in ("", self._report_defaults[0]):
                options.title = title
            if options.subtitle in ("", self._report_defaults[1]):
                options.subtitle = subtitle
            self._report_defaults = (title, subtitle)
            if not options.sources and self.drawing_path:
                options.sources = f"{self.drawing_path.name}; OpenArch Swept Paths {__version__}"
            paths = []
            for path in self.swept_paths:
                if len(path.points) < 2:
                    continue
                findings = self._path_findings(path, options)
                previous = {f.path_id: f for f in self._report_findings}.get(path.id)
                findings.suggest(options)
                if previous is not None:
                    findings.include = previous.include
                    if previous.edited():
                        # Keep what the user wrote; untouched suggestions follow the new measurements.
                        findings.status = previous.status
                        findings.heading, findings.findings = previous.heading, previous.findings
                paths.append(findings)
            vehicles = sorted({f.vehicle for f in paths})
        finally:
            QApplication.restoreOverrideCursor()
        target = (self.project_path or self.drawing_path or Path.cwd() / "report").with_name(
            ((self.project_path or self.drawing_path).stem if (self.project_path or self.drawing_path) else "report")
            + " - swept path analysis")
        dialog = ReportDialog(self, options, paths, vehicles, target)
        log.info("Report dialog for %d paths", len(paths))
        dialog.exec()
        self._report_options = dialog.collect()
        self._report_findings = paths

    def _path_findings(self, path, options: ReportOptions) -> PathFindings:
        """Measure one path for the report: moves, boundary gap and crossings, drawing."""
        from shapely.geometry import LineString
        from shapely.ops import unary_union

        units = self.units_spin.value()
        settings = path.settings or self._settings()
        geometry = self.vehicle_geometries.get(path.vehicle_id)
        vehicle = self.vehicle_definitions.get(path.vehicle_id)
        name = vehicle.name if vehicle else path.vehicle_id
        try:
            result, envelope = calculate_path(path.points, geometry, settings, units, False,
                                              path.reverse_segments, PathPose.of(path))
        except Exception:  # noqa: BLE001 - reported as an incomplete path
            log.exception("Report calculation failed for %s", path.name)
            result, envelope = None, None
        # Moves: legs between full stops, each in its gear.
        count = len(path.points)
        stops = sorted(i for i in path.full_stops if 0 < i < count - 1)
        starts = [0] + stops
        gears = []
        for start in starts:
            reverse = path.reverse_segments[start] if start < len(path.reverse_segments) else settings.reverse
            gears.append("R" if reverse else "F")
        legs_points = []
        if result is not None and result.steer_axle_path:
            steer = [(x * units, y * units) for x, y in result.steer_axle_path]
            leg = [steer[0]]
            for a, b in zip(steer, steer[1:]):
                if math.dist(a, b) < 1e-9:
                    legs_points.append(leg)
                    leg = [b]
                else:
                    leg.append(b)
            legs_points.append(leg)
        else:
            bounds = [0] + stops + [count - 1]
            legs_points = [path.points[a:b + 1] for a, b in zip(bounds, bounds[1:])]
        lines_by_handle = self._report_underlay_lines()
        boundary_lines = [lines_by_handle[h] for h in self.boundary_handles if h in lines_by_handle]
        for element in self.sketch_elements:
            if element.boundary and len(element.points) >= 2:
                boundary_lines.append(LineString([*element.points, *(element.points[:1] if element.closed else ())]))
        # Only the site boundary decides conformance; other drawing lines are not tested.
        boundary_gap = None
        crossed = 0
        if envelope is not None and not envelope.is_empty and boundary_lines:
            # A body that only touches the line, within a millimetre, has not crossed it.
            inside = envelope.buffer(-0.001 * units)
            crossed = sum(1 for line in boundary_lines if inside.intersects(line))
            boundary_gap = 0.0 if crossed else envelope.distance(unary_union(boundary_lines)) / units
        vehicles = self._report_vehicles(path, result, geometry, settings, stops, gears)
        image = self._report_image(envelope, legs_points, gears, options.test_gap_m * units, vehicles)
        key = []
        if "F" in gears:
            key.append("Forward movement")
        if "R" in gears:
            key.append("Reverse movement")
        if envelope is not None:
            key += ["Vehicle body swept envelope", "Body plus test clearance"]
        if vehicles:
            key.append("Vehicle at full stops")
        if boundary_lines:
            key.append("Site boundary")
        if any(not e.boundary for e in self.sketch_elements):
            key.append("Drawn lines")
        if self.parking_lots:
            key.append("Parking bays")
        if self.envelope_templates or (self.parking_lots and self.lot_envelopes_action.isChecked()):
            key.append("Design envelope (AS/NZS 2890.1 Fig 5.2)")
        if geometry is not None:
            details = f"{name}"
            if vehicle is not None:
                details += f" · {vehicle.length_m:.2f} m long, {vehicle.width_m:.2f} m wide"
            wheelbase = getattr(geometry, "steer_axle_m", None)
            if wheelbase:
                details += f" · wheelbase {wheelbase:.2f} m"
            max_steer = min(settings.steering_limit, getattr(geometry, "max_steer_deg", settings.steering_limit))
            turning = ("Parking manoeuvre, driven from waypoint to waypoint" if settings.check == PARKING_CHECK
                       else f"{settings.corner_radius:.2f} m waypoint turn radius")
            turning += f" · steering limit {max_steer:.0f}°"
            if wheelbase and max_steer > 0:
                turning += f" · minimum steer-axle radius {wheelbase / math.sin(math.radians(max_steer)):.2f} m"
        else:
            details = f"{name} · {settings.length:.2f} m long, {settings.width:.2f} m wide (rigid body)"
            turning = f"{settings.corner_radius:.2f} m waypoint turn radius"
        return PathFindings(
            path.id, path.name, name, details, turning, len(gears), "-".join(gears) if len(gears) > 1 else gears[0],
            result.path_length_m if result is not None else None, boundary_gap, bool(boundary_lines), crossed,
            image, key,
            complete=bool(result.path_complete) if result is not None else envelope is not None,
        )

    def _report_vehicles(self, path, result, geometry, settings, stops: list[int], gears: list[str]) -> list:
        """(label, items) of the vehicle standing at the start, each full stop and the finish.

        At the start and at full stops the wheels are at the angle it sets off
        with; at the finish they are as it comes to rest.
        """
        units = self.units_spin.value()
        labels = ["Start", *(f"Stop {i}" for i in range(1, len(stops) + 1)), "Finish"]
        if result is not None and result.units and result.steer_axle_path and geometry is not None:
            driven = result.steer_axle_path
            last = len(driven) - 1
            # The path repeats a point where the vehicle stands still; the later pose sets off.
            halts = [i + 1 for i in range(last) if math.dist(driven[i], driven[i + 1]) < 1e-9]
            if not result.path_complete and len(halts) != len(stops):
                labels = ["Start", *(f"Stop {i}" for i in range(1, len(halts) + 1)), "End of travel"]
            at_rest = (result.front_wheel_angles_deg if path.end_steer_deg is not None
                       else driven_wheel_angles(result))
            placed = []
            for label, index in zip(labels, [0, *halts, last]):
                poses = [(unit.reference_points[index], unit.headings_rad[index]) for unit in result.units]
                lead = result.units[0]
                wheels = at_rest[index] if index == last else result.front_wheel_angles_deg[index]
                placed.append((label, combination_items(
                    geometry, poses, wheels, units,
                    direction=motion_direction(lead.reference_points, lead.headings_rad, index))))
            return placed
        placed = []
        points = path.points
        for order, (label, index) in enumerate(zip(labels, [0, *stops, len(points) - 1])):
            # A rigid preview body has no wheels to show; it stands along its line of travel.
            a, b = (points[index], points[index + 1]) if index < len(points) - 1 else (points[index - 1], points[index])
            reverse = gears[min(order, len(gears) - 1)] == "R"
            heading = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0])) + (180.0 if reverse else 0.0)
            if index == 0 and path.start_heading_deg is not None:
                heading = path.start_heading_deg
            items = static_vehicle_items(None, points[index], heading, 0.0, units,
                                         rigid_size=(settings.length, settings.width),
                                         direction=-1.0 if reverse else 1.0)
            placed.append((label, [(item, "vehicle") for item in items]))
        return placed

    def _report_underlay_lines(self) -> dict:
        """Underlay entities as shapely lines in drawing units, by DXF handle."""
        cached = self._report_lines_cache
        if cached is not None and cached[0] is self.document:
            return cached[1]
        from shapely.geometry import LineString, MultiLineString

        lines = {}
        for handle, shape in self.background_entities:
            parts = []
            for polygon in shape.toSubpathPolygons():
                coords = [(p.x(), -p.y()) for p in polygon]
                if len(coords) >= 2:
                    parts.append(LineString(coords))
            if parts:
                lines[handle] = parts[0] if len(parts) == 1 else MultiLineString(parts)
        self._report_lines_cache = (self.document, lines)
        return lines

    def _report_image(self, envelope, legs, gears, test_gap: float, vehicles=()) -> QImage | None:
        """The path drawn over the site: underlay, boundaries, sketch and parking, then the swept path."""
        from shapely.geometry import Polygon as ShapelyPolygon

        xs, ys = [], []
        if envelope is not None and not envelope.is_empty:
            x0, y0, x1, y1 = envelope.bounds
            xs += [x0, x1]
            ys += [y0, y1]
        for leg in legs:
            xs += [p[0] for p in leg]
            ys += [p[1] for p in leg]
        if not xs:
            return None
        units = self.units_spin.value()
        margin = max(4.0 * units, 0.25 * max(max(xs) - min(xs), max(ys) - min(ys)))
        source = QRectF(min(xs) - margin, -(max(ys) + margin), (max(xs) - min(xs)) + 2 * margin,
                        (max(ys) - min(ys)) + 2 * margin)
        width = 1800
        height = max(200, min(2400, round(width * source.height() / max(source.width(), 1e-9))))
        image = QImage(width, height, QImage.Format.Format_ARGB32)
        image.fill(QColor("white"))
        keep = set(map(id, self.background_items + self.underlay_items + self.sketch_items + self.parking_items))
        hidden = []
        for item in self.view.scene.items():
            if id(item) not in keep and item.isVisible():
                item.setVisible(False)
                hidden.append(item)
        selected = list(self.view.scene.selectedItems())
        for item in selected:
            item.setSelected(False)
        painter = QPainter(image)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        try:
            target = QRectF(0, 0, width, height)
            self.view.scene.render(painter, target, source, Qt.AspectRatioMode.KeepAspectRatio)
            # Map drawing coordinates onto the image, as the scene render did.
            scale = min(width / source.width(), height / source.height())
            offset_x = (width - source.width() * scale) / 2
            offset_y = (height - source.height() * scale) / 2

            def to_image(x, y):
                return QPointF(offset_x + (x - source.left()) * scale, offset_y + (-y - source.top()) * scale)

            def draw_geometry(geometry, fill, outline, width_px):
                polygons = getattr(geometry, "geoms", [geometry])
                for polygon in polygons:
                    if not isinstance(polygon, ShapelyPolygon):
                        continue
                    shape = QPainterPath()
                    for ring in [polygon.exterior, *polygon.interiors]:
                        points = [to_image(x, y) for x, y in ring.coords]
                        shape.addPolygon(QPolygonF(points))
                        shape.closeSubpath()
                    painter.setBrush(fill)
                    painter.setPen(QPen(outline, width_px))
                    painter.drawPath(shape)

            if envelope is not None and not envelope.is_empty:
                limit = QColor(LIMIT_COLOR)
                fill = QColor(LIMIT_COLOR)
                fill.setAlpha(45)
                draw_geometry(envelope.buffer(test_gap), fill, limit, 2.0)
                fill = QColor(ENVELOPE_COLOR)
                fill.setAlpha(70)
                draw_geometry(envelope, fill, QColor(ENVELOPE_COLOR), 2.0)
            for leg, gear in zip(legs, gears):
                if len(leg) < 2:
                    continue
                color = QColor(FORWARD_COLOR if gear == "F" else REVERSE_COLOR)
                painter.setPen(QPen(color, 3.2, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
                painter.setBrush(Qt.BrushStyle.NoBrush)
                painter.drawPolyline(QPolygonF([to_image(x, y) for x, y in leg]))
                # Arrowhead at the end of the leg.
                end, before = to_image(*leg[-1]), to_image(*leg[max(0, len(leg) - 4)])
                angle = math.atan2(end.y() - before.y(), end.x() - before.x())
                size = 16
                head = QPolygonF([end, QPointF(end.x() - size * math.cos(angle - 0.4), end.y() - size * math.sin(angle - 0.4)),
                                  QPointF(end.x() - size * math.cos(angle + 0.4), end.y() - size * math.sin(angle + 0.4))])
                painter.setBrush(color)
                painter.setPen(Qt.PenStyle.NoPen)
                painter.drawPolygon(head)
            # The vehicle standing at the start, every full stop and the finish, in print colours.
            to_page = QTransform(scale, 0, 0, scale, offset_x - source.left() * scale, offset_y - source.top() * scale)
            for _label, items in vehicles:
                for item, kind in items:
                    painter.save()
                    painter.setTransform(item.sceneTransform() * to_page)
                    if kind == "wheel":
                        pen, brush = QPen(QColor("#14181b"), 1.5), QBrush(QColor("#14181b"))
                    elif item.pen().style() == Qt.PenStyle.NoPen:        # travel arrow
                        pen, brush = QPen(Qt.PenStyle.NoPen), item.brush()
                    elif item.brush().style() == Qt.BrushStyle.NoBrush:  # coupling
                        pen, brush = QPen(QColor(VEHICLE_COLOR), 2.0), QBrush()
                    else:
                        pen, brush = QPen(QColor(VEHICLE_COLOR), 3.5), QBrush(QColor(255, 255, 255, 150))
                    pen.setCosmetic(True)
                    painter.setPen(pen)
                    painter.setBrush(brush)
                    painter.drawPath(item.path())
                    painter.restore()
            font = QFont("Segoe UI")
            font.setPixelSize(30)
            font.setBold(True)
            painter.setFont(font)
            taken: list[QRectF] = []
            for label, items in vehicles:
                body = to_page.mapRect(items[0][0].sceneTransform().mapRect(items[0][0].path().boundingRect()))
                text = painter.fontMetrics().boundingRect(label)
                box = QRectF(0, 0, text.width() + 18, text.height() + 6)
                box.moveCenter(QPointF(body.center().x(), body.bottom() + box.height() / 2 + 6))
                # Vehicles can stand close together: move a label down past the ones already placed.
                while any(box.intersects(other) for other in taken):
                    box.translate(0, box.height() + 4)
                box.moveLeft(min(max(box.left(), 4), width - box.width() - 4))
                box.moveTop(min(box.top(), height - box.height() - 4))
                taken.append(box)
                painter.setPen(QPen(QColor(VEHICLE_COLOR), 1.5))
                painter.setBrush(QColor(255, 255, 255, 235))
                painter.drawRoundedRect(box, 5, 5)
                painter.drawText(box, Qt.AlignmentFlag.AlignCenter, label)
        finally:
            painter.end()
            for item in hidden:
                item.setVisible(True)
            for item in selected:
                item.setSelected(True)
        return image

    def closeEvent(self, event: object) -> None:
        if not self._confirm_replace():
            event.ignore()
            return
        if self._background_tempdir:
            self._background_tempdir.cleanup()
            self._background_tempdir = None
        super().closeEvent(event)


def main(extend: Callable[[MainWindow], None] | None = None) -> None:
    """Run the app. ``extend`` may add to the window before it is shown."""
    setup_logging()
    app = QApplication(sys.argv)
    app.setApplicationName("OpenArch Swept Paths")
    app.setWindowIcon(QIcon(str(asset_path("app-icon.svg"))))
    window = MainWindow()
    if extend is not None:
        extend(window)
    window.show()
    if len(sys.argv) > 1 and Path(sys.argv[1]).is_file():
        QTimer.singleShot(0, lambda: window.load_drawing(sys.argv[1]))
    sys.exit(app.exec())


if __name__ == "__main__":
    main()






