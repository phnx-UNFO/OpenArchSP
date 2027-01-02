"""DXF drawing loading and rendering helpers."""

from __future__ import annotations

import math
import shutil
import subprocess
import sys
from pathlib import Path
from collections.abc import Callable

from openarchsp.project import PathPose, calculate_path, load_project

import ezdxf
from ezdxf.document import Drawing
from ezdxf.path import make_path
from PySide6.QtCore import QRectF
from PySide6.QtGui import QColor, QPainterPath, QPen
from PySide6.QtWidgets import QGraphicsScene


def read_dxf(path: str | Path) -> Drawing:
    """Read a DXF document from disk."""
    return ezdxf.readfile(str(path))


def convert_dwg_to_dxf(source: str | Path, destination: str | Path) -> None:
    """Convert DWG to DXF using the bundled acadrust helper."""
    executable = "openarch-dwg-helper.exe" if sys.platform == "win32" else "openarch-dwg-helper"
    if getattr(sys, "frozen", False):
        helper = Path(sys._MEIPASS) / "openarchsp" / "bin" / executable
    else:
        helper = Path(__file__).resolve().parents[2] / "dwg-helper" / "target" / "release" / executable
    if not helper.is_file():
        raise RuntimeError(
            "The DWG converter is missing. Rebuild the application with the Rust helper, "
            "or run `cargo build --manifest-path dwg-helper/Cargo.toml --release`."
        )
    try:
        result = subprocess.run(
            [str(helper), str(source), str(destination)],
            capture_output=True,
            creationflags=subprocess.CREATE_NO_WINDOW if sys.platform == "win32" else 0,
            text=True,
            timeout=1800,
            check=False,
        )
    except subprocess.TimeoutExpired as error:
        raise RuntimeError("DWG conversion timed out after 30 minutes.") from error
    if result.returncode != 0:
        detail = (result.stderr or result.stdout).strip()
        raise RuntimeError(detail or f"DWG converter exited with code {result.returncode}.")
    if not Path(destination).is_file():
        raise RuntimeError("DWG converter completed without creating a DXF file.")


def _xy(point: object) -> tuple[float, float]:
    return float(point[0]), -float(point[1])  # CAD y-up to Qt scene y-down


def _entity_path(entity: object) -> QPainterPath | None:
    kind = entity.dxftype()
    path = QPainterPath()

    if kind in ("ELLIPSE", "SPLINE") or kind == "LWPOLYLINE" and entity.has_arc or (
            kind == "POLYLINE" and entity.has_arc and entity.is_2d_polyline):
        # Curves: flattened to within a tenth of a percent of their own size.
        curve = make_path(entity)
        ends = [(p.x, p.y) for p in curve.control_vertices()]
        size = math.dist(*(tuple(pick(axis) for axis in zip(*ends)) for pick in (min, max))) if ends else 0.0
        if size <= 0:
            return None
        points = [(p.x, p.y) for p in curve.flattening(size / 5000)]
        path.moveTo(*_xy(points[0]))
        for point in points[1:]:
            path.lineTo(*_xy(point))
        if getattr(entity, "closed", False) or getattr(entity, "is_closed", False):
            path.closeSubpath()
    elif kind == "LINE":
        path.moveTo(*_xy(entity.dxf.start))
        path.lineTo(*_xy(entity.dxf.end))
    elif kind in ("LWPOLYLINE", "POLYLINE"):
        points = list(entity.get_points("xy")) if kind == "LWPOLYLINE" else [
            (v.dxf.location.x, v.dxf.location.y) for v in entity.vertices
        ]
        if len(points) < 2:
            return None
        path.moveTo(*_xy(points[0]))
        for point in points[1:]:
            path.lineTo(*_xy(point))
        if kind == "LWPOLYLINE" and entity.closed or kind == "POLYLINE" and entity.is_closed:
            path.closeSubpath()
    elif kind == "CIRCLE":
        center = _xy(entity.dxf.center)
        radius = float(entity.dxf.radius)
        path.addEllipse(center[0] - radius, center[1] - radius, 2 * radius, 2 * radius)
    elif kind == "ARC":
        center = _xy(entity.dxf.center)
        radius = float(entity.dxf.radius)
        start = float(entity.dxf.start_angle)
        end = float(entity.dxf.end_angle)
        sweep = (end - start) % 360.0
        steps = max(8, math.ceil(sweep))
        for index in range(steps + 1):
            angle = math.radians(start + sweep * index / steps)
            x = float(entity.dxf.center.x) + radius * math.cos(angle)
            y = float(entity.dxf.center.y) + radius * math.sin(angle)
            if index == 0:
                path.moveTo(*_xy((x, y)))
            else:
                path.lineTo(*_xy((x, y)))
    else:
        return None
    return path


def prepare_background(source: Path, directory: Path, progress: Callable[[str, int], None]):
    """Read and prepare independent Qt paths off the GUI thread."""
    base = directory / "background.dxf"
    project = None
    warnings = []
    if source.suffix.lower() == ".oasp":
        progress("Opening project…", -1)
        project = load_project(source, base)
    elif source.suffix.lower() == ".dwg":
        progress("Converting DWG to DXF…", -1)
        convert_dwg_to_dxf(source, base)
    else:
        progress("Reading drawing…", -1)
        shutil.copyfile(source, base)
    progress("Reading DXF geometry…", -1)
    document = read_dxf(base)
    shapes = []
    # Each entity's own outline, by DXF handle, for picking and hiding lines.
    entities: list[tuple[str, QPainterPath]] = []
    batch = QPainterPath()
    model = document.modelspace()
    total = len(model)
    rendered = 0
    last_percent = -1
    for index, entity in enumerate(model, 1):
        shape = _entity_path(entity)
        if shape is not None:
            entities.append((str(entity.dxf.handle), shape))
            batch.addPath(shape)
            rendered += 1
            if rendered % 128 == 0:
                shapes.append(batch)
                batch = QPainterPath()
        percent = index * 100 // total
        if percent != last_percent:
            progress("Preparing drawing…", percent)
            last_percent = percent
    if not batch.isEmpty():
        shapes.append(batch)
    if project:
        for index, path in enumerate(project.paths):
            progress(f"Restoring path {index + 1} of {len(project.paths)}…", -1)
            geometry = project.geometries.get(path.vehicle_id)
            if len(path.points) >= 2 and (geometry or project.vehicles[path.vehicle_id].supports_preview):
                try:
                    path.simulation_result, path.envelope_geometry = calculate_path(
                        path.points, geometry, path.settings, project.units, False,
                        path.reverse_segments, PathPose.of(path),
                    )
                    path.detailed = True
                except ValueError as error:
                    warnings.append(f"{path.name}: {error}")
    return document, project, shapes, rendered, warnings, entities


def _exploded(entities, depth: int = 0):
    """The entities, with blocks replaced by what is in them."""
    for entity in entities:
        if entity.dxftype() == "INSERT" and depth < 8:
            yield from _exploded(entity.virtual_entities(), depth + 1)
        else:
            yield entity


def prepare_section(source: Path, target: Path, progress: Callable[[str, int], None]):
    """Copy a section drawing to ``target`` as DXF and read its lines off the GUI thread."""
    if source != target:
        if source.suffix.lower() == ".dwg":
            progress("Converting DWG to DXF…", -1)
            convert_dwg_to_dxf(source, target)
        else:
            progress("Reading drawing…", -1)
            shutil.copyfile(source, target)
    progress("Reading DXF geometry…", -1)
    document = read_dxf(target)
    entities = []
    for index, entity in enumerate(_exploded(document.modelspace())):
        shape = _entity_path(entity)
        if shape is not None:
            entities.append((str(index), shape))
    if not entities:
        raise ValueError("There are no lines in this drawing's model space.")
    return document.header, batch_paths(entities), entities


BACKGROUND_COLOR = "#89939e"


def batch_paths(entities, hidden=frozenset()) -> list[QPainterPath]:
    """Merge entity outlines into a few large paths, leaving out ``hidden`` handles."""
    shapes, batch, count = [], QPainterPath(), 0
    for handle, shape in entities:
        if handle in hidden:
            continue
        batch.addPath(shape)
        count += 1
        if count % 128 == 0:
            shapes.append(batch)
            batch = QPainterPath()
    if not batch.isEmpty():
        shapes.append(batch)
    return shapes


def background_pen() -> QPen:
    pen = QPen(QColor(BACKGROUND_COLOR))
    pen.setCosmetic(True)
    pen.setWidthF(0.0)
    return pen


def new_scene(parent) -> QGraphicsScene:
    """An empty drawing scene.

    It keeps no spatial index. Route lines have a clickable margin in screen
    pixels, so their bounds change with the zoom, and Qt's index then keeps
    pointers to deleted lines and crashes on the next redraw.
    """
    scene = QGraphicsScene(parent)
    scene.setItemIndexMethod(QGraphicsScene.ItemIndexMethod.NoIndex)
    return scene


def make_scene(shapes, parent) -> tuple[QGraphicsScene, QRectF]:
    scene = new_scene(parent)
    bounds = QRectF()
    pen = QPen(QColor("#89939e"))
    pen.setCosmetic(True)
    pen.setWidthF(0.0)
    for shape in shapes:
        item = scene.addPath(shape, pen)
        bounds = bounds.united(item.boundingRect())

    if shapes:
        bounds = bounds.adjusted(-1, -1, 1, 1)
        scene.setSceneRect(bounds)
    else:
        bounds = QRectF(-10, -10, 20, 20)
        scene.setSceneRect(bounds)
    return scene, bounds
