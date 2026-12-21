"""Dark and light appearance.

The interface is designed in dark colours. Light mode keeps every colour's hue
and saturation but inverts its lightness, so backgrounds turn light, text and
outlines turn dark, and accents keep their character. The same rule applies to
stylesheets, drawing items and the SVG icons, which keeps both modes in step
without a second hand-made palette.
"""

from __future__ import annotations

import re
from pathlib import Path

from PySide6.QtCore import QByteArray, QPoint, QRect, QRectF, QSize, Qt
from PySide6.QtGui import QColor, QIcon, QIconEngine, QPainter, QPixmap
from PySide6.QtSvg import QSvgRenderer

DARK = "dark"
LIGHT = "light"

_current = DARK
_HEX = re.compile(r"#[0-9a-fA-F]{6}\b")


def current() -> str:
    return _current


def set_current(name: str) -> None:
    global _current
    _current = LIGHT if name == LIGHT else DARK


def is_light() -> bool:
    return _current == LIGHT


def tone(color: QColor | str) -> QColor:
    """The colour to show for a dark-design colour in the current mode."""
    source = QColor(color)
    if _current == DARK or not source.isValid():
        return source
    hue, saturation, lightness, alpha = source.getHslF()
    return QColor.fromHslF(max(hue, 0.0), saturation, 1.0 - lightness, alpha)


def tone_hex(value: str) -> str:
    return tone(value).name()


def tone_css(css: str) -> str:
    """Rewrite every #rrggbb colour of a stylesheet for the current mode."""
    if _current == DARK:
        return css
    return _HEX.sub(lambda match: tone_hex(match.group(0)), css)


class ThemedSvgIconEngine(QIconEngine):
    """Draws an SVG icon in the colours of the mode current when it is painted."""

    def __init__(self, svg: str) -> None:
        super().__init__()
        self.svg = svg
        self._renderers: dict[str, QSvgRenderer] = {}

    def _renderer(self) -> QSvgRenderer:
        renderer = self._renderers.get(_current)
        if renderer is None:
            text = tone_css(self.svg)
            renderer = QSvgRenderer(QByteArray(text.encode("utf-8")))
            self._renderers[_current] = renderer
        return renderer

    def clone(self) -> "ThemedSvgIconEngine":
        return ThemedSvgIconEngine(self.svg)

    def paint(self, painter: QPainter, rect: QRect, mode: QIcon.Mode, state: QIcon.State) -> None:
        painter.save()
        if mode == QIcon.Mode.Disabled:
            painter.setOpacity(0.38)
        self._renderer().render(painter, QRectF(rect))
        painter.restore()

    def pixmap(self, size: QSize, mode: QIcon.Mode, state: QIcon.State) -> QPixmap:
        pixmap = QPixmap(size)
        pixmap.fill(Qt.GlobalColor.transparent)
        painter = QPainter(pixmap)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        self.paint(painter, QRect(QPoint(0, 0), size), mode, state)
        painter.end()
        return pixmap

    def actualSize(self, size: QSize, mode: QIcon.Mode, state: QIcon.State) -> QSize:
        return size


def themed_icon(path: Path) -> QIcon:
    svg = Path(path).read_text(encoding="utf-8")
    if not QSvgRenderer(QByteArray(svg.encode("utf-8"))).isValid():
        return QIcon()
    return QIcon(ThemedSvgIconEngine(svg))


# ---- Applying the mode --------------------------------------------------------

_CSS_SOURCE = "_themeCssSource"
_CSS_OUTPUT = "_themeCssOutput"
_COLOR_KEY = 7  # QGraphicsItem.data slot holding (source colours, shown colours)


def set_css(widget, css: str) -> None:
    """Set a dark-design stylesheet on ``widget``, shown in the current mode."""
    shown = tone_css(css)
    widget.setProperty(_CSS_SOURCE, css)
    widget.setProperty(_CSS_OUTPUT, shown)
    widget.setStyleSheet(shown)


def restyle_widgets(widgets) -> None:
    for widget in widgets:
        css = widget.styleSheet()
        source = widget.property(_CSS_SOURCE)
        if source is None or css != widget.property(_CSS_OUTPUT):
            # Not seen yet, or the widget set a new (dark-design) stylesheet since.
            if not css:
                continue
            source = css
        set_css(widget, source)


def _colors(item) -> tuple:
    pen = item.pen().color() if hasattr(item, "pen") else None
    brush = item.brush().color() if hasattr(item, "brush") else None
    return (
        None if pen is None else pen.rgba(),
        None if brush is None else brush.rgba(),
    )


def recolor_item(item, *, everything: bool = False) -> None:
    if not (hasattr(item, "pen") or hasattr(item, "brush")):
        return
    current = _colors(item)
    stored = item.data(_COLOR_KEY)
    changed = stored is None or tuple(stored[1]) != current
    if not changed and not everything and stored[2] == _current:
        return
    source = current if changed else tuple(stored[0])
    pen_rgba, brush_rgba = source
    if pen_rgba is not None:
        pen = item.pen()
        if pen.style() != Qt.PenStyle.NoPen:
            pen.setColor(tone(QColor.fromRgba(pen_rgba)))
            item.setPen(pen)
    if brush_rgba is not None:
        brush = item.brush()
        if brush.style() != Qt.BrushStyle.NoBrush:
            brush.setColor(tone(QColor.fromRgba(brush_rgba)))
            item.setBrush(brush)
    item.setData(_COLOR_KEY, (source, _colors(item), _current))


def recolor_scene(scene, *, everything: bool = False) -> None:
    """Show the scene's items in the current mode (new or changed items only,
    unless ``everything`` is set, as after switching modes)."""
    for item in scene.items():
        recolor_item(item, everything=everything)
