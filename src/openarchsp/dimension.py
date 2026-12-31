"""Small length boxes shown beside a line, as with Revit's temporary dimensions."""

from __future__ import annotations

import math
import re

from PySide6.QtCore import QPointF, QRect, Qt, Signal
from PySide6.QtWidgets import QLineEdit, QWidget

from openarchsp import theme

_ENTRY = re.compile(r"^[RrLl]?\s*(\d*[.,]?\d+)\s*(mm|cm|m)?$")
_IN_METRES = {"mm": 0.001, "cm": 0.01, "m": 1.0, None: 1.0}


def parse_length(text: str) -> float | None:
    """Metres typed as "3.5", "3,5 m" or "3500 mm"; None if it is not a length."""
    match = _ENTRY.match(text.strip())
    if match is None:
        return None
    value = float(match.group(1).replace(",", ".")) * _IN_METRES[match.group(2)]
    return value if value > 0 else None


class DimensionBox(QLineEdit):
    """One length beside the line it measures. Typing a new one and pressing Enter emits it."""

    entered = Signal(str, float)   # which dimension, metres

    GAP = 12

    def __init__(self, viewport: QWidget) -> None:
        super().__init__(viewport)
        self.key = ""
        self.shown = ""
        self.setAlignment(Qt.AlignmentFlag.AlignCenter)
        self.returnPressed.connect(self._enter)

    def show_length(self, key: str, prefix: str, metres: float, editable: bool) -> None:
        self.key = key
        self.shown = f"{prefix}{metres:.3f} m"
        if not self.hasFocus():
            self.setText(self.shown)
        self.setReadOnly(not editable)
        # While drawing, the pointer goes through the box to the drawing.
        self.setAttribute(Qt.WidgetAttribute.WA_TransparentForMouseEvents, not editable)
        self.setFocusPolicy(Qt.FocusPolicy.ClickFocus if editable else Qt.FocusPolicy.NoFocus)
        self.setToolTip("Type a new length in metres (or add mm) and press Enter" if editable else "")
        theme.set_css(self, "QLineEdit { background: #181a1d; color: #ffd166; font-weight: 600; padding: 2px 5px; "
                            f"border: 1px solid {'#ffd166' if editable else '#454b52'}; border-radius: 3px; }}")
        self.resize(self.fontMetrics().horizontalAdvance(self.shown) + 24, self.fontMetrics().height() + 8)

    def place(self, a: QPointF, b: QPointF, away_from: QPointF | None = None) -> None:
        """Sit beside the middle of the screen line a-b, clear of it, on the side away from a point."""
        dx, dy = b.x() - a.x(), b.y() - a.y()
        length = math.hypot(dx, dy)
        nx, ny = (dy / length, -dx / length) if length > 1e-6 else (0.0, -1.0)
        middle = QPointF((a.x() + b.x()) / 2, (a.y() + b.y()) / 2)
        if away_from is not None:
            if nx * (middle.x() - away_from.x()) + ny * (middle.y() - away_from.y()) < 0:
                nx, ny = -nx, -ny
        elif ny > 1e-6 or (abs(ny) <= 1e-6 and nx < 0):
            nx, ny = -nx, -ny                       # above the line, or right of an upright one
        reach = self.GAP + abs(nx) * self.width() / 2 + abs(ny) * self.height() / 2
        self.move(round(middle.x() + nx * reach - self.width() / 2),
                  round(middle.y() + ny * reach - self.height() / 2))
        self.setVisible(self.parentWidget().rect().intersects(QRect(self.pos(), self.size())))

    def _enter(self) -> None:
        metres = parse_length(self.text())
        if metres is None:
            self.setText(self.shown)
            self.selectAll()
            return
        self.entered.emit(self.key, metres)

    def mousePressEvent(self, event) -> None:
        fresh = not self.hasFocus()
        super().mousePressEvent(event)
        if fresh:
            self.selectAll()

    def keyPressEvent(self, event) -> None:
        if event.key() == Qt.Key.Key_Escape:
            self.setText(self.shown)
            self.parentWidget().parentWidget().setFocus()
            event.accept()
            return
        super().keyPressEvent(event)
        if event.key() in (Qt.Key.Key_Return, Qt.Key.Key_Enter):
            event.accept()

    def focusOutEvent(self, event) -> None:
        super().focusOutEvent(event)
        self.setText(self.shown)
