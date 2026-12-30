"""Picking lines of the background drawing by DXF handle."""

from __future__ import annotations

import math
from collections import defaultdict

from PySide6.QtCore import QPointF, QRectF
from PySide6.QtGui import QPainterPath, QPainterPathStroker


class UnderlayIndex:
    """Grid index over the outlines of the background entities (scene coordinates)."""

    def __init__(self, entities: list[tuple[str, QPainterPath]]) -> None:
        self.paths = dict(entities)
        self.bounds = {handle: path.boundingRect() for handle, path in entities}
        total = QRectF()
        for rect in self.bounds.values():
            total = total.united(rect)
        self.origin = total.topLeft()
        span = max(total.width(), total.height(), 1e-6)
        self.cell = span / max(8, int(math.sqrt(max(1, len(entities))) * 2))
        self.grid: dict[tuple[int, int], list[str]] = defaultdict(list)
        for handle, rect in self.bounds.items():
            for key in self._cells(rect):
                self.grid[key].append(handle)
        # Entities too big for their capped cells are always candidates.
        self.large = {h for h, r in self.bounds.items()
                      if r.width() > self.cell * 60 or r.height() > self.cell * 60}

    def _cells(self, rect: QRectF):
        x0 = int((rect.left() - self.origin.x()) // self.cell)
        x1 = int((rect.right() - self.origin.x()) // self.cell)
        y0 = int((rect.top() - self.origin.y()) // self.cell)
        y1 = int((rect.bottom() - self.origin.y()) // self.cell)
        # Very long entities would fill the grid; cap the cells they claim.
        if (x1 - x0 + 1) * (y1 - y0 + 1) > 4096:
            x1 = min(x1, x0 + 63)
            y1 = min(y1, y0 + 63)
        for x in range(x0, x1 + 1):
            for y in range(y0, y1 + 1):
                yield x, y

    def _near(self, rect: QRectF) -> set[str]:
        found: set[str] = set()
        for key in self._cells(rect):
            found.update(self.grid.get(key, ()))
        return found | self.large

    def pick(self, point: QPointF, tolerance: float, *, only=None, exclude=frozenset()) -> str | None:
        """The entity whose line passes within ``tolerance`` of ``point``.

        ``only`` limits the pick to those handles; ``exclude`` leaves handles out.
        """
        probe = QRectF(point.x() - tolerance, point.y() - tolerance, 2 * tolerance, 2 * tolerance)
        stroker = QPainterPathStroker()
        stroker.setWidth(2 * tolerance)
        best, best_area = None, math.inf
        for handle in self._near(probe):
            if handle in exclude or (only is not None and handle not in only):
                continue
            rect = self.bounds[handle]
            if not rect.adjusted(-tolerance, -tolerance, tolerance, tolerance).contains(point):
                continue
            if stroker.createStroke(self.paths[handle]).contains(point):
                # Prefer the smallest entity under the pointer.
                area = rect.width() + rect.height()
                if area < best_area:
                    best, best_area = handle, area
        return best

    def inside(self, rect: QRectF) -> set[str]:
        """Entities lying wholly inside ``rect``."""
        rect = rect.normalized()

        def within(r: QRectF) -> bool:
            # Compare edges: a straight horizontal or vertical line has an empty rect.
            return (r.left() >= rect.left() and r.right() <= rect.right()
                    and r.top() >= rect.top() and r.bottom() <= rect.bottom())

        return {h for h in self._near(rect) if within(self.bounds[h])}

    def _vertices(self):
        """Snap points: ends and corners of the lines (curves give only their ends)."""
        if getattr(self, "_vertex_grid", None) is not None:
            return self._vertex_grid
        grid: dict[tuple[int, int], list[tuple[QPointF, str]]] = defaultdict(list)
        for handle, path in self.paths.items():
            for polygon in path.toSubpathPolygons():
                count = polygon.count()
                if count == 0:
                    continue
                points = [polygon.at(i) for i in range(count)] if count <= 48 else \
                    [polygon.at(0), polygon.at(count - 1)]
                for p in points:
                    key = (int((p.x() - self.origin.x()) // self.cell), int((p.y() - self.origin.y()) // self.cell))
                    grid[key].append((p, handle))
        self._vertex_grid = grid
        return grid

    def nearest_vertex(self, point: QPointF, tolerance: float, *, exclude=frozenset()) -> QPointF | None:
        grid = self._vertices()
        cx = int((point.x() - self.origin.x()) // self.cell)
        cy = int((point.y() - self.origin.y()) // self.cell)
        reach = max(1, int(tolerance // self.cell) + 1)
        best, best_d = None, tolerance
        for x in range(cx - reach, cx + reach + 1):
            for y in range(cy - reach, cy + reach + 1):
                for p, handle in grid.get((x, y), ()):
                    if handle in exclude:
                        continue
                    d = math.hypot(p.x() - point.x(), p.y() - point.y())
                    if d <= best_d:
                        best, best_d = p, d
        return best
