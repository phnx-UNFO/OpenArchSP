"""Linework drawn over the site: lines, rectangles, arcs, splines and ellipses.

Every element is kept as a polyline in drawing units (curves are sampled
finely), with the name of the tool that drew it. That keeps saving, picking
and exporting simple; the curve tools work out their own geometry from the
points clicked, after the Revit Draw panel.
"""

from __future__ import annotations

import math
import uuid
from dataclasses import dataclass, replace

Point = tuple[float, float]

TOOLS = {
    "line": "Line",
    "rect": "Rectangle",
    "circle": "Circle",
    "arc_3pt": "Start-end-radius arc",
    "arc_centre": "Centre-ends arc",
    "arc_tangent": "Tangent end arc",
    "fillet": "Fillet arc",
    "spline": "Spline",
    "ellipse": "Ellipse",
    "ellipse_partial": "Partial ellipse",
    "pick": "Pick lines",
}

# Clicks each tool needs (None: open-ended, finished with Enter or a right-click).
CLICKS = {
    "line": 2, "rect": 2, "circle": 2, "arc_3pt": 3,
    "arc_centre": 3, "arc_tangent": 2, "ellipse": 3, "ellipse_partial": 3, "spline": None,
}

PROMPTS = {
    "line": ("Click the start of the line", "Click the end · lines chain on · Esc or right-click stops"),
    "rect": ("Click a corner", "Click the opposite corner"),
    "circle": ("Click the centre", "Click a point on the circle"),
    "arc_3pt": ("Click the start of the arc", "Click the end of the arc", "Click a point on the arc to set its radius"),
    "arc_centre": ("Click the centre", "Click the start of the arc", "Click the end of the arc"),
    "arc_tangent": ("Click the end of a line or arc to continue from", "Click the end of the arc"),
    "fillet": ("Click the first line", "Click the second line", "Move to set the radius, then click"),
    "spline": ("Click the first point", "Click the next point · Enter or right-click finishes"),
    "ellipse": ("Click the centre", "Click the end of the first axis", "Click to set the second axis"),
    "ellipse_partial": ("Click one end of the axis", "Click the other end", "Click to set the radius"),
    "pick": ("Click a line, or drag a window round several",),
}


def _pts(values) -> tuple[Point, ...]:
    return tuple((float(x), float(y)) for x, y in values)


@dataclass(frozen=True)
class SketchElement:
    """One drawn element.

    ``controls`` are the points that define it (a line's ends, a circle's
    centre and a point on it, a spline's control points ...); ``points`` is
    the polyline drawn from them. ``params`` holds anything else the shape
    needs, such as the start direction of a tangent arc. A ``boundary``
    element is a site boundary: crossing it makes a path non-conforming.
    """

    id: str
    kind: str
    points: tuple[Point, ...]
    closed: bool = False
    controls: tuple[Point, ...] = ()
    params: tuple[float, ...] = ()
    boundary: bool = False

    @staticmethod
    def new(kind: str, points, closed: bool = False, controls=None, params=()) -> "SketchElement":
        points = _pts(points)
        return SketchElement(uuid.uuid4().hex, kind, points, closed,
                             _pts(controls) if controls is not None else points, tuple(float(v) for v in params))

    @staticmethod
    def build(kind: str, controls, params=()) -> "SketchElement | None":
        """A new element of ``kind`` defined by ``controls``."""
        made = element_shape(kind, _pts(controls), tuple(params))
        if made is None:
            return None
        points, closed = made
        return SketchElement(uuid.uuid4().hex, kind, _pts(points), closed, _pts(controls),
                             tuple(float(v) for v in params))

    def with_controls(self, controls) -> "SketchElement":
        """The same element reshaped by new control points."""
        controls = _pts(controls)
        made = element_shape(self.kind, controls, self.params)
        if made is None:
            return self
        points, closed = made
        return replace(self, points=_pts(points), closed=closed, controls=controls)

    def moved(self, dx: float, dy: float) -> "SketchElement":
        return replace(self, points=tuple((x + dx, y + dy) for x, y in self.points),
                       controls=tuple((x + dx, y + dy) for x, y in self.controls))

    def to_dict(self) -> dict:
        data = {"id": self.id, "kind": self.kind, "points": [list(p) for p in self.points], "closed": self.closed}
        if self.controls and self.controls != self.points:
            data["controls"] = [list(p) for p in self.controls]
        if self.params:
            data["params"] = list(self.params)
        if self.boundary:
            data["boundary"] = True
        return data

    @staticmethod
    def from_dict(data: dict) -> "SketchElement":
        points = _pts(data["points"])
        if len(points) < 2 or not all(math.isfinite(v) for p in points for v in p):
            raise ValueError("Invalid sketch line.")
        controls = _pts(data["controls"]) if data.get("controls") else points
        params = tuple(float(v) for v in data.get("params", ()))
        kind = str(data.get("kind", "line"))
        if kind in ("polygon_in", "polygon_out"):    # from the polygon tools of older versions
            kind, controls = "polyline", points
        return SketchElement(str(data["id"]), kind, points, bool(data.get("closed", False)), controls, params,
                             bool(data.get("boundary", False)))

    def grips(self) -> list[tuple[str, Point]]:
        """(role, point) of the stretch points shown when the element is selected.

        A role is a control's index, ``corner:k`` for a rectangle's corners,
        or ``centre`` to move the whole element.
        """
        c = self.controls
        kind = self.kind
        if kind == "rect" and len(c) == 2:
            (x0, y0), (x1, y1) = c
            return [("corner:0", (x0, y0)), ("corner:1", (x1, y0)), ("corner:2", (x1, y1)), ("corner:3", (x0, y1))]
        if kind in ("circle", "ellipse", "arc_centre") and c:
            return [("centre", c[0])] + [(str(i), p) for i, p in enumerate(c) if i > 0]
        if kind == "ellipse_partial" and len(c) == 3:
            (ax, ay), (bx, by) = c[0], c[1]
            return [(str(i), p) for i, p in enumerate(c)] + [("centre", ((ax + bx) / 2, (ay + by) / 2))]
        return [(str(i), p) for i, p in enumerate(c)]

    def drag_grip(self, role: str, point: Point) -> "SketchElement":
        """The element after its stretch point ``role`` moves to ``point``."""
        c = list(self.controls)
        if role == "centre":
            if self.kind == "ellipse_partial":
                (ax, ay), (bx, by) = c[0], c[1]
                origin = ((ax + bx) / 2, (ay + by) / 2)
            else:
                origin = c[0]
            return self.moved(point[0] - origin[0], point[1] - origin[1])
        if role.startswith("corner:") and len(c) == 2:
            k = int(role.split(":")[1])
            (x0, y0), (x1, y1) = c
            if k == 0:
                x0, y0 = point
            elif k == 1:
                x1, y0 = point
            elif k == 2:
                x1, y1 = point
            else:
                x0, y1 = point
            return self.with_controls([(x0, y0), (x1, y1)])
        index = int(role)
        c[index] = point
        return self.with_controls(c)

    def anchor_for(self, role: str) -> Point | None:
        """The point a stretch is measured from for Ortho (the neighbouring control)."""
        c = self.controls
        if not role.isdigit() or len(c) < 2:
            return None
        index = int(role)
        if self.kind in ("circle", "ellipse", "arc_centre"):
            return c[0]
        return c[index - 1] if index > 0 else c[1]

    def dimensions(self) -> list[tuple[str, str, float, Point, Point, bool]]:
        """(name, prefix, length, from, to, editable) of the sizes shown beside the element."""
        c, pts = self.controls, self.points
        if self.kind == "rect" and len(pts) == 4:
            return [("width", "", math.dist(pts[0], pts[1]), pts[0], pts[1], True),
                    ("height", "", math.dist(pts[1], pts[2]), pts[1], pts[2], True)]
        if self.kind in ("circle", "arc_centre") and len(c) >= 2:
            return [("radius", "R ", math.dist(c[0], c[1]), c[0], c[1], True)]
        if len(pts) == 2:
            return [("length", "", math.dist(*pts), pts[0], pts[1], len(c) == 2)]
        middle = max(1, len(pts) // 2)
        return [("total", "L ", self.length(), pts[middle - 1], pts[middle], False)]

    def with_dimension(self, name: str, value: float) -> "SketchElement":
        """The element with one of its ``dimensions`` set, keeping its first point where it is."""
        if value <= 0 or len(self.controls) < 2:
            return self
        c = list(self.controls)
        (x0, y0), (x1, y1) = c[0], c[1]
        if name == "width":
            c[1] = (x0 + math.copysign(value, x1 - x0), y1)
        elif name == "height":
            c[1] = (x1, y0 + math.copysign(value, y1 - y0))
        elif name in ("length", "radius"):
            present = math.dist(c[0], c[1])
            if present < 1e-12:
                return self
            c[1] = (x0 + (x1 - x0) * value / present, y0 + (y1 - y0) * value / present)
        else:
            return self
        return self.with_controls(c)

    def length(self) -> float:
        pts = list(self.points) + ([self.points[0]] if self.closed else [])
        return sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))


def _steps(angle: float) -> int:
    return max(8, int(abs(angle) / math.radians(4)) + 1)


def arc_points(centre: Point, radius: float, start: float, sweep: float) -> list[Point]:
    n = _steps(sweep)
    cx, cy = centre
    return [(cx + radius * math.cos(start + sweep * i / n), cy + radius * math.sin(start + sweep * i / n))
            for i in range(n + 1)]


def circle_through(a: Point, b: Point, c: Point):
    """Centre and radius of the circle through three points, or None if they line up."""
    (ax, ay), (bx, by), (cx, cy) = a, b, c
    d = 2 * (ax * (by - cy) + bx * (cy - ay) + cx * (ay - by))
    if abs(d) < 1e-12:
        return None
    ux = ((ax * ax + ay * ay) * (by - cy) + (bx * bx + by * by) * (cy - ay) + (cx * cx + cy * cy) * (ay - by)) / d
    uy = ((ax * ax + ay * ay) * (cx - bx) + (bx * bx + by * by) * (ax - cx) + (cx * cx + cy * cy) * (bx - ax)) / d
    return (ux, uy), math.dist((ux, uy), a)


def _ccw_sweep(a0: float, a1: float) -> float:
    return (a1 - a0) % (2 * math.pi)


def arc_3pt(start: Point, end: Point, through: Point) -> list[Point]:
    circle = circle_through(start, through, end)
    if circle is None:
        return [start, end]
    centre, r = circle
    a0 = math.atan2(start[1] - centre[1], start[0] - centre[0])
    a1 = math.atan2(end[1] - centre[1], end[0] - centre[0])
    am = math.atan2(through[1] - centre[1], through[0] - centre[0])
    sweep = _ccw_sweep(a0, a1)
    if _ccw_sweep(a0, am) > sweep:   # the mid point lies the other way round
        sweep -= 2 * math.pi
    return arc_points(centre, r, a0, sweep)


def arc_centre_ends(centre: Point, start: Point, end: Point) -> list[Point]:
    r = math.dist(centre, start)
    a0 = math.atan2(start[1] - centre[1], start[0] - centre[0])
    a1 = math.atan2(end[1] - centre[1], end[0] - centre[0])
    sweep = math.atan2(math.sin(a1 - a0), math.cos(a1 - a0))   # the shorter way, as in Revit
    return arc_points(centre, r, a0, sweep)


def arc_tangent(start: Point, direction: Point, end: Point) -> list[Point]:
    """Arc leaving ``start`` along ``direction`` and ending at ``end``."""
    tx, ty = direction
    length = math.hypot(tx, ty) or 1.0
    tx, ty = tx / length, ty / length
    nx, ny = -ty, tx
    dx, dy = end[0] - start[0], end[1] - start[1]
    across = dx * nx + dy * ny
    if abs(across) < 1e-9:
        return [start, end]
    r = (dx * dx + dy * dy) / (2 * across)          # signed: + turns left
    centre = (start[0] + nx * r, start[1] + ny * r)
    a0 = math.atan2(start[1] - centre[1], start[0] - centre[0])
    a1 = math.atan2(end[1] - centre[1], end[0] - centre[0])
    sweep = _ccw_sweep(a0, a1) if r > 0 else -_ccw_sweep(a1, a0)
    return arc_points(centre, abs(r), a0, sweep)


def ellipse_points(centre: Point, axis_end: Point, minor: float, start: float = 0.0,
                   sweep: float = 2 * math.pi) -> list[Point]:
    major = math.dist(centre, axis_end)
    rot = math.atan2(axis_end[1] - centre[1], axis_end[0] - centre[0])
    n = max(16, int(abs(sweep) / math.radians(3)))
    out = []
    for i in range(n + 1):
        t = start + sweep * i / n
        x, y = major * math.cos(t), minor * math.sin(t)
        out.append((centre[0] + x * math.cos(rot) - y * math.sin(rot),
                    centre[1] + x * math.sin(rot) + y * math.cos(rot)))
    return out


def _distance_from_line(p: Point, a: Point, b: Point) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    length = math.hypot(dx, dy) or 1.0
    return ((p[0] - a[0]) * dy - (p[1] - a[1]) * dx) / length


def catmull_rom(points: list[Point]) -> list[Point]:
    if len(points) < 3:
        return list(points)
    pts = [points[0]] + list(points) + [points[-1]]
    out = []
    for i in range(1, len(pts) - 2):
        p0, p1, p2, p3 = pts[i - 1], pts[i], pts[i + 1], pts[i + 2]
        n = max(6, int(math.dist(p1, p2) / max(math.dist(points[0], points[-1]), 1e-9) * 60))
        for k in range(n):
            t = k / n
            t2, t3 = t * t, t * t * t
            out.append(tuple(0.5 * ((2 * p1[j]) + (-p0[j] + p2[j]) * t
                                    + (2 * p0[j] - 5 * p1[j] + 4 * p2[j] - p3[j]) * t2
                                    + (-p0[j] + 3 * p1[j] - 3 * p2[j] + p3[j]) * t3) for j in (0, 1)))
    out.append(points[-1])
    return out


def shape(tool: str, clicks: list[Point], *, tangent: Point | None = None):
    """(points, closed) for a tool's clicked points, or None if more are needed."""
    if tool in ("line", "rect", "circle") and len(clicks) < 2:
        return None
    if tool == "line":
        return [clicks[0], clicks[1]], False
    if tool == "rect":
        (x0, y0), (x1, y1) = clicks[0], clicks[1]
        return [(x0, y0), (x1, y0), (x1, y1), (x0, y1)], True
    if tool == "circle":
        r = math.dist(clicks[0], clicks[1])
        return arc_points(clicks[0], r, 0.0, 2 * math.pi)[:-1], True
    if tool == "arc_3pt":
        if len(clicks) == 2:
            return [clicks[0], clicks[1]], False
        return (arc_3pt(clicks[0], clicks[1], clicks[2]), False) if len(clicks) >= 3 else None
    if tool == "arc_centre":
        if len(clicks) == 2:
            r = math.dist(clicks[0], clicks[1])
            return arc_points(clicks[0], r, 0.0, 2 * math.pi)[:-1], True
        return (arc_centre_ends(*clicks[:3]), False) if len(clicks) >= 3 else None
    if tool == "arc_tangent":
        if len(clicks) < 2 or tangent is None:
            return None
        return arc_tangent(clicks[0], tangent, clicks[1]), False
    if tool == "spline":
        return (catmull_rom(clicks), False) if len(clicks) >= 2 else None
    if tool == "ellipse":
        if len(clicks) == 2:
            return [clicks[0], clicks[1]], False
        if len(clicks) >= 3:
            minor = abs(_distance_from_line(clicks[2], clicks[0], clicks[1])) or 1e-6
            return ellipse_points(clicks[0], clicks[1], minor)[:-1], True
        return None
    if tool == "ellipse_partial":
        if len(clicks) == 2:
            return [clicks[0], clicks[1]], False
        if len(clicks) >= 3:
            a, b = clicks[0], clicks[1]
            centre = ((a[0] + b[0]) / 2, (a[1] + b[1]) / 2)
            side = _distance_from_line(clicks[2], a, b)
            minor = abs(side) or 1e-6
            # Half the ellipse, on the side of the third click.
            return ellipse_points(centre, b, minor, 0.0, math.pi if side < 0 else -math.pi), False
        return None
    return None


def end_tangent(element: SketchElement, point: Point, tolerance: float) -> tuple[Point, Point] | None:
    """If ``point`` is near an open end of ``element``: (that end, direction leaving it)."""
    if element.closed or len(element.points) < 2:
        return None
    pts = element.points
    if math.dist(point, pts[-1]) <= tolerance:
        (x0, y0), (x1, y1) = pts[-2], pts[-1]
        return pts[-1], (x1 - x0, y1 - y0)
    if math.dist(point, pts[0]) <= tolerance:
        (x0, y0), (x1, y1) = pts[1], pts[0]
        return pts[0], (x1 - x0, y1 - y0)
    return None


def _intersect(a0: Point, a1: Point, b0: Point, b1: Point) -> Point | None:
    d = (a1[0] - a0[0]) * (b1[1] - b0[1]) - (a1[1] - a0[1]) * (b1[0] - b0[0])
    if abs(d) < 1e-12:
        return None
    t = ((b0[0] - a0[0]) * (b1[1] - b0[1]) - (b0[1] - a0[1]) * (b1[0] - b0[0])) / d
    return (a0[0] + (a1[0] - a0[0]) * t, a0[1] + (a1[1] - a0[1]) * t)


def fillet(line_a: SketchElement, line_b: SketchElement, cursor: Point):
    """Fillet two straight lines with an arc whose middle follows ``cursor``.

    Returns (trimmed a points, trimmed b points, arc points) or None.
    """
    if len(line_a.points) != 2 or len(line_b.points) != 2:
        return None
    a0, a1 = line_a.points
    b0, b1 = line_b.points
    corner = _intersect(a0, a1, b0, b1)
    if corner is None:
        return None
    # Keep each line's far end; it runs from that end towards the corner.
    far_a = a0 if math.dist(a0, corner) > math.dist(a1, corner) else a1
    far_b = b0 if math.dist(b0, corner) > math.dist(b1, corner) else b1
    ua = ((far_a[0] - corner[0]), (far_a[1] - corner[1]))
    ub = ((far_b[0] - corner[0]), (far_b[1] - corner[1]))
    la, lb = math.hypot(*ua), math.hypot(*ub)
    if la < 1e-9 or lb < 1e-9:
        return None
    ua, ub = (ua[0] / la, ua[1] / la), (ub[0] / lb, ub[1] / lb)
    angle = math.acos(max(-1.0, min(1.0, ua[0] * ub[0] + ua[1] * ub[1])))
    if angle < 1e-3 or angle > math.pi - 1e-3:
        return None
    half = angle / 2
    bis = (ua[0] + ub[0], ua[1] + ub[1])
    bl = math.hypot(*bis)
    bis = (bis[0] / bl, bis[1] / bl)
    along = max(1e-6, (cursor[0] - corner[0]) * bis[0] + (cursor[1] - corner[1]) * bis[1])
    r = along / (1 / math.sin(half) - 1)
    tangent = r / math.tan(half)
    tangent = min(tangent, la, lb)
    r = tangent * math.tan(half)
    ta = (corner[0] + ua[0] * tangent, corner[1] + ua[1] * tangent)
    tb = (corner[0] + ub[0] * tangent, corner[1] + ub[1] * tangent)
    centre_d = r / math.sin(half)
    centre = (corner[0] + bis[0] * centre_d, corner[1] + bis[1] * centre_d)
    a_start = math.atan2(ta[1] - centre[1], ta[0] - centre[0])
    a_end = math.atan2(tb[1] - centre[1], tb[0] - centre[0])
    sweep = math.atan2(math.sin(a_end - a_start), math.cos(a_end - a_start))
    return [far_a, ta], [tb, far_b], arc_points(centre, r, a_start, sweep)


def simplify(points: list[Point], tolerance: float) -> list[Point]:
    """Douglas-Peucker: fewer points along the same line, within ``tolerance``."""
    if len(points) < 3:
        return list(points)
    a, b = points[0], points[-1]
    worst, index = 0.0, 0
    for i in range(1, len(points) - 1):
        d = abs(_distance_from_line(points[i], a, b)) if math.dist(a, b) > 1e-12 else math.dist(points[i], a)
        if d > worst:
            worst, index = d, i
    if worst <= tolerance:
        return [a, b]
    return simplify(points[: index + 1], tolerance)[:-1] + simplify(points[index:], tolerance)


def nearest_on(element: SketchElement, point: Point) -> float:
    pts = list(element.points) + ([element.points[0]] if element.closed else [])
    best = math.inf
    for a, b in zip(pts, pts[1:]):
        dx, dy = b[0] - a[0], b[1] - a[1]
        span = dx * dx + dy * dy
        t = 0.0 if span < 1e-18 else max(0.0, min(1.0, ((point[0] - a[0]) * dx + (point[1] - a[1]) * dy) / span))
        best = min(best, math.dist(point, (a[0] + dx * t, a[1] + dy * t)))
    return best


def element_shape(kind: str, controls: tuple, params: tuple = ()):
    """(points, closed) drawn from an element's control points."""
    if kind in ("line", "pick", "polyline"):
        return (list(controls), False) if len(controls) >= 2 else None
    if kind == "fillet":
        return (arc_3pt(*controls[:3]), False) if len(controls) >= 3 else None
    if kind == "arc_tangent":
        tangent = (params[0], params[1]) if len(params) >= 2 else None
        return shape(kind, list(controls), tangent=tangent)
    if kind == "spline":
        return (catmull_rom(list(controls)), False) if len(controls) >= 2 else None
    return shape(kind, list(controls))


def snap_targets(elements) -> list[Point]:
    """Points the cursor snaps to on sketch elements: ends, vertices and centres."""
    points: list[Point] = []
    for element in elements:
        if element.kind in ("circle", "ellipse", "arc_centre"):
            points.append(element.controls[0])
        if element.kind == "rect":
            points.extend(element.points)
        elif element.kind in ("line", "pick", "polyline", "spline"):
            points.extend(element.controls)
        if not element.closed:
            points.extend([element.points[0], element.points[-1]])
    return points
