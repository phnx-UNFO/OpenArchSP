"""Vertical check of a vehicle driven along a section drawing.

The section is read as drawn: across the page is distance along the driveway,
up the page is height. Ground lines are driven on, overhead lines are what the
roof must clear, and boundary lines must not be touched by the body at all.

The car checks follow AS/NZS 2890.1:2004: the ground clearance templates of
Appendix C (the wheels are knife edges, and the underside line between them
must not fall below the ground), headroom measured square to the line between
the wheels as in Figure 5.3, and the grade changes that need a transition.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, replace

import numpy as np
from shapely.geometry import LineString, Polygon
from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union

from openarchsp.sketch import SketchElement, simplify
from openarchsp.standard_profiles import standard_vehicle_geometries
from openarchsp.swept_path import swept_spans

Point = tuple[float, float]

GROUND, OVERHEAD, BOUNDARY = "ground", "overhead", "boundary"
ROLES = {GROUND: "Ground", OVERHEAD: "Overhead", BOUNDARY: "Boundary"}

GRID_M = 0.01           # spacing of the height profiles
TRAVEL_STEP_M = 0.05    # spacing of the checked positions
BODY_STEP_M = 0.05      # spacing of the checked points along the vehicle
BRIDGE_M = 0.5          # gaps in the ground shorter than this are driven across
MAX_LENGTH_M = 2000.0

# AS/NZS 2890.1:2004 clause 2.5.3: sharper changes of grade need a transition.
SUMMIT_LIMIT = 0.125
SAG_LIMIT = 0.15


@dataclass(frozen=True)
class SideProfile:
    """A vehicle seen from the side. Lengths in metres, angles in degrees."""

    id: str
    name: str
    wheelbase_m: float
    front_overhang_m: float
    rear_overhang_m: float
    ground_clearance_m: float
    approach_deg: float
    departure_deg: float
    headroom_m: float
    wheel_radius_m: float
    template: bool = False      # wheels touch the ground at a point, as the AS template does
    source: str = ""

    def __post_init__(self) -> None:
        values = (self.wheelbase_m, self.front_overhang_m, self.rear_overhang_m, self.ground_clearance_m,
                  self.approach_deg, self.departure_deg, self.headroom_m, self.wheel_radius_m)
        if not all(math.isfinite(v) for v in values):
            raise ValueError("Vehicle sizes must be numbers.")
        if min(self.wheelbase_m, self.headroom_m, self.wheel_radius_m) <= 0 or min(values) < 0:
            raise ValueError("Vehicle sizes must be positive.")
        if max(self.approach_deg, self.departure_deg) >= 80 or self.ground_clearance_m >= self.headroom_m:
            raise ValueError("Check the approach and departure angles, ground clearance and headroom.")

    @property
    def length_m(self) -> float:
        return self.rear_overhang_m + self.wheelbase_m + self.front_overhang_m

    def to_dict(self) -> dict:
        return asdict(self)

    @staticmethod
    def from_dict(data: dict) -> "SideProfile":
        return SideProfile(**{
            key: str(data[key]) if key in ("id", "name", "source")
            else bool(data[key]) if key == "template" else float(data[key])
            for key in SideProfile.__dataclass_fields__
        })


def _standard_profiles() -> dict[str, SideProfile]:
    source = "AS/NZS 2890.1:2004 Appendix C ground clearance template; 2.2 m headroom from clause 5.3"
    made = [
        SideProfile("b99", "B99 car", 3.05, 0.95, 1.2, 0.12, 10, 10, 2.2, 0.33, True, source),
        SideProfile("b85", "B85 car", 2.8, 0.92, 1.19, 0.12, 10, 10, 2.2, 0.33, True, source),
    ]
    for key, geometry in standard_vehicle_geometries().items():
        if len(geometry.units) != 1 or key.startswith("passenger"):
            continue        # cars are covered by the templates; combinations bend at the coupling
        unit, wheelbase = geometry.units[0], geometry.steer_axle_m
        made.append(SideProfile(
            key, geometry.name, wheelbase, unit.front_extent_m - wheelbase, unit.rear_extent_m,
            0.2, 10, 10, 4.5, 0.5, False,
            "Lengths from the vehicle library. Ground clearance, angles and headroom are assumed: check them",
        ))
    return {profile.id: profile for profile in made}


STANDARD_PROFILES = _standard_profiles()


@dataclass(frozen=True)
class Section:
    """The section drawing of a project and what has been marked on it."""

    name: str                       # the drawing it came from
    file: str                       # its DXF copy in the project's working folder
    units: float                    # drawing units per metre
    lines: tuple[tuple[str, SketchElement], ...] = ()
    profile: SideProfile = STANDARD_PROFILES["b99"]
    facing: int = 1                 # 1: the front is to the right, -1: to the left

    def with_line(self, role: str, element: SketchElement) -> "Section":
        return replace(self, lines=(*self.lines, (role, element)))

    def without(self, ids) -> "Section":
        return replace(self, lines=tuple(entry for entry in self.lines if entry[1].id not in ids))

    def with_element(self, element: SketchElement) -> "Section":
        return replace(self, lines=tuple((role, element if old.id == element.id else old)
                                         for role, old in self.lines))

    def find(self, element_id: str) -> SketchElement | None:
        return next((element for _role, element in self.lines if element.id == element_id), None)

    def polylines(self, role: str) -> list[list[Point]]:
        """Lines of a role in metres, closed shapes closed."""
        return [
            [(x / self.units, y / self.units)
             for x, y in (*element.points, *(element.points[:1] if element.closed else ()))]
            for kind, element in self.lines if kind == role
        ]

    def to_dict(self) -> dict:
        return {"name": self.name, "units": self.units, "facing": self.facing, "profile": self.profile.to_dict(),
                "lines": [{"role": role, **element.to_dict()} for role, element in self.lines]}

    @staticmethod
    def from_dict(data: dict, file: str) -> "Section":
        units, facing = float(data["units"]), int(data["facing"])
        if not 1e-6 <= units <= 1e9 or facing not in (1, -1):
            raise ValueError("Invalid section settings.")
        lines = []
        for entry in data["lines"]:
            if entry["role"] not in ROLES:
                raise ValueError("Invalid section line.")
            lines.append((entry["role"], SketchElement.from_dict(entry)))
        return Section(str(data["name"]), file, units, tuple(lines), SideProfile.from_dict(data["profile"]), facing)


@dataclass(frozen=True)
class GradeChange:
    x_m: float
    z_m: float
    before: float       # grades as rise over run, left to right
    after: float

    @property
    def change(self) -> float:
        return self.after - self.before

    @property
    def too_sharp(self) -> bool:
        return self.change < -SUMMIT_LIMIT - 1e-6 or self.change > SAG_LIMIT + 1e-6


@dataclass(frozen=True)
class Tightest:
    gap_m: float        # to spare; below zero it touches
    index: int          # position along the run
    point: Point        # where on the vehicle, in section metres
    part: str


@dataclass(frozen=True)
class SectionResult:
    left_wheel: np.ndarray      # (n, 2) wheel contact points, or axle points less the wheel radius
    right_wheel: np.ndarray
    under: Tightest
    overhead: Tightest | None
    boundary_hits: tuple[Point, ...]
    swept: BaseGeometry
    grades: tuple[GradeChange, ...]
    steepest: float
    notes: tuple[str, ...]

    @property
    def count(self) -> int:
        return len(self.left_wheel)

    @property
    def conforms(self) -> bool:
        return (self.under.gap_m >= -1e-4 and (self.overhead is None or self.overhead.gap_m >= -1e-4)
                and not self.boundary_hits)


def _heights(lines: list[list[Point]], x0: float, count: int, highest: bool) -> np.ndarray:
    """The highest (or lowest) of ``lines`` at each grid point; NaN where there is none."""
    heights = np.full(count, -np.inf if highest else np.inf)
    keep = np.maximum if highest else np.minimum
    for line in lines:
        for (xa, za), (xb, zb) in zip(line, line[1:]):
            if xb < xa:
                xa, za, xb, zb = xb, zb, xa, za
            first = max(0, math.ceil((xa - x0) / GRID_M - 1e-9))
            last = min(count - 1, math.floor((xb - x0) / GRID_M + 1e-9))
            if first <= last:
                if xb - xa < GRID_M:
                    values = np.full(last - first + 1, max(za, zb) if highest else min(za, zb))
                else:
                    t = (x0 + np.arange(first, last + 1) * GRID_M - xa) / (xb - xa)
                    values = za + (zb - za) * np.clip(t, 0, 1)
                heights[first:last + 1] = keep(heights[first:last + 1], values)
    heights[~np.isfinite(heights)] = np.nan
    return heights


def _driven_run(heights: np.ndarray) -> tuple[int, int, int]:
    """(first, last, number of runs) of the longest ground, filling short gaps in place."""
    known = np.flatnonzero(~np.isnan(heights))
    breaks = np.flatnonzero(np.diff(known) > BRIDGE_M / GRID_M)
    starts = [0, *(breaks + 1)]
    ends = [*breaks, len(known) - 1]
    runs = [(known[a], known[b]) for a, b in zip(starts, ends)]
    first, last = max(runs, key=lambda run: run[1] - run[0])
    inside = known[(known >= first) & (known <= last)]
    span = np.arange(first, last + 1)
    heights[first:last + 1] = np.interp(span, inside, heights[inside])
    return int(first), int(last), len(runs)


def _rolled(heights: np.ndarray, radius: float) -> np.ndarray:
    """Height of the bottom of a wheel of ``radius`` resting on the ground at each grid point."""
    reach = int(radius / GRID_M)
    padded = np.pad(heights, reach, constant_values=-np.inf)
    best = np.full(len(heights), -np.inf)
    for offset in range(-reach, reach + 1):
        drop = radius - math.sqrt(max(0.0, radius * radius - (offset * GRID_M) ** 2))
        np.maximum(best, padded[reach + offset:reach + offset + len(heights)] - drop, out=best)
    return best


def _grade_changes(x: np.ndarray, z: np.ndarray) -> tuple[tuple[GradeChange, ...], float]:
    """Changes of grade of at least 1 %, and the steepest grade, ignoring bumps under 15 mm."""
    points = simplify(list(zip(x.tolist(), z.tolist())), 0.015)
    grades = [(b[1] - a[1]) / (b[0] - a[0]) for a, b in zip(points, points[1:])]
    changes = tuple(GradeChange(*point, before, after)
                    for point, before, after in zip(points[1:], grades, grades[1:]) if abs(after - before) >= 0.01)
    return changes, max(grades, key=abs)


def side_outline(profile: SideProfile, facing: int) -> tuple[np.ndarray, np.ndarray]:
    """(stations, heights) of the underside, measured from the left wheel along the line between the wheels."""
    left, right = ((profile.rear_overhang_m, profile.front_overhang_m) if facing > 0
                   else (profile.front_overhang_m, profile.rear_overhang_m))
    left_angle, right_angle = ((profile.departure_deg, profile.approach_deg) if facing > 0
                               else (profile.approach_deg, profile.departure_deg))
    length = left + profile.wheelbase_m + right
    bends = [-left, 0.0, profile.wheelbase_m, profile.wheelbase_m + right]
    # Where the ramp angle from the wheel rises above the flat underside.
    for angle, end, sign in ((left_angle, 0.0, -1), (right_angle, profile.wheelbase_m, 1)):
        if angle > 0:
            bend = end + sign * profile.ground_clearance_m / math.tan(math.radians(angle))
            if -left < bend < profile.wheelbase_m + right:
                bends.append(bend)
    stations = np.unique(np.concatenate([np.linspace(-left, -left + length, math.ceil(length / BODY_STEP_M) + 1), bends]))
    beyond_left = np.maximum(0.0, -stations) * math.tan(math.radians(left_angle))
    beyond_right = np.maximum(0.0, stations - profile.wheelbase_m) * math.tan(math.radians(right_angle))
    return stations, np.maximum(profile.ground_clearance_m, np.maximum(beyond_left, beyond_right))


def body_points(profile: SideProfile, facing: int, left: Point, right: Point) -> list[Point]:
    """The body outline of the vehicle standing with its wheels at ``left`` and ``right``."""
    stations, under = side_outline(profile, facing)
    base = profile.wheelbase_m
    fx, fz = (right[0] - left[0]) / base, (right[1] - left[1]) / base
    bends = [0, *(i for i in range(1, len(stations) - 1)
                  if abs(under[i + 1] - 2 * under[i] + under[i - 1]) > 1e-9
                  or abs((under[i + 1] - under[i]) * (stations[i] - stations[i - 1])
                         - (under[i] - under[i - 1]) * (stations[i + 1] - stations[i])) > 1e-9),
             len(stations) - 1]
    local = [(float(stations[i]), float(under[i])) for i in bends]
    local += [(float(stations[-1]), profile.headroom_m), (float(stations[0]), profile.headroom_m)]
    return [(left[0] + s * fx - h * fz, left[1] + s * fz + h * fx) for s, h in local]


def _part(station: float, profile: SideProfile, facing: int) -> str:
    if 0.0 <= station <= profile.wheelbase_m:
        return "between the wheels"
    return "front overhang" if (station > 0) == (facing > 0) else "rear overhang"


def _tightest(gaps: np.ndarray, px: np.ndarray, pz: np.ndarray, stations, profile, facing) -> Tightest | None:
    if np.all(np.isnan(gaps)):
        return None
    pose, station = np.unravel_index(np.nanargmin(gaps), gaps.shape)
    return Tightest(float(gaps[pose, station]), int(pose), (float(px[pose, station]), float(pz[pose, station])),
                    _part(float(stations[station]), profile, facing))


def analyse(section: Section) -> SectionResult:
    """Drive the section's vehicle along its ground lines and measure what it clears."""
    profile, facing = section.profile, section.facing
    ground = section.polylines(GROUND)
    if not ground:
        raise ValueError("Mark the ground the vehicle drives on first.")
    xs = [x for line in ground for x, _z in line]
    x0, span = min(xs), max(xs) - min(xs)
    if span > MAX_LENGTH_M:
        raise ValueError(f"The ground is {span:,.0f} m long. Check the section's drawing units.")
    count = int(span / GRID_M + 1e-6) + 1
    heights = _heights(ground, x0, count, highest=True)
    if np.all(np.isnan(heights)):
        raise ValueError("The ground lines are too short to drive on. Check the section's drawing units.")
    first, last, runs = _driven_run(heights)
    notes = []
    if runs > 1:
        notes.append("The ground lines do not join up, so only the longest run is checked.")
    grid = x0 + np.arange(count) * GRID_M
    x, z = grid[first:last + 1], heights[first:last + 1]
    if x[-1] - x[0] < profile.wheelbase_m + TRAVEL_STEP_M:
        raise ValueError(f"The ground is {x[-1] - x[0]:.2f} m long, shorter than the vehicle's wheelbase. "
                         "Draw more of it, or check the section's drawing units.")
    surface = z if profile.template else _rolled(z, profile.wheel_radius_m)

    # Every position of the left wheel, with the right wheel one wheelbase further on.
    left_x = np.append(np.arange(x[0], x[-1] - 1e-9, TRAVEL_STEP_M), x[-1])
    left_z = np.interp(left_x, x, surface)
    low, high = np.zeros_like(left_x), np.full_like(left_x, profile.wheelbase_m)
    for _ in range(40):
        middle = (low + high) / 2
        rise = np.interp(left_x + middle, x, surface) - left_z
        near = middle * middle + rise * rise < profile.wheelbase_m ** 2
        low, high = np.where(near, middle, low), np.where(near, high, middle)
    right_x = left_x + high
    fits = right_x <= x[-1] + 1e-9
    if not fits.any():
        raise ValueError("The ground is too short for the vehicle.")
    left_x, left_z, right_x = left_x[fits], left_z[fits], right_x[fits]
    right_z = np.interp(right_x, x, surface)

    base = np.hypot(right_x - left_x, right_z - left_z)
    fx, fz = ((right_x - left_x) / base)[:, None], ((right_z - left_z) / base)[:, None]
    stations, under = side_outline(profile, facing)

    def body_at(level) -> tuple[np.ndarray, np.ndarray]:
        return left_x[:, None] + stations * fx - level * fz, left_z[:, None] + stations * fz + level * fx

    ux, uz = body_at(under)
    under_gaps = uz - np.interp(ux, x, z, left=np.nan, right=np.nan)
    rx, rz = body_at(profile.headroom_m)
    overhead = None
    if overhead_lines := section.polylines(OVERHEAD):
        above = _heights(overhead_lines, x0, count, highest=False)
        # Square to the line between the wheels, as in AS/NZS 2890.1 Figure 5.3.
        overhead = _tightest((np.interp(rx, grid, above, left=np.nan, right=np.nan) - rz) * fx,
                             rx, rz, stations, profile, facing)
        if overhead is None:
            notes.append("No overhead line is above the ground that is driven on.")

    bodies = [Polygon(body_points(profile, facing, a, b))
              for a, b in zip(zip(left_x, left_z), zip(right_x, right_z))]
    swept = unary_union(list(swept_spans(bodies))) if len(bodies) > 1 else bodies[0]
    hits = []
    inner = swept.buffer(-0.001)
    for line in section.polylines(BOUNDARY):
        touching = LineString(line).intersection(inner)
        for part in getattr(touching, "geoms", [touching]):
            if not part.is_empty:
                hits.append(tuple(part.representative_point().coords[0]))
    grades, steepest = _grade_changes(x, z)
    return SectionResult(
        np.column_stack([left_x, left_z]), np.column_stack([right_x, right_z]),
        _tightest(under_gaps, ux, uz, stations, profile, facing), overhead, tuple(hits), swept.simplify(0.0002),
        grades, steepest, tuple(notes),
    )
