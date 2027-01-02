"""Low-speed, no-slip kinematics for steer-axle-guided vehicle combinations.

All dimensions are metres. Unit reference points are the centres of their
rearmost axle groups. This is a geometric low-speed model; it does not model
tyre forces, suspension, load transfer, or high-speed transient behaviour.
"""

from __future__ import annotations

import math
from bisect import bisect_right
from dataclasses import asdict, dataclass, replace
from collections.abc import Sequence
from itertools import accumulate

from shapely.geometry import Polygon
from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union

from openarchsp.manoeuvre import DRY_TURN_PER_M, ON_POINT_M, REACH_LIMIT_M, drive_between_stops
from openarchsp.swept_path import swept_spans

Point = tuple[float, float]


@dataclass(frozen=True)
class VehicleUnitGeometry:
    """One vehicle body with axle and coupling offsets from its rear axle group."""

    name: str
    width_m: float
    front_extent_m: float
    rear_extent_m: float
    axle_offsets_m: tuple[float, ...]
    track_m: float
    front_hitch_m: float = 0.0
    rear_hitch_m: float = 0.0
    hitch_width_m: float = 0.25

    def validate(self, *, has_predecessor: bool) -> None:
        if not self.name.strip():
            raise ValueError("Every vehicle unit needs a name.")
        numeric_values = (
            self.width_m,
            self.front_extent_m,
            self.rear_extent_m,
            self.track_m,
            self.front_hitch_m,
            self.rear_hitch_m,
            self.hitch_width_m,
            *self.axle_offsets_m,
        )
        if not all(math.isfinite(value) for value in numeric_values):
            raise ValueError(f"{self.name}: geometry values must be finite numbers.")
        if min(
            self.width_m,
            self.front_extent_m,
            self.rear_extent_m,
            self.track_m,
            self.hitch_width_m,
        ) <= 0:
            raise ValueError(
                f"{self.name}: width, body extents, axle track and hitch width must be positive."
            )
        if not self.axle_offsets_m:
            raise ValueError(f"{self.name}: enter at least one axle position.")
        if any(
            offset > self.front_extent_m or offset < -self.rear_extent_m
            for offset in self.axle_offsets_m
        ):
            raise ValueError(f"{self.name}: an axle lies outside the body extents.")
        if has_predecessor and self.front_hitch_m <= 0:
            raise ValueError(f"{self.name}: enter the distance from its front coupling to its axle group.")


@dataclass(frozen=True)
class CombinationGeometry:
    """Geometry for one steerable lead unit and zero or more towed units."""

    name: str
    units: tuple[VehicleUnitGeometry, ...]
    steer_axle_m: float
    max_steer_deg: float = 35.0
    max_articulation_deg: float = 70.0
    source_reference: str = "User-defined; verify dimensions"

    @property
    def overall_length_m(self) -> float:
        references = [0.0]
        for index in range(1, len(self.units)):
            references.append(
                references[-1]
                - self.units[index - 1].rear_hitch_m
                - self.units[index].front_hitch_m
            )
        front_points = [
            reference + offset
            for reference, unit in zip(references, self.units)
            for offset in (unit.front_extent_m, unit.front_hitch_m, -unit.rear_hitch_m)
        ]
        rear_points = [
            reference + offset
            for reference, unit in zip(references, self.units)
            for offset in (-unit.rear_extent_m, unit.front_hitch_m, -unit.rear_hitch_m)
        ]
        front = max(front_points)
        rear = min(rear_points)
        return front - rear

    @property
    def overall_width_m(self) -> float:
        return max(unit.width_m for unit in self.units)

    def to_dict(self) -> dict[str, object]:
        return asdict(self)

    @classmethod
    def from_dict(cls, value: dict[str, object]) -> "CombinationGeometry":
        raw_units = value.get("units")
        if not isinstance(raw_units, (list, tuple)) or not raw_units:
            raise ValueError("Geometry JSON must contain a non-empty 'units' list.")
        steer_axle_m = float(value["steer_axle_m"])
        units_list: list[VehicleUnitGeometry] = []
        for index, raw in enumerate(raw_units):
            axle_offsets = [float(offset) for offset in raw["axle_offsets_m"]]
            if index == 0 and not any(
                math.isclose(offset, steer_axle_m, abs_tol=1e-6)
                for offset in axle_offsets
            ):
                # Older profiles kept the steering station separately and omitted it
                # from axle traces. Add it during load so it is tracked as an axle.
                axle_offsets.append(steer_axle_m)
            units_list.append(
                VehicleUnitGeometry(
                    name=str(raw["name"]),
                    width_m=float(raw["width_m"]),
                    front_extent_m=float(raw["front_extent_m"]),
                    rear_extent_m=float(raw["rear_extent_m"]),
                    axle_offsets_m=tuple(axle_offsets),
                    track_m=float(raw["track_m"]),
                    front_hitch_m=float(raw.get("front_hitch_m", 0.0)),
                    rear_hitch_m=float(raw.get("rear_hitch_m", 0.0)),
                    hitch_width_m=float(raw.get("hitch_width_m", 0.25)),
                )
            )
        units = tuple(units_list)
        result = cls(
            name=str(value.get("name", "Vehicle combination")),
            units=units,
            steer_axle_m=steer_axle_m,
            max_steer_deg=float(value.get("max_steer_deg", 35.0)),
            max_articulation_deg=float(value.get("max_articulation_deg", 70.0)),
            source_reference=str(value.get("source_reference", "User-defined; verify dimensions")),
        )
        result.validate()
        return result

    def validate(self) -> None:
        if not self.units:
            raise ValueError("A vehicle combination must have at least one unit.")
        if not all(
            math.isfinite(value)
            for value in (
                self.steer_axle_m,
                self.max_steer_deg,
                self.max_articulation_deg,
            )
        ):
            raise ValueError("Steering and articulation parameters must be finite numbers.")
        if self.steer_axle_m <= 0 or self.steer_axle_m >= self.units[0].front_extent_m:
            raise ValueError("The lead steer axle must be ahead of its rear axle and inside the body.")
        if not 0 < self.max_steer_deg < 90:
            raise ValueError("Maximum steering angle must be between 0 and 90 degrees.")
        if not 0 < self.max_articulation_deg < 180:
            raise ValueError("Maximum articulation angle must be between 0 and 180 degrees.")
        for index, unit in enumerate(self.units):
            unit.validate(has_predecessor=index > 0)
        if not any(
            math.isclose(offset, self.steer_axle_m, abs_tol=1e-6)
            for offset in self.units[0].axle_offsets_m
        ):
            raise ValueError("Include the lead steer axle station in the first unit's axle list.")


@dataclass(frozen=True)
class RouteSample:
    point: Point
    heading_rad: float
    curvature_per_m: float
    distance_m: float


@dataclass(frozen=True)
class UnitTrajectory:
    name: str
    reference_points: tuple[Point, ...]
    headings_rad: tuple[float, ...]
    axle_traces: dict[str, tuple[Point, ...]]
    wheel_traces: dict[str, tuple[Point, ...]]
    articulation_deg: tuple[float, ...]


@dataclass(frozen=True)
class SimulationResult:
    envelope: BaseGeometry
    steer_axle_path: tuple[Point, ...]
    target_steer_axle_path: tuple[Point, ...]
    steering_angles_deg: tuple[float, ...]
    units: tuple[UnitTrajectory, ...]
    offtracking_by_axle_m: dict[str, float]
    maximum_articulation_deg: float
    path_length_m: float
    front_wheel_angles_deg: tuple[tuple[float, float], ...]
    max_steering_rate_deg_s: float
    allowed_steering_rate_deg_s: float
    steering_rate_saturated: bool
    maximum_path_error_m: float
    path_complete: bool
    dry_steering: bool = False
    # A parking manoeuvre's pose at each waypoint it drove to, and what to know about it.
    waypoint_poses: tuple[int, ...] = ()
    note: str = ""


# Beyond this tracking error on a reverse leg the vehicle has lost the path.
REVERSE_DIVERGENCE_LIMIT_M = 6.0
# Spacing of points along rounded corners: under 1 mm off the true curve at a 2 m radius.
CURVE_SPACING_M = 0.1
# The vehicle has arrived when it is this close to the end of a leg.
STOP_TOLERANCE_M = 0.001
# Level with the end of a leg but further than this to the side, the vehicle has missed it.
ARRIVAL_LIMIT_M = 0.5
# A parking manoeuvre that misses a waypoint by more than this is not drawn towards it.
SHOWN_MISS_M = 1.5
# With dry steering, the wheels ease from the angle they set off with over this distance.
DRY_STEER_EASE_M = 1.0
# Reversing with dry steering, the wheels turn into a curve over twice this distance.
CURVATURE_EASE_M = 0.9
# Reversing with dry steering, the wheels turn no more than this per metre travelled.
REVERSE_STEER_PER_M = math.radians(50)
# Vertices closer than this to a straight run are dropped from the swept outline.
OUTLINE_TOLERANCE_M = 0.0002


def _unit(angle: float) -> Point:
    return math.cos(angle), math.sin(angle)


def _normal(angle: float) -> Point:
    return -math.sin(angle), math.cos(angle)


def _add(a: Point, b: Point) -> Point:
    return a[0] + b[0], a[1] + b[1]


def _scale(vector: Point, factor: float) -> Point:
    return vector[0] * factor, vector[1] * factor


def _sub(a: Point, b: Point) -> Point:
    return a[0] - b[0], a[1] - b[1]


def _dot(a: Point, b: Point) -> float:
    return a[0] * b[0] + a[1] * b[1]


def _append_sample(
    samples: list[RouteSample], point: Point, heading: float, curvature: float
) -> None:
    if samples:
        distance = math.dist(samples[-1].point, point)
        if distance <= 1e-9:
            return
        total = samples[-1].distance_m + distance
    else:
        total = 0.0
    samples.append(RouteSample(point, heading, curvature, total))


def _transition_curve_samples(
    turn: float, radius_m: float, spacing_m: float
) -> tuple[tuple[Point, float, float], ...]:
    """Create a sampled straight-to-curve-to-straight path with continuous curvature."""
    angle = abs(turn)
    turn_sign = 1.0 if turn > 0 else -1.0
    ramp_angle = min(angle / 4, math.radians(15))
    ramp_length = radius_m * ramp_angle
    circular_length = radius_m * (angle - ramp_angle)
    curve: list[tuple[Point, float, float]] = [((0.0, 0.0), 0.0, 0.0)]
    point = (0.0, 0.0)
    heading = 0.0

    phases = (
        (ramp_length, "in"),
        (circular_length, "arc"),
        (ramp_length, "out"),
    )
    for phase_length, phase in phases:
        steps = max(1, math.ceil(phase_length / spacing_m))
        ds = phase_length / steps if phase_length > 0 else 0.0
        for step in range(steps):
            if phase == "in":
                curvature = (step + 0.5) * ds / (radius_m * ramp_length)
                end_curvature = (step + 1) * ds / (radius_m * ramp_length)
            elif phase == "arc":
                curvature = end_curvature = 1.0 / radius_m
            else:
                curvature = 1.0 / radius_m * (
                    1.0 - (step + 0.5) * ds / ramp_length
                )
                end_curvature = 1.0 / radius_m * (
                    1.0 - (step + 1) * ds / ramp_length
                )
            signed_curvature = turn_sign * curvature
            next_heading = heading + signed_curvature * ds
            if abs(signed_curvature) < 1e-12:
                point = (
                    point[0] + ds * math.cos(heading),
                    point[1] + ds * math.sin(heading),
                )
            else:
                point = (
                    point[0] + (math.sin(next_heading) - math.sin(heading)) / signed_curvature,
                    point[1] + (math.cos(heading) - math.cos(next_heading)) / signed_curvature,
                )
            heading = next_heading
            curve.append((point, heading, turn_sign * end_curvature))

    # The symmetric curvature profile has this exact final heading; remove round-off.
    last_point, _last_heading, _last_curvature = curve[-1]
    curve[-1] = (last_point, turn, 0.0)
    return tuple(curve)


def smooth_steer_axle_path(
    route: Sequence[Point], corner_radius_m: float, spacing_m: float
) -> tuple[RouteSample, ...]:
    """Smooth waypoint turns with curvature ramps and sample the path."""
    if corner_radius_m <= 0 or spacing_m <= 0:
        raise ValueError("Corner radius and sampling spacing must be positive.")
    points: list[Point] = []
    for point in route:
        normalized = float(point[0]), float(point[1])
        if not points or math.dist(points[-1], normalized) > 1e-8:
            points.append(normalized)
    if len(points) < 2:
        raise ValueError("Draw a path with at least two distinct points.")

    directions: list[Point] = []
    segment_lengths: list[float] = []
    for start, end in zip(points, points[1:]):
        delta = _sub(end, start)
        length = math.hypot(*delta)
        segment_lengths.append(length)
        directions.append((delta[0] / length, delta[1] / length))

    curve_spacing_m = min(spacing_m, CURVE_SPACING_M)
    corner_data: dict[
        int, tuple[float, Point, Point, float, tuple[tuple[Point, float, float], ...]]
    ] = {}
    setbacks: dict[int, float] = {}
    for index in range(1, len(points) - 1):
        incoming, outgoing = directions[index - 1], directions[index]
        turn = math.atan2(
            incoming[0] * outgoing[1] - incoming[1] * outgoing[0],
            _dot(incoming, outgoing),
        )
        if abs(turn) < 1e-6:
            continue
        if abs(abs(turn) - math.pi) < math.radians(2):
            raise ValueError("A near-reversal waypoint cannot be rounded as a tangent turn.")
        curve = _transition_curve_samples(turn, corner_radius_m, curve_spacing_m)
        curve_end = curve[-1][0]
        setback = math.hypot(*curve_end) / (2 * math.cos(abs(turn) / 2))
        setbacks[index] = setback
        corner_data[index] = (turn, incoming, outgoing, setback, curve)

    # Reduce neighbouring fillets only where their tangent points would overlap.
    corner_scale = {index: 1.0 for index in setbacks}
    for _ in range(2):
        for segment_index, length in enumerate(segment_lengths):
            first = segment_index if segment_index in setbacks else None
            second = segment_index + 1 if segment_index + 1 in setbacks else None
            used = (setbacks.get(first, 0.0) * corner_scale.get(first, 1.0)) + (
                setbacks.get(second, 0.0) * corner_scale.get(second, 1.0)
            )
            if used > length * 0.98:
                factor = (length * 0.98) / used
                if first is not None:
                    corner_scale[first] *= factor
                if second is not None:
                    corner_scale[second] *= factor

    tangent_in: dict[int, Point] = {}
    tangent_out: dict[int, Point] = {}
    for index, (turn, incoming, outgoing, setback, _curve) in corner_data.items():
        effective_setback = setback * corner_scale[index]
        entry = _sub(points[index], _scale(incoming, effective_setback))
        exit_point = _add(points[index], _scale(outgoing, effective_setback))
        tangent_in[index] = entry
        tangent_out[index] = exit_point

    samples: list[RouteSample] = []
    cursor = points[0]
    _append_sample(
        samples,
        cursor,
        math.atan2(directions[0][1], directions[0][0]),
        0.0,
    )
    for corner_index in range(1, len(points) - 1):
        entry = tangent_in.get(corner_index, points[corner_index])
        line_heading = math.atan2(
            entry[1] - cursor[1], entry[0] - cursor[0]
        ) if math.dist(cursor, entry) > 1e-9 else math.atan2(
            directions[corner_index - 1][1], directions[corner_index - 1][0]
        )
        length = math.dist(cursor, entry)
        steps = max(1, math.ceil(length / spacing_m))
        for step in range(1, steps + 1):
            fraction = step / steps
            point = (cursor[0] + (entry[0] - cursor[0]) * fraction,
                     cursor[1] + (entry[1] - cursor[1]) * fraction)
            _append_sample(samples, point, line_heading, 0.0)

        if corner_index in corner_data:
            _turn, incoming, _outgoing, _setback, curve = corner_data[corner_index]
            base_heading = math.atan2(incoming[1], incoming[0])
            scale = corner_scale[corner_index]
            entry = tangent_in[corner_index]
            exit_point = tangent_out[corner_index]
            cosine, sine = math.cos(base_heading), math.sin(base_heading)
            for curve_index, (local_point, local_heading, curvature) in enumerate(curve[1:], start=1):
                point = (
                    entry[0] + scale * (local_point[0] * cosine - local_point[1] * sine),
                    entry[1] + scale * (local_point[0] * sine + local_point[1] * cosine),
                )
                if curve_index == len(curve) - 1:
                    point = exit_point
                _append_sample(
                    samples,
                    point,
                    base_heading + local_heading,
                    curvature / scale,
                )
        cursor = tangent_out.get(corner_index, points[corner_index])

    final_point = points[-1]
    heading = math.atan2(directions[-1][1], directions[-1][0])
    length = math.dist(cursor, final_point)
    steps = max(1, math.ceil(length / spacing_m))
    for step in range(1, steps + 1):
        fraction = step / steps
        point = (cursor[0] + (final_point[0] - cursor[0]) * fraction,
                 cursor[1] + (final_point[1] - cursor[1]) * fraction)
        _append_sample(samples, point, heading, 0.0)

    if len(samples) < 2:
        raise ValueError("The rounded steer-axle path has no measurable length.")
    return tuple(samples)


def _wrap_angle(angle: float) -> float:
    return (angle + math.pi) % (2 * math.pi) - math.pi


ProjectionSegment = tuple[float, float, float, float, float, float, float]


def _prepare_path_projection(
    samples: Sequence[RouteSample],
) -> tuple[ProjectionSegment, ...]:
    """Cache invariant segment values used by the many path projections in a simulation."""
    segments: list[ProjectionSegment] = []
    for start, end in zip(samples, samples[1:]):
        dx = end.point[0] - start.point[0]
        dy = end.point[1] - start.point[1]
        length_squared = dx * dx + dy * dy
        inverse_length_squared = 1.0 / length_squared if length_squared > 0 else 0.0
        segments.append(
            (
                start.point[0],
                start.point[1],
                dx,
                dy,
                inverse_length_squared,
                start.distance_m,
                end.distance_m - start.distance_m,
            )
        )
    return tuple(segments)


def _project_onto_path(
    point: Point,
    samples: Sequence[RouteSample],
    start_segment: int,
    projection_segments: Sequence[ProjectionSegment],
) -> tuple[Point, float, int, float]:
    """Project onto a forward window of path segments for monotonic driver tracking."""
    first = max(0, start_segment - 2)
    last = min(len(samples) - 1, start_segment + 64)
    best_point = samples[first].point
    best_distance_squared = math.inf
    best_progress = samples[first].distance_m
    best_segment = first
    for index in range(first, last):
        start_x, start_y, dx, dy, inverse_length_squared, distance_start, distance_delta = (
            projection_segments[index]
        )
        offset_x = point[0] - start_x
        offset_y = point[1] - start_y
        fraction = min(
            1.0,
            max(0.0, (offset_x * dx + offset_y * dy) * inverse_length_squared),
        )
        candidate_x = start_x + dx * fraction
        candidate_y = start_y + dy * fraction
        error_x = candidate_x - point[0]
        error_y = candidate_y - point[1]
        distance_squared = error_x * error_x + error_y * error_y
        if distance_squared < best_distance_squared:
            best_distance_squared = distance_squared
            best_point = (candidate_x, candidate_y)
            best_progress = distance_start + fraction * distance_delta
            best_segment = index
    return best_point, best_progress, best_segment, math.sqrt(best_distance_squared)


def _point_at_distance(
    distance: float,
    samples: Sequence[RouteSample],
    distances: Sequence[float],
) -> Point:
    if distance <= 0:
        return samples[0].point
    if distance >= distances[-1]:
        return samples[-1].point
    index = min(len(samples) - 2, bisect_right(distances, distance) - 1)
    start, end = samples[index], samples[index + 1]
    span = end.distance_m - start.distance_m
    fraction = (distance - start.distance_m) / span
    return (
        start.point[0] + (end.point[0] - start.point[0]) * fraction,
        start.point[1] + (end.point[1] - start.point[1]) * fraction,
    )


def _heading_at_distance(
    distance: float, samples: Sequence[RouteSample], distances: Sequence[float]
) -> float:
    """Direction of the path at ``distance`` along it, turning evenly between samples."""
    index = max(0, min(len(samples) - 2, bisect_right(distances, distance) - 1))
    start, end = samples[index], samples[index + 1]
    fraction = min(1.0, max(0.0, (distance - start.distance_m) / (end.distance_m - start.distance_m)))
    return start.heading_rad + _wrap_angle(end.heading_rad - start.heading_rad) * fraction


def _eased_curvature(
    distance: float, samples: Sequence[RouteSample], distances: Sequence[float]
) -> float:
    """Curvature of the path around ``distance``, evened out so that wheels can follow it.

    Tight corners between close waypoints curve in and out within centimetres.
    """
    ahead = _heading_at_distance(distance + CURVATURE_EASE_M, samples, distances)
    behind = _heading_at_distance(distance - CURVATURE_EASE_M, samples, distances)
    return _wrap_angle(ahead - behind) / (2 * CURVATURE_EASE_M)


def _path_following_steer(
    front: Point, heading: float, projected: Point, path_heading: float, recovery_m: float
) -> float:
    """Wheel angle that keeps the steer axle on the path.

    The wheels point along the path, turned toward it in proportion to how far
    the axle stands off it. The angle depends only on where the vehicle is, not
    on the wheels' present angle, so it cannot swing from side to side.
    """
    offset = _dot(_sub(projected, front), _normal(path_heading))
    return _wrap_angle(path_heading + math.atan(offset / recovery_m) - heading)


def _reversing_steer(
    rear: Point, heading: float, aim: Point, path_heading: float, path_curvature: float,
    steer_axle_m: float, recovery_m: float,
) -> float:
    """Wheel angle that keeps the rear axle on the path while reversing.

    The wheels take the angle the path's own curve needs, plus a correction
    that brings the vehicle back onto the path within about ``recovery_m``.
    """
    offset = _dot(_sub(aim, rear), _normal(path_heading))
    wanted = path_heading + math.atan(offset / recovery_m)
    error = _wrap_angle(wanted - heading - math.pi)
    return math.atan(-steer_axle_m * (path_curvature + error / recovery_m))


def _rectangle(reference: Point, heading: float, unit: VehicleUnitGeometry) -> Polygon:
    forward = _unit(heading)
    side = _normal(heading)
    corners: list[Point] = []
    for longitudinal, lateral in (
        (unit.front_extent_m, unit.width_m / 2),
        (unit.front_extent_m, -unit.width_m / 2),
        (-unit.rear_extent_m, -unit.width_m / 2),
        (-unit.rear_extent_m, unit.width_m / 2),
    ):
        corners.append(_add(reference, _add(_scale(forward, longitudinal), _scale(side, lateral))))
    return Polygon(corners)


def _coupling_strip(
    reference: Point, heading: float, start_m: float, end_m: float, width_m: float
) -> Polygon:
    forward = _unit(heading)
    side = _normal(heading)
    start = _add(reference, _scale(forward, start_m))
    end = _add(reference, _scale(forward, end_m))
    half_width = width_m / 2
    return Polygon(
        (
            _add(start, _scale(side, half_width)),
            _sub(start, _scale(side, half_width)),
            _sub(end, _scale(side, half_width)),
            _add(end, _scale(side, half_width)),
        )
    )


def static_combination_poses(
    geometry: CombinationGeometry, steer_point: Point, heading_rad: float
) -> list[tuple[Point, float]]:
    """Reference point and heading of every unit for a stationary, straight combination.

    ``steer_point`` is the lead unit's steer-axle centre, matching the first
    waypoint of a steer-axle path.
    """
    reference = _sub(steer_point, _scale(_unit(heading_rad), geometry.steer_axle_m))
    poses = [(reference, heading_rad)]
    for towing, trailer in zip(geometry.units, geometry.units[1:]):
        hitch = _sub(poses[-1][0], _scale(_unit(heading_rad), towing.rear_hitch_m))
        poses.append((_sub(hitch, _scale(_unit(heading_rad), trailer.front_hitch_m)), heading_rad))
    return poses


def lead_in_route(
    route: Sequence[Point],
    reverse_segments: Sequence[bool],
    start_heading_rad: float | None,
    lead_in_m: float,
) -> tuple[list[Point], list[bool]]:
    """Make the route leave its first waypoint along a placed vehicle's heading.

    ``start_heading_rad`` is the direction the vehicle body faces. The first leg
    is driven forward or in reverse according to ``reverse_segments[0]``. When
    the first leg does not already leave along that travel direction, a lead-in
    waypoint is inserted straight ahead of (or behind) the vehicle so the
    rounded target path starts tangent to the placed body.
    """
    points = [(float(x), float(y)) for x, y in route]
    directions = list(reverse_segments)
    if start_heading_rad is None or len(points) < 2 or not directions:
        return points, directions
    travel = start_heading_rad + (math.pi if directions[0] else 0.0)
    leg = _sub(points[1], points[0])
    leg_length = math.hypot(*leg)
    if leg_length <= 1e-9:
        return points, directions
    turn = _wrap_angle(math.atan2(leg[1], leg[0]) - travel)
    if abs(turn) < math.radians(0.5):
        return points, directions
    if abs(turn) > math.radians(170):
        gear = "reverse" if directions[0] else "forward"
        raise ValueError(
            f"Waypoint 2 lies behind the placed vehicle for {gear} travel. "
            "Change the first leg's gear, rotate the vehicle or move waypoint 2."
        )
    distance = min(max(lead_in_m, 0.1), leg_length * 0.5)
    lead_in = _add(points[0], _scale(_unit(travel), distance))
    return [points[0], lead_in, *points[1:]], [directions[0], *directions]


def simulate_combination(
    route: Sequence[Point],
    geometry: CombinationGeometry,
    *,
    corner_radius_m: float = 12.5,
    spacing_m: float = 0.25,
    speed_kmh: float = 5.0,
    lock_to_lock_s: float = 6.0,
    integration_step_s: float = 0.05,
    envelope_pose_stride: int = 1,
    reverse: bool = False,
    reverse_segments: Sequence[bool] | None = None,
    dry_steering: bool = False,
    max_poses: int = 60_000,
    start_heading_rad: float | None = None,
    start_steer_deg: float = 0.0,
    end_steer_deg: float | None = None,
    initial_trailer_headings: Sequence[float] | None = None,
) -> SimulationResult:
    """Simulate a vehicle combination moving forward or in reverse.

    The lead unit uses a bicycle model and pure-pursuit driver. Its road-wheel
    steering angle changes at the configured lock-to-lock rate unless dry
    steering is enabled, in which case steering adjustments are made while
    stationary and do not limit the spatial path. In reverse, the
    lead body starts facing opposite the route direction and travels backward;
    towed units follow their couplings with a no-lateral-slip rear axle constraint.

    ``start_heading_rad`` fixes the lead body's initial heading (a placed
    vehicle) and ``start_steer_deg`` its initial centre road-wheel angle.
    ``end_steer_deg`` sets the road wheels to that angle while stopped at the
    final waypoint; it changes the final pose only, not the travelled path.
    """
    geometry.validate()
    if speed_kmh <= 0 or lock_to_lock_s <= 0 or integration_step_s <= 0:
        raise ValueError("Speed, steering lock-to-lock time and integration step must be positive.")
    if envelope_pose_stride < 1:
        raise ValueError("Envelope pose stride must be at least one.")
    if reverse_segments is None:
        reverse_segments = [reverse] * (len(route) - 1)
    if len(reverse_segments) != len(route) - 1:
        raise ValueError("Travel directions must be provided for each route segment.")
    if not all(isinstance(value, bool) for value in reverse_segments):
        raise ValueError("Route segment directions must be boolean values.")
    if start_heading_rad is not None:
        route, reverse_segments = lead_in_route(
            route, reverse_segments, start_heading_rad,
            max(corner_radius_m * 0.75, geometry.steer_axle_m),
        )
    target_samples = smooth_steer_axle_path(route, corner_radius_m, spacing_m)
    if len(target_samples) > max_poses:
        raise ValueError("This path exceeds the simulation pose limit; increase sampling spacing.")
    projection_segments = _prepare_path_projection(target_samples)

    # Associate smoothed target samples with their source polyline leg. The
    # smoothing algorithm rounds corners, so use a forward-only nearest-leg
    # search to keep gear changes attached to the waypoint where they were set.
    route_segments = list(zip(route, route[1:]))
    target_route_segments: list[int] = []
    source_cursor = 0
    for sample in target_samples:
        stop = min(len(route_segments), source_cursor + 4)
        best_leg, best_distance = source_cursor, math.inf
        for leg_index in range(source_cursor, stop):
            start, end = route_segments[leg_index]
            dx, dy = end[0] - start[0], end[1] - start[1]
            length_squared = dx * dx + dy * dy
            fraction = 0.0 if length_squared <= 1e-15 else min(
                1.0, max(0.0, ((sample.point[0] - start[0]) * dx
                               + (sample.point[1] - start[1]) * dy) / length_squared)
            )
            error = math.dist(sample.point, (start[0] + fraction * dx, start[1] + fraction * dy))
            if error < best_distance:
                best_leg, best_distance = leg_index, error
        source_cursor = best_leg
        target_route_segments.append(best_leg)

    speed = speed_kmh / 3.6
    dt = min(integration_step_s, spacing_m / speed)
    maximum_steer = math.radians(geometry.max_steer_deg)
    maximum_steer_rate = 2 * maximum_steer / lock_to_lock_s
    lookahead = max(2.0, 1.5 * geometry.steer_axle_m)
    target_distances = [sample.distance_m for sample in target_samples]
    total_target_length = target_distances[-1]

    initial_reverse = reverse_segments[0]
    direction_sign = -1.0 if initial_reverse else 1.0
    heading = (
        start_heading_rad if start_heading_rad is not None
        else target_samples[0].heading_rad + (math.pi if initial_reverse else 0.0)
    )
    steering_angle = min(maximum_steer, max(-maximum_steer, math.radians(start_steer_deg)))
    rear_axle = _sub(target_samples[0].point, _scale(_unit(heading), geometry.steer_axle_m))
    lead_poses: list[tuple[Point, float]] = [(rear_axle, heading)]
    steering: list[float] = [steering_angle]
    steer_points: list[Point] = [target_samples[0].point]
    actual_distances: list[float] = [0.0]
    step_times: list[float] = []
    progress = 0.0
    path_segment = 0
    maximum_path_error = 0.0
    path_complete = False
    steering_rate_saturated = False
    rear_segment = 0
    rear_progress = 0.0
    end_heading = target_samples[-1].heading_rad
    maximum_duration = max(60.0, total_target_length / speed * 4 + 30.0)
    maximum_steps = min(max_poses - 1, math.ceil(maximum_duration / dt))

    for _step in range(maximum_steps):
        front = _add(rear_axle, _scale(_unit(heading), geometry.steer_axle_m))
        projected, projected_s, path_segment, path_error = _project_onto_path(
            front, target_samples, path_segment, projection_segments
        )
        progress = max(progress, projected_s)
        sample_segment = min(path_segment, len(target_route_segments) - 1)
        segment_reverse = reverse_segments[target_route_segments[sample_segment]]
        direction_sign = -1.0 if segment_reverse else 1.0
        if segment_reverse:
            # Reversing, the rear axle leads and is the axle held on the path.
            rear_point, rear_s, rear_segment, path_error = _project_onto_path(
                rear_axle, target_samples, rear_segment, projection_segments
            )
            rear_progress = max(rear_progress, rear_s)
            end_point = target_samples[-1].point
            past_end = _dot(_sub(rear_axle, end_point), _unit(end_heading))
            if past_end > 0 and rear_progress >= total_target_length - STOP_TOLERANCE_M:
                # Past the end the rear axle runs straight on while the front arrives.
                path_error = abs(_dot(_sub(rear_axle, end_point), _normal(end_heading)))
        maximum_path_error = max(maximum_path_error, path_error)
        if segment_reverse and path_error > REVERSE_DIVERGENCE_LIMIT_M:
            # Reversing along a set path is unstable: once the vehicle is this
            # far off it will not recover, so stop rather than wander in circles.
            break
        distance_to_end = math.dist(front, target_samples[-1].point)
        remaining = total_target_length - progress
        if remaining <= STOP_TOLERANCE_M and (
            not segment_reverse or rear_progress >= total_target_length - STOP_TOLERANCE_M
        ):
            # Level with the last waypoint. Too far to the side, the vehicle has
            # missed it, and driving on would only add ground it never needs.
            path_complete = distance_to_end <= ARRIVAL_LIMIT_M
            break
        # Shorten the last step to stop on the waypoint. The steer axle covers
        # more ground than the rear one while the wheels are turned.
        step_s = max(1e-4, min(dt, remaining * math.cos(steering_angle) / speed)) if remaining > 0 else dt

        if segment_reverse and dry_steering:
            # Reversing, the rear axle leads: hold it on the path.
            if past_end > 0:
                # Beyond the end, carry on straight so the front axle can arrive.
                rear_point = _add(end_point, _scale(_unit(end_heading), past_end))
            desired_steering = _reversing_steer(
                rear_axle, heading, rear_point,
                _heading_at_distance(rear_s, target_samples, target_distances),
                _eased_curvature(rear_s, target_samples, target_distances),
                geometry.steer_axle_m, max(1.0, geometry.steer_axle_m / 2),
            )
        elif segment_reverse:
            # Reversing, the rear axle leads: steer it along the path the way a
            # driver does. Tracking the trailing steer axle instead is unstable,
            # and the body swings off any line that is not exactly straight.
            target_s = rear_progress + lookahead
            if target_s <= total_target_length:
                aim = _point_at_distance(target_s, target_samples, target_distances)
            else:
                # Beyond the end, carry on straight so the front axle can arrive.
                aim = _add(target_samples[-1].point,
                           _scale(_unit(end_heading), target_s - total_target_length))
            chord = _sub(aim, rear_axle)
            chord_length = max(math.hypot(*chord), 0.1)
            heading_error = _wrap_angle(math.atan2(chord[1], chord[0]) - (heading + math.pi))
            desired_curvature = 2 * math.sin(heading_error) / chord_length
            desired_steering = math.atan(-geometry.steer_axle_m * desired_curvature)
            # Turn the wheels toward the target at a rate that grows with speed,
            # as the forward branch does, rather than demanding a jump each step.
            steering_rate = (desired_steering - steering_angle) * 2 * speed / geometry.steer_axle_m
        elif dry_steering:
            desired_steering = _path_following_steer(
                front, heading, projected,
                _heading_at_distance(projected_s, target_samples, target_distances),
                max(1.0, geometry.steer_axle_m / 2),
            )
        else:
            target_s = min(total_target_length, progress + lookahead)
            aim = _point_at_distance(target_s, target_samples, target_distances)
            chord = _sub(aim, front)
            chord_length = max(math.hypot(*chord), 0.1)
            front_course = heading + steering_angle
            aim_angle = math.atan2(chord[1], chord[0])
            heading_error = _wrap_angle(aim_angle - front_course)
            desired_curvature = 2 * math.sin(heading_error) / chord_length
            desired_steering = math.atan(geometry.steer_axle_m * desired_curvature)
            curvature_rate = speed / max(math.cos(steering_angle), 1e-4) * (
                desired_curvature - math.sin(steering_angle) / geometry.steer_axle_m
            )
            steering_rate = curvature_rate
        if not dry_steering and abs(steering_rate) > maximum_steer_rate:
            steering_rate_saturated = True
        if dry_steering:
            # Ease off the angle the vehicle sets off with instead of snapping to the path.
            eased = min(1.0, (actual_distances[-1] + speed * step_s) / DRY_STEER_EASE_M)
            eased = eased * eased * (3 - 2 * eased)
            next_steering = steering[0] + (desired_steering - steering[0]) * eased
            if segment_reverse:
                turn = REVERSE_STEER_PER_M * speed * step_s
                next_steering = min(steering_angle + turn, max(steering_angle - turn, next_steering))
        else:
            steering_rate = min(max(steering_rate, -maximum_steer_rate), maximum_steer_rate)
            next_steering = steering_angle + steering_rate * step_s
        next_steering = min(maximum_steer, max(-maximum_steer, next_steering))

        mid_steering = (steering_angle + next_steering) / 2
        yaw_rate = direction_sign * speed / geometry.steer_axle_m * math.tan(mid_steering)
        mid_heading = heading + yaw_rate * step_s / 2
        next_rear_axle = _add(
            rear_axle, _scale(_unit(mid_heading), direction_sign * speed * step_s)
        )
        next_heading = heading + yaw_rate * step_s
        next_front = _add(next_rear_axle, _scale(_unit(next_heading), geometry.steer_axle_m))
        step_times.append(step_s)
        actual_distances.append(actual_distances[-1] + math.dist(steer_points[-1], next_front))
        steer_points.append(next_front)
        lead_poses.append((next_rear_axle, next_heading))
        steering.append(next_steering)
        rear_axle, heading, steering_angle = next_rear_axle, next_heading, next_steering

    if len(lead_poses) < 2:
        raise ValueError("The vehicle cannot set off along this path. Check its start position and first leg.")
    return _driven_result(
        geometry, lead_poses, steering, steer_points, actual_distances, step_times,
        [sample.point for sample in target_samples], dry_steering=dry_steering,
        end_steer_deg=end_steer_deg, initial_trailer_headings=initial_trailer_headings,
        envelope_pose_stride=envelope_pose_stride, max_poses=max_poses,
        maximum_steer_rate=maximum_steer_rate, steering_rate_saturated=steering_rate_saturated,
        maximum_path_error=maximum_path_error, path_complete=path_complete,
    )


def _driven_result(
    geometry: CombinationGeometry,
    lead_poses: Sequence[tuple[Point, float]],
    steering: list[float],
    steer_points: Sequence[Point],
    actual_distances: Sequence[float],
    step_times: Sequence[float],
    target_points: Sequence[Point],
    *,
    dry_steering: bool,
    end_steer_deg: float | None,
    initial_trailer_headings: Sequence[float] | None,
    envelope_pose_stride: int,
    max_poses: int,
    maximum_steer_rate: float,
    steering_rate_saturated: bool,
    maximum_path_error: float,
    path_complete: bool,
) -> SimulationResult:
    """Towed units, wheel traces and swept area for the way the lead unit was driven."""
    lead = geometry.units[0]
    maximum_steer = math.radians(geometry.max_steer_deg)
    # Steering changes made while stopped at the end are not travel and are
    # left out of the steering-rate check.
    travel_steering = list(steering)
    if end_steer_deg is not None:
        steering[-1] = min(maximum_steer, max(-maximum_steer, math.radians(end_steer_deg)))

    samples = tuple(
        RouteSample(point, body_heading + angle, 0.0, distance)
        for point, (_rear, body_heading), angle, distance in zip(
            steer_points, lead_poses, steering, actual_distances
        )
    )
    actual_projection_segments = _prepare_path_projection(samples)
    if len(samples) > max_poses:
        raise ValueError("This path exceeds the simulation pose limit; increase sampling spacing.")

    front_wheel_angles: list[tuple[float, float]] = []
    for angle in steering:
        if abs(angle) < 1e-9:
            front_wheel_angles.append((0.0, 0.0))
            continue
        rear_radius = geometry.steer_axle_m / abs(math.tan(angle))
        inner_radius = max(0.01, rear_radius - lead.track_m / 2)
        inner = math.atan(geometry.steer_axle_m / inner_radius)
        outer = math.atan(
            geometry.steer_axle_m / (rear_radius + lead.track_m / 2)
        )
        turn_sign = 1.0 if angle > 0 else -1.0
        left_angle, right_angle = (
            (turn_sign * inner, turn_sign * outer)
            if turn_sign > 0
            else (turn_sign * outer, turn_sign * inner)
        )
        front_wheel_angles.append((math.degrees(left_angle), math.degrees(right_angle)))

    max_steer_rate = 0.0 if dry_steering else max(
        (
            math.degrees(abs(after - before) / step_s)
            for before, after, step_s in zip(travel_steering, travel_steering[1:], step_times)
        ),
        default=0.0,
    )
    allowed_steer_rate = 0.0 if dry_steering else math.degrees(maximum_steer_rate)
    all_poses: list[list[tuple[Point, float]]] = [lead_poses]
    articulation_values: list[list[float]] = [[0.0] * len(samples)]

    for unit_index in range(1, len(geometry.units)):
        towing_unit = geometry.units[unit_index - 1]
        trailer = geometry.units[unit_index]
        towing_poses = all_poses[-1]
        hitch_distance = trailer.front_hitch_m
        hitches = [
            _sub(reference, _scale(_unit(heading), towing_unit.rear_hitch_m))
            for reference, heading in towing_poses
        ]
        trailer_headings = [
            initial_trailer_headings[unit_index - 1]
            if initial_trailer_headings is not None and unit_index - 1 < len(initial_trailer_headings)
            else towing_poses[0][1]
        ]
        trailer_references = [
            _sub(hitches[0], _scale(_unit(trailer_headings[0]), hitch_distance))
        ]
        for sample_index in range(len(samples) - 1):
            ds = samples[sample_index + 1].distance_m - samples[sample_index].distance_m
            hitch_velocity = _scale(_sub(hitches[sample_index + 1], hitches[sample_index]), 1 / ds)
            heading = trailer_headings[-1]

            def heading_derivative(value: float) -> float:
                return _dot(hitch_velocity, _normal(value)) / hitch_distance

            k1 = heading_derivative(heading)
            k2 = heading_derivative(heading + ds * k1 / 2)
            k3 = heading_derivative(heading + ds * k2 / 2)
            k4 = heading_derivative(heading + ds * k3)
            next_heading = heading + ds * (k1 + 2 * k2 + 2 * k3 + k4) / 6
            articulation = (next_heading - towing_poses[sample_index + 1][1] + math.pi) % (
                2 * math.pi
            ) - math.pi
            if abs(articulation) > math.radians(geometry.max_articulation_deg):
                raise ValueError(
                    f"{trailer.name} exceeds the {geometry.max_articulation_deg:.0f}° "
                    "maximum articulation limit. Change the path or the vehicle geometry."
                )
            trailer_headings.append(next_heading)
            trailer_references.append(
                _sub(hitches[sample_index + 1], _scale(_unit(next_heading), hitch_distance))
            )
        relative_angles = [
            (heading - towing[1] + math.pi) % (2 * math.pi) - math.pi
            for heading, towing in zip(trailer_headings, towing_poses)
        ]
        all_poses.append(list(zip(trailer_references, trailer_headings)))
        articulation_values.append([math.degrees(value) for value in relative_angles])

    swept: list[Polygon] = []
    trajectories: list[UnitTrajectory] = []
    offtracking: dict[str, float] = {}
    for unit_index, (unit, poses) in enumerate(zip(geometry.units, all_poses)):
        references = tuple(reference for reference, _heading in poses)
        headings = tuple(heading for _reference, heading in poses)
        axle_traces: dict[str, tuple[Point, ...]] = {}
        wheel_traces: dict[str, tuple[Point, ...]] = {}
        for axle_index, offset in enumerate(unit.axle_offsets_m, start=1):
            key = f"{unit.name} axle {axle_index}"
            axle_points: list[Point] = []
            left_wheels: list[Point] = []
            right_wheels: list[Point] = []
            path_segment = 0
            for reference, heading in poses:
                axle_center = _add(reference, _scale(_unit(heading), offset))
                axle_points.append(axle_center)
                normal = _normal(heading)
                left_wheels.append(_add(axle_center, _scale(normal, unit.track_m / 2)))
                right_wheels.append(_sub(axle_center, _scale(normal, unit.track_m / 2)))
                projection, _progress, path_segment, _error = _project_onto_path(
                    axle_center, samples, path_segment, actual_projection_segments
                )
                path_start = samples[path_segment].point
                path_end = samples[path_segment + 1].point
                path_delta = _sub(path_end, path_start)
                path_length = max(math.hypot(*path_delta), 1e-9)
                relative = (
                    path_delta[0] * (axle_center[1] - projection[1])
                    - path_delta[1] * (axle_center[0] - projection[0])
                ) / path_length
                offtracking[key] = max(offtracking.get(key, 0.0), abs(relative))
            axle_traces[key] = tuple(axle_points)
            wheel_traces[f"{key} left wheel"] = tuple(left_wheels)
            wheel_traces[f"{key} right wheel"] = tuple(right_wheels)
        # The body, plus any coupling that reaches past either end of it.
        sampled = [pose for pose_index, pose in enumerate(poses)
                   if pose_index % envelope_pose_stride == 0 or pose_index == len(poses) - 1]
        outlines = [[_rectangle(reference, heading, unit) for reference, heading in sampled]]
        strips = []
        if unit.front_hitch_m > unit.front_extent_m:
            strips.append((unit.front_extent_m, unit.front_hitch_m))
        rear_hitch = -unit.rear_hitch_m
        if rear_hitch < -unit.rear_extent_m:
            strips.append((rear_hitch, -unit.rear_extent_m))
        elif rear_hitch > unit.front_extent_m:
            strips.append((unit.front_extent_m, rear_hitch))
        for start_m, end_m in strips:
            outlines.append([
                _coupling_strip(reference, heading, start_m, end_m, unit.hitch_width_m)
                for reference, heading in sampled
            ])
        for shapes in outlines:
            # Cover the ground between poses too, so the outline has no steps.
            swept.extend(swept_spans(shapes))
        trajectories.append(
            UnitTrajectory(
                unit.name,
                references,
                headings,
                axle_traces,
                wheel_traces,
                tuple(articulation_values[unit_index]),
            )
        )

    envelope = unary_union(swept).simplify(OUTLINE_TOLERANCE_M)
    if envelope.is_empty or not envelope.is_valid:
        raise ValueError("Could not create a valid vehicle envelope for this path.")
    max_articulation = max(
        (abs(value) for unit in articulation_values[1:] for value in unit), default=0.0
    )
    return SimulationResult(
        envelope,
        tuple(sample.point for sample in samples),
        tuple(target_points),
        tuple(math.degrees(value) for value in steering),
        tuple(trajectories),
        offtracking,
        max_articulation,
        samples[-1].distance_m,
        tuple(front_wheel_angles),
        max_steer_rate,
        allowed_steer_rate,
        steering_rate_saturated,
        maximum_path_error,
        path_complete,
        dry_steering,
    )


def merge_simulation_results(results: Sequence[SimulationResult], complete: bool) -> SimulationResult:
    """Join consecutive legs into one result, pose arrays in driving order."""
    units: list[UnitTrajectory] = []
    for unit_index, first in enumerate(results[0].units):
        legs = [result.units[unit_index] for result in results]
        axle: dict[str, tuple[Point, ...]] = {}
        wheels: dict[str, tuple[Point, ...]] = {}
        for leg in legs:
            for key, points in leg.axle_traces.items():
                axle[key] = axle.get(key, ()) + points
            for key, points in leg.wheel_traces.items():
                wheels[key] = wheels.get(key, ()) + points
        units.append(UnitTrajectory(
            first.name,
            tuple(point for leg in legs for point in leg.reference_points),
            tuple(value for leg in legs for value in leg.headings_rad),
            axle,
            wheels,
            tuple(value for leg in legs for value in leg.articulation_deg),
        ))
    offsets = [0, *accumulate(len(result.steering_angles_deg) for result in results)]
    offtracking: dict[str, float] = {}
    for result in results:
        for key, value in result.offtracking_by_axle_m.items():
            offtracking[key] = max(offtracking.get(key, 0.0), value)
    return SimulationResult(
        unary_union([result.envelope for result in results]),
        tuple(point for result in results for point in result.steer_axle_path),
        tuple(point for result in results for point in result.target_steer_axle_path),
        tuple(value for result in results for value in result.steering_angles_deg),
        tuple(units),
        offtracking,
        max(result.maximum_articulation_deg for result in results),
        sum(result.path_length_m for result in results),
        tuple(pair for result in results for pair in result.front_wheel_angles_deg),
        max(result.max_steering_rate_deg_s for result in results),
        results[0].allowed_steering_rate_deg_s,
        any(result.steering_rate_saturated for result in results),
        max(result.maximum_path_error_m for result in results),
        complete,
        results[0].dry_steering,
        tuple(index + offset for result, offset in zip(results, offsets) for index in result.waypoint_poses),
        next((result.note for result in reversed(results) if result.note), ""),
    )


def simulate_route(
    route: Sequence[Point],
    geometry: CombinationGeometry,
    *,
    reverse_segments: Sequence[bool] | None = None,
    reverse: bool = False,
    stop_indices: Sequence[int] = (),
    stop_steer_deg: dict[int, float | None] | None = None,
    start_heading_rad: float | None = None,
    start_steer_deg: float = 0.0,
    end_steer_deg: float | None = None,
    **options: object,
) -> SimulationResult:
    """Drive a route that may come to a full stop at intermediate waypoints.

    At each full stop the vehicle halts on the waypoint, may turn its road
    wheels while stationary (``stop_steer_deg``) and may change gear: the next
    leg leaves along the stopped body in the gear set for it. Each leg starts
    from the previous leg's final pose, trailer angles included. Without stops
    this is :func:`simulate_combination`.
    """
    points = [(float(x), float(y)) for x, y in route]
    if reverse_segments is None:
        reverse_segments = [reverse] * (len(points) - 1)
    directions = list(reverse_segments)
    if len(directions) != len(points) - 1:
        raise ValueError("Travel directions must be provided for each route segment.")
    cuts = sorted({index for index in stop_indices if 0 < index < len(points) - 1})
    if not cuts:
        return simulate_combination(
            points, geometry, reverse_segments=directions, start_heading_rad=start_heading_rad,
            start_steer_deg=start_steer_deg, end_steer_deg=end_steer_deg, **options,
        )
    stop_steer = stop_steer_deg or {}
    bounds = [0, *cuts, len(points) - 1]
    results: list[SimulationResult] = []
    heading, steer, trailers, start_point = start_heading_rad, start_steer_deg, None, points[0]
    for leg_index, (first, last) in enumerate(zip(bounds, bounds[1:])):
        if leg_index:
            stopped_steer = stop_steer.get(first)
            if stopped_steer is not None:
                steer = stopped_steer
        final_leg = leg_index == len(bounds) - 2
        try:
            result = simulate_combination(
                [start_point, *points[first + 1:last + 1]], geometry,
                reverse_segments=directions[first:last], start_heading_rad=heading,
                start_steer_deg=steer, end_steer_deg=end_steer_deg if final_leg else None,
                initial_trailer_headings=trailers, **options,
            )
        except ValueError as error:
            if not leg_index:
                raise
            raise ValueError(f"After the full stop at waypoint {first + 1}: {error}") from error
        results.append(result)
        if not result.path_complete:
            break
        heading = result.units[0].headings_rad[-1]
        steer = result.steering_angles_deg[-1]
        trailers = [unit.headings_rad[-1] for unit in result.units[1:]]
        start_point = result.steer_axle_path[-1]
    complete = len(results) == len(bounds) - 1 and all(result.path_complete for result in results)
    return merge_simulation_results(results, complete)


def simulate_manoeuvre(
    route: Sequence[Point],
    geometry: CombinationGeometry,
    *,
    reverse_segments: Sequence[bool],
    waypoint_steer_deg: dict[int, float | None] | None = None,
    stop_indices: Sequence[int] = (),
    start_heading_rad: float | None = None,
    start_steer_deg: float = 0.0,
    end_steer_deg: float | None = None,
    speed_kmh: float = 5.0,
    lock_to_lock_s: float = 6.0,
    dry_steering: bool = False,
    envelope_pose_stride: int = 1,
) -> SimulationResult:
    """Drive a parking manoeuvre: from waypoint to waypoint on the wheel angles set there.

    The first waypoint is the steer axle's start. After it, a waypoint is where
    the leading axle goes: the steer axle driving forward, the rear axle in
    reverse. ``waypoint_steer_deg`` holds the wheel angles chosen at waypoints;
    where there is none, the manoeuvre finds the gentlest. A gear change is a stop.
    """
    geometry.validate()
    points = [(float(x), float(y)) for x, y in route]
    gears = list(reverse_segments)
    if len(points) < 2:
        raise ValueError("Draw a path with at least two distinct points.")
    if len(gears) != len(points) - 1:
        raise ValueError("Travel directions must be provided for each route segment.")
    if speed_kmh <= 0 or lock_to_lock_s <= 0:
        raise ValueError("Speed and steering lock-to-lock time must be positive.")
    steer_at = dict(waypoint_steer_deg or {})
    last = len(points) - 1
    if end_steer_deg is not None:
        steer_at[last] = end_steer_deg
    stops = {index for index in stop_indices if 0 < index < last}
    stops |= {index for index in range(1, last) if gears[index] != gears[index - 1]}
    bounds = [0, *sorted(stops), last]
    maximum_steer = math.radians(geometry.max_steer_deg)
    speed = speed_kmh / 3.6
    maximum_steer_rate = 2 * maximum_steer / lock_to_lock_s
    turn_per_m = DRY_TURN_PER_M if dry_steering else maximum_steer_rate / speed
    heading = start_heading_rad if start_heading_rad is not None else (
        math.atan2(points[1][1] - points[0][1], points[1][0] - points[0][0]) + (math.pi if gears[0] else 0.0))
    rear = _sub(points[0], _scale(_unit(heading), geometry.steer_axle_m))
    steer: float | None = math.radians(start_steer_deg)
    arrived = steer
    trailers: list[float] | None = None
    results: list[SimulationResult] = []
    note, complete = "", True
    for first, final in zip(bounds, bounds[1:]):
        gear = gears[first]
        targets = points[first + 1:final + 1]
        drive = drive_between_stops(
            rear, heading, targets, wheelbase=geometry.steer_axle_m, reverse=gear, limit=maximum_steer,
            turn_per_m=turn_per_m, start_steer=steer,
            # Before a gear change the wheels arrive as they must, and are turned standing.
            set_steer=[None if steer_at.get(index) is None or index < last and gears[index] != gear
                       else math.radians(steer_at[index]) for index in range(first + 1, final + 1)],
        )
        ahead = _dot(_sub(targets[0], rear), _unit(heading)) * (-1.0 if gear else 1.0) - (
            0.0 if gear else geometry.steer_axle_m)
        worst = max(range(len(drive.misses)), key=drive.misses.__getitem__)
        miss = drive.misses[worst]
        if miss > ON_POINT_M:
            note = f"passes {miss:.2f} m from waypoint {first + worst + 2}"
        if miss > REACH_LIMIT_M:
            complete = False
            number, axle = first + worst + 2, "rear" if gear else "front"
            note = (f"waypoint {number} is out of reach in {'reverse' if gear else 'forward'}: the {axle} axle "
                    f"gets within {miss:.2f} m. Move it, change the gear, or set other wheels at waypoint {number - 1}"
                    + ("" if dry_steering else ", or allow dry steering"))
            if miss > SHOWN_MISS_M:
                note = (f"waypoint {number} cannot be reached in {'reverse' if gear else 'forward'} from waypoint "
                        f"{number - 1}. Change the gear, or move it further in the direction of travel")
                if worst == 0 and -geometry.steer_axle_m <= ahead <= 0:
                    note = (f"waypoint {number} is too close to waypoint {number - 1}: move it at least "
                            f"{geometry.steer_axle_m:.1f} m away, as {'in reverse' if gear else 'driving forward'} "
                            f"a waypoint is where the {axle} axle goes")
                # Keep the legs before it, which are fine.
                reached = drive.arrivals[worst - 1] + 1 if worst else 0
                drive = replace(
                    drive, rear=drive.rear[:reached], headings=drive.headings[:reached],
                    steering=drive.steering[:reached], steer_points=drive.steer_points[:reached],
                    arrivals=drive.arrivals[:worst], misses=drive.misses[:worst])
        if len(drive.rear) < 2:
            break
        distances = [0.0, *accumulate(math.dist(a, b) for a, b in zip(drive.steer_points, drive.steer_points[1:]))]
        step_times = [max(1e-6, math.dist(a, b) / speed) for a, b in zip(drive.rear, drive.rear[1:])]
        standing = steer_at.get(final) if complete else None
        result = _driven_result(
            geometry, list(zip(drive.rear, drive.headings)), list(drive.steering), drive.steer_points,
            distances, step_times, drive.rear if gear else drive.steer_points, dry_steering=dry_steering,
            # Wheels not yet at the chosen angle are turned after stopping.
            end_steer_deg=standing if final == last else None,
            initial_trailer_headings=trailers, envelope_pose_stride=envelope_pose_stride,
            max_poses=60_000, maximum_steer_rate=maximum_steer_rate, steering_rate_saturated=False,
            maximum_path_error=max(drive.misses, default=0.0), path_complete=complete,
        )
        poses = drive.arrivals if first else (0, *drive.arrivals)
        results.append(replace(result, waypoint_poses=poses, note=note))
        if not complete:
            break
        rear, heading, arrived = drive.rear[-1], drive.headings[-1], drive.steering[-1]
        trailers = [unit.headings_rad[-1] for unit in result.units[1:]]
        chosen = steer_at.get(final)
        # Standing still the wheels can be turned: to the chosen angle, or to what the next leg needs.
        steer = math.radians(chosen) if chosen is not None else None if dry_steering else arrived
    if not results:
        raise ValueError(note[0].upper() + note[1:] + ".")
    merged = merge_simulation_results(results, complete)
    return replace(merged, note=note)
