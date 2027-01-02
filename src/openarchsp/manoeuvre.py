"""Parking manoeuvres: the vehicle drives from waypoint to waypoint on its wheel angles.

A passage path is a line that the vehicle follows. A manoeuvre has no line to
follow: from the position it stands in, the wheels go from the angle set at one
waypoint to the angle set at the next, and the turn between them is found so
that the leading axle arrives on the waypoint: the steer axle driving forward,
the rear axle reversing. Waypoints that are driven through are solved together, so the wheels never jump there. At a full stop the
vehicle sets off afresh from where it stands, in the gear chosen for the next leg.
"""

from __future__ import annotations

import math
from collections.abc import Sequence
from dataclasses import dataclass

import numpy as np

Point = tuple[float, float]

# The wheels turn no more than this per metre travelled, when dry steering is allowed.
DRY_TURN_PER_M = math.radians(50)
# Further than this from a waypoint, the vehicle cannot be said to reach it.
REACH_LIMIT_M = 0.5
# Closer than this, it is on the waypoint.
ON_POINT_M = 0.05
POSE_SPACING_M = 0.1
# What makes a good manoeuvre: wheels that turn little, then wheels that are held near straight.
_TURN_WEIGHT, _ANGLE_WEIGHT = 1.0, 0.35
_POINT_WEIGHT, _LIMIT_WEIGHT, _SET_WEIGHT = 300.0, 1000.0, 40.0


@dataclass(frozen=True)
class Drive:
    """The lead vehicle's movement from one stop towards the next, pose by pose."""

    rear: tuple[Point, ...]
    headings: tuple[float, ...]
    steering: tuple[float, ...]
    steer_points: tuple[Point, ...]
    arrivals: tuple[int, ...]       # pose at each waypoint it drove to
    misses: tuple[float, ...]       # and how far from the waypoint it is there


class _Run:
    """Waypoints from one stop to the next, all driven in one gear."""

    def __init__(self, start: Point, heading: float, targets: Sequence[Point], wheelbase: float,
                 sign: float, limit: float, turn_per_m: float,
                 start_steer: float | None, set_steer: Sequence[float | None]) -> None:
        # ``start`` is the leading axle's position.
        self.start, self.heading, self.targets = np.array(start), heading, np.array(targets)
        self.wheelbase, self.sign, self.limit, self.turn_per_m = wheelbase, sign, limit, turn_per_m
        self.start_steer, self.set_steer = start_steer, list(set_steer)
        ends = np.vstack([self.start, self.targets])
        self.chords = np.maximum(np.hypot(*(ends[1:] - ends[:-1]).T), 1e-3)
        knots = 12 if len(targets) <= 4 else 8
        # Knots sit closer together at the waypoints, where the wheels turn fastest.
        spread = (1 - np.cos(np.linspace(0, np.pi, knots + 1))) / 2
        self.knots = knots
        self.knot_at = np.concatenate([[0.0], *(leg + spread[1:] for leg in range(len(targets)))])
        pieces = [max(knots * 2, math.ceil(chord * 1.3 / POSE_SPACING_M)) for chord in self.chords]
        self.ends = np.cumsum(pieces)
        self.pieces = np.array(pieces)
        self.leg_of = np.repeat(np.arange(len(targets)), pieces)
        at = np.concatenate([[0.0], *(leg + np.arange(1, n + 1) / n for leg, n in enumerate(pieces))])
        # Each pose's wheel angle is a blend of the two knots around it.
        right = np.clip(np.searchsorted(self.knot_at, at, side="left"), 1, len(self.knot_at) - 1)
        share = (at - self.knot_at[right - 1]) / (self.knot_at[right] - self.knot_at[right - 1])
        self.blend = np.zeros((len(at), len(self.knot_at)))
        rows = np.arange(len(at))
        self.blend[rows, right - 1] = 1 - share
        self.blend[rows, right] += share

    def _turn(self, angle: np.ndarray):
        """Heading change per metre of the leading axle, and its course relative to the body."""
        if self.sign > 0:
            return np.sin(angle) / self.wheelbase, angle
        return -np.tan(angle) / self.wheelbase, 0.0

    def travel(self, steer: np.ndarray, lengths: np.ndarray):
        """Positions of the leading axle and headings for rows of knot angles and leg lengths."""
        angles = steer @ self.blend.T
        step = lengths[:, self.leg_of] / self.pieces[self.leg_of]
        middle = (angles[:, :-1] + angles[:, 1:]) / 2
        per_metre, offset = self._turn(middle)
        turned = per_metre * step
        headings = self.heading + np.concatenate(
            [np.zeros((len(steer), 1)), np.cumsum(turned, axis=1)], axis=1)
        course = (headings[:, :-1] + headings[:, 1:]) / 2 + offset
        x = self.start[0] + np.cumsum(self.sign * np.cos(course) * step, axis=1)
        y = self.start[1] + np.cumsum(self.sign * np.sin(course) * step, axis=1)
        return angles, headings, x, y

    def unpack(self, values: np.ndarray):
        count = len(self.knot_at)
        steer = values[:, :count].copy()
        if self.start_steer is not None:
            steer[:, 0] = self.start_steer
        return steer, np.exp(values[:, count:])

    def residuals(self, values: np.ndarray) -> np.ndarray:
        steer, lengths = self.unpack(values)
        _angles, _headings, x, y = self.travel(steer, lengths)
        ends = self.ends - 1
        leg = np.minimum(self.knot_at[:-1].astype(int), len(self.targets) - 1)
        gap = np.diff(self.knot_at)[None, :] * lengths[:, leg]
        rate = np.diff(steer, axis=1) / gap
        middle = (steer[:, :-1] + steer[:, 1:]) / 2
        parts = [
            _POINT_WEIGHT * (x[:, ends] - self.targets[:, 0]),
            _POINT_WEIGHT * (y[:, ends] - self.targets[:, 1]),
            _TURN_WEIGHT * rate * np.sqrt(gap),
            _ANGLE_WEIGHT * middle * np.sqrt(gap),
            _LIMIT_WEIGHT * np.maximum(0, np.abs(rate) - self.turn_per_m),
            # No detours: a waypoint beside the vehicle is out of reach, not a lap away.
            _LIMIT_WEIGHT * np.maximum(0, lengths / (self.chords * 1.6 + 0.5) - 1),
        ]
        for index, angle in enumerate(self.set_steer):
            if angle is not None:
                parts.append(_SET_WEIGHT * (steer[:, [(index + 1) * self.knots]] - angle))
        return np.concatenate(parts, axis=1)

    def first_guess(self) -> np.ndarray:
        """Leg by leg, the best of a grid of two-arc turns."""
        options = np.linspace(-1, 1, 11) * self.limit
        first, second, stretch = (grid.ravel() for grid in np.meshgrid(
            options, options, np.linspace(1.0, 1.7, 8), indexing="ij"))
        steps = 16
        angles = np.where(np.arange(steps)[None, :] < steps // 2, first[:, None], second[:, None])
        position, heading, previous = self.start, self.heading, self.start_steer
        steer, lengths = [0.0], []
        half = self.knots // 2
        for target, chord in zip(self.targets, self.chords):
            step = (chord * stretch / steps)[:, None]
            per_metre, offset = self._turn(angles)
            turned = np.cumsum(per_metre * step, axis=1)
            course = heading + turned - per_metre * step / 2 + offset
            x = position[0] + np.sum(self.sign * np.cos(course) * step, axis=1)
            y = position[1] + np.sum(self.sign * np.sin(course) * step, axis=1)
            miss = np.hypot(x - target[0], y - target[1])
            effort = np.abs(second - first) * 0.5 + (first ** 2 + second ** 2) * 0.3
            if previous is not None:
                effort = effort + np.abs(first - previous) * 0.3
            best = int(np.argmin(miss + effort * 0.5))
            if not lengths:
                steer[0] = first[best]
            steer += [first[best]] * half + [second[best]] * (self.knots - half)
            lengths.append(chord * stretch[best])
            position, heading = np.array([x[best], y[best]]), heading + turned[best, -1]
            previous = second[best]
        # The wheels need some distance to get from one angle to the next.
        if self.start_steer is not None:
            steer[0] = self.start_steer
        for knot in range(1, len(steer)):
            gap = (self.knot_at[knot] - self.knot_at[knot - 1]) * lengths[(knot - 1) // self.knots]
            most = self.turn_per_m * gap * 0.98
            steer[knot] = min(steer[knot - 1] + most, max(steer[knot - 1] - most, steer[knot]))
        return np.concatenate([steer, np.log(lengths)])

    def solve(self) -> Drive:
        values = self.first_guess()
        current = self.residuals(values[None])[0]
        cost, damping = float(current @ current), 1e-2
        nudge = np.eye(len(values)) * 1e-6
        bound = np.full(len(values), np.inf)
        bound[:len(self.knot_at)] = self.limit
        for _ in range(60):
            slopes = (self.residuals(values + nudge) - self.residuals(values - nudge)).T / 2e-6
            square, pull = slopes.T @ slopes, slopes.T @ current
            # Wheels at full lock stay there unless it helps to ease them.
            free = np.nonzero((np.abs(values) < bound) | (np.sign(values) * pull > 0))[0]
            square, improved = square[np.ix_(free, free)], False
            for _ in range(10):
                change = np.zeros(len(values))
                change[free] = np.linalg.solve(square + damping * np.eye(len(free)), -pull[free])
                change *= min(1.0, 0.6 / max(1e-12, float(np.abs(change).max())))
                trial = np.clip(values + change, -bound, bound)
                found = self.residuals(trial[None])[0]
                trial_cost = float(found @ found)
                if trial_cost < cost:
                    improved = True
                    break
                damping *= 6
            if not improved:
                break
            settled = cost - trial_cost < 1e-7 * max(cost, 1e-3)
            values, current, cost, damping = trial, found, trial_cost, max(1e-9, damping / 8)
            if settled:
                break
        steer, lengths = self.unpack(values[None])
        angles, headings, x, y = self.travel(steer, lengths)
        xs, ys = np.concatenate([[self.start[0]], x[0]]), np.concatenate([[self.start[1]], y[0]])
        misses = np.hypot(xs[self.ends] - self.targets[:, 0], ys[self.ends] - self.targets[:, 1])
        late = np.nonzero(misses > REACH_LIMIT_M)[0]
        reached = int(late[0]) if len(late) else len(self.targets) - 1
        stop = int(self.ends[reached]) + 1
        heading = headings[0][:stop]
        xs, ys = xs[:stop], ys[:stop]
        lead = tuple(zip(xs.tolist(), ys.tolist()))
        other = tuple(zip((xs - self.sign * self.wheelbase * np.cos(heading)).tolist(),
                          (ys - self.sign * self.wheelbase * np.sin(heading)).tolist()))
        rear, front = (other, lead) if self.sign > 0 else (lead, other)
        return Drive(rear, tuple(heading.tolist()), tuple(angles[0][:stop].tolist()), front,
                     tuple(self.ends[:reached + 1].tolist()), tuple(misses[:reached + 1].tolist()))


def drive_between_stops(
    rear: Point, heading: float, targets: Sequence[Point], *, wheelbase: float, reverse: bool,
    limit: float, turn_per_m: float, start_steer: float | None,
    set_steer: Sequence[float | None],
) -> Drive:
    """Drive through ``targets`` in one gear, from a rear axle position. Angles are in radians.

    ``start_steer`` is the wheel angle to set off with and ``set_steer`` the one
    to arrive with at each target; None leaves the choice to the manoeuvre. At
    the last target, where the vehicle stops, the waypoint comes first: if it
    cannot be reached with the wheels at that angle, they are turned standing.
    """
    def within(angle):
        return None if angle is None else min(limit, max(-limit, angle))

    def run(arrive):
        return _Run(start, heading, targets, wheelbase, -1.0 if reverse else 1.0, limit, turn_per_m,
                    within(start_steer), [within(angle) for angle in arrive]).solve()

    start = rear if reverse else (
        rear[0] + wheelbase * math.cos(heading), rear[1] + wheelbase * math.sin(heading))
    drive = run(set_steer)
    if set_steer[-1] is not None and (
            drive.misses[-1] > ON_POINT_M or abs(drive.steering[-1] - within(set_steer[-1])) > 0.05):
        drive = run([*set_steer[:-1], None])
    return drive
