"""Parking lots and the AS/NZS 2890.1 design envelope.

A parking lot is a straight row of bays drawn along a line picked in the
drawing, with its parking aisle alongside. Bays can be at 90°, parallel to the
row, or angled at any angle in between. Dimensions are in metres; the drawing
scale converts them to drawing units.

The defaults follow AS/NZS 2890.1:2004 for a B85 car: 5.4 m long bays, 2.4 m
wide at 90° (2.5 m angled, 2.1 m parallel), and aisle widths from the
standard's tables. They are starting values only: every dimension can be
changed per lot, and the designer remains responsible for checking the user
class and the standard.
"""

from __future__ import annotations

import math
import uuid
from dataclasses import asdict, dataclass, field, replace

Point = tuple[float, float]

NINETY = "90"
ANGLED = "angled"
PARALLEL = "parallel"
LAYOUTS = {NINETY: "90° bays", ANGLED: "Angled bays", PARALLEL: "Parallel bays"}

# AS/NZS 2890.1 aisle width (m) for angled bays, 2.5 m wide, with clearances.
_ANGLED_AISLE = ((30.0, 2.8), (45.0, 3.7), (60.0, 4.6), (90.0, 5.8))


def default_aisle_m(layout: str, angle_deg: float) -> float:
    if layout == PARALLEL:
        return 3.0
    if layout == NINETY:
        return 5.8
    angle = max(30.0, min(90.0, angle_deg))
    for (a0, w0), (a1, w1) in zip(_ANGLED_AISLE, _ANGLED_AISLE[1:]):
        if angle <= a1:
            return round(w0 + (w1 - w0) * (angle - a0) / (a1 - a0), 2)
    return _ANGLED_AISLE[-1][1]


def default_bay(layout: str) -> tuple[float, float]:
    """(width, length) in metres."""
    return {NINETY: (2.4, 5.4), ANGLED: (2.5, 5.4), PARALLEL: (2.1, 5.4)}[layout]


@dataclass(frozen=True)
class DesignEnvelope:
    """Clear zone around a parked car (AS/NZS 2890.1 Figure 5.2).

    Distances are in metres. Confirm them against the standard for the user
    class in use.
    """

    parallel_clearance_m: float = 0.3  # parallel bays: clear margin all round

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass
class ParkingLot:
    id: str
    start: Point                    # drawing units, y up
    end: Point
    layout: str = NINETY
    angle_deg: float = 90.0         # angled layouts only
    bay_width_m: float = 2.4
    bay_length_m: float = 5.4
    aisle_m: float = 5.8
    side: int = 1                   # +1 bays to the left of start→end, -1 to the right
    envelope: DesignEnvelope = field(default_factory=DesignEnvelope)
    opposite: bool = False          # a second row of bays across the driveway
    drive_start_m: float = 0.0      # driveway run past the first bay
    drive_end_m: float = 0.0        # driveway run past the last bay

    @staticmethod
    def new(start: Point, end: Point, layout: str = NINETY, angle_deg: float = 90.0) -> "ParkingLot":
        width, length = default_bay(layout)
        angle = 90.0 if layout == NINETY else 0.0 if layout == PARALLEL else angle_deg
        return ParkingLot(uuid.uuid4().hex, tuple(start), tuple(end), layout, angle, width, length,
                          default_aisle_m(layout, angle))

    def to_dict(self) -> dict:
        data = asdict(self)
        data["start"], data["end"] = list(self.start), list(self.end)
        return data

    @staticmethod
    def from_dict(data: dict) -> "ParkingLot":
        values = dict(data)
        envelope = DesignEnvelope(**{k: float(v) for k, v in values.pop("envelope", {}).items()
                                     if k in DesignEnvelope.__dataclass_fields__})
        lot = ParkingLot(
            str(values["id"]), tuple(float(v) for v in values["start"]),
            tuple(float(v) for v in values["end"]), str(values.get("layout", NINETY)),
            float(values.get("angle_deg", 90.0)), float(values.get("bay_width_m", 2.4)),
            float(values.get("bay_length_m", 5.4)), float(values.get("aisle_m", 5.8)),
            1 if int(values.get("side", 1)) >= 0 else -1, envelope,
            bool(values.get("opposite", False)),
            max(0.0, float(values.get("drive_start_m", 0.0))),
            max(0.0, float(values.get("drive_end_m", 0.0))),
        )
        if lot.layout not in LAYOUTS:
            raise ValueError("Invalid parking layout.")
        if min(lot.bay_width_m, lot.bay_length_m) <= 0 or lot.aisle_m < 0:
            raise ValueError("Invalid parking bay dimensions.")
        return lot

    def frozen(self) -> tuple:
        return (self.id, self.start, self.end, self.layout, self.angle_deg, self.bay_width_m,
                self.bay_length_m, self.aisle_m, self.side, self.envelope, self.opposite,
                self.drive_start_m, self.drive_end_m)

    def pitch_m(self) -> float:
        """Distance along the row taken by one bay."""
        if self.layout == PARALLEL:
            return self.bay_length_m
        return self.bay_width_m / max(math.sin(math.radians(max(10.0, min(90.0, self.angle_deg)))), 1e-6)

    @staticmethod
    def thaw(state: tuple) -> "ParkingLot":
        return ParkingLot(*state)

    def copy(self, **changes) -> "ParkingLot":
        return replace(self, **changes)


@dataclass(frozen=True)
class LotGeometry:
    bays: list[list[Point]]          # each bay's outline, drawing units
    envelopes: list[list[Point]]     # design envelope outline per bay
    aisle: list[Point]               # driveway outline
    label_at: Point
    label: str
    grips: dict[str, Point] = field(default_factory=dict)   # stretch points by role
    count: int = 0                   # bays in one row


def _row_frame(lot: ParkingLot):
    (x0, y0), (x1, y1) = lot.start, lot.end
    length = math.hypot(x1 - x0, y1 - y0)
    if length < 1e-9:
        return None
    ux, uy = (x1 - x0) / length, (y1 - y0) / length
    nx, ny = -uy * lot.side, ux * lot.side      # towards the bays
    return length, (ux, uy), (nx, ny)


def fig52_outline(at, W: float, L: float) -> list[Point]:
    """AS/NZS 2890.1 Figure 5.2 design envelope round a parked B85 car.

    ``at(w, d)`` maps a point ``w`` across the bay (0 at one side line, W at
    the other) and ``d`` into it (0 at the aisle, L at the closed end) to the
    drawing. Dimensions in metres, after the figure: 0.75 m flare at the
    aisle out to 0.3 m past the side lines, a 1.9 m door zone 0.3 m past the
    side lines from 1.75 m to 3.65 m off the closed end, and the front 1.2 m
    narrowed to the car: 2.0 m wide, then 1.9 m wide for the last 0.3 m.
    """
    c, half = W / 2, W / 2
    door_far, door_near = max(0.0, L - 3.65), max(0.0, L - 1.75)
    nose, tip = max(0.0, L - 1.2), max(0.0, L - 0.3)
    flare = min(0.75, door_far)
    right = [
        (c + half + 0.3, 0.0), (c + half, flare), (c + half, door_far), (c + half + 0.3, door_far),
        (c + half + 0.3, door_near), (c + half, door_near), (c + half, nose), (c + 1.0, nose),
        (c + 1.0, tip), (c + 0.95, tip), (c + 0.95, L),
    ]
    left = [(2 * c - w, d) for w, d in reversed(right)]
    return [at(w, d) for w, d in right + left]


def _row_bays(lot: ParkingLot, s: float, origin: Point, u, n, count: int):
    """Bays and envelopes of one row starting at ``origin``; n points into the bays."""
    ux, uy = u
    nx, ny = n
    x0, y0 = origin
    env = lot.envelope
    bays, envelopes = [], []
    if lot.layout == PARALLEL:
        L, W, c = lot.bay_length_m, lot.bay_width_m, env.parallel_clearance_m
        for i in range(count):
            bx, by = x0 + ux * i * L * s, y0 + uy * i * L * s

            def at(a, d, bx=bx, by=by):
                return (bx + (ux * a + nx * d) * s, by + (uy * a + ny * d) * s)

            bays.append([at(0, 0), at(L, 0), at(L, W), at(0, W)])
            envelopes.append([at(-c, -c), at(L + c, -c), at(L + c, W + c), at(-c, W + c)])
        return bays, envelopes
    theta = math.radians(max(10.0, min(90.0, lot.angle_deg)))
    sin_t, cos_t = math.sin(theta), math.cos(theta)
    ax, ay = ux * cos_t + nx * sin_t, uy * cos_t + ny * sin_t      # into the bay
    wx, wy = ux * sin_t - nx * cos_t, uy * sin_t - ny * cos_t      # across the bay
    W, L = lot.bay_width_m, lot.bay_length_m
    pitch = W / sin_t
    shift = W * cos_t / sin_t
    for i in range(count):
        bx, by = x0 + ux * i * pitch * s, y0 + uy * i * pitch * s
        Ax, Ay = bx + ax * shift * s, by + ay * shift * s

        def at(w, d, Ax=Ax, Ay=Ay):
            return (Ax + (wx * w + ax * d) * s, Ay + (wy * w + ay * d) * s)

        bays.append([(bx, by), at(W, 0), at(W, L), at(0, L), at(0, 0)] if shift > 1e-9
                    else [at(0, 0), at(W, 0), at(W, L), at(0, L)])
        envelopes.append(fig52_outline(at, W, L))
    return bays, envelopes


def lot_geometry(lot: ParkingLot, units_per_metre: float) -> LotGeometry | None:
    """Bays, envelopes, driveway and stretch points of a lot.

    The picked line is the aisle edge of the bays (their open end). Bays fill
    it on ``side``; the driveway runs alongside on the other side, as long as
    the row of bays plus any stretch past either end. With ``opposite`` a
    second row faces the first across the driveway.
    """
    frame = _row_frame(lot)
    if frame is None:
        return None
    length, (ux, uy), (nx, ny) = frame
    s = units_per_metre
    x0, y0 = lot.start
    pitch = lot.pitch_m()
    count = int(length / s / pitch + 1e-9)
    bays, envelopes = _row_bays(lot, s, lot.start, (ux, uy), (nx, ny), count)
    if lot.opposite:
        far = (x0 - nx * lot.aisle_m * s, y0 - ny * lot.aisle_m * s)
        more_bays, more_envelopes = _row_bays(lot, s, far, (ux, uy), (-nx, -ny), count)
        bays += more_bays
        envelopes += more_envelopes

    def row(a, d):
        return (x0 + (ux * a - nx * d) * s, y0 + (uy * a - ny * d) * s)

    run = count * pitch
    a0, a1 = -lot.drive_start_m, run + lot.drive_end_m
    aisle = [row(a0, 0), row(a1, 0), row(a1, lot.aisle_m), row(a0, lot.aisle_m)]
    mid = row(run / 2, lot.aisle_m / 2)
    name = LAYOUTS[lot.layout] if lot.layout != ANGLED else f"{lot.angle_deg:.0f}° bays"
    rows = 2 if lot.opposite else 1
    label = f"{count * rows} × {name} · driveway {lot.aisle_m:.1f} m"
    beyond = lot.aisle_m + (lot.bay_length_m if lot.opposite and lot.layout != PARALLEL
                            else lot.bay_width_m if lot.opposite else 0.0) + 1.2
    grips = {
        "start": row(0, 0), "end": row(run, 0),
        "drive_start": row(a0, lot.aisle_m / 2), "drive_end": row(a1, lot.aisle_m / 2),
        "plus": row(run / 2, beyond),
    }
    return LotGeometry(bays, envelopes, aisle, mid, label, grips, count)


def snap_direction(origin: Point, point: Point, step_deg: float, keep_deg: float | None = None) -> Point:
    """``point`` moved onto the nearest ``step_deg`` direction from ``origin``.

    ``keep_deg`` is one more direction to hold to, such as a row's present one.
    """
    dx, dy = point[0] - origin[0], point[1] - origin[1]
    if math.hypot(dx, dy) < 1e-12:
        return point
    angle = math.degrees(math.atan2(dy, dx))
    snapped = round(angle / step_deg) * step_deg
    if keep_deg is not None and abs((angle - keep_deg + 180.0) % 360.0 - 180.0) <= abs(angle - snapped):
        snapped = keep_deg
    ux, uy = math.cos(math.radians(snapped)), math.sin(math.radians(snapped))
    along = dx * ux + dy * uy
    return origin[0] + ux * along, origin[1] + uy * along


def snap_lot_end(lot: ParkingLot, units_per_metre: float) -> ParkingLot:
    """Move the end point onto the last whole bay, keeping at least one bay."""
    frame = _row_frame(lot)
    if frame is None:
        return lot
    length, (ux, uy), _n = frame
    pitch = lot.pitch_m()
    count = max(1, int(length / units_per_metre / pitch + 1e-9))
    run = count * pitch * units_per_metre
    return lot.copy(end=(lot.start[0] + ux * run, lot.start[1] + uy * run))


@dataclass
class EnvelopeTemplate:
    """One parked-car design envelope placed on its own, like a template.

    ``centre`` is the middle of the bay in drawing units; ``heading_deg`` is the
    way the parked car faces, from the open (aisle) end to the closed end.
    """

    id: str
    centre: Point
    heading_deg: float
    bay_width_m: float = 2.4
    bay_length_m: float = 5.4
    envelope: DesignEnvelope = field(default_factory=DesignEnvelope)

    @staticmethod
    def new(centre: Point, heading_deg: float) -> "EnvelopeTemplate":
        return EnvelopeTemplate(uuid.uuid4().hex, tuple(centre), heading_deg)

    def to_dict(self) -> dict:
        data = asdict(self)
        data["centre"] = list(self.centre)
        return data

    @staticmethod
    def from_dict(data: dict) -> "EnvelopeTemplate":
        envelope = DesignEnvelope(**{k: float(v) for k, v in data.get("envelope", {}).items()
                                     if k in DesignEnvelope.__dataclass_fields__})
        template = EnvelopeTemplate(
            str(data["id"]), tuple(float(v) for v in data["centre"]), float(data["heading_deg"]),
            float(data.get("bay_width_m", 2.4)), float(data.get("bay_length_m", 5.4)), envelope,
        )
        if min(template.bay_width_m, template.bay_length_m) <= 0:
            raise ValueError("Invalid design envelope size.")
        return template

    def frozen(self) -> tuple:
        return (self.id, self.centre, self.heading_deg, self.bay_width_m, self.bay_length_m, self.envelope)

    @staticmethod
    def thaw(state: tuple) -> "EnvelopeTemplate":
        return EnvelopeTemplate(*state)

    def copy(self, **changes) -> "EnvelopeTemplate":
        return replace(self, **changes)


def template_geometry(template: EnvelopeTemplate, units_per_metre: float):
    """(bay outline, envelope outline, direction arrow) in drawing units."""
    s = units_per_metre
    h = math.radians(template.heading_deg)
    ax, ay = math.cos(h), math.sin(h)          # towards the closed end
    wx, wy = math.sin(h), -math.cos(h)         # across the bay
    W, L = template.bay_width_m, template.bay_length_m
    cx, cy = template.centre

    def at(w, d):
        # w from the bay's right side line, d from the open end.
        w -= W / 2
        d -= L / 2
        return (cx + (wx * w + ax * d) * s, cy + (wy * w + ay * d) * s)

    bay = [at(0, 0), at(W, 0), at(W, L), at(0, L)]
    # Figure 5.2 works from the aisle end; ``at`` here counts d from the open end too.
    outline = fig52_outline(at, W, L)
    # Arrow points into the bay (the way the car drives in).
    arrow = [at(W / 2, L * 0.62), at(W / 2 - 0.35, L * 0.45), at(W / 2 - 0.12, L * 0.45),
             at(W / 2 - 0.12, L * 0.25), at(W / 2 + 0.12, L * 0.25), at(W / 2 + 0.12, L * 0.45),
             at(W / 2 + 0.35, L * 0.45)]
    return bay, outline, arrow
