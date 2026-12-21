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

    Columns and walls may stand only in the two side pockets left outside it,
    a zone measured from the closed (front) end of the bay. Distances are in
    metres. Confirm them against the standard for the user class in use.
    """

    pocket_start_m: float = 0.75   # from the closed end
    pocket_length_m: float = 1.0
    pocket_depth_m: float = 0.25   # into the bay from each side line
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
        )
        if lot.layout not in LAYOUTS:
            raise ValueError("Invalid parking layout.")
        if min(lot.bay_width_m, lot.bay_length_m) <= 0 or lot.aisle_m < 0:
            raise ValueError("Invalid parking bay dimensions.")
        return lot

    def frozen(self) -> tuple:
        return (self.id, self.start, self.end, self.layout, self.angle_deg, self.bay_width_m,
                self.bay_length_m, self.aisle_m, self.side, self.envelope)

    @staticmethod
    def thaw(state: tuple) -> "ParkingLot":
        return ParkingLot(*state)

    def copy(self, **changes) -> "ParkingLot":
        return replace(self, **changes)


@dataclass(frozen=True)
class LotGeometry:
    bays: list[list[Point]]          # each bay as 4 corners, drawing units
    envelopes: list[list[Point]]     # design envelope outline per bay
    aisle: list[Point]               # aisle outline
    label_at: Point
    label: str


def _row_frame(lot: ParkingLot):
    (x0, y0), (x1, y1) = lot.start, lot.end
    length = math.hypot(x1 - x0, y1 - y0)
    if length < 1e-9:
        return None
    ux, uy = (x1 - x0) / length, (y1 - y0) / length
    nx, ny = -uy * lot.side, ux * lot.side      # towards the bays
    return length, (ux, uy), (nx, ny)


def lot_geometry(lot: ParkingLot, units_per_metre: float) -> LotGeometry | None:
    """Bays, envelopes and aisle of a lot.

    The picked line is the aisle edge of the bays (the open end). Bays extend
    away from it on ``side``; the aisle lies on the other side.
    """
    frame = _row_frame(lot)
    if frame is None:
        return None
    length, (ux, uy), (nx, ny) = frame
    s = units_per_metre
    x0, y0 = lot.start
    env = lot.envelope
    bays: list[list[Point]] = []
    envelopes: list[list[Point]] = []
    if lot.layout == PARALLEL:
        count = int(length / s / lot.bay_length_m + 1e-9)
        for i in range(count):
            bx, by = x0 + ux * i * lot.bay_length_m * s, y0 + uy * i * lot.bay_length_m * s

            def at(a, d, bx=bx, by=by):
                return (bx + (ux * a + nx * d) * s, by + (uy * a + ny * d) * s)

            L, W, c = lot.bay_length_m, lot.bay_width_m, env.parallel_clearance_m
            bays.append([at(0, 0), at(L, 0), at(L, W), at(0, W)])
            envelopes.append([at(-c, -c), at(L + c, -c), at(L + c, W + c), at(-c, W + c)])
    else:
        theta = math.radians(max(10.0, min(90.0, lot.angle_deg)))
        sin_t, cos_t = math.sin(theta), math.cos(theta)
        ax, ay = ux * cos_t + nx * sin_t, uy * cos_t + ny * sin_t      # into the bay
        wx, wy = ux * sin_t - nx * cos_t, uy * sin_t - ny * cos_t      # across the bay
        W, L = lot.bay_width_m, lot.bay_length_m
        pitch = W / sin_t
        shift = W * cos_t / sin_t
        count = int(length / s / pitch + 1e-9)
        for i in range(count):
            bx, by = x0 + ux * i * pitch * s, y0 + uy * i * pitch * s
            # A: corner of the W × L rectangle on the first stall line.
            Ax, Ay = bx + ax * shift * s, by + ay * shift * s

            def at(w, d, Ax=Ax, Ay=Ay):
                return (Ax + (wx * w + ax * d) * s, Ay + (wy * w + ay * d) * s)

            start = (bx, by)
            bays.append([start, at(W, 0), at(W, L), at(0, L), at(0, 0)] if shift > 1e-9
                        else [at(0, 0), at(W, 0), at(W, L), at(0, L)])
            # Fig 5.2: the whole bay rectangle less side pockets near the closed end.
            p0 = L - env.pocket_start_m - env.pocket_length_m
            p1 = L - env.pocket_start_m
            k = env.pocket_depth_m
            envelopes.append([
                at(0, 0), at(W, 0), at(W, p0), at(W - k, p0), at(W - k, p1), at(W, p1),
                at(W, L), at(0, L), at(0, p1), at(k, p1), at(k, p0), at(0, p0),
            ])
    aisle_far = lot.aisle_m

    def row(a, d):
        return (x0 + (ux * a - nx * d) * s, y0 + (uy * a - ny * d) * s)

    total = length / s
    aisle = [row(0, 0), row(total, 0), row(total, aisle_far), row(0, aisle_far)]
    mid = row(total / 2, aisle_far / 2)
    name = LAYOUTS[lot.layout] if lot.layout != ANGLED else f"{lot.angle_deg:.0f}° bays"
    label = f"{len(bays)} × {name} · aisle {lot.aisle_m:.1f} m"
    return LotGeometry(bays, envelopes, aisle, mid, label)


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

    env = template.envelope
    p0 = L - env.pocket_start_m - env.pocket_length_m
    p1 = L - env.pocket_start_m
    k = env.pocket_depth_m
    bay = [at(0, 0), at(W, 0), at(W, L), at(0, L)]
    outline = [at(0, 0), at(W, 0), at(W, p0), at(W - k, p0), at(W - k, p1), at(W, p1),
               at(W, L), at(0, L), at(0, p1), at(k, p1), at(k, p0), at(0, p0)]
    # Arrow points into the bay (the way the car drives in).
    arrow = [at(W / 2, L * 0.62), at(W / 2 - 0.35, L * 0.45), at(W / 2 - 0.12, L * 0.45),
             at(W / 2 - 0.12, L * 0.25), at(W / 2 + 0.12, L * 0.25), at(W / 2 + 0.12, L * 0.45),
             at(W / 2 + 0.35, L * 0.45)]
    return bay, outline, arrow
