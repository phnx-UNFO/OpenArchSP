"""Portable editable project archive. The embedded DXF uses original drawing units."""

from __future__ import annotations

import json
import math
import os
import shutil
import tempfile
from dataclasses import asdict, dataclass, field, replace
from pathlib import Path
from zipfile import ZIP_DEFLATED, ZipFile

from openarchsp.parking import EnvelopeTemplate, ParkingLot
from openarchsp.section import Section
from openarchsp.sketch import SketchElement
from openarchsp.vehicle_kinematics import (
    CombinationGeometry, SimulationResult, lead_in_route, simulate_route
)
from openarchsp.vehicles import VehicleDefinition
from openarchsp.swept_path import swept_footprint
from shapely.affinity import scale as scale_geometry


SECTION_FILE = "section.dxf"


@dataclass(frozen=True)
class PathSettings:
    length: float
    width: float
    corner_radius: float
    speed: float
    steering_limit: float
    lock_to_lock: float
    dry_steering: bool = False
    reverse: bool = False


@dataclass
class SweptPathDocument:
    id: str
    name: str
    vehicle_id: str
    color: str
    points: list[tuple[float, float]]
    # Travel gear for each leg from point i to point i + 1.
    reverse_segments: list[bool] = field(default_factory=list)
    simulation_result: SimulationResult | None = None
    envelope_geometry: object | None = None
    simulation_scale: float = 1.0
    vehicle_stations: list[float] = field(default_factory=list)
    settings: PathSettings | None = None
    detailed: bool = False
    clearance_summary: dict | None = None
    # Placed-vehicle start pose. ``None`` keeps the original behaviour where the
    # vehicle starts aligned with the first leg.
    start_heading_deg: float | None = None
    start_steer_deg: float = 0.0
    # Road-wheel angle set while stopped at the last waypoint; ``None`` keeps
    # the angle the vehicle arrives with.
    end_steer_deg: float | None = None
    # Intermediate waypoints where the vehicle comes to a full stop, mapped to
    # the road-wheel angle set while stopped there (``None`` keeps the angle it
    # arrives with). The gear can only change at a full stop.
    full_stops: dict[int, float | None] = field(default_factory=dict)


@dataclass(frozen=True)
class PathPose:
    """Start, stop and end vehicle state passed to the simulation."""

    start_heading_deg: float | None = None
    start_steer_deg: float = 0.0
    end_steer_deg: float | None = None
    full_stops: tuple[tuple[int, float | None], ...] = ()

    @classmethod
    def of(cls, path: "SweptPathDocument") -> "PathPose":
        return cls(path.start_heading_deg, path.start_steer_deg, path.end_steer_deg,
                   tuple(sorted(path.full_stops.items())))


def is_stop(path: "SweptPathDocument", index: int) -> bool:
    """The start, the end and any full-stop waypoint halt the vehicle."""
    return index == 0 or index == len(path.points) - 1 or index in path.full_stops


def enforce_gears(path: "SweptPathDocument") -> None:
    """Keep the gear unchanged through waypoints that are driven through."""
    count = len(path.points)
    path.full_stops = {i: v for i, v in path.full_stops.items() if 0 < i < count - 1}
    segments = path.reverse_segments
    del segments[max(0, count - 1):]
    while len(segments) < max(0, count - 1):
        segments.append(segments[-1] if segments else False)
    for index in range(1, len(segments)):
        if index not in path.full_stops:
            segments[index] = segments[index - 1]


def shift_stops_for_insert(stops: dict[int, float | None], index: int) -> dict[int, float | None]:
    """Renumber stops after a waypoint is inserted at ``index``."""
    return {key + 1 if key >= index else key: value for key, value in stops.items()}


def shift_stops_for_delete(stops: dict[int, float | None], removed: set[int]) -> dict[int, float | None]:
    """Renumber stops after the ``removed`` waypoints are deleted."""
    kept: dict[int, float | None] = {}
    for key, value in stops.items():
        if key in removed:
            continue
        kept[key - sum(1 for gone in removed if gone < key)] = value
    return kept


def calculate_path(route, geometry, settings: PathSettings, units: float, fast: bool,
                   reverse_segments=None, pose: PathPose | None = None):
    pose = pose or PathPose()
    heading = None if pose.start_heading_deg is None else math.radians(pose.start_heading_deg)
    if geometry is None:
        directions = list(reverse_segments) if reverse_segments is not None else (
            [settings.reverse] * max(0, len(route) - 1))
        route, _directions = lead_in_route(
            route, directions, heading,
            max(settings.corner_radius * 0.75, settings.length * 0.5) * units,
        )
        return None, swept_footprint(route, settings.length * units, settings.width * units,
                                     max(0.25 * units, 1e-6))
    result = simulate_route(
        [(x / units, y / units) for x, y in route],
        replace(geometry, max_steer_deg=settings.steering_limit),
        corner_radius_m=settings.corner_radius, spacing_m=0.5 if fast else 0.25,
        speed_kmh=settings.speed, lock_to_lock_s=settings.lock_to_lock,
        dry_steering=settings.dry_steering,
        reverse=settings.reverse,
        reverse_segments=reverse_segments,
        integration_step_s=0.15 if fast else 0.05,
        start_heading_rad=heading, start_steer_deg=pose.start_steer_deg,
        end_steer_deg=pose.end_steer_deg,
        stop_indices=[index for index, _steer in pose.full_stops],
        stop_steer_deg=dict(pose.full_stops),
    )
    return result, scale_geometry(result.envelope, xfact=units, yfact=units, origin=(0, 0))


@dataclass
class Project:
    paths: list[SweptPathDocument]
    active_id: str
    units: float
    vehicles: dict[str, VehicleDefinition]
    geometries: dict[str, CombinationGeometry]
    display: dict[str, bool]
    clearance_layers: list[str] = field(default_factory=list)
    # Area to export as a snapshot: (x0, y0, x1, y1) in drawing units, or None.
    snapshot_frame: tuple[float, float, float, float] | None = None
    parking_lots: list = field(default_factory=list)
    envelope_templates: list = field(default_factory=list)
    site: dict | None = None
    boundary_handles: list[str] = field(default_factory=list)
    hidden_handles: list[str] = field(default_factory=list)
    sketch: list = field(default_factory=list)
    # Its drawing is kept beside the background as section.file.
    section: Section | None = None


def save_project(target: Path, background: Path, project: Project) -> None:
    paths = []
    for path in project.paths:
        paths.append(dict(id=path.id, name=path.name, vehicle_id=path.vehicle_id,
                          color=path.color, points=path.points,
                          reverse_segments=path.reverse_segments, stations=path.vehicle_stations,
                          settings=asdict(path.settings), clearance_summary=path.clearance_summary,
                          start_heading_deg=path.start_heading_deg,
                          start_steer_deg=path.start_steer_deg, end_steer_deg=path.end_steer_deg,
                          full_stops=[[index, steer] for index, steer in sorted(path.full_stops.items())]))
    used = {path.vehicle_id for path in project.paths}
    manifest = dict(version=1, paths=paths, active_id=project.active_id, units=project.units,
                    vehicles=[project.vehicles[key].to_dict() for key in sorted(used)],
                    geometries={k: v.to_dict() for k, v in project.geometries.items() if k in used},
                    display=project.display, clearance_layers=project.clearance_layers)
    if project.snapshot_frame is not None:
        manifest["snapshot_frame"] = [float(v) for v in project.snapshot_frame]
    if project.parking_lots:
        manifest["parking_lots"] = [lot.to_dict() for lot in project.parking_lots]
    if project.site:
        manifest["site"] = {k: str(v) for k, v in project.site.items()}
    if project.boundary_handles:
        manifest["boundary_handles"] = sorted(project.boundary_handles)
    if project.hidden_handles:
        manifest["hidden_handles"] = sorted(project.hidden_handles)
    if project.sketch:
        manifest["sketch"] = [element.to_dict() for element in project.sketch]
    if project.envelope_templates:
        manifest["envelope_templates"] = [t.to_dict() for t in project.envelope_templates]
    if project.section:
        manifest["section"] = project.section.to_dict()
    # Replace only after all members have been written successfully.
    with tempfile.NamedTemporaryFile(dir=target.parent, delete=False) as temp:
        temporary = Path(temp.name)
    try:
        with ZipFile(temporary, "w", compression=ZIP_DEFLATED) as archive:
            archive.writestr("project.json", json.dumps(manifest, allow_nan=False))
            archive.write(background, "background.dxf")
            if project.section:
                archive.write(background.with_name(project.section.file), SECTION_FILE)
        os.replace(temporary, target)
    finally:
        temporary.unlink(missing_ok=True)


def load_project(source: Path, background: Path) -> Project:
    with ZipFile(source) as archive:
        data = json.loads(archive.read("project.json"))
        if data["version"] != 1:
            raise ValueError("This project version is unsupported.")
        vehicles = {v.id: v for v in map(VehicleDefinition.from_dict, data["vehicles"])}
        geometries = {k: CombinationGeometry.from_dict(v) for k, v in data["geometries"].items()}
        units = float(data["units"])
        if not 0.000001 <= units <= 1_000_000_000:
            raise ValueError("Invalid project drawing scale.")
        paths = []
        for entry in data["paths"]:
            settings = PathSettings(**{
                k: bool(v) if k in ("dry_steering", "reverse") else float(v)
                for k, v in entry["settings"].items()
            })
            points = [(float(x), float(y)) for x, y in entry["points"]]
            reverse_segments = entry.get("reverse_segments")
            if reverse_segments is None:
                reverse_segments = [settings.reverse] * max(0, len(points) - 1)
            if (not isinstance(reverse_segments, list)
                    or len(reverse_segments) != max(0, len(points) - 1)
                    or not all(isinstance(value, bool) for value in reverse_segments)):
                raise ValueError("Invalid swept path travel directions.")
            stations = [float(value) for value in entry["stations"]]
            if (entry["vehicle_id"] not in vehicles
                    or not all(math.isfinite(v) for xy in points for v in xy)
                    or not all(0 <= value <= 1 for value in stations)
                    or not all(
                        math.isfinite(getattr(settings, key)) and getattr(settings, key) > 0
                        for key in ("length", "width", "corner_radius", "speed", "steering_limit", "lock_to_lock")
                    )):
                raise ValueError("Invalid swept path in project.")
            start_heading = entry.get("start_heading_deg")
            start_heading = None if start_heading is None else float(start_heading)
            start_steer = float(entry.get("start_steer_deg", 0.0))
            end_steer = entry.get("end_steer_deg")
            end_steer = None if end_steer is None else float(end_steer)
            if not all(math.isfinite(v) for v in (start_steer, end_steer or 0.0, start_heading or 0.0)):
                raise ValueError("Invalid swept path start or end pose.")
            full_stops: dict[int, float | None] = {}
            if "full_stops" in entry:
                for item in entry["full_stops"]:
                    index, steer = int(item[0]), item[1]
                    steer = None if steer is None else float(steer)
                    if not 0 < index < len(points) - 1 or (steer is not None and not math.isfinite(steer)):
                        raise ValueError("Invalid swept path full stop.")
                    full_stops[index] = steer
            else:
                # Older projects: a gear change at a waypoint is a full stop there.
                full_stops = {
                    index: None for index in range(1, len(reverse_segments))
                    if reverse_segments[index] != reverse_segments[index - 1]
                }
            for key in ("id", "name", "color"):
                if not isinstance(entry[key], str) or not entry[key]:
                    raise ValueError("Invalid swept path details.")
            paths.append(SweptPathDocument(entry["id"], entry["name"], entry["vehicle_id"],
                                           entry["color"], points, reverse_segments=reverse_segments,
                                           vehicle_stations=stations,
                                           settings=settings, simulation_scale=units,
                                           clearance_summary=entry.get("clearance_summary"),
                                           start_heading_deg=start_heading,
                                           start_steer_deg=start_steer, end_steer_deg=end_steer,
                                           full_stops=full_stops))
        ids = {path.id for path in paths}
        if len(ids) != len(paths) or data["active_id"] not in ids:
            raise ValueError("Invalid project path selection.")
        display = data["display"]
        if not isinstance(display, dict) or not all(isinstance(v, bool) for v in display.values()):
            raise ValueError("Invalid project display options.")
        with archive.open("background.dxf") as member, background.open("wb") as dest:
            shutil.copyfileobj(member, dest)
        section = None
        if data.get("section") is not None:
            try:
                section = Section.from_dict(data["section"], SECTION_FILE)
            except (KeyError, TypeError) as error:
                raise ValueError("Invalid section.") from error
            with archive.open(SECTION_FILE) as member, background.with_name(SECTION_FILE).open("wb") as dest:
                shutil.copyfileobj(member, dest)
    clearance_layers = data.get("clearance_layers", [])
    if not isinstance(clearance_layers, list) or not all(isinstance(x, str) for x in clearance_layers):
        raise ValueError("Invalid clearance layer selection.")
    snapshot_frame = data.get("snapshot_frame")
    if snapshot_frame is not None:
        if (not isinstance(snapshot_frame, list) or len(snapshot_frame) != 4
                or not all(isinstance(v, (int, float)) and math.isfinite(v) for v in snapshot_frame)):
            raise ValueError("Invalid snapshot frame.")
        snapshot_frame = tuple(float(v) for v in snapshot_frame)
    raw_lots = data.get("parking_lots", [])
    if not isinstance(raw_lots, list):
        raise ValueError("Invalid parking lots.")
    try:
        parking_lots = [ParkingLot.from_dict(lot) for lot in raw_lots]
        raw_templates = data.get("envelope_templates", [])
        if not isinstance(raw_templates, list):
            raise ValueError("Invalid design envelopes.")
        envelope_templates = [EnvelopeTemplate.from_dict(t) for t in raw_templates]
    except (KeyError, TypeError) as error:
        raise ValueError("Invalid parking lot.") from error
    raw_sketch = data.get("sketch", [])
    if not isinstance(raw_sketch, list):
        raise ValueError("Invalid drawn lines.")
    try:
        sketch = [SketchElement.from_dict(element) for element in raw_sketch]
    except (KeyError, TypeError) as error:
        raise ValueError("Invalid drawn line.") from error
    site = data.get("site")
    if site is not None and (not isinstance(site, dict) or not all(isinstance(v, str) for v in site.values())):
        raise ValueError("Invalid site location.")
    handles = {}
    for key in ("boundary_handles", "hidden_handles"):
        value = data.get(key, [])
        if not isinstance(value, list) or not all(isinstance(v, str) for v in value):
            raise ValueError("Invalid underlay selection.")
        handles[key] = value
    return Project(paths, data["active_id"], units, vehicles, geometries, display, clearance_layers,
                   snapshot_frame, parking_lots, envelope_templates, site,
                   handles["boundary_handles"], handles["hidden_handles"], sketch, section)
