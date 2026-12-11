"""Check measured lateral obstacles against each moving body of the convoy."""

from dataclasses import dataclass

from shapely import STRtree
from shapely.affinity import rotate, scale, translate
from shapely.geometry import Polygon, box
from shapely.geometry.base import BaseGeometry
from shapely.ops import nearest_points

from .datamodel import PolygonObstacle, RoadObstacle
from .sweep_sampling import SweepMargins
from .swept_path import connect_sweep_poses


def displayed_x(x, metrics):
    """Match the X-axis coordinates printed on the engineering and 3D drawings."""
    return 2 * metrics["corner_point"][0] - x if metrics.get("turn_direction") == "右转" else x


def to_simulation_geometry(geometry, metrics):
    """Convert a footprint from engineering drawing coordinates to the solver frame."""
    if metrics.get("turn_direction") == "右转":
        return scale(geometry, xfact=-1, origin=(metrics["corner_point"][0], 0))
    return geometry


@dataclass(frozen=True)
class ObstacleContact:
    body: str
    frame: int
    point: tuple[float, float]
    touches_footprint: bool
    sampling_uncertain: bool = False

    @property
    def event_label(self):
        if self.sampling_uncertain:
            return "帧间包络可能接触或侵入预留范围"
        return "接触" if self.touches_footprint else "进入预留范围"


@dataclass(frozen=True)
class ObstacleCheck:
    obstacle: RoadObstacle | PolygonObstacle
    footprint: BaseGeometry
    exclusion: BaseGeometry
    contact: ObstacleContact | None
    distance_m: float | None
    padding: float


def _body_parts(frame):
    _, _, combined, deck, cargo = frame[:5]
    yield "车板", deck
    yield "货物", cargo
    if combined.geom_type == "MultiPolygon":
        yield "牵引车", combined.geoms[-1]
    if len(frame) > 5 and frame[5] and "full_trailer_joints" in frame[5]:
        yield "牵引杆", frame[5]["drawbar"]


def measure_obstacles(obstacles, frames, metrics, *, margins=SweepMargins(), turn_frames=(), rigid_trailer=False):
    """Return the earliest body contact for each obstacle, including between samples."""
    parts_by_name = {}
    for frame in frames:
        for name, part in _body_parts(frame):
            parts_by_name.setdefault(name, []).append(part)
    parts = []
    sources = []
    interval_margins = []
    by_body = {"车板": margins.deck, "货物": margins.cargo, "牵引车": margins.tractor, "牵引杆": margins.drawbar}
    broad_padding = max(by_body.values())
    for name, poses in parts_by_name.items():
        hulls = connect_sweep_poses(poses)
        parts.extend(hulls)
        sources.extend((i, name) for i in range(len(hulls)))
        if turn_frames:
            start, stop = turn_frames
            stop = stop if rigid_trailer or name == "牵引车" else len(hulls)
            interval_margins.extend(by_body[name] if start <= i < stop else 0. for i in range(len(hulls)))
        else:
            interval_margins.extend([by_body[name]] * len(hulls))
    tree = STRtree(parts)
    checks = []
    for obstacle in obstacles:
        if isinstance(obstacle, PolygonObstacle):
            footprint = Polygon(obstacle.vertices)
            padding = obstacle.clearance + obstacle.approximation
        else:
            shape = box(-obstacle.length / 2, -obstacle.width / 2,
                        obstacle.length / 2, obstacle.width / 2)
            footprint = translate(rotate(shape, obstacle.angle, origin=(0, 0)), obstacle.x, obstacle.y)
            padding = obstacle.clearance
        footprint = to_simulation_geometry(footprint, metrics)
        exclusion = footprint.buffer(padding) if padding else footprint
        if padding or broad_padding:
            x0, y0, x1, y1 = footprint.bounds
            limit = padding + broad_padding + 1e-9
            nearby = tree.query(box(x0 - limit, y0 - limit, x1 + limit, y1 + limit))
            hits = [k for k in nearby if parts[k].distance(footprint) <= padding + interval_margins[k] + 1e-9]
        else:
            hits = tree.query(footprint, predicate="intersects")
        nearest = tree.nearest(footprint)
        distance = parts[nearest].distance(footprint) if nearest is not None else None
        contact = None
        if len(hits):
            first = min(hits, key=lambda k: (sources[k][0], k))
            index, name = sources[first]
            overlap = parts[first].intersection(exclusion)
            point = (overlap.representative_point() if not overlap.is_empty
                     else nearest_points(parts[first], footprint)[0])
            poses = parts_by_name[name]
            # The contact belongs to the swept interval. Show the nearer saved pose.
            if index + 1 < len(poses) and poses[index + 1].distance(point) < poses[index].distance(point):
                index += 1
            uncertain = parts[first].distance(footprint) > padding + 1e-9
            contact = ObstacleContact(name, index, point.coords[0], parts[first].intersects(footprint), uncertain)
        checks.append(ObstacleCheck(obstacle, footprint, exclusion, contact, distance, padding))
    return checks
