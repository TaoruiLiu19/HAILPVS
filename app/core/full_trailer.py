"""Low-speed forward kinematics of a turntable drawbar full trailer."""

from dataclasses import dataclass
import math

import numpy as np
from pydantic import BaseModel, Field, model_validator
import shapely
from shapely.ops import unary_union

from .kinematics import _rect_into, advance_axle
from .sweep_sampling import SweepMargins, full_trailer_sweep_margins
from .swept_path import connect_sweep_poses


class FullTrailerGeometry(BaseModel):
    """Effective axle-group centres and hitch distances, in metres."""

    towing_wheelbase: float = Field(gt=0, allow_inf_nan=False)
    hitch_setback: float = Field(ge=0, allow_inf_nan=False)
    drawbar_length: float = Field(gt=0, allow_inf_nan=False)
    trailer_wheelbase: float = Field(gt=0, allow_inf_nan=False)
    front_steering_limit_deg: float = Field(gt=0, lt=90, allow_inf_nan=False)


@dataclass(frozen=True)
class FullTrailerPose:
    """Towing rear-axle centre and the three forward headings, in radians."""

    x: float
    y: float
    towing_heading: float
    front_axle_heading: float
    trailer_heading: float

    @property
    def front_steering_deg(self):
        return math.degrees(math.remainder(self.front_axle_heading - self.trailer_heading, math.tau))


class FullTrailerDimensions(BaseModel):
    """Physical envelopes relative to the towing rear and trailer front axles."""

    towing_length: float = Field(gt=0, allow_inf_nan=False)
    towing_width: float = Field(gt=0, allow_inf_nan=False)
    towing_rear_overhang: float = Field(ge=0, allow_inf_nan=False)
    trailer_length: float = Field(gt=0, allow_inf_nan=False)
    trailer_width: float = Field(gt=0, allow_inf_nan=False)
    trailer_front_overhang: float = Field(ge=0, allow_inf_nan=False)
    drawbar_width: float = Field(gt=0, allow_inf_nan=False)
    cargo_length: float = Field(gt=0, allow_inf_nan=False)
    cargo_width: float = Field(gt=0, allow_inf_nan=False)
    cargo_offset: float = Field(default=0.0, allow_inf_nan=False)

    @model_validator(mode="after")
    def check_overhangs(self):
        if self.towing_rear_overhang >= self.towing_length:
            raise ValueError("牵引车后悬须小于车长。")
        if self.trailer_front_overhang >= self.trailer_length:
            raise ValueError("全挂车前悬须小于车板长。")
        return self


def full_trailer_configuration(cargo, trailer, tractor, extra):
    return (
        FullTrailerGeometry(
            towing_wheelbase=tractor.wheelbase, hitch_setback=extra.hitch_setback,
            drawbar_length=tractor.drawbar_length, trailer_wheelbase=extra.wheelbase,
            front_steering_limit_deg=extra.turntable_limit),
        FullTrailerDimensions(
            towing_length=tractor.length, towing_width=tractor.width,
            towing_rear_overhang=extra.towing_rear_overhang, trailer_length=trailer.length,
            trailer_width=trailer.width, trailer_front_overhang=extra.trailer_front_overhang,
            drawbar_width=extra.drawbar_width, cargo_length=cargo.length, cargo_width=cargo.width,
            cargo_offset=-max(0.0, float(cargo.length) - float(trailer.length)) / 2.0),
    )


def full_trailer_axle_points(geometry, pose):
    """Return the pintle, trailer front axle and trailer rear axle in that order."""
    hitch = (pose.x - geometry.hitch_setback * math.cos(pose.towing_heading),
             pose.y - geometry.hitch_setback * math.sin(pose.towing_heading))
    front = (hitch[0] - geometry.drawbar_length * math.cos(pose.front_axle_heading),
             hitch[1] - geometry.drawbar_length * math.sin(pose.front_axle_heading))
    rear = (front[0] - geometry.trailer_wheelbase * math.cos(pose.trailer_heading),
            front[1] - geometry.trailer_wheelbase * math.sin(pose.trailer_heading))
    return hitch, front, rear


def full_trailer_footprints(geometry, dimensions, pose):
    """Return separate towing vehicle, drawbar, trailer deck and cargo polygons."""
    return full_trailer_footprint_frames(geometry, dimensions, [pose])[0]


def _footprint_coordinates(geometry, dimensions, pose):
    def rectangle(x, y, heading, offset, length, width):
        vertices = []
        _rect_into(x + offset * math.cos(heading), y + offset * math.sin(heading),
                   heading, length, width, vertices)
        return vertices

    hitch, front, _ = full_trailer_axle_points(geometry, pose)
    towing = rectangle(pose.x, pose.y, pose.towing_heading,
                       dimensions.towing_length / 2 - dimensions.towing_rear_overhang,
                       dimensions.towing_length, dimensions.towing_width)
    deck_offset = dimensions.trailer_front_overhang - dimensions.trailer_length / 2
    deck = rectangle(*front, pose.trailer_heading, deck_offset,
                     dimensions.trailer_length, dimensions.trailer_width)
    cargo = rectangle(*front, pose.trailer_heading, deck_offset + dimensions.cargo_offset,
                      dimensions.cargo_length, dimensions.cargo_width)
    return towing, (hitch, front), deck, cargo


def full_trailer_footprint_frames(geometry, dimensions, poses):
    """Build all polygons of each body in a single GEOS call."""
    if dimensions.towing_length - dimensions.towing_rear_overhang < geometry.towing_wheelbase:
        raise ValueError("牵引车前轴须位于车身范围内。")
    if dimensions.trailer_length - dimensions.trailer_front_overhang < geometry.trailer_wheelbase:
        raise ValueError("全挂车后轴须位于车板范围内。")
    if not poses:
        return []
    towing, links, deck, cargo = zip(*(_footprint_coordinates(geometry, dimensions, pose) for pose in poses))
    drawbars = shapely.buffer(shapely.linestrings(links), dimensions.drawbar_width / 2, cap_style="flat")
    return list(zip(shapely.polygons(towing), drawbars, shapely.polygons(deck), shapely.polygons(cargo)))


def full_trailer_min_radius(geometry):
    """Minimum steady towing rear-axle radius from the front turntable limit."""
    turn_limit = math.radians(geometry.front_steering_limit_deg)
    front_radius = geometry.trailer_wheelbase / math.sin(turn_limit)
    radius_sq = front_radius**2 + geometry.drawbar_length**2 - geometry.hitch_setback**2
    return math.sqrt(max(0.0, radius_sq))


def full_trailer_steady_pose(geometry, radius, *, turning_left=True):
    """Pose at (radius, 0) for a concentric steady turn around (0, 0)."""
    if not math.isfinite(radius) or radius <= 0:
        raise ValueError("牵引车后轴走行半径须为有限正数。")
    hitch_radius_sq = radius**2 + geometry.hitch_setback**2
    front_radius_sq = hitch_radius_sq - geometry.drawbar_length**2
    rear_radius_sq = front_radius_sq - geometry.trailer_wheelbase**2
    if rear_radius_sq <= 0:
        raise ValueError("该半径下，全挂车后轴无法形成正向稳态圆周走行。")
    hitch_bearing = -math.atan2(geometry.hitch_setback, radius)
    front_bearing = hitch_bearing - math.atan2(geometry.drawbar_length, math.sqrt(front_radius_sq))
    rear_bearing = front_bearing - math.atan2(geometry.trailer_wheelbase, math.sqrt(rear_radius_sq))
    direction = 1 if turning_left else -1
    return FullTrailerPose(radius, 0.0, direction * math.pi / 2,
                           direction * (front_bearing + math.pi / 2),
                           direction * (rear_bearing + math.pi / 2))


def advance_full_trailer(geometry, pose, distance, steering_deg):
    """Advance at fixed towing steering over a forward rear-axle distance.

    The towing axle follows an exact line or arc. The two trailer headings
    use RK4 in travelled distance. The steering limit is checked separately
    against the required articulation so an infeasible path stays visible.
    """
    if not math.isfinite(distance) or distance < 0:
        raise ValueError("走行距离须为有限非负数。")
    if not math.isfinite(steering_deg) or abs(steering_deg) >= 90:
        raise ValueError("牵引车转角须在 −90° 与 90° 之间。")
    curvature = math.tan(math.radians(steering_deg)) / geometry.towing_wheelbase
    yaw_change = curvature * distance
    towing = pose.towing_heading
    front = pose.front_axle_heading
    trailer = pose.trailer_heading

    def rates(theta, phi, psi):
        # H' = u(theta) - setback * curvature * n(theta), per metre of tow travel.
        angle = theta - phi
        hitch_offset = geometry.hitch_setback * curvature
        front_speed = math.cos(angle) + hitch_offset * math.sin(angle)
        front_yaw = (math.sin(angle) - hitch_offset * math.cos(angle)) / geometry.drawbar_length
        trailer_yaw = front_speed * math.sin(phi - psi) / geometry.trailer_wheelbase
        return front_yaw, trailer_yaw

    half = distance / 2
    f1, t1 = rates(towing, front, trailer)
    f2, t2 = rates(towing + yaw_change / 2, front + half * f1, trailer + half * t1)
    f3, t3 = rates(towing + yaw_change / 2, front + half * f2, trailer + half * t2)
    f4, t4 = rates(towing + yaw_change, front + distance * f3, trailer + distance * t3)

    return FullTrailerPose(
        *advance_axle(pose.x, pose.y, towing, distance, yaw_change),
        front + distance / 6 * (f1 + 2 * f2 + 2 * f3 + f4),
        trailer + distance / 6 * (t1 + 2 * t2 + 2 * t3 + t4),
    )


def simulate_full_trailer_bend(geometry, radius, turn_deg, *, approach, departure, max_step=0.15):
    """Sample tangent–arc–tangent forward travel, returning poses and phase indices."""
    if not math.isfinite(radius) or radius <= 0:
        raise ValueError("牵引车后轴走行半径须为有限正数。")
    if not math.isfinite(turn_deg) or not 0 < abs(turn_deg) < 180:
        raise ValueError("弯道转角绝对值须在 0° 与 180° 之间。")
    if not all(math.isfinite(value) and value >= 0 for value in (approach, departure)):
        raise ValueError("出入弯直道长度须为有限非负数。")
    if not math.isfinite(max_step) or max_step <= 0:
        raise ValueError("采样步距须为有限正数。")

    # Resolve short articulated links even when the caller requests coarse sampling.
    step_limit = min(max_step, radius / 16, geometry.drawbar_length / 8, geometry.trailer_wheelbase / 8)
    heading = math.copysign(math.pi / 2, turn_deg)
    poses = [FullTrailerPose(radius, -math.copysign(approach, turn_deg), heading, heading, heading)]
    steering = math.copysign(math.degrees(math.atan(geometry.towing_wheelbase / radius)), turn_deg)
    phases = ((approach, 0.0), (radius * abs(math.radians(turn_deg)), steering), (departure, 0.0))
    if step_limit == 0 or sum(distance for distance, _ in phases) / step_limit > 40000:
        raise ValueError("全挂车扫掠仿真超出最大步数，请核查连接尺寸和走行半径。")
    steps = [math.ceil(distance / step_limit) for distance, _ in phases]
    for (distance, steer), count in zip(phases, steps):
        if count:
            step = distance / count
            for _ in range(count):
                poses.append(advance_full_trailer(geometry, poses[-1], step, steer))
    return poses, (steps[0], steps[0] + steps[1])


@dataclass(frozen=True)
class FullTrailerSweep:
    poses: list[FullTrailerPose]
    turn_frames: tuple[int, int]
    required_angle_deg: float
    steering_ok: bool
    footprints: dict
    outside: dict
    frames: list
    interference_area: float
    sampling_margins: SweepMargins = SweepMargins()


def _component_envelope(poses):
    return unary_union(connect_sweep_poses(poses))


def full_trailer_sweep_footprints(frames, *, map_components=map):
    envelopes = map_components(_component_envelope, zip(*frames))
    return dict(zip(("towing", "drawbar", "deck", "cargo"), envelopes))


def full_trailer_playback_frames(geometry, poses, parts, curvatures, *, center=(0., 0.)):
    """Format the component footprints for the shared plan and wheel views."""
    parts = np.asarray(parts, dtype=object)
    envelopes = shapely.multipolygons(parts[:, [2, 0]])
    frames = []
    for pose, (_, bar, deck, load), envelope, curvature in zip(poses, parts, envelopes, curvatures, strict=True):
        joints = tuple((x + center[0], y + center[1]) for x, y in full_trailer_axle_points(geometry, pose))
        frames.append((
            pose.x + center[0], pose.y + center[1], envelope, deck, load,
            {"drawbar": bar, "full_trailer_joints": joints, "psi": pose.trailer_heading,
             "front_heading": pose.front_axle_heading, "towing_curvature": curvature,
             "steering_required_deg": abs(pose.front_steering_deg),
             "steering_limit_deg": geometry.front_steering_limit_deg}))
    return frames


def sweep_full_trailer_bend(geometry, dimensions, road, radius, turn_deg, *,
                           approach, departure, max_step=0.15, map_components=map):
    """Measure steering and component sweep beyond a road in the same coordinates."""
    if road.geom_type not in ("Polygon", "MultiPolygon") or road.is_empty or not road.is_valid:
        raise ValueError("全挂车扫掠需要有效的道路面。")
    poses, turn_frames = simulate_full_trailer_bend(
        geometry, radius, turn_deg, approach=approach, departure=departure, max_step=max_step)
    frames = full_trailer_footprint_frames(geometry, dimensions, poses)
    footprints = full_trailer_sweep_footprints(frames, map_components=map_components)
    outside = {name: shape.difference(road) for name, shape in footprints.items()}
    required = max(abs(pose.front_steering_deg) for pose in poses)
    # At each instant, test physical body projections. The drawbar intentionally
    # enters the front turntable and is excluded from this overlap check.
    trucks, _, decks, loads = np.asarray(frames, dtype=object).T
    interference = float(max(shapely.area(shapely.intersection(trucks, decks)).max(),
                             shapely.area(shapely.intersection(trucks, loads)).max()))
    margins = full_trailer_sweep_margins(geometry, dimensions, radius, max_step)
    return FullTrailerSweep(poses, turn_frames, required,
                            required <= geometry.front_steering_limit_deg + 1e-6,
                            footprints, outside, frames, interference, margins)
