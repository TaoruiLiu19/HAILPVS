"""Engineering figure and measurement data for a prescribed front-axle turn."""

import csv
import math
from dataclasses import dataclass
from types import SimpleNamespace

from shapely.geometry.base import BaseGeometry
from shapely.ops import unary_union

from .front_axle_bend import (
    FrontAxleBend, RadialOfftracking, measure_radial_gap, measure_radial_offtracking, simulate_front_axle_bend,
)
from .full_trailer import (
    full_trailer_configuration, full_trailer_footprints, full_trailer_playback_frames, full_trailer_sweep_footprints,
)
from .full_trailer_front_bend import simulate_full_trailer_front_bend
from .kinematics import TractorTrailerKinematics, build_trajectory_geoms
from .tractor_drawing import wheel_drawing_metrics
from .swept_path import vehicle_and_cargo_sweep


@dataclass(frozen=True)
class FrontAxleReview:
    title: str
    bend: FrontAxleBend
    measure: RadialOfftracking
    geometry: list
    swept: BaseGeometry
    wheel_metrics: dict
    steering_deg: list[float]
    max_steering_deg: float
    steering_limit_deg: float | None
    published_m: float | None
    reference_label: str = "牵引车前轴中心"
    turntable_deg: list[float] | None = None
    turntable_limit_deg: float | None = None
    turntable_peak_frame: int | None = None
    fixed_offsets_m: tuple[float, float] | None = None
    published_label: str = "AutoTURN 公布值"

    @property
    def measure_label(self):
        if self.fixed_offsets_m is not None:
            return "最大轴心内轮差" if self.fixed_offsets_m == (0., 0.) else "最大固定点间距"
        return "最大内轮差" if self.turntable_deg is None else "最大径向间距"

    @property
    def turntable_max_deg(self):
        return abs(self.turntable_deg[self.turntable_peak_frame])


def build_front_axle_review(title, geometry, radius, turn_deg, *, published_m=None):
    cargo, trailer, tractor = geometry
    if not all(math.isfinite(value) for value in (tractor.wheelbase, tractor.width, tractor.fifth_wheel_pos,
                                                  trailer.length, trailer.width, trailer.track_width,
                                                  cargo.length, cargo.width)):
        raise ValueError("车辆和货物的平面尺寸须为有限数值。")
    kin = TractorTrailerKinematics(SimpleNamespace(cargo=cargo, trailer=trailer, tractor=tractor))
    bend = simulate_front_axle_bend(kin, radius, turn_deg, max_step=.025)
    steering = [math.remainder(heading - frame[2], math.tau)
                for heading, frame in zip(bend.front_headings, bend.frames)]
    maximum = max(map(abs, steering))
    if maximum >= math.pi / 2:
        raise ValueError("该走线要求牵引车后轴倒行或原地转向，当前模型仅支持低速前进。")
    measurement = measure_radial_offtracking(kin, bend)
    curvatures = [math.tan(angle) / kin.wheelbase for angle in steering]
    poses = build_trajectory_geoms(kin, bend.frames, towing_curvatures=curvatures)
    vehicle_swept, load_swept = vehicle_and_cargo_sweep(poses)
    return FrontAxleReview(
        title=title, bend=bend, measure=measurement, geometry=poses,
        swept=vehicle_swept.union(load_swept), steering_deg=[math.degrees(angle) for angle in steering],
        max_steering_deg=math.degrees(maximum), steering_limit_deg=tractor.max_steering_angle_deg,
        published_m=published_m,
        wheel_metrics=wheel_drawing_metrics(tractor, trailer),
    )


def build_full_trailer_front_review(title, parameters, radius, turn_deg, *, outside=False,
                                    fixed_offsets_m=None, published_m=None):
    cargo, trailer, tractor, extra = parameters
    if outside and tractor.track_width is None:
        raise ValueError("外侧前轮走线须填写牵引车前轮轮距。")
    if not math.isfinite(trailer.track_width):
        raise ValueError("全挂轮距须为有限正数。")
    front_offset, rear_offset = (0., trailer.track_width / 2) if fixed_offsets_m is None else fixed_offsets_m
    if not math.isfinite(rear_offset) or rear_offset < 0:
        raise ValueError("后轴内侧参考点偏距须为有限非负数。")
    if outside and fixed_offsets_m is not None:
        raise ValueError("请在外侧前轮和轴线固定点中选择一种走线参考。")
    geometry, dimensions = full_trailer_configuration(cargo, trailer, tractor, extra)
    reference = simulate_full_trailer_front_bend(
        geometry, radius, turn_deg, outside_track=tractor.track_width if outside else None,
        outside_reference_m=front_offset, max_step=.025)
    bend, poses = reference.bend, reference.poses
    side = math.copysign(rear_offset, turn_deg)
    inside = [(frame[3] - side * math.sin(pose.trailer_heading),
               frame[4] + side * math.cos(pose.trailer_heading)) for frame, pose in zip(bend.frames, poses)]
    parts = [full_trailer_footprints(geometry, dimensions, pose) for pose in poses]
    steering = [math.degrees(math.atan(geometry.towing_wheelbase * k)) for k in reference.curvatures]
    turntable = [pose.front_steering_deg for pose in poses]
    return FrontAxleReview(
        title=title, bend=bend, measure=measure_radial_gap(bend, inside),
        geometry=full_trailer_playback_frames(geometry, poses, parts, reference.curvatures),
        swept=unary_union(list(full_trailer_sweep_footprints(parts).values())),
        wheel_metrics=wheel_drawing_metrics(tractor, trailer, full=True),
        steering_deg=steering, max_steering_deg=max(map(abs, steering)),
        steering_limit_deg=tractor.max_steering_angle_deg if published_m is None else None,
        published_m=published_m, published_label="FHWA 公布值", fixed_offsets_m=fixed_offsets_m,
        reference_label=("前轴外侧固定点" if front_offset else
                         "牵引车外侧前轮中心" if outside else "牵引车前轴中心"),
        turntable_deg=turntable,
        turntable_limit_deg=geometry.front_steering_limit_deg if published_m is None else None,
        turntable_peak_frame=max(range(len(turntable)), key=lambda i: abs(turntable[i])),
    )


def save_front_axle_csv(review, path):
    """Write drawing coordinates and mark the pose used by the radial measurement."""
    bend = review.bend
    with open(path, "w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        point = "inside_wheel" if review.fixed_offsets_m is None else "rear_reference"
        header = ("X", "Y", "front_station_m", "tractor_rear_x_m", "tractor_rear_y_m",
                  "trailer_axle_x_m", "trailer_axle_y_m", f"{point}_x_m", f"{point}_y_m",
                  "equivalent_steering_deg", "radial_peak")
        full = review.turntable_deg is not None
        if full:
            header += ("reference", "pintle_x_m", "pintle_y_m", "full_front_axle_x_m", "full_front_axle_y_m",
                       "turntable_deg")
        if review.fixed_offsets_m is not None:
            header += ("front_reference_outside_offset_m", "rear_reference_inside_offset_m")
        writer.writerow(header)
        for index, (front, station, frame, wheel, steer) in enumerate(zip(
                bend.front_path, bend.front_stations, bend.frames, review.measure.inside_path, review.steering_deg)):
            coordinates = (*front, station, *frame[:2], *frame[3:5], *wheel, steer)
            row = [*(f"{value:.6f}" for value in coordinates), int(index == review.measure.frame)]
            if full:
                hitch, group, _ = review.geometry[index][5]["full_trailer_joints"]
                row.extend((review.reference_label, *(f"{value:.6f}" for value in (*hitch, *group,
                                                                                  review.turntable_deg[index]))))
            if review.fixed_offsets_m is not None:
                row.extend(f"{offset:.6f}" for offset in review.fixed_offsets_m)
            writer.writerow(row)
