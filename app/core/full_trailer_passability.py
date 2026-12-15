"""Bend inspection for the turntable full trailer, using the common road geometry."""

import math
import os
from concurrent.futures import ThreadPoolExecutor

import numpy as np
import shapely
from shapely.affinity import translate
from shapely.geometry import Point
from shapely.ops import unary_union

from config import INTERSECTION_RESERVE, TURN_SAFE_CLEARANCE
from . import passability as shared
from .road_obstacles import measure_obstacles
from .radius_search import radius_gap_probes
from .intrusion import RoadIntrusion
from .full_trailer import (
    full_trailer_axle_points, full_trailer_configuration, full_trailer_playback_frames,
    full_trailer_footprints, full_trailer_min_radius, full_trailer_steady_pose,
    sweep_full_trailer_bend,
)


def _steady_extents(bundle, geometry, dimensions, radius):
    pose = full_trailer_steady_pose(geometry, radius)
    bodies = full_trailer_footprints(geometry, dimensions, pose)
    outer = max(math.hypot(x, y) for body in bodies for x, y in body.exterior.coords)
    inner = min(Point(0, 0).distance(body) for body in bodies)
    _, front, rear = full_trailer_axle_points(geometry, pose)
    track = bundle.tractor.track_width or bundle.tractor.width
    front_radius = math.hypot(*front)
    rear_radius = math.hypot(*rear)
    half_track = bundle.trailer.track_width / 2
    wheel_outer = max(math.hypot(radius + track / 2, geometry.towing_wheelbase),
                      front_radius + half_track)
    wheel_inner = min(max(0.0, radius - track / 2), max(0.0, rear_radius - half_track))
    return outer, inner, wheel_outer - wheel_inner + TURN_SAFE_CLEARANCE


def _turn_candidates(bundle, geometry, is_arc, sigma):
    tr = bundle.tractor
    lower = max(full_trailer_min_radius(geometry),
                tr.wheelbase / math.tan(math.radians(tr.max_steering_angle_deg)))
    if is_arc:
        arc = bundle.road.arc
        centerline = arc.outer_radius - arc.lane_width / 2
        if arc.trajectory_mode == "center":
            return [centerline]
        half_body = max(bundle.tractor.width, bundle.trailer.width) / 2
        upper = arc.outer_radius - half_body - sigma
        if upper <= 0:
            return [centerline]
        lower = max(lower, arc.outer_radius - arc.lane_width + half_body + sigma)
        if lower > upper:
            return [centerline]
    else:
        ra = bundle.road.right_angle
        road_width = max(ra.entry_width, ra.exit_width)
        lower = max(lower, 0.30 * road_width, 2.0)
        upper = max(lower, road_width + 4)
    if upper == lower:
        return [lower]
    return [upper - (upper - lower) * i / 8 for i in range(9)]


def _evaluate(bundle, geometry, dimensions, road, center, radius, turn_deg, departure, extension=0.0,
              cad_geometry=None, *, line, map_components=map):
    local_road = translate(road, -center[0], -center[1])
    step = shared._SWEEP_STEP
    measure = RoadIntrusion(local_road)
    for attempt in range(3):
        sweep = sweep_full_trailer_bend(geometry, dimensions, local_road, radius, turn_deg,
                                       approach=shared._STRAIGHT + extension + line.approach,
                                       departure=departure + extension + line.departure, max_step=step,
                                       map_components=map_components)
        parts = ("towing", "drawbar", "deck")
        vehicle = unary_union([sweep.outside[name] for name in parts])
        cargo = sweep.outside["cargo"]
        depths = [measure.measure(shape, limit=shared._SWEPT_DEPTH_TOL) for shape in (vehicle, cargo)]
        vehicle_sweep = unary_union([sweep.footprints[name] for name in parts])
        sampling = shared._sampling_checks((vehicle_sweep, sweep.footprints["cargo"]),
                                           (vehicle, cargo), depths, measure, sweep.sampling_margins)
        ok = [shape.area <= shared._SWEPT_OVERRUN_TOL and depth.within(shared._SWEPT_DEPTH_TOL)
              and (bound is None or bound.ok) for shape, depth, bound in zip((vehicle, cargo), depths, sampling)]
        cad_check = (_check_cad_sweep(cad_geometry, sweep, center, vehicle=vehicle_sweep)
                     if cad_geometry is not None and all(ok) else None)
        outside_area = max(shape.area for shape in sweep.outside.values())
        refine = (attempt == 0 and 0 < outside_area <= 2 * shared._SWEPT_OVERRUN_TOL
                  or shared._sampling_limited(sampling)
                  or (cad_check is not None and shared._sampling_limited(cad_check.sampling)))
        if not refine or attempt == 2:
            break
        step /= 2
    try:
        outer, inner, channel = _steady_extents(bundle, geometry, dimensions, radius)
        valid = True
    except ValueError:
        # The transient frames remain useful for diagnosing why this circle is infeasible.
        outer, inner, channel, valid = 0.0, 0.0, 0.0, False
    return sweep, vehicle, cargo, depths, ok, outer, inner, channel, valid, step, sampling, cad_check


def _playback_frames(geometry, sweep, center, radius):
    parts = shapely.transform(np.asarray(sweep.frames, dtype=object), lambda xy: xy + center)
    entry, leave = sweep.turn_frames
    curvatures = (1 / radius if entry <= i < leave else 0. for i in range(len(sweep.poses)))
    return full_trailer_playback_frames(geometry, sweep.poses, parts, curvatures, center=center)


def _check_cad_sweep(cad_geometry, sweep, center, *, vehicle=None):
    if vehicle is None:
        vehicle = unary_union([sweep.footprints[name] for name in ("towing", "drawbar", "deck")])
    return shared._check_cad_road(cad_geometry, translate(vehicle, *center),
                                  translate(sweep.footprints["cargo"], *center), margins=sweep.sampling_margins)


def run_full_trailer_scene(bundle, *, with_playback_clearance=True):
    """Select a feasible forward line, evaluate the four component envelopes and build a result."""
    workers = min(4, os.cpu_count() or 1)
    if workers == 1:
        return _run_full_trailer_scene(bundle, with_playback_clearance)
    # GEOS releases the GIL during these independent hull and union operations.
    # Reuse the workers for all radius trials and refinements in this inspection.
    with ThreadPoolExecutor(max_workers=workers) as pool:
        return _run_full_trailer_scene(bundle, with_playback_clearance, map_components=pool.map)


def _run_full_trailer_scene(bundle, with_playback_clearance, *, map_components=map):
    geometry, dimensions = full_trailer_configuration(bundle.cargo, bundle.trailer, bundle.tractor, bundle.full_trailer)
    road_input = bundle.road
    is_arc = road_input.road_type == "圆弧弯道"
    ra = road_input.right_angle
    arc = road_input.arc
    sigma = shared._effective_sigma(bundle) if is_arc else (
        INTERSECTION_RESERVE if road_input.lateral_clearance is None else road_input.lateral_clearance)
    candidates = _turn_candidates(bundle, geometry, is_arc, sigma)
    rear_reach = geometry.hitch_setback + geometry.drawbar_length + dimensions.trailer_length
    rear_reach += max(0.0, (dimensions.cargo_length - dimensions.trailer_length) / 2
                      - dimensions.cargo_offset)
    departure = rear_reach + 3
    tail = shared._STRAIGHT + departure + dimensions.towing_length
    metrics = {}
    if is_arc:
        turn_deg = shared._TURN_DEG
        centerline = arc.outer_radius - arc.lane_width / 2
        tail += max(abs(radius - centerline) for radius in candidates)
        road = shared._road_from_centerline(centerline, (arc.lane_width / 2,) * 3, turn_deg, straight=tail)
        metrics.update(road_outer=arc.outer_radius, road_lane=arc.lane_width,
                       r_centerline=centerline, lookup="fallback", method="全挂车分部件扫掠",
                       road_width=shared._transverse.road_width(road_input, arc.lane_width),
                       transverse_space_w=shared._transverse.transverse_space_width(road_input, arc.lane_width))
        corner = (0.0, 0.0)
    else:
        turn_deg = min(ra.intersection_angle_deg, 179.9)
        width = max(ra.entry_width, ra.exit_width)
        corner = (width + 4, width + 4)
        tail += max(candidates) * math.tan(math.radians(turn_deg) / 2)
        road = shared._road_right_angle(corner, ra.entry_width, ra.exit_width, turn_deg,
                                       straight=tail, corner_radius=ra.corner_radius)
        metrics.update(
            corner_point=corner, corner_radius=ra.corner_radius, turn_direction=ra.turn_direction,
            entry_width=ra.entry_width, exit_width=ra.exit_width,
            entry_net_w=ra.entry_width - 2 * sigma, exit_net_w=ra.exit_width - 2 * sigma,
            section_net_w=(ra.entry_width if ra.W_section is None else ra.W_section) - sigma,
            lturn_net_w=(ra.exit_width if ra.W_lturn is None else ra.W_lturn) - sigma)
    best = None
    obstacles = road_input.obstacles
    search = bool(obstacles) and (not is_arc or arc.trajectory_mode == "auto")
    cad_geometry = (shared._cad_road_geometry(road_input.cad_boundary, metrics)
                    if road_input.cad_boundary is not None else None)
    tested = blocked = 0
    coarse = set(candidates)
    refined = 0
    found = False
    probes = radius_gap_probes(candidates) if search or cad_geometry is not None else ()
    lines = ([shared._IntersectionLine(corner)] if is_arc else
             shared._intersection_lines(bundle, corner, turn_deg, sigma))
    for radius, line in shared._line_trials(lines, candidates, probes):
        center = corner if is_arc else shared._ra_turn_center(line.corner, radius, turn_deg)
        extension = ((candidates[0] - radius) * math.tan(math.radians(turn_deg) / 2)
                     if not is_arc and (search or cad_geometry is not None) else 0.0)
        trial = _evaluate(bundle, geometry, dimensions, road, center, radius, turn_deg, departure, extension,
                          cad_geometry=cad_geometry, line=line, map_components=map_components)
        refined += int(radius not in coarse)
        sweep, vehicle, cargo, _, split_ok, outer, inner, channel, valid, _, _, cad_check = trial
        swept_width = outer - inner
        if is_arc:
            inner_gap = inner - (arc.outer_radius - arc.lane_width)
            outer_gap = arc.outer_radius - outer
            width_checks = (channel <= metrics["road_width"] + shared._TOL,
                            swept_width + sigma <= metrics["transverse_space_w"] + shared._TOL,
                            inner_gap >= sigma - shared._TOL, outer_gap >= sigma - shared._TOL)
        else:
            keys = ("section_net_w", "lturn_net_w") if ra.turn_direction == "左转" else (
                "entry_net_w", "exit_net_w")
            required_width = max(swept_width, dimensions.trailer_width, dimensions.cargo_width)
            width_checks = (required_width <= min(metrics[key] for key in keys) + shared._TOL,)
        towing_ok = math.degrees(math.atan(geometry.towing_wheelbase / radius)) <= (
            bundle.tractor.max_steering_angle_deg + shared._TOL)
        steering_ok = towing_ok and sweep.steering_ok
        articulation_ok = steering_ok and sweep.interference_area <= shared._TOL
        road_ok = valid and articulation_ok and all(split_ok) and all(width_checks)
        frames, checks = None, []
        passes = road_ok and (cad_check is None or cad_check.ok)
        if (search or cad_geometry) and passes:
            passes = shared._lateral_check(bundle, inner)["ok"]
            if passes and search:
                tested += 1
                frames = _playback_frames(geometry, sweep, center, radius)
                checks = measure_obstacles(obstacles, frames, metrics, margins=sweep.sampling_margins,
                                           turn_frames=sweep.turn_frames)
                passes = not any(check.contact for check in checks)
                blocked += int(not passes)
        score = (not passes, (search or cad_geometry is not None) and not road_ok,
                 cad_check is not None and not cad_check.ok, not valid or not articulation_ok,
                 vehicle.area + cargo.area)
        if best is None or score < best[0]:
            best = (score, radius, center, trial, width_checks, towing_ok, frames, checks, cad_check, line)
        if passes:
            found = True
            break

    _, radius, center, trial, width_checks, towing_ok, frames, checks, cad_check, line = best
    sweep, vehicle, cargo, depths, split_ok, outer, inner, channel, valid, step, sampling, _ = trial
    result = shared.SweepScenarioResult()
    result.full_trailer = True
    result.sweep_margins = sweep.sampling_margins
    result.scene = "arc" if is_arc else "right_angle"
    result.road = road
    result.swept = translate(unary_union(list(sweep.footprints.values())), *center)
    result.vehicle_overrun = translate(vehicle, *center)
    result.cargo_overrun = translate(cargo, *center)
    if dimensions.cargo_width > dimensions.trailer_width or dimensions.cargo_length > dimensions.trailer_length:
        result.cargo_sweep = translate(sweep.footprints["cargo"], *center)
    result.playback_turn_frames = sweep.turn_frames
    result.playback_frames = frames if frames is not None else _playback_frames(geometry, sweep, center, radius)
    result.obstacle_checks = checks
    result.cad_road = (cad_check if cad_check is not None else
                       _check_cad_sweep(cad_geometry, sweep, center) if cad_geometry is not None else None)
    result.travel_path = [frame[:2] for frame in result.playback_frames]
    entry, leaving = sweep.turn_frames
    result.vehicle_frames = [result.playback_frames[i] for i in (0, (entry + leaving) // 2, -1)]
    if with_playback_clearance:
        result.playback_clearance, result.playback_frame_clearances = shared._measure_playback_clearance(
            result.playback_frames, result.cad_road.usable if result.cad_road is not None else road)

    def road_point(index):
        point = depths[index].point
        return (point[0] + center[0], point[1] + center[1]) if point is not None else None

    metrics.update(
        R_o=outer, R_i=inner, R_m=inner, W_needed=outer-inner,
        required_w=max(outer-inner, dimensions.trailer_width, dimensions.cargo_width),
        turn_deg=turn_deg, turn_center=center, r_path=radius, R_path=radius,
        steering_ok=towing_ok and sweep.steering_ok, full_steering_required=sweep.required_angle_deg,
        full_steering_limit=geometry.front_steering_limit_deg, sim_unstable=not valid,
        interference_area=sweep.interference_area,
        tractor_length=dimensions.towing_length, drawbar_length=geometry.drawbar_length,
        vehicle_outside=vehicle.area, cargo_outside=cargo.area,
        vehicle_depth=depths[0].depth, cargo_depth=depths[1].depth,
        vehicle_depth_upper=depths[0].upper, cargo_depth_upper=depths[1].upper,
        vehicle_depth_point=road_point(0), cargo_depth_point=road_point(1),
        split_vehicle_ok=split_ok[0], split_cargo_ok=split_ok[1], split_error="", sigma=sigma,
        sweep_sampling=sampling, sweep_step=step,
        full_outside={name: shape.area for name, shape in sweep.outside.items()})
    measure = RoadIntrusion(translate(road, -center[0], -center[1]))
    metrics["full_depths"] = {
        name: measure.measure(shape).depth for name, shape in sweep.outside.items()
    }
    if is_arc:
        metrics.update(
            trajectory_mode=arc.trajectory_mode,
            trajectory_note=("居中行驶，沿道路中心线。" if arc.trajectory_mode == "center" else
                             f"靠外侧行驶优先，相对中心线偏移 {radius-centerline:+.3f} m。"),
            geometry_swept_w=outer-inner, W_needed=outer-inner+sigma,
            W_swept=outer-inner+sigma, W=channel, turn_channel_w=channel,
            trajectory_offset=radius-centerline, clearance_inner=inner-(arc.outer_radius-arc.lane_width),
            clearance_outer=arc.outer_radius-outer, turn_channel_ok=width_checks[0],
            swept_width_ok=width_checks[1], inner_clearance_ok=width_checks[2],
            outer_clearance_ok=width_checks[3])
    else:
        shared._record_intersection_line(metrics, ra, line)
        metrics["direction_width_ok"] = width_checks[0]
    result.metrics = metrics
    result.pass_ok = (valid and metrics["steering_ok"] and sweep.interference_area <= shared._TOL
                      and all(split_ok) and all(width_checks))
    result.verdict_lines = shared._vehicle_cargo_lines(bundle) + [
        "【轨迹与扫掠量测】",
        metrics["trajectory_note"],
        f"牵引杆长 {geometry.drawbar_length:.3f} m，尾钩后置 {geometry.hitch_setback:.3f} m，"
        f"前后轴组距 {geometry.trailer_wheelbase:.3f} m。",
        f"牵引车后轴走行半径 {radius:.3f} m，前转盘限位对应的稳态最小半径 "
        f"{full_trailer_min_radius(geometry):.3f} m（初选半径 {len(candidates)} 个）。",
        f"全程前转盘峰值所需 {sweep.required_angle_deg:.3f}°，允许 "
        f"{geometry.front_steering_limit_deg:g}° → {'满足' if sweep.steering_ok else '不满足'}",
        f"牵引车前轴所需等效转角 {math.degrees(math.atan(geometry.towing_wheelbase / radius)):.3f}°，"
        f"允许 {bundle.tractor.max_steering_angle_deg:g}° → {'满足' if towing_ok else '不满足'}",
        f"牵引车与车板或货物的平面投影最大重叠 {sweep.interference_area:.3f} m² "
        f"→ {'不满足' if sweep.interference_area > shared._TOL else '满足'}",
    ]
    if not valid:
        result.verdict_lines.append("该半径不存在正向稳态走行解 → 不通过")
    if is_arc:
        width_lines = [
            f"轮迹通道宽度 {channel:.3f} m，路面宽度 {metrics['road_width']:.3f} m。",
            f"内缘 / 外缘净空 {metrics['clearance_inner']:.3f} / {metrics['clearance_outer']:.3f} m，"
            f"各需预留至少 {sigma:.3f} m。",
        ]
    else:
        left = ra.turn_direction == "左转"
        first, second = ("section_net_w", "lturn_net_w") if left else ("entry_net_w", "exit_net_w")
        width_lines = [
            f"{'物理区 / 左转处' if left else '入口 / 出口'}净宽 "
            f"{metrics[first]:.3f} / {metrics[second]:.3f} m，"
            f"各需至少 {metrics['required_w']:.3f} m。",
        ]
    result.verdict_lines += [
        "【宽度与横向净空】" if is_arc else "【转向宽度校核】",
        f"稳态扫掠内径 {inner:.3f} m，外径 {outer:.3f} m，"
        f"扫掠宽度 {outer-inner:.3f} m → {'满足' if all(width_checks) else '不满足'}",
        *width_lines,
        "【全程扫掠越界】" if is_arc else "【路口扫掠越界】",
        f"实际过渡段及弧段按不大于 {step:.3f} m 的采样间距扫掠。",
        *(f"{name}越界面积 {metrics['full_outside'][key]:.3f} m²，"
          f"最大侵入 {metrics['full_depths'][key]:.3f} m"
          for key, name in (("towing", "牵引车"), ("drawbar", "牵引杆"),
                            ("deck", "车板"), ("cargo", "货物"))),
        f"车辆最大已定位侵入 {shared._intrusion_text(depths[0].depth, depths[0].upper)}，"
        f"货物最大已定位侵入 {shared._intrusion_text(depths[1].depth, depths[1].upper)} "
        f"→ {'满足' if all(split_ok) else '不满足'}",
        *shared._sampling_lines(sampling),
    ]
    result.verdict_lines += shared._attach_common_checks(result, bundle, r_inner_min=inner, sigma_override=sigma)
    if search:
        shared._record_obstacle_search(result, tested, blocked, found)
    shared._record_radius_refinement(result, refined, found and radius not in coarse)
    return result
