"""Export the bend result as editable metre-scale plan geometry."""

import os
from pathlib import Path
from tempfile import NamedTemporaryFile

import ezdxf
from ezdxf import const, units
from shapely.geometry.polygon import orient

from app.core.mechanical_wheels import mechanical_axles
from app.core.road_obstacles import displayed_x, to_simulation_geometry
from .plot_geometry import (
    MECHANICAL_TIRE_RADIUS, display_tractor, hydraulic_axle_plan_geometry, hydraulic_tire_radius,
    hydraulic_wheel_banks, mechanical_axle_plan_geometry, mechanical_trailer_plan_geometry, reference_axle_labels,
    semitrailer_kingpin, spaced_vehicle_frames, trajectory_label, wheel_center_tracks, wheel_direction_segment,
)
from .summary import HYDRAULIC_SCOPE, arc_sweep_warning, cad_summary, clearance_color, clearance_summary, depth_with_bound
from .verdict_style import COLOR_GREEN, COLOR_RED, COLOR_WARNING, verdict_color


_LAYERS = {
    "ROAD_MODEL": (9, "Continuous"), "ROAD_DXF": (4, "DASHED"),
    "ROAD_DXF_USABLE": (4, "DOTTED"), "SWEEP": (151, "Continuous"),
    "SWEEP_AREA": (153, "Continuous"), "CARGO_SWEEP": (3, "DASHED"),
    "TRAVEL_PATH": (151, "CENTER"), "DECK_PATH": (3, "CENTER"),
    "DECK": (7, "Continuous"), "CARGO": (3, "Continuous"),
    "TRACTOR": (7, "Continuous"), "TRACTOR_DISPLAY": (8, "DASHED"),
    "TRACTOR_AXLES": (6, "Continuous"), "TRACTOR_TIRES": (8, "Continuous"),
    "TRAILER_AXLES": (6, "Continuous"), "TRAILER_TIRES": (8, "Continuous"),
    "TOWING_LINK": (30, "Continuous"), "TOWING_DISPLAY": (30, "DASHED"),
    "AXLES": (6, "Continuous"), "TIRES": (8, "Continuous"),
    "WHEEL_DIRECTIONS": (141, "CENTER"), "LOCKED_AXLES": (30, "Continuous"),
    "OBSTACLES": (30, "Continuous"), "OBSTACLE_CLEARANCE": (30, "DASHED"),
    "ROAD_VEHICLE_OVERRUN": (1, "Continuous"), "ROAD_CARGO_OVERRUN": (1, "Continuous"),
    "CAD_VEHICLE_OVERRUN": (1, "DASHED"), "CAD_CARGO_OVERRUN": (1, "DASHED"),
    "OVERRUN_HATCH": (1, "Continuous"), "CONTACT_POINTS": (1, "Continuous"),
    "ARTICULATION": (30, "Continuous"),
    "FIELD_REFERENCE": (5, "DASHED"), "FIELD_TRACE": (3, "Continuous"),
    "FIELD_DEVIATION": (1, "Continuous"), "CONSTRUCTION": (8, "CENTER"),
    "NOTES": (7, "Continuous"),
}


def _polygons(geometry):
    if geometry is None or geometry.is_empty:
        return
    if geometry.geom_type == "Polygon":
        yield orient(geometry)
    else:
        for part in getattr(geometry, "geoms", ()):
            yield from _polygons(part)


def build_sweep_dxf(result):
    """Build a DXF in the same displayed coordinates as the engineering drawing."""
    if result.road is None or result.road.is_empty or not result.travel_path:
        raise ValueError("当前检验结果没有可导出的道路和走线。")

    document = ezdxf.new("R2010", setup=True, units=units.M)
    document.styles.new("HAIL_TEXT", dxfattribs={"font": "msyh.ttc"})
    document.header["$PDMODE"] = 35
    document.header["$PDSIZE"] = -1
    layout = document.modelspace()
    metrics = result.metrics

    def layer_attrs(name):
        if name not in document.layers:
            color, line_type = _LAYERS[name]
            document.layers.add(name, color=color, linetype=line_type)
        return {"layer": name}

    def shown(point):
        return displayed_x(point[0], metrics), point[1]

    def line(points, layer, *, close=False, already_displayed=False, style=None):
        coords = [(x, y) for x, y in points]
        if not already_displayed:
            coords = [shown(point) for point in coords]
        if len(coords) >= (3 if close else 2):
            layout.add_lwpolyline(coords, close=close, dxfattribs={**layer_attrs(layer), **(style or {})})

    def polygon_set(shape, layer, hatch_layer=None):
        if shape is None:
            return
        # The same reflection converts solver geometry back to drawing coordinates.
        for polygon in _polygons(to_simulation_geometry(shape, metrics)):
            rings = [polygon.exterior, *polygon.interiors]
            for ring in rings:
                line(list(ring.coords)[:-1], layer, close=True, already_displayed=True)
            if hatch_layer:
                hatch = layout.add_hatch(dxfattribs=layer_attrs(hatch_layer))
                hatch.set_pattern_fill("ANSI31", scale=.18, color=256, style=0)
                for index, ring in enumerate(rings):
                    flag = const.BOUNDARY_PATH_EXTERNAL if index == 0 else const.BOUNDARY_PATH_DEFAULT
                    hatch.paths.add_polyline_path(list(ring.coords)[:-1], is_closed=True, flags=flag)

    def point_at(point, layer="CONTACT_POINTS"):
        if point is not None:
            layout.add_point(shown(point), dxfattribs=layer_attrs(layer))

    def axle_at(geometry, layer="AXLES", tire_layer="TIRES"):
        axis, tires = geometry
        line(axis, layer)
        for tire in tires:
            line(tire, tire_layer, close=True)

    polygon_set(result.road, "ROAD_MODEL")
    polygon_set(result.swept, "SWEEP", "SWEEP_AREA")
    polygon_set(result.cargo_sweep, "CARGO_SWEEP")
    polygon_set(result.vehicle_overrun, "ROAD_VEHICLE_OVERRUN", "OVERRUN_HATCH")
    polygon_set(result.cargo_overrun, "ROAD_CARGO_OVERRUN", "OVERRUN_HATCH")
    for key in ("vehicle_depth_point", "cargo_depth_point"):
        point_at(metrics.get(key))
    if result.cad_road is not None:
        cad = result.cad_road
        polygon_set(cad.boundary, "ROAD_DXF")
        if cad.usable is not cad.boundary:
            polygon_set(cad.usable, "ROAD_DXF_USABLE")
        polygon_set(cad.vehicle_outside, "CAD_VEHICLE_OVERRUN", "OVERRUN_HATCH")
        polygon_set(cad.cargo_outside, "CAD_CARGO_OVERRUN", "OVERRUN_HATCH")
        point_at(cad.vehicle_point)
        point_at(cad.cargo_point)
    for check in result.obstacle_checks:
        polygon_set(check.footprint, "OBSTACLES")
        if check.padding:
            polygon_set(check.exclusion, "OBSTACLE_CLEARANCE")
        if check.contact:
            point_at(check.contact.point)

    line(result.travel_path, "TRAVEL_PATH")
    if not result.hydraulic:
        line([frame[3].centroid.coords[0] for frame in result.playback_frames], "DECK_PATH")
    track_layers = ()
    axle_count = len(reference_axle_labels(result))
    if axle_count and len(result.playback_frames) > 1:
        if result.hydraulic:
            suffixes = tuple(f"HYD_{i + 1:02d}" for i in range(axle_count))
        elif result.full_trailer:
            suffixes = ("TRACTOR_FRONT", "FULL_FRONT", "FULL_REAR")
        else:
            suffixes = ("TRACTOR_FRONT", "SEMI_REAR")
        track_layers = tuple(f"WHEEL_TRACK_{suffix}" for suffix in suffixes)
        tracks = wheel_center_tracks(result, range(axle_count))
        for layer, (left, right) in zip(track_layers, tracks):
            document.layers.add(layer).off()
            line(left, layer, style={"color": 6})
            line(right, layer, style={"color": 30, "linetype": "DASHED", "ltscale": .25})
    for frame in spaced_vehicle_frames(result):
        _, _, body, deck, cargo = frame[:5]
        polygon_set(deck, "DECK")
        polygon_set(cargo, "CARGO")
        if not result.hydraulic and body.geom_type == "MultiPolygon":
            polygon_set(body.geoms[-1], "TRACTOR")
            if not result.full_trailer:
                point_at(semitrailer_kingpin(frame), "ARTICULATION")
        if result.full_trailer:
            info = frame[5]
            polygon_set(info["drawbar"], "TOWING_LINK")
            hitch, front, _ = info["full_trailer_joints"]
            line((hitch, front), "TOWING_LINK")
            point_at(hitch, "ARTICULATION")
            point_at(front, "ARTICULATION")
        reference_axles = mechanical_axles(frame, metrics)
        if not result.hydraulic:
            for wheels in reference_axles:
                axle_at(mechanical_axle_plan_geometry(wheels))
                for wheel in wheels:
                    line(wheel_direction_segment(*wheel.center, wheel.heading, MECHANICAL_TIRE_RADIUS),
                         "WHEEL_DIRECTIONS")
            for geometry in mechanical_trailer_plan_geometry(frame, metrics, reference_axles):
                axle_at(geometry, "TRAILER_AXLES", "TRAILER_TIRES")
        towing = display_tractor(frame, metrics, reference_axles)
        if towing:
            for name in ("cab", "windshield", "rear_crossmember", "ballast", "bumper", "roof"):
                polygon_set(towing[name], "TRACTOR_DISPLAY")
            for rail in towing["rails"]:
                polygon_set(rail, "TRACTOR_DISPLAY")
            for axle in towing["axles"]:
                line(tuple(wheel.center for wheel in axle), "TRACTOR_AXLES")
            for tire in towing["wheels"]:
                polygon_set(tire, "TRACTOR_TIRES")
        if result.hydraulic and len(frame) > 5 and frame[5]:
            info = frame[5]
            for axle in info["axles"]:
                axle_at(hydraulic_axle_plan_geometry(axle, info["psi"], info["n_tires"], info["tire_columns"]),
                        "LOCKED_AXLES" if axle.locked else "AXLES")
                for x, y, heading in hydraulic_wheel_banks(axle, info["psi"]):
                    line(wheel_direction_segment(x, y, heading, hydraulic_tire_radius(axle)), "WHEEL_DIRECTIONS")
            if towing and "gooseneck" in towing:
                polygon_set(towing["gooseneck"], "TOWING_DISPLAY")
                point_at(towing["kingpin"], "TOWING_DISPLAY")
            elif towing:
                line(towing["drawbar"], "TOWING_DISPLAY")
                if "fork" in towing:
                    first, second, tip = towing["fork"]
                    line((first, tip, second), "TOWING_DISPLAY")

    if not result.hydraulic:
        for layer in ("AXLES", "TIRES"):
            layer_attrs(layer)
            document.layers.get(layer).off()

    center, turn = metrics.get("turn_center"), metrics.get("turn_deg")
    if center is not None and turn is not None:
        right = metrics.get("turn_direction") == "右转"
        start, end = (180 - turn, 180) if right else (0, turn)
        for name in ("R_i", "R_o"):
            radius = metrics.get(name, 0)
            if radius > 0:
                layout.add_arc(shown(center), radius, start, end, dxfattribs=layer_attrs("CONSTRUCTION"))

    review = result.trajectory_comparison
    if review is not None:
        line(review.reference, "FIELD_REFERENCE", already_displayed=True)
        line(review.measured, "FIELD_TRACE", already_displayed=True)
        i = review.worst
        line((review.measured[i], review.projected[i]), "FIELD_DEVIATION", already_displayed=True)

    outline = to_simulation_geometry(result.road, metrics)
    x0, y0, x1, y1 = outline.bounds
    extent = max(x1 - x0, y1 - y0)
    height = min(1., max(.24, extent * .012))
    path_radius = metrics.get("R_path", metrics.get("r_path"))
    notes = [f"HAILPVS 弯道扫掠 · {result.verdict} · 单位 m"]
    # ACI 30 为橙色。在深色和浅色 CAD 背景上均能与通过、失败区分。
    aci = {COLOR_RED: 1, COLOR_WARNING: 30, COLOR_GREEN: 3}
    note_colors = {0: aci[verdict_color(result.verdict)]}
    clearance = clearance_summary(result)
    if clearance:
        note_colors[len(notes)] = aci.get(clearance_color(result), 256)
        notes.append(clearance)
    if path_radius is not None:
        notes.append(f"所选走行半径 {path_radius:.3f} m")
    if selection := trajectory_label(metrics, result.scene):
        notes.append(selection)
    if metrics.get("steady_radius_band") is not None:
        lower, upper = metrics["steady_radius_band"]
        notes.append(f"稳态净空半径区间 {lower:.3f}–{upper:.3f} m")
    if metrics.get("radius_refinement_selected"):
        notes.append(f"所选走线来自候选间隙补点（追加试算 {metrics['radius_refinement_tested']} 条）")
    if warning := arc_sweep_warning(result):
        note_colors[len(notes)] = 1
        notes.append(warning)
    elif any(bound is not None and not bound.ok for bound in metrics.get("sweep_sampling", ())):
        notes.append("参数路面复核：帧间越界上界超出容差")
    if result.cad_road is not None:
        cad = result.cad_road
        note_colors[len(notes)] = 256 if cad.ok else 1
        notes.append(cad_summary(result))
        if cad.cargo_outside is not None:
            for body, area, depth, upper in (
                    ("车辆", cad.vehicle_outside.area, cad.vehicle_depth, cad.vehicle_depth_upper),
                    ("货物", cad.cargo_outside.area, cad.cargo_depth, cad.cargo_depth_upper)):
                notes.append(f"DXF 越界：{body} {area:.3f} m² / {depth_with_bound(depth, upper)}")
        if any(bound is not None and not bound.ok for bound in cad.sampling):
            notes.append("DXF 路面复核：帧间越界上界超出容差")
    if any(check.contact is not None and check.contact.sampling_uncertain for check in result.obstacle_checks):
        notes.append("障碍复核：帧间包络可能接触障碍或侵入预留范围")
    if result.hydraulic:
        mode = metrics.get("coupling_mode", "")
        link = "鹅颈" if mode == "半挂" else "牵引杆"
        notes.append(f"液压{mode} · {HYDRAULIC_SCOPE}，牵引车及{link}为示意图层")
    elif metrics.get("tractor_front_track") is None:
        notes.append("牵引车前轮轮距以车宽示意")
    if track_layers:
        notes.append("打开 WHEEL_TRACK_* 查看参考轮心轨迹（左轮实线，右轮虚线）")
    if metrics.get("kingpin_setback"):
        notes.append(f"半挂牵引销退距 {metrics['kingpin_setback']:+.3f} m（车板前缘向后为正）")
    for row, message in enumerate(notes):
        layout.add_text(message, dxfattribs={
            **layer_attrs("NOTES"), "style": "HAIL_TEXT", "height": height,
            "color": note_colors.get(row, 256),
            "insert": (x0, y1 + height * (1.3 + 1.35 * (len(notes) - row - 1))),
        })
    notes_height = height * (1.35 * len(notes) + 1)
    document.set_modelspace_vport(height=max((extent + notes_height) * 1.1, 2.),
                                  center=((x0 + x1) / 2, (y0 + y1 + notes_height) / 2))
    return document


def save_sweep_dxf(result, path):
    """Write atomically so a failed export preserves an existing drawing."""
    target = Path(path)
    document = build_sweep_dxf(result)
    with NamedTemporaryFile(suffix=".dxf", dir=target.parent, delete=False) as stream:
        temporary = Path(stream.name)
    try:
        document.saveas(temporary)
        os.replace(temporary, target)
    finally:
        temporary.unlink(missing_ok=True)
