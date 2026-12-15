"""将道路和扫掠多边形转为保留内环的 Matplotlib 路径。"""

import math

from matplotlib.lines import Line2D
from matplotlib.patches import PathPatch
from matplotlib.path import Path
from shapely.geometry import LineString, Polygon
from shapely.geometry.polygon import orient
from shapely.ops import unary_union

from app.core.kinematics import _rect_into
from app.core.mechanical_wheels import _wheel_pair, mechanical_axles, tractor_forward
from app.core.tractor_drawing import paired_tire_rows, tractor_drawing


TRAVEL_PATH_COLOR = "#d55a08"


def travel_path_legend(res):
    reference = "车板中心" if res.hydraulic else "牵引车后轴"
    return Line2D([], [], color=TRAVEL_PATH_COLOR, lw=1.8, marker=">", markevery=[1],
                  label=f"行驶线（{reference}）")


def semitrailer_kingpin(frame):
    """Read the articulation point, with a front-edge fallback for old frames."""
    if len(frame) > 5 and frame[5] and "kingpin" in frame[5]:
        return frame[5]["kingpin"]
    left, right = frame[3].exterior.coords[1:3]
    return tuple((a + b) / 2 for a, b in zip(left, right))


def vehicle_footprint(frame, metrics=None):
    """Plan footprint including the displayed tractor and towing hardware."""
    _, _, body, deck, cargo = frame[:5]
    parts = [deck, cargo]
    if body.geom_type == "MultiPolygon":
        if metrics and metrics.get("tractor_display_length") is not None:
            rear, heading, length, width = _mechanical_tractor_dimensions(frame, metrics)
            parts.append(Polygon(rotated_rectangle(rear[0] + math.cos(heading) * length / 2,
                                                  rear[1] + math.sin(heading) * length / 2,
                                                  heading, length / 2, width / 2)))
        else:
            parts.append(body.geoms[-1])
    if len(frame) > 5 and frame[5] and "full_trailer_joints" in frame[5]:
        parts.append(frame[5]["drawbar"])
    if len(frame) > 6 and frame[6] is not None:
        parts.append(frame[6])
        towing = frame[5].get("towing")
        if towing and "gooseneck" in towing:
            parts.append(towing["gooseneck"])
        elif towing:
            parts.append(LineString(towing["drawbar"]))
            if "fork" in towing:
                left, right, tip = towing["fork"]
                parts.append(LineString((left, tip, right)))
    return unary_union(parts)


def spaced_vehicle_frames(result):
    """Select spaced entry, curve and exit poses for the static views."""
    preferred = result.vehicle_frames
    if len(preferred) < 2:
        return preferred

    gap = 1.5
    entry, departure = preferred[0], preferred[-1]
    departure_footprint = vehicle_footprint(departure, result.metrics)
    occupied = [vehicle_footprint(entry, result.metrics)]
    exit_visible = departure_footprint.distance(occupied[0]) >= gap
    if exit_visible:
        occupied.append(departure_footprint)

    frames = result.playback_frames
    if frames and result.playback_turn_frames:
        start, stop = result.playback_turn_frames
        middle = (start + stop) / 2
        candidates = (frames[i] for i in sorted(range(start, stop + 1), key=lambda i: abs(i - middle)))
    else:
        candidates = iter(preferred[1:-1])

    selected = [entry]
    for frame in candidates:
        footprint = vehicle_footprint(frame, result.metrics)
        if all(footprint.distance(shape) >= gap for shape in occupied):
            selected.append(frame)
            break
    if exit_visible:
        selected.append(departure)
    return selected


def rotated_rectangle(cx, cy, heading, half_length, half_width):
    points = []
    _rect_into(cx, cy, heading, 2 * half_length, 2 * half_width, points)
    return points


MECHANICAL_TIRE_RADIUS = .46
MECHANICAL_TIRE_WIDTH = .24


def mechanical_axle_plan_geometry(wheels):
    """Draw reference wheels at the given full track and rolling headings."""
    axis = tuple(wheel.center for wheel in wheels)
    return axis, [rotated_rectangle(*wheel.center, wheel.heading,
                                    MECHANICAL_TIRE_RADIUS, MECHANICAL_TIRE_WIDTH / 2)
                  for wheel in wheels]


def _mechanical_tractor_dimensions(frame, metrics):
    ux, uy = tractor_forward(frame)
    heading = math.atan2(uy, ux)
    a, b, c, d = frame[2].geoms[-1].exterior.coords[:4]
    width = math.dist(a, d)
    length = math.dist(a, b)
    rear = ((a[0] + d[0]) / 2, (a[1] + d[1]) / 2)
    if "tractor_display_length" in metrics:
        wheelbase = metrics["tractor_wheelbase"]
        length = max(metrics["tractor_display_length"], wheelbase + 1.)
        overhang = (length - wheelbase) / 2
        rear = frame[0] - overhang * ux, frame[1] - overhang * uy
    return rear, heading, length, width


def display_tractor(frame, metrics, wheel_axles=()):
    info = frame[5] if len(frame) > 5 and frame[5] else {}
    if "towing" in info:
        return info["towing"]
    if frame[2].geom_type != "MultiPolygon":
        return None
    rear, heading, length, width = _mechanical_tractor_dimensions(frame, metrics)
    return tractor_drawing(rear, heading, length, width, metrics.get("tractor_axle_count", 2),
                           metrics.get("tractor_wheel_columns", 1),
                           front=wheel_axles[0] if wheel_axles else None,
                           rear_axle=frame[:2] if wheel_axles else None,
                           front_curvature=info.get("towing_curvature", 0.),
                           wheelbase=metrics.get("tractor_wheelbase", 0.))


def mechanical_trailer_tires(frame, metrics, reference_axles):
    """Draw physical axles around the model's effective axle groups."""
    info = frame[5] if len(frame) > 5 and frame[5] else {}
    pitch = metrics.get("trailer_axle_spacing", 1.5)
    columns = metrics.get("trailer_column_count", 1)
    groups = ([metrics.get("trailer_front_axle_count", 1)]
              if "full_trailer_joints" in info else []) + [metrics.get("trailer_axle_count", 1)]
    for count, ref in zip(groups, reference_axles[1:]):
        heading = ref[0].heading
        track = math.dist(ref[0].center, ref[1].center)
        x, y = ((a + b) / 2 for a, b in zip(ref[0].center, ref[1].center))
        if metrics.get("trailer_axles_estimated"):
            deck_rear, deck_front = frame[3].exterior.coords[:2]
            ux, uy = math.cos(heading), math.sin(heading)
            extent = (count - 1) * pitch / 2 + min(MECHANICAL_TIRE_RADIUS, .44 * pitch)
            if math.dist(deck_rear, deck_front) >= 2 * extent:
                station = (x - deck_rear[0]) * ux + (y - deck_rear[1]) * uy
                shift = max(0., extent - station)
                x, y = x + shift * ux, y + shift * uy
        width = min(MECHANICAL_TIRE_WIDTH, .38 * track)
        for i in range(count):
            offset = (i - (count - 1) / 2) * pitch
            wheels = _wheel_pair((x + offset * math.cos(heading), y + offset * math.sin(heading)), heading, track)
            axis = tuple(wheel.center for wheel in wheels)
            tires = (paired_tire_rows(*axis, columns, width, lambda _: heading) if columns > 1
                     else ((*wheel.center, wheel.heading, width) for wheel in wheels))
            yield axis, tuple(tires)


def mechanical_trailer_plan_geometry(frame, metrics, reference_axles):
    half_length = min(MECHANICAL_TIRE_RADIUS, .44 * metrics.get("trailer_axle_spacing", 1.5))
    for axis, tires in mechanical_trailer_tires(frame, metrics, reference_axles):
        yield axis, [rotated_rectangle(x, y, yaw, half_length, width / 2) for x, y, yaw, width in tires]


def wheel_direction_segment(x, y, heading, half_length):
    dx, dy = half_length * math.cos(heading), half_length * math.sin(heading)
    return (x - dx, y - dy), (x + dx, y + dy)


HYDRAULIC_TIRE_RADIUS = .48


def hydraulic_tire_radius(axle):
    return axle.tire_diameter / 2 if axle.tire_diameter is not None else HYDRAULIC_TIRE_RADIUS


def hydraulic_wheel_banks(axle, heading):
    """Two nominal wheel centres and their rolling headings, outer bank first."""
    nx, ny = -math.sin(heading), math.cos(heading)
    return tuple((axle.x + side * nx * axle.half_track,
                  axle.y + side * ny * axle.half_track,
                  heading + math.radians(turn))
                 for side, turn in ((-1, axle.outer_drawn), (1, axle.inner_drawn)))


def hydraulic_tire_layout(axle, heading, count, columns=1):
    """Keep the drawn companion treads on the same shaft as the reference tire."""
    banks = hydraulic_wheel_banks(axle, heading)
    axis = (banks[0][:2], banks[1][:2])
    width_limit = axle.tire_width or .24
    if columns > 1:
        span = axle.tire_center_span or 2 * axle.half_track
        nx, ny = -math.sin(heading) * span / 2, math.cos(heading) * span / 2
        start, end = (axle.x - nx, axle.y - ny), (axle.x + nx, axle.y + ny)

        def yaw_at(fraction):
            if axle.locked:
                return heading
            lateral = (fraction - .5) * span
            steer = math.atan2(axle.longitudinal_offset, axle.radius - lateral)
            return heading + min(axle.turn_limit, max(-axle.turn_limit, steer))

        return axis, list(paired_tire_rows(start, end, columns, width_limit, yaw_at))
    per_side = max(1, count // 2)
    width = min(width_limit, .76 * axle.half_track / per_side)
    tires = []
    for inward, (x, y, yaw) in zip((1, -1), banks):
        dx, dy = -math.sin(yaw), math.cos(yaw)
        for index in range(per_side):
            offset = inward * (index * 1.16 * width)
            tires.append((x + dx * offset, y + dy * offset, yaw, width))
    return axis, tires


def hydraulic_axle_plan_geometry(axle, heading, count, columns=1):
    axis, tires = hydraulic_tire_layout(axle, heading, count, columns)
    outlines = [rotated_rectangle(x, y, yaw, hydraulic_tire_radius(axle), width / 2)
                for x, y, yaw, width in tires]
    return axis, outlines


def reference_axle_labels(result):
    """Names in the same order as the reference wheels drawn in each pose."""
    if not result.playback_frames:
        return ()
    frame = result.playback_frames[0]
    info = frame[5] if len(frame) > 5 and frame[5] else {}
    if result.hydraulic:
        return tuple(f"第 {axle.number} 轴" for axle in info.get("axles", ()))
    if "towing_curvature" not in info:
        return ()
    trailer = ("全挂前转盘轴", "全挂后轴组") if result.full_trailer else ("半挂有效尾随轴",)
    return ("牵引车前轴", *trailer)


def wheel_center_tracks(result, indices):
    """Collect sampled left/right wheel centres in solver coordinates.

    Sides are relative to the vehicle as displayed, including right-turn reflection.
    """
    tracks = [([], []) for _ in indices]
    side_order = slice(None, None, -1) if result.metrics.get("turn_direction") == "右转" else slice(None)
    for frame in result.playback_frames:
        if result.hydraulic:
            info = frame[5]
            pairs = (hydraulic_wheel_banks(info["axles"][index], info["psi"])[::-1] for index in indices)
        else:
            axles = mechanical_axles(frame, result.metrics)
            pairs = (tuple(wheel.center for wheel in axles[index]) for index in indices)
        for (left, right), pair in zip(tracks, pairs):
            first, second = pair[side_order]
            left.append(first[:2])
            right.append(second[:2])
    return tracks


def towing_size_label(metrics):
    """Format the lengths used in the hydraulic vehicle drawing."""
    connector = "鹅颈" if metrics.get("coupling_mode") == "半挂" else "连接杆"
    return f"车头总长 {metrics['tractor_length']:.2f} m · {connector} {metrics['drawbar_length']:.2f} m"


def trajectory_label(metrics, scene):
    if scene == "arc" and "trajectory_offset" in metrics:
        offset = metrics["trajectory_offset"]
        if abs(offset) < 1e-9:
            return "居中走线"
        return f"{'外移' if offset > 0 else '内移'} {abs(offset):.3f} m"
    if scene == "right_angle" and "entry_offset" in metrics:
        entry, exit_ = metrics["entry_offset"], metrics["exit_offset"]
        if entry or exit_:
            return f"进出弯外移 {entry:.3f} / {exit_:.3f} m"
        return "居中行驶" if metrics["trajectory_mode"] == "center" else "回退居中"
    return ""


def turn_selection_label(metrics, scene):
    if metrics.get("radius_refinement_selected"):
        radius = metrics.get("R_path", metrics.get("r_path"))
        return f"补点半径 {radius:.3f} m"
    band = metrics.get("steady_radius_band")
    if band is not None:
        return f"净空半径区间 {band[0]:.3f}–{band[1]:.3f} m"
    return trajectory_label(metrics, scene)


def polygon_patches(geometry, **style):
    if geometry is None or geometry.is_empty:
        return
    polygons = (geometry,) if geometry.geom_type == "Polygon" else getattr(geometry, "geoms", ())
    for polygon in polygons:
        if polygon.geom_type != "Polygon":
            continue
        polygon = orient(polygon)
        rings = [polygon.exterior, *polygon.interiors]
        vertices = [point for ring in rings for point in ring.coords]
        codes = [code for ring in rings for code in
                 [Path.MOVETO] + [Path.LINETO] * (len(ring.coords) - 2) + [Path.CLOSEPOLY]]
        yield PathPatch(Path(vertices, codes), **style)
