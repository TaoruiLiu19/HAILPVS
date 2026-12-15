"""三维查看平面扫掠与车货外廓，所有坐标以米计。"""

import math

from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Patch
from matplotlib.ticker import FuncFormatter, MaxNLocator
from mpl_toolkits.mplot3d import art3d

from ..core.mechanical_wheels import mechanical_axles
from .plot_geometry import (
    MECHANICAL_TIRE_RADIUS, TRAVEL_PATH_COLOR, display_tractor, mechanical_trailer_tires, travel_path_legend,
    hydraulic_tire_layout, hydraulic_tire_radius, hydraulic_wheel_banks,
    polygon_patches, spaced_vehicle_frames, towing_size_label, turn_selection_label, vehicle_footprint, wheel_direction_segment,
)
from .summary import HYDRAULIC_SCOPE, arc_sweep_warning, cad_summary, clearance_color, clearance_summary
from .verdict_style import verdict_color

OBLIQUE_VIEW = (36, -62)
TOP_VIEW = (90, -90)
SIDE_VIEW = (0, -90)

_FONT = "Microsoft YaHei"
_INK = "#19334f"
_MUTED = "#526981"
_ROAD = "#e9eef3"
_ROAD_EDGE = "#73869b"
_SWEEP = "#b9d8f5"
_SWEEP_EDGE = "#477eaf"
_DECK = "#487aa3"
_CARGO = "#79b9a5"
_CARGO_EDGE = "#215d55"
_AXLE = "#713fbe"
_EXCESS = "#b03637"
_TOLERANCE = "#92724c"


def _plane(ax, geometry, z=0, **style):
    for patch in polygon_patches(geometry, **style):
        ax.add_patch(patch)
        art3d.pathpatch_2d_to_3d(patch, z=z)


def _prism_faces(footprint, z_base, z_top):
    ring = list(footprint.exterior.coords)[:-1]
    bottom = [(x, y, z_base) for x, y in ring]
    top = [(x, y, z_top) for x, y in ring]
    walls = [[bottom[i - 1], bottom[i], top[i], top[i - 1]] for i in range(len(ring))]
    return [*walls, top]


def _wheel_faces(x, y, heading, radius, width):
    """轮胎沿横轴展开成圆柱，保持与俯视轮向一致。"""
    rings = []
    for lateral in (-width / 2, width / 2):
        rings.append([(x + radius * math.cos(a) * math.cos(heading) - lateral * math.sin(heading),
                       y + radius * math.cos(a) * math.sin(heading) + lateral * math.cos(heading),
                       radius + radius * math.sin(a))
                      for a in (2 * math.pi * i / 12 for i in range(12))])
    return [rings[0], rings[1], *[[rings[0][i - 1], rings[0][i], rings[1][i], rings[1][i - 1]]
                                 for i in range(12)]]


def _steering_lines(info):
    for axle in info["axles"]:
        banks = hydraulic_wheel_banks(axle, info["psi"])
        yield [(x, y, 0) for x, y, _ in banks]
        for wheel_x, wheel_y, angle in banks:
            dx, dy = .45 * math.cos(angle), .45 * math.sin(angle)
            yield [(wheel_x - dx, wheel_y - dy, 0), (wheel_x + dx, wheel_y + dy, 0)]


def _tractor_z(metrics):
    return metrics.get("tractor_drawing_height") or metrics.get("tractor_height") or 3.0


def _draw_vehicles(ax, res, frames):
    deck_z = res.metrics["deck_height"]
    cargo_top = res.metrics.get("cargo_top", res.metrics["total_height"])
    tractor_z = _tractor_z(res.metrics)
    # 将所有三维面交给同一个 collection，旋转时按观察方向排序。
    faces, fills, edges, steering = [], [], [], []
    for frame in frames:
        _, _, body, deck, cargo = frame[:5]
        plate = _prism_faces(deck, deck_z - min(0.12, deck_z * 0.1), deck_z)
        load = _prism_faces(cargo, deck_z, cargo_top)
        faces.extend(plate + load)
        fills.extend([_DECK] * len(plate) + ["#62a38d"] * (len(load) - 1) + [_CARGO])
        edges.extend([_INK] * len(plate) + [_CARGO_EDGE] * len(load))
        if res.full_trailer:
            info = frame[5]
            link_height = deck_z * .5
            link_faces = _prism_faces(info["drawbar"], link_height, link_height + .08)
            faces.extend(link_faces)
            fills.extend(["#c29957"] * len(link_faces))
            edges.extend(["#94651d"] * len(link_faces))
        wheel_axles = mechanical_axles(frame, res.metrics)
        for wheels in wheel_axles:
            steering.append([(*wheel.center, 0) for wheel in wheels])
            for wheel in wheels:
                direction = wheel_direction_segment(*wheel.center, wheel.heading, MECHANICAL_TIRE_RADIUS)
                steering.append([(*point, 0) for point in direction])
        if res.hydraulic:
            info = frame[5]
            steering.extend(_steering_lines(info))
            tire_rows = ((hydraulic_tire_radius(axle),
                          hydraulic_tire_layout(axle, info["psi"], info["n_tires"], info["tire_columns"])[1])
                         for axle in info["axles"])
        else:
            radius = min(MECHANICAL_TIRE_RADIUS, deck_z * .45,
                         .44 * res.metrics.get("trailer_axle_spacing", 1.5))
            tire_rows = ((radius, tires) for _, tires in mechanical_trailer_tires(frame, res.metrics, wheel_axles))
        for radius, tires in tire_rows:
            for x, y, yaw, width in tires:
                rubber = _wheel_faces(x, y, yaw, radius, width)
                faces.extend(rubber)
                fills.extend(["#495763"] * len(rubber))
                edges.extend(["#334451"] * len(rubber))
        towing = display_tractor(frame, res.metrics, wheel_axles)
        if towing is None:
            continue
        if "drawbar" in towing:
            ax.plot(*zip(*towing["drawbar"]), zs=deck_z * .5, color=_INK, lw=1.8)
            first, second, tip = towing["fork"]
            ax.plot(*zip(first, tip, second), zs=deck_z * .5, color=_INK, lw=1.2)
        chassis_top = tractor_z * .38
        if "gooseneck" in towing:
            neck_z = max(deck_z, chassis_top + tractor_z * .14)
            neck = _prism_faces(towing["gooseneck"], neck_z, neck_z + .1)
            faces.extend(neck)
            fills.extend(["#dfbe80"] * len(neck))
            edges.extend(["#94651d"] * len(neck))
        details = [(part, chassis_top * .6, chassis_top, _INK)
                   for part in (*towing["rails"], towing["rear_crossmember"], towing["bumper"])]
        details.extend(((towing["cab"], chassis_top, tractor_z - .015, "#e2ebf3"),
                        (towing["ballast"], chassis_top, chassis_top + tractor_z * .14, "#7291a9"),
                        (towing["windshield"], tractor_z - .010, tractor_z, "#7b9dbb"),
                        (towing["roof"], tractor_z - .011, tractor_z - .003, "#f6f9fc")))
        for part, low, high, color in details:
            surface = _prism_faces(part, low, high)
            faces.extend(surface)
            fills.extend([color] * len(surface))
            edges.extend([_INK] * len(surface))
        tire_radius = min(towing["wheel_length"] / 2, chassis_top * .55)
        for x, y, yaw, width in towing["tires"]:
            rubber = _wheel_faces(x, y, yaw, tire_radius, width)
            faces.extend(rubber)
            fills.extend(["#495763"] * len(rubber))
            edges.extend(["#334451"] * len(rubber))
    if steering:
        ax.add_collection3d(art3d.Line3DCollection(steering, colors=_AXLE, linewidths=1.45,
                                                  zorder=5))
    if faces:
        ax.add_collection3d(art3d.Poly3DCollection(faces, facecolors=fills, edgecolors=edges,
                                                  linewidths=0.85, zorder=6))


def _draw_ground(ax, res):
    _plane(ax, res.road, facecolor=_ROAD, edgecolor=_ROAD_EDGE, linewidth=1.2, zorder=1)
    _plane(ax, res.swept, facecolor=_SWEEP, edgecolor=_SWEEP_EDGE, linewidth=0.85, zorder=2)
    _plane(ax, res.cargo_sweep, facecolor="none", edgecolor=_CARGO_EDGE,
           linestyle="--", linewidth=1.2, zorder=3)
    overrun_legend = {}
    if res.cad_road is not None:
        check = res.cad_road
        _plane(ax, check.boundary, z=.015, facecolor="none", edgecolor="#21697b",
               linestyle="--", linewidth=1.4, zorder=4)
        for outside in (check.vehicle_outside, check.cargo_outside):
            _plane(ax, outside, z=.018, facecolor="#ebaeae", edgecolor=_EXCESS,
                   linewidth=.9, alpha=.65, zorder=4)
        overrun_legend["DXF 路面"] = Line2D([0], [0], color="#21697b", ls="--", label="DXF 路面")
    for check in res.obstacle_checks:
        color = _EXCESS if check.contact else "#9c6721"
        if check.padding:
            _plane(ax, check.exclusion, z=.012, facecolor="none", edgecolor=color,
                   linewidth=.9, linestyle="--", zorder=4)
        _plane(ax, check.footprint, z=.02, facecolor="#fae7c5", edgecolor=color,
               linewidth=1.1, zorder=5)
    if res.obstacle_checks:
        overrun_legend["路内障碍"] = Patch(fc="#fae7c5", ec="#9c6721", label="路内障碍")
    for body, geometry in (("vehicle", res.vehicle_overrun), ("cargo", res.cargo_overrun)):
        if geometry is None or geometry.is_empty:
            continue
        ok = res.metrics[f"split_{body}_ok"]
        color = _TOLERANCE if ok else _EXCESS
        fill = "#f6e1c3" if ok else "#edb3b2"
        _plane(ax, geometry, facecolor=fill, edgecolor=color, linewidth=1.2, zorder=4)
        label = "容差内侵入" if ok else "超限区域"
        overrun_legend[label] = Patch(fc=fill, ec=color, label=label)
    path = res.travel_path
    if res.scene == "arc":
        m = res.metrics
        radius = m["r_centerline"]
        cx, cy = m["turn_center"]
        angle = math.radians(m["turn_deg"])
        points = [(cx + radius * math.cos(angle * i / 100),
                   cy + radius * math.sin(angle * i / 100)) for i in range(101)]
        ax.plot(*zip(*points), zs=0, color=_MUTED, ls=":", lw=.85)
    if len(path) > 1:
        xs, ys = zip(*path)
        ax.plot(xs, ys, zs=0, color=TRAVEL_PATH_COLOR, lw=1.8, zorder=4, gid="travel-path")
        for fraction in (0.20, 0.50, 0.82):
            end = min(len(path) - 1, max(1, round((len(path) - 1) * fraction)))
            start = max(0, end - max(1, round(len(path) * 0.035)))
            x, y = path[start]
            dx, dy = path[end][0] - x, path[end][1] - y
            ax.quiver(x, y, 0, dx, dy, 0, color=TRAVEL_PATH_COLOR, linewidth=1.8,
                      arrow_length_ratio=0.45, zorder=4)
    return list(overrun_legend.values())


def _set_view_limits(ax, res, frames):
    bounds = [g.bounds for g in (res.road, res.swept) if g is not None and not g.is_empty]
    bounds.extend(vehicle_footprint(frame, res.metrics).bounds for frame in frames)
    x0 = min(b[0] for b in bounds)
    y0 = min(b[1] for b in bounds)
    x1 = max(b[2] for b in bounds)
    y1 = max(b[3] for b in bounds)
    display_tractor_height = _tractor_z(res.metrics)
    z1 = max(res.metrics["total_height"], display_tractor_height) * 1.35
    pad = 0.04 * max(x1 - x0, y1 - y0)
    xlim = (x0 - pad, x1 + pad)
    if res.metrics.get("turn_direction") == "右转":
        xlim = xlim[::-1]
        pivot_x = res.metrics["corner_point"][0]
        ax.xaxis.set_major_formatter(FuncFormatter(lambda x, _: f"{2 * pivot_x - x:g}"))
    ax.set(xlim=xlim, ylim=(y0 - pad, y1 + pad), zlim=(0, z1))
    ax.set_box_aspect((abs(xlim[1] - xlim[0]), y1 - y0 + 2 * pad, z1))


def build_3d_figure(res, figsize=(12, 10)):
    """同一三维图供 Qt 交互窗口、主窗口预览和报告出图使用。"""
    fig = Figure(figsize=figsize, facecolor="white")
    ax = fig.add_axes((.04, .17, .92, .685), projection="3d", proj_type="ortho",
                      computed_zorder=False)
    ax.view_init(*OBLIQUE_VIEW)
    extras = _draw_ground(ax, res)
    frames = spaced_vehicle_frames(res)
    _draw_vehicles(ax, res, frames)
    _set_view_limits(ax, res, frames)
    ax.grid(False)
    for axis in (ax.xaxis, ax.yaxis, ax.zaxis):
        axis.set_major_locator(MaxNLocator(nbins=4))
        axis.pane.set_facecolor("#f5f7fa")
        axis.pane.set_edgecolor("#e2e8ef")
    ax.set_zticks([0, max(res.metrics["total_height"], _tractor_z(res.metrics))])
    ax.set(xlabel="X (m)", ylabel="Y (m)", zlabel="Z (m)")
    ax.tick_params(colors=_MUTED, labelsize=10, pad=1)

    m = res.metrics
    corner = "圆弧弯道" if res.scene == "arc" else f"直角弯道 · {m['turn_direction']}"
    vehicle_type = f"液压轴线板车 · {m.get('coupling_mode', '全挂')} · {HYDRAULIC_SCOPE}" if res.hydraulic else (
        "机械全挂车 · 牵引杆与前转盘" if res.full_trailer else "机械半挂车 · 牵引销铰接")
    fig.text(.055, .966, f"{corner} / 三维扫掠", ha="left", va="top",
             family=_FONT, color=_INK, weight="bold", fontsize=20)
    detail = towing_size_label(m) if "drawbar_length" in m else "平面扫掠投影与车货外廓"
    if not res.hydraulic and m.get("tractor_front_track") is None:
        detail += " · 前轮距按车宽示意"
    selection = turn_selection_label(m, res.scene)
    if selection:
        if res.hydraulic:
            detail += f" · {selection}"
        else:
            vehicle_type += f" · {selection}"
    fig.text(.055, .881, f"{vehicle_type}\n{detail}", ha="left", va="top",
             family=_FONT, color=_MUTED, fontsize=11)
    status_color = verdict_color(res.verdict)
    fig.text(.945, .944, res.verdict, ha="right", va="top", family=_FONT,
             color=status_color, weight="bold", fontsize=15)

    handles = [
        Patch(fc=_ROAD, ec=_ROAD_EDGE, label="道路"),
        Patch(fc=_SWEEP, ec=_SWEEP_EDGE, label="板车及货物扫掠" if res.hydraulic else "车货扫掠"),
        Patch(fc=_DECK, label="车板"),
        Patch(fc=_CARGO, ec=_CARGO_EDGE, label="货物"),
        travel_path_legend(res),
    ]
    if res.cargo_sweep is not None and not res.cargo_sweep.is_empty:
        handles.append(Line2D([0], [0], color=_CARGO_EDGE, ls="--", label="外伸货物扫掠"))
    if res.full_trailer:
        handles.append(Patch(fc="#c29957", ec="#94651d", label="牵引杆"))
    axle_label = "转向轴及轮向" if res.hydraulic else "参考轴及轮向"
    handles.append(Line2D([0], [0], color=_AXLE, lw=1.4, label=axle_label))
    tractor_label = "牵引车（示意）" if res.hydraulic or not m["tractor_height"] else "牵引车"
    handles.append(Patch(fc="#e2ebf3", ec=_INK, label=tractor_label))
    handles.extend(extras)
    columns = max(4, math.ceil(len(handles) / 2))
    fig.legend(handles=handles, loc="lower left", bbox_to_anchor=(.049, .104),
               ncol=columns, frameon=False, prop={"family": _FONT, "size": 40 / columns},
               handlelength=1.5, handletextpad=.5, columnspacing=.85)

    height_name = "车货总高" if m["tractor_height"] else "已知货顶高"
    height = f"车板 {m['deck_height']:.2f} m    {height_name} {m['total_height']:.2f} m"
    fig.text(.055, .075, height, family=_FONT, fontsize=11, color=_INK)
    fig.text(.945, .075, clearance_summary(res, include_reason=False), ha="right", family=_FONT, fontsize=11,
             color=clearance_color(res, _INK))
    if m.get("pending_reason"):
        fig.text(.945, .022, m["pending_reason"], ha="right", family=_FONT, fontsize=10,
                 color=clearance_color(res))
    if res.cad_road is not None:
        fig.text(.055, .022, cad_summary(res), family=_FONT, fontsize=10,
                 color=_INK if res.cad_road.ok else _EXCESS)
    elif warning := arc_sweep_warning(res):
        fig.text(.055, .022, warning, family=_FONT, fontsize=10, color=_EXCESS)
    return fig, ax
