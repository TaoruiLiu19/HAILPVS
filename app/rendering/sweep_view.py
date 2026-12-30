"""原版标注、三维展示和扫掠回放的绘图入口。

对标参考工程图：
  - 白底线框，路口越界区域单独着色；
  - 道路边界 = 黑色粗实线（主结构）；
  - 车辆轮廓 = 蓝色中实线（构件）；
  - 扫掠包络与半径构造圆弧 = 蓝色细虚线（构造/测量几何）；
  - 转弯圆心 = 红色十字（关键参考点）；
  - 扫掠半径 R_o / R_i 用构造线表示，数值集中在图例。
沿用 LasingSystem2.0 输出约定：Agg 后端、等比例、300dpi。
"""
import math

from matplotlib.backends.backend_agg import FigureCanvasAgg
from matplotlib.figure import Figure
from matplotlib.lines import Line2D
from matplotlib.patches import Arc, Patch
from mpl_toolkits.axes_grid1.anchored_artists import AnchoredSizeBar

from config import PLOT_DPI
from ..core.mechanical_wheels import mechanical_axles
from ..core.passability import SweepScenarioResult
from .plot_geometry import (
    display_tractor, hydraulic_axle_plan_geometry, mechanical_trailer_plan_geometry, polygon_patches,
    semitrailer_kingpin, spaced_vehicle_frames, towing_size_label, trajectory_label, turn_selection_label,
    TRAVEL_PATH_COLOR, travel_path_legend, vehicle_footprint, wheel_direction_segment,
)
from .summary import HYDRAULIC_SCOPE, arc_sweep_warning, cad_summary, clearance_color, clearance_summary, depth_value
from .sweep_3d import build_3d_figure
from .verdict_style import verdict_color

# —— CAD 风格配色：白底 / 黑主结构 / 蓝构件与构造线 / 红关键点 ——
ROAD_COLOR = "#111111"        # 道路边界：黑色粗实线
VEHICLE_COLOR = "#111111"     # 车辆轮廓：黑色中实线
CARGO_COLOR = "#2e9e44"       # 货物轮廓：绿色实线（与车辆/道路区分）
SWEPT_COLOR = "#4d8dd0"       # 扫掠包络（整车占道范围）：蓝色细虚线
SWEPT_ARC_COLOR = "#90959a"   # 扫掠曲线（R_o / R_i 两条半径圆弧）：灰色，区别于标注线
DIM_COLOR = "#0d47a1"         # 尺寸/半径/交角等所有标注线统一色：深蓝色（区别于曲线，避开红色）
CENTER_COLOR = "#e02020"      # 关键参考点：红色十字
ROAD_CENTER_COLOR = "#8995a1"
TEXT_COLOR = "#0d47a1"        # 标注文字：与标注线同色（深蓝）
SPINE_COLOR = "#b8c0c8"       # 坐标轴细线：浅灰
AXLE_COLOR = "#7b3fe4"        # 液压车轴段/转向轮：紫色（区别于机械车黑色轮廓）
CARGO_SWEPT_COLOR = "#2f9e44"  # 货物扫空曲线（R_sf/R_sa/r_s，货物外伸时）：绿色短划线，区别于车辆扫掠灰线
OVERRUN_COLOR = "#c53030"
PLOT_STYLES = {"classic": "原版详细标注图", "3d": "三维展示图", "playback": "扫掠回放图"}

# 构造弧(扫掠 R_o/R_i)相对道路边界的向内留隙(m)：避免半径弧贴近/压过内缘线
_SWEPT_ARC_INSET = 0.5


def _iter_geometries(geom):
    """把 Polygon/MultiPolygon 展开为 (环点表) 迭代器（含内部环）。"""
    if geom is None or geom.is_empty:
        return
    if geom.geom_type == "Polygon":
        yield list(geom.exterior.coords)
        for interior in geom.interiors:
            yield list(interior.coords)
    elif geom.geom_type == "MultiPolygon":
        for poly in geom.geoms:
            yield list(poly.exterior.coords)
            for interior in poly.interiors:
                yield list(interior.coords)


def _draw_overrun(ax, geometry):
    return _draw_polygons(ax, geometry, facecolor=OVERRUN_COLOR,
                          edgecolor=OVERRUN_COLOR, alpha=0.28, zorder=1)


def _draw_polygons(ax, geometry, **style):
    patches = list(polygon_patches(geometry, **style))
    for patch in patches:
        ax.add_patch(patch)
    return bool(patches)


def _draw_road_obstacles(ax, res):
    for i, check in enumerate(res.obstacle_checks, 1):
        color = OVERRUN_COLOR if check.contact else "#9c6721"
        if check.padding:
            _draw_polygons(ax, check.exclusion, facecolor="none", edgecolor=color,
                           linestyle="--", linewidth=.9, zorder=7)
        _draw_polygons(ax, check.footprint, facecolor="#fae7c5", edgecolor=color,
                       hatch="///", linewidth=1.1, zorder=8)
        ax.annotate(str(i), check.footprint.centroid.coords[0], xytext=(3, 5),
                    textcoords="offset points", family="Microsoft YaHei", fontsize=8, color=color, zorder=10,
                    annotation_clip=True, bbox=dict(fc="white", ec="none", pad=.4))
        if check.contact:
            ax.plot(*check.contact.point, marker="x", color=color, ms=6, zorder=11)


def _draw_cad_road(ax, check):
    _draw_polygons(ax, check.boundary, facecolor="none", edgecolor="#21697b",
                   linestyle="--", linewidth=1.55, zorder=7)
    if check.usable is not check.boundary:
        _draw_polygons(ax, check.usable, facecolor="none", edgecolor="#21697b",
                       linestyle=":", linewidth=.8, zorder=7)
    for area in (check.vehicle_outside, check.cargo_outside):
        _draw_polygons(ax, area, facecolor="#ebaeae", edgecolor=OVERRUN_COLOR,
                       hatch="///", linewidth=.9, alpha=.65, zorder=7)
    _, point, _ = check.deepest
    if point is not None:
        ax.plot(*point, marker="D", mfc="white", mec=OVERRUN_COLOR, ms=6, zorder=11)


def _extents(*geoms):
    xs, ys = [], []
    for g in geoms:
        if g is None or g.is_empty:
            continue
        xs0, ys0, xs1, ys1 = g.bounds
        xs += [xs0, xs1]
        ys += [ys0, ys1]
    if not xs:
        return (-10, 10, -10, 10)
    return (min(xs), max(xs), min(ys), max(ys))


def _view_extents(ax, *geoms):
    """视图范围 = 几何 bounds ∪ 已绘制折线数据点 ∪ 文字/标注锚点。

    尺寸线与半径/宽度标注都画在车辆轮廓之外（`_annotate_rect_dims` 最多外移
    3.2+1.7 / 6.6+1.9 m），只用 road/swept 的 bounds 会把它们排除在 xlim/ylim
    之外，最终图只能依赖 `bbox_inches="tight"` 兜底，留白与比例不稳定。
    """
    minx, maxx, miny, maxy = _extents(*geoms)

    def _acc(x, y):
        nonlocal minx, maxx, miny, maxy
        if math.isfinite(x) and math.isfinite(y):
            minx, maxx = min(minx, x), max(maxx, x)
            miny, maxy = min(miny, y), max(maxy, y)

    for ln in ax.lines:                      # 道路/扫掠/车辆/货物/尺寸线等全部折线
        for x, y in zip(ln.get_xdata(), ln.get_ydata()):
            _acc(float(x), float(y))
    for t in ax.texts:                       # 含 ax.annotate 生成的对象（xy/xyann）
        for p in (getattr(t, "xy", None), getattr(t, "xyann", None)):
            if p is not None:
                _acc(float(p[0]), float(p[1]))
        pos = t.get_position()
        _acc(float(pos[0]), float(pos[1]))
    return minx, maxx, miny, maxy


def _plot_ring(ax, coords, color, lw, ls="-", *, zorder=None):
    """闭合折线绘制（首尾相连），供道路/车辆/包络环共用。"""
    xs = [c[0] for c in coords] + [coords[0][0]]
    ys = [c[1] for c in coords] + [coords[0][1]]
    ax.plot(xs, ys, color=color, linewidth=lw, linestyle=ls, zorder=zorder)


def _crosshair(ax, x, y, arm=1.8):
    """红色十字：关键参考点（转弯圆心）。"""
    ax.plot([x - arm, x + arm], [y, y], color=CENTER_COLOR, linewidth=1.2, zorder=5)
    ax.plot([x, x], [y - arm, y + arm], color=CENTER_COLOR, linewidth=1.2, zorder=5)


def _locked_axle_axis_line(ax, frame, center, tol=0.15, color=AXLE_COLOR):
    """液压车：画**锁死轴（δ=0）**的轴线延长线，指向瞬时转向中心。

    依据规范 B.1.2 条文说明：「轮胎随圆弧切线方向转向，转向角度第一轴线和最后一
    轴线为最大，依次到中间**不转向的一轴线**或中间转向的两轴线（锁死轴）」——
    不转向轴的轴线（垂直于轮胎滚动方向的旋转轴线）延长后即为过瞬心的那条线。

    仅当存在零转角的锁止轴且延长线通过弯心（垂距 ≤ tol）时绘制。
    圆弧上的转向轮朝各自轮迹的切线方向，图中用轮胎外廓表示。
    返回是否已绘制。
    """
    if not frame or len(frame) <= 5 or not frame[5]:
        return False
    info = frame[5]
    if not math.isfinite(info.get("rho", math.inf)):
        return False
    psi = float(info.get("psi", 0.0))
    locked = [a for a in info.get("axles", []) if a.locked and abs(a.inner_required) < 1e-9]
    if not locked:
        return False
    mx, my = locked[0].x, locked[0].y
    nx, ny = -math.sin(psi), math.cos(psi)          # 车板横向＝不转向轴的轴线方向
    cx, cy = center
    # 圆心在轴线上的投影参数：n̂ 无论朝向圆心与否都成立
    t_star = (cx - mx) * nx + (cy - my) * ny
    if math.hypot(mx + t_star * nx - cx, my + t_star * ny - cy) > tol:
        return False                                 # 瞬心不在此轴线上（直道/口径不符）
    half_track = locked[0].half_track
    t0, t1 = -(half_track + 2.0), t_star           # 外端让开板车半宽；内端**止于转弯圆心**
    if t0 > t1:
        t0, t1 = t1, t0
    ax.plot([mx + t0 * nx, mx + t1 * nx], [my + t0 * ny, my + t1 * ny],
            color=color, linewidth=0.8, linestyle=(0, (7, 3)), zorder=3)
    return True


def _plot_axle_geometry(ax, geometry, color, zorder=None):
    from matplotlib.patches import Polygon

    axle, tires = geometry
    layer = 4 if zorder is None else zorder
    ax.plot(*zip(*axle), color=color, linewidth=.6, zorder=layer)
    for corners in tires:
        ax.add_patch(Polygon(corners, fc="#fafcfe", ec=color, lw=.65, zorder=layer))


def _plot_hydraulic_axles(ax, info, zorder=None):
    for axle in info["axles"]:
        color = "#87570f" if axle.locked else "#4b6074"
        _plot_axle_geometry(ax, hydraulic_axle_plan_geometry(axle, info["psi"], info["n_tires"], info["tire_columns"]),
                            color, zorder)


def _plot_mechanical_axles(ax, frame, metrics, axles):
    for geometry in mechanical_trailer_plan_geometry(frame, metrics, axles):
        _plot_axle_geometry(ax, geometry, AXLE_COLOR, zorder=10)
    for wheels in axles:
        for wheel in wheels:
            direction = wheel_direction_segment(*wheel.center, wheel.heading, .62)
            ax.plot(*zip(*direction), color=AXLE_COLOR, linewidth=1., zorder=11)


def _draw_radius_arc(ax, center, radius, span_deg, road=None, ls="-", color=DIM_COLOR):
    """画半径构造线，数值集中在图例。直角弯的构造线仅保留路面内的部分。"""
    cxx, cyy = center
    if road is not None:
        from shapely.geometry import Point
        n = 240
        run_x, run_y = [], []
        for i in range(n + 1):
            d = span_deg * i / n
            px = cxx + radius * math.cos(math.radians(d))
            py = cyy + radius * math.sin(math.radians(d))
            if road.covers(Point(px, py)):
                run_x.append(px)
                run_y.append(py)
            else:
                if len(run_x) >= 2:
                    ax.plot(run_x, run_y, color=color,
                            linewidth=0.9, linestyle=ls, zorder=3)
                run_x, run_y = [], []
        if len(run_x) >= 2:
            ax.plot(run_x, run_y, color=color, linewidth=0.9,
                    linestyle=ls, zorder=3)
    else:
        ax.add_patch(Arc((cxx, cyy), 2 * radius, 2 * radius,
                         theta1=0.0, theta2=span_deg,
                         color=color, linewidth=0.9,
                         linestyle=ls, zorder=3))


def _band_angle_avoiding(frames, center, r_in, r_out, turn_deg, label_pad=3.0):
    """为径向宽度标注线挑一个**不与已画车辆轮廓重叠**的角度（度）。

    在 [8°, turn_deg−7°] 内逐度试算：以该角度作从 r_in−0.5 到 r_out+label_pad 的
    径向线段（含引出到文字的段落），若与任一车辆包络/货物多边形都不相交即视为可用；
    在所有可用角度里取**最靠近弧中点**的那个（既不压车、又落在弯道中段）。
    全部角度都被车占住时返回 None——此时宁可不画标注，也不要把尺寸线压在车上
    （窄路口、车板长相对走行半径很大时会出现这种情况，所需宽度仍见结论框）。
    """
    from shapely.geometry import LineString
    from shapely.ops import unary_union

    # 标注同时避让图示牵引机构和用于校核的车货包络。
    veh = unary_union([part for frame in frames for part in (vehicle_footprint(frame), frame[2])]).buffer(.15)
    cx, cy = center
    mid = float(turn_deg) * 0.5
    free = []
    for a in range(8, max(9, int(round(turn_deg)) - 6)):
        ar = math.radians(a)
        seg = LineString([(cx + (r_in - 0.5) * math.cos(ar),
                           cy + (r_in - 0.5) * math.sin(ar)),
                          (cx + (r_out + label_pad) * math.cos(ar),
                           cy + (r_out + label_pad) * math.sin(ar))])
        if not seg.intersects(veh):
            free.append(float(a))
    if not free:
        return None
    return min(free, key=lambda a: abs(a - mid))


def _draw_band_dimension(ax, center, r_in, r_out, ang_deg):
    """在两条扫掠弧之间画双向箭头，数值在图例中。"""
    a = math.radians(ang_deg)
    dx, dy = math.cos(a), math.sin(a)
    p0 = (center[0] + r_in * dx, center[1] + r_in * dy)
    p1 = (center[0] + r_out * dx, center[1] + r_out * dy)
    ax.annotate("", xy=p1, xytext=p0,
                arrowprops=dict(arrowstyle="<->", color=DIM_COLOR, lw=1.0,
                                shrinkA=0, shrinkB=0), zorder=3)


def _annotate_angle(ax, center, ang_deg, radius, label, start_deg=0.0):
    """CAD 交角标注：以 center 为顶点画一段张角弧，在弧中点外穿出引出线+文字。"""
    cxx, cyy = center
    ax.add_patch(Arc((cxx, cyy), 2 * radius, 2 * radius,
                     theta1=start_deg, theta2=start_deg + ang_deg,
                     color=DIM_COLOR, linewidth=0.9, zorder=3))
    a = math.radians(start_deg + ang_deg * 0.5)
    ex = cxx + radius * math.cos(a)
    ey = cyy + radius * math.sin(a)
    lx = cxx + (radius + 2.2) * math.cos(a)
    ly = cyy + (radius + 2.2) * math.sin(a)
    ax.plot([lx, ex], [ly, ey], color=DIM_COLOR, linewidth=0.7, zorder=3)
    ax.text(lx, ly, label, color=TEXT_COLOR, fontsize=9,
            ha="center", va="center", family="Microsoft YaHei",
            bbox=dict(facecolor="white", edgecolor="none", pad=1.2), zorder=4)


def _annotate_rect_dims(ax, geom, prefix, offset, color=DIM_COLOR, text_off=1.7,
                        rear_anchor=None):
    """CAD 长/宽尺寸标注：长度沿最长边、宽度沿“尾部”短边。

    长度尺寸线沿矩形最长边外移 offset；宽度尺寸线移到车尾侧的短边（即离
    rear_anchor=牵引车形心 最远的一条短边），避免宽度标注压到车头/牵引车。
    offset 为尺寸线相对轮廓的垂直偏移；prefix 区分“车”“货”；数字不带单位。
    """
    pts = list(geom.exterior.coords)[:4]
    cx = sum(p[0] for p in pts) / 4.0
    cy = sum(p[1] for p in pts) / 4.0
    E = []
    for i in range(4):
        a, b = pts[i], pts[(i + 1) % 4]
        dx, dy = b[0] - a[0], b[1] - a[1]
        L = math.hypot(dx, dy)
        ux, uy = dx / L, dy / L
        nx, ny = -uy, ux
        mx, my = (a[0] + b[0]) / 2.0, (a[1] + b[1]) / 2.0
        if nx * (mx - cx) + ny * (my - cy) < 0:   # 取背离形心的外法向
            nx, ny = -nx, -ny
        E.append([a, b, ux, uy, nx, ny, L, mx, my])

    E.sort(key=lambda e: e[6], reverse=True)        # 长度降序
    len_e = E[0]                                   # 最长边 = 尺寸“长”
    short_edges = [e for e in E[1:] if e[6] < len_e[6] - 1e-6]
    if not short_edges:
        width_e = len_e                            # 正方形：长宽同边
    elif rear_anchor is not None:
        # 尾部短边 = 离车头锚点最远的那条短边
        width_e = max(short_edges, key=lambda e:
                      math.hypot(e[7] - rear_anchor[0], e[8] - rear_anchor[1]))
    else:
        width_e = short_edges[0]

    for idx, (e, tag) in enumerate(((len_e, "长"), (width_e, "宽"))):
        if width_e is len_e and idx == 1:
            continue                               # 正方形长宽同边，仅标一条
        a, b, ux, uy, nx, ny, L, _mx, _my = e
        oa = (a[0] + nx * offset, a[1] + ny * offset)
        ob = (b[0] + nx * offset, b[1] + ny * offset)
        ax.plot([a[0], oa[0]], [a[1], oa[1]], color=color, linewidth=0.6, zorder=3)
        ax.plot([b[0], ob[0]], [b[1], ob[1]], color=color, linewidth=0.6, zorder=3)
        ax.annotate("", xy=ob, xytext=oa,
                    arrowprops=dict(arrowstyle="<->", color=color, lw=0.8,
                                    shrinkA=0, shrinkB=0), zorder=3)
        mx, my = (oa[0] + ob[0]) / 2.0, (oa[1] + ob[1]) / 2.0
        tx, ty = mx + nx * text_off, my + ny * text_off
        ax.text(tx, ty, f"{prefix}{tag} {L:.2f}", color=TEXT_COLOR, fontsize=8,
                ha="center", va="center", family="Microsoft YaHei",
                rotation=(math.degrees(math.atan2(uy, ux)) + 90) % 180 - 90,
                bbox=dict(facecolor="white", edgecolor="none", pad=1.0), zorder=4)


def _hydraulic_front_anchor(trailer_geom, frame0, frame1, heading=None):
    """液压车（无牵引车图形）的“车头前端”锚点，使宽度标注稳定落向车尾。

    前向优先取**该帧自身航向** heading（帧携带 axle_geoms 时即 psi，精确）；
    无航向时退化为"首帧→次帧"的弦方向。锚点放在车板前端短边外侧；
    `_annotate_rect_dims` 取距它最远的短边 = 车尾短边。

    注：圆弧弯道现在同时画入弯前/弯道内/出弯后的车，相邻帧不再共线，
    故必须用自身航向而非弦方向，否则宽度标注会落到错误的短边。
    """
    ux, uy = 0.0, 1.0
    if heading is not None:
        ux, uy = math.cos(heading), math.sin(heading)
    elif frame1 is not None:
        dx, dy = frame1[0] - frame0[0], frame1[1] - frame0[1]
        dl = math.hypot(dx, dy)
        if dl > 1e-6:
            ux, uy = dx / dl, dy / dl
    pts = list(trailer_geom.exterior.coords)[:4]
    half_len = max(math.hypot(pts[i][0] - pts[(i + 1) % 4][0],
                              pts[i][1] - pts[(i + 1) % 4][1])
                  for i in range(4)) / 2.0
    c = trailer_geom.centroid
    return (c.x + ux * (half_len + 0.5), c.y + uy * (half_len + 0.5))


def _build_classic(res: SweepScenarioResult, figsize):
    """原 CAD 标注图，保留半径、车货尺寸和液压转向轴标注。"""
    fig = Figure(figsize=figsize)
    FigureCanvasAgg(fig)
    ax = fig.subplots()
    ax.set_facecolor("white")
    scene = getattr(res, "scene", "arc")
    metrics = res.metrics
    direction = metrics.get("turn_direction")
    frames = spaced_vehicle_frames(res)

    show_overrun = _draw_overrun(ax, res.vehicle_overrun)
    show_overrun = _draw_overrun(ax, res.cargo_overrun) or show_overrun
    worst_body = max(("vehicle", "cargo"), key=lambda body: metrics.get(f"{body}_depth", 0))
    depth_point = metrics.get(f"{worst_body}_depth_point")
    if depth_point is not None:
        ax.plot(*depth_point, marker="o", markerfacecolor="none", markeredgecolor=OVERRUN_COLOR,
                markersize=7, markeredgewidth=1.2, zorder=6)
    # Layer 1: 扫掠包络 —— 蓝色细虚线（构造/测量几何）
    if res.swept is not None:
        for ring in _iter_geometries(res.swept):
            _plot_ring(ax, ring, SWEPT_COLOR, 0.9, ls=(0, (5, 3)))

    # Layer 2: 道路边界 —— 黑色粗实线（主结构）
    if res.road is not None:
        for ring in _iter_geometries(res.road):
            _plot_ring(ax, ring, ROAD_COLOR, 1.9)

    # Layer 3: 抽帧车辆轮廓 —— 挂车/牵引车蓝色中实线；货物绿色细线
    #           （无论超宽与否都单独画出货物轮廓，直观反映车货相对关系）
    for frame in frames:
        _x, _y, _, trailer_geom, cargo_geom = frame[:5]
        axle_geoms = frame[5] if res.hydraulic and len(frame) > 5 else None
        wheel_axles = mechanical_axles(frame, metrics)
        _draw_tractor(ax, display_tractor(frame, metrics, wheel_axles), VEHICLE_COLOR)
        # 挂车车板
        _plot_ring(ax, list(trailer_geom.exterior.coords), VEHICLE_COLOR, 1.1)
        if axle_geoms:
            _draw_deck_structure(ax, frame, "#768b9d")
        if res.full_trailer:
            _draw_full_trailer(ax, frame)
        elif not res.hydraulic:
            _draw_semitrailer_kingpin(ax, frame, VEHICLE_COLOR)
        # 液压车轴线层（仅当此帧携带 axle_geoms）
        if axle_geoms and axle_geoms.get("axles"):
            _plot_hydraulic_axles(ax, axle_geoms)
        elif not res.hydraulic:
            _plot_mechanical_axles(ax, frame, metrics, wheel_axles)
        # 货物轮廓（始终显示）
        _plot_ring(ax, list(cargo_geom.exterior.coords), CARGO_COLOR, 1.2)
        ax.plot([_x], [_y], "o", color=VEHICLE_COLOR, markersize=3, zorder=4)

    # —— 车辆/货物尺寸标注：沿“入弯前第一辆车”的外沿画 CAD 长/宽尺寸线 ——
    if frames:
        _first = frames[0]       # 第一辆车 = 入弯前的初始轮廓
        _fg = _first[2].geoms if _first[2].geom_type == "MultiPolygon" else [_first[2]]
        if len(_fg) >= 2:
            # 机械车：以牵引车形心为“车头”锚点，宽度标注落在车尾侧、避开车头
            rear_anchor = (_fg[-1].centroid.x, _fg[-1].centroid.y)
        else:
            # 液压车（无车头图形）：用该帧自身航向 psi 合成车头前端锚点，宽度线落向车尾
            _nf = frames[1] if len(frames) > 1 else None
            _psi = (_first[5].get("psi")
                    if len(_first) > 5 and _first[5] else None)
            rear_anchor = _hydraulic_front_anchor(_first[3], _first, _nf,
                                                 heading=_psi)
        _annotate_rect_dims(ax, _first[3], "车", 3.2, color=DIM_COLOR,
                            rear_anchor=rear_anchor)
        _annotate_rect_dims(ax, _first[4], "货", 6.6, color=DIM_COLOR,
                            text_off=1.9, rear_anchor=rear_anchor)

    # Layer 4: 转弯圆心红色十字 + 扫掠半径 / 道路曲线半径 标注（数字无单位，统一为 m）
    # 转弯圆心与仿真转角均由计算层给出，渲染层不再硬编码 (0,0)、也不再跨模块
    # 引用 passability 的私有常量（_TURN_DEG / _RA_TURN_DEG）
    _ctr = metrics.get("turn_center") or (0.0, 0.0)
    center = (float(_ctr[0]), float(_ctr[1]))
    _crosshair(ax, center[0], center[1])
    turn_deg = float(metrics.get("turn_deg") or (140.0 if scene == "arc" else 90.0))
    r_o = float(metrics.get("R_o", 0.0) or 0.0)
    r_i = float(metrics.get("R_i", 0.0) or 0.0)
    # 扫掠曲线 = 外/内两条半径圆弧 R_o / R_i，用灰色（区别于深蓝标注线）。
    # 圆弧弯道：道路即整条弯曲带，构造圆弧完整铺满；直角弯道：道路为 L 形带，
    # 扫掠内弧 R_m 会在中段伸进内角空腔而越出路面，故按道路 footprint 裁剪，
    # 使扫掠曲线只落在弯道（道路带）内。
    clip_road = (res.road.buffer(-_SWEPT_ARC_INSET)
                 if (scene == "right_angle" and res.road is not None
                     and not res.road.is_empty) else None)
    if r_o > 0.5:
        _draw_radius_arc(ax, center, r_o, turn_deg, color=SWEPT_ARC_COLOR, road=clip_road)
    if r_i > 0.5:
        _draw_radius_arc(ax, center, r_i, turn_deg, color=SWEPT_ARC_COLOR, road=clip_road)

    # —— 货物前/后外侧扫空曲线（第六章公式；仅在货物外伸时绘制）——
    #    不再标注"货物内扫空 r_s"（用户要求：图面只保留前后外扫空曲线）
    cargo_swept = res.metrics.get("cargo_swept")
    cargo_arcs = scene == "arc" and isinstance(cargo_swept, dict) and cargo_swept.get("active")
    if cargo_arcs:
        for radius in dict.fromkeys((cargo_swept["R_sf"], cargo_swept["R_sa"])):
            if radius > 0.5 and radius >= r_o - 1e-9:
                _draw_radius_arc(ax, center, radius, turn_deg, color=CARGO_SWEPT_COLOR, ls=(0, (3, 2)))

    # —— 圆弧弯道：补画“弯道部分”道路曲线内/外缘半径（区别于整车扫掠半径）——
    if scene == "arc":
        road_outer = float(metrics.get("road_outer", 0.0) or 0.0)
        road_lane = float(metrics.get("road_lane", 0.0) or 0.0)
        road_inner = road_outer - road_lane

    # —— 液压车：锁死轴轴线延长线（指向转弯圆心）——
    #    液压锁止轴可画出通过瞬心的延长线。
    #    只为图上显示的姿态绘制延长线。
    for frame in frames:
        _locked_axle_axis_line(ax, frame, center)

    # —— 扫掠环带宽度标注 ——
    #    标注角取"最空"的径向方位，避免标注线与已画车辆轮廓重叠；
    #    全被车辆占住（窄路口 + 长车板）时不画该标注，改由结论框给出所需宽度。
    mid_ang = _band_angle_avoiding(frames, center,
                                   r_i, r_o, turn_deg)
    band_w = max(r_o - r_i, 0.0)
    if mid_ang is not None and r_i > 0.5 and r_o > 0.5 and band_w > 0:
        _draw_band_dimension(ax, center, r_i, r_o, mid_ang)

    # —— 直角弯：交角 + 弯道（内角导圆）半径 标注 ——
    #    路口角点由计算层给出（与车辆走行半径解耦）；缺省时退回 r_path 老口径。
    if scene != "arc":
        r_path = float(metrics.get("r_path", 0.0) or 0.0)
        _cp = metrics.get("corner_point") or (r_path, r_path)
        px, py = float(_cp[0]), float(_cp[1])
        if abs(turn_deg - 90.0) < 1e-6:
            eh = float(metrics.get("entry_width", 0.0) or 0.0) / 2.0
            xh = float(metrics.get("exit_width", 0.0) or 0.0) / 2.0
            # 交角：顶点锚在 L 形弯路的外角肘点（两条车道外缘线的交会点，
            # 即外角轴点），张角弧开口朝向弯道内侧，表示入口/出口两直道
            # 在转角处的夹角（区别于内角导圆那个"圆"）。
            _annotate_angle(ax, (px + eh, py + xh), 90.0, 4.5,
                            f"交角 {turn_deg:.0f}°", start_deg=180.0)
            # 弯道内半径：内角导圆的圆弧半径（圆心在内角顶点左下方）
            cr = float(metrics.get("corner_radius", 0.0) or 0.0)
            if cr > 1e-9:
                cxx, cyy = px - eh - cr, py - xh - cr
                ax.add_patch(Arc((cxx, cyy), 2 * cr, 2 * cr,
                                 theta1=0.0, theta2=90.0,
                                 color=DIM_COLOR, linewidth=0.9,
                                 linestyle=(0, (6, 2)), zorder=3))
                a = math.radians(45.0)
                ex = cxx + cr * math.cos(a)
                ey = cyy + cr * math.sin(a)
                # 标注放在**路面之外**：内角导圆的圆心位于 L 形被切掉的内角空腔里，
                # 故把文字沿 45° 收到弧线内侧（空腔内）再引出，避免像原先取
                # cr+2.4 那样正好落在内角顶点、压住路面转角。半径过小时保底留出余量。
                lab_r = max(cr - 2.6, 0.35 * cr, 0.4)
                lx = cxx + lab_r * math.cos(a)
                ly = cyy + lab_r * math.sin(a)
                ax.plot([lx, ex], [ly, ey], color=DIM_COLOR, linewidth=0.7, zorder=3)
                ax.text(lx, ly, f"内角半径 = {cr:.2f}", color=TEXT_COLOR, fontsize=9,
                        ha="center", va="center", family="Microsoft YaHei",
                        bbox=dict(facecolor="white", edgecolor="none", pad=1.2),
                        zorder=4)
        else:
            # 非正交交角：绕转弯圆心标一段“入口→出口”的转角弧
            r_ang = (min(r_i, r_path) * 0.5 if r_i > 0.5 else r_path * 0.5)
            _annotate_angle(ax, center, turn_deg, max(r_ang, 1.5),
                            f"交角 {turn_deg:.0f}°", start_deg=90.0)

    # Layer 5: 检验结论 + 图例（左下角）
    vc = verdict_color(res.verdict)
    info_lines = [f"检验结论：{res.verdict}" + (f"（{direction}）" if direction else "")]
    if selection := trajectory_label(metrics, scene):
        info_lines.append(selection)
    if res.hydraulic:
        info_lines.append(f"液压{metrics.get('coupling_mode', '')} · {HYDRAULIC_SCOPE}")
    if scene == "arc":
        info_lines.append(f"判定依据：{metrics.get('method', '验算法')}")
        if metrics.get("lookup") == "pass":
            info_lines.append("查表宽度条件：满足")
        else:
            for label, key, available, check in (
                ("通道宽度", "turn_channel_w", "road_width", "turn_channel_ok"),
                ("扫空宽度", "W_swept", "transverse_space_w", "swept_width_ok"),
            ):
                info_lines.append(f"{label} {metrics.get(key, 0):.2f} / {metrics.get(available, 0):.2f} m"
                                  f"（{'满足' if metrics.get(check) else '不满足'}）")
        info_lines.append(f"内缘 / 外缘净空 {metrics.get('clearance_inner', 0):.2f} / "
                          f"{metrics.get('clearance_outer', 0):.2f} m，要求 ≥ {metrics.get('sigma', 0):.2f} m")
        if not metrics.get("steering_ok", True):
            info_lines.append("所需转角超过挂车限值")
        if metrics.get("sim_unstable"):
            info_lines.append("超出稳态圆周校核范围")
    elif "entry_width" in metrics:
        widths = (("物理区 / 左转处净宽", "section_net_w", "lturn_net_w") if direction == "左转"
                  else ("入口 / 出口净宽", "entry_net_w", "exit_net_w"))
        title, first, second = widths
        info_lines.append(f"{title} {metrics[first]:.2f} / {metrics[second]:.2f} m，"
                          f"要求 ≥ {metrics['required_w']:.2f} m")
        if metrics.get("split_error"):
            info_lines.append("扫掠越界校核未完成")
        else:
            prefix = "参数路面" if res.cad_road is not None else ""
            for label, key in (("车辆", "vehicle"), ("货物", "cargo")):
                info_lines.append(f"{prefix}{label}越界 {metrics[f'{key}_outside']:.3f} m²，"
                                  f"最大侵入 {depth_value(metrics[f'{key}_depth'])}")
    if res.cad_road is not None:
        info_lines.append(cad_summary(res))
    if warning := arc_sweep_warning(res):
        info_lines.append(warning)
    if clearance_color(res):
        info_lines.append(clearance_summary(res))
    if metrics.get("ok") is False:
        info_lines.append("横向稳定性不满足")
    info = "\n".join(info_lines)
    x = 0.985 if direction == "右转" else 0.015
    y = 0.97 if scene == "arc" else 0.03
    ax.text(x, y, info, transform=ax.transAxes, verticalalignment="top" if scene == "arc" else "bottom",
            horizontalalignment="right" if direction == "右转" else "left",
            multialignment="left", fontsize=9 if scene == "arc" and len(info_lines) >= 5 else 10,
            family="Microsoft YaHei",
            fontweight="bold", color=vc, linespacing=1.35,
            bbox=dict(facecolor="white", alpha=0.9, edgecolor=vc, linewidth=1.0,
                      boxstyle="round,pad=0.4"))

    handles = [
        Line2D([0], [0], color=ROAD_COLOR, lw=1.9, label="道路边界"),
        Line2D([0], [0], color=SWEPT_COLOR, lw=1.0, ls=(0, (5, 3)),
               label="板车及货物扫掠包络" if res.hydraulic else "扫掠包络 - 整车全程占道范围"),
        Line2D([0], [0], color=SWEPT_ARC_COLOR, lw=1.0,
               label=f"扫掠内 / 外半径 {r_i:.2f} / {r_o:.2f} m"),
    ]
    if show_overrun:
        handles.append(Patch(facecolor=OVERRUN_COLOR, alpha=0.28, label="扫掠越界区域"))
    if res.obstacle_checks:
        _draw_road_obstacles(ax, res)
        handles.append(Patch(fc="#fae7c5", ec="#9c6721", hatch="///", label="路内障碍"))
    if res.cad_road is not None:
        _draw_cad_road(ax, res.cad_road)
        handles.append(Line2D([0], [0], color="#21697b", ls="--", label="DXF 路面"))
    if depth_point is not None:
        handles.append(Line2D([0], [0], color=OVERRUN_COLOR, ls="none", marker="o",
                              markerfacecolor="none", label="最大侵入位置"))
    # 仅列入本图实际绘制的图元（货物扫空曲线仅在货物外伸时绘制；
    # 道路曲线内/外缘半径、交角构造线仅圆弧弯道绘制）
    if cargo_arcs:
        handles.append(Line2D([0], [0], color=CARGO_SWEPT_COLOR, lw=1.0,
                              ls=(0, (3, 2)),
                              label=f"货物前 / 后外扫空 {cargo_swept['R_sf']:.2f} / {cargo_swept['R_sa']:.2f} m"))
    handles += [
        Line2D([0], [0], color=VEHICLE_COLOR, lw=1.1, label="车辆轮廓（挂车 / 牵引车）"),
        Line2D([0], [0], color=CARGO_COLOR, lw=1.2, label="货物轮廓"),
    ]
    if res.full_trailer:
        handles.append(Line2D([0], [0], color="#94651d", lw=1.2, marker="o",
                              label="全挂牵引杆 / 铰接点"))
    elif res.hydraulic and any(len(f) > 5 and f[5] for f in frames):
        handles.append(Line2D([0], [0], color=VEHICLE_COLOR, lw=1.3,
                              label=("车头 / 鹅颈（示意）" if metrics.get("coupling_mode") == "半挂"
                                     else "液压车牵引车 / 牵引杆（示意）")))
        handles.append(Line2D([0], [0], color="#4b6074", lw=1.1,
                              label="液压车轴线/转向轮（δ 朝瞬心）"))
        handles.append(Line2D([0], [0], color=AXLE_COLOR, lw=0.9, ls=(0, (7, 3)),
                              label="锁死轴轴线延长线（指向转弯圆心）"))
    if not res.hydraulic and frames:
        track_note = "（前轮距按车宽示意）" if metrics.get("tractor_front_track") is None else ""
        handles.append(Line2D([0], [0], color=AXLE_COLOR, lw=1., label=f"参考轴与轮向{track_note}"))
    if metrics.get("kingpin_setback"):
        handles.append(Line2D([0], [0], marker="o", mfc="white", mec=VEHICLE_COLOR, ls="none",
                              label=f"牵引销退距 {metrics['kingpin_setback']:+.3f} m"))
    if scene == "arc":
        handles.append(Line2D([0], [0], color=ROAD_COLOR, lw=1.2,
                              label=f"道路内 / 外缘半径 {road_inner:.2f} / {road_outer:.2f} m"))
    else:
        handles.append(Line2D([0], [0], color=DIM_COLOR, lw=0.9, ls=(0, (6, 2)),
                              label="交角 / 内角半径 构造线"))
    handles.append(Line2D([0], [0], color=ROAD_CENTER_COLOR, ls=":", label="道路中心线"))
    if len(res.travel_path) > 1:
        handles.append(travel_path_legend(res))
    handles += [
        Line2D([0], [0], color=CENTER_COLOR, ls='none', marker='+', markersize=8,
               label="转弯圆心（车辆绕其转弯）"),
        Line2D([0], [0], color=DIM_COLOR, lw=1.0, ls="-",
               label=f"几何扫掠宽度 R_o−R_i = {band_w:.2f} m"),
    ]
    from matplotlib.font_manager import FontProperties
    ax.legend(handles=handles, loc="upper center", bbox_to_anchor=(0.5, -0.085), ncol=3,
              framealpha=0.94, edgecolor="#444444", labelspacing=0.45,
              prop=dict(family="Microsoft YaHei", size=8),
              title=towing_size_label(metrics) if "drawbar_length" in metrics else None,
              title_fontproperties=FontProperties(family="Microsoft YaHei", size=9))

    minx, maxx, miny, maxy = _view_extents(ax, res.road, res.swept,
                                           *(vehicle_footprint(frame, metrics) for frame in frames))
    xpad = max((maxx - minx) * 0.12, 2.0)
    ypad = max((maxy - miny) * 0.12, 2.0)
    ax.set_xlim(minx - xpad, maxx + xpad)
    ax.set_ylim(miny - ypad, maxy + ypad)
    if direction == "右转":
        # 仿真以左弯为标准坐标，右弯示意镜像显示，横轴刻度同步映射。
        from matplotlib.ticker import FuncFormatter
        pivot_x = metrics["corner_point"][0]
        ax.invert_xaxis()
        ax.xaxis.set_major_formatter(FuncFormatter(lambda x, _pos: f"{2 * pivot_x - x:g}"))
    ax.set_aspect("equal", "box")
    for spine in ax.spines.values():
        spine.set_color(SPINE_COLOR)
        spine.set_linewidth(0.8)
    ax.tick_params(colors=SPINE_COLOR, labelsize=8, length=3)
    ax.grid(False)
    ax.set_title("大件运输弯道扫掠通过性检验图", fontsize=13,
                 family="Microsoft YaHei", color="#000000")
    ax.set_xlabel("X (m)", fontsize=10, color="#666666")
    ax.set_ylabel("Y (m)", fontsize=10, color="#666666")
    _draw_road_centerline(ax, res)
    _draw_travel_direction(ax, res)
    return fig, ax


_OV_INK = "#19334f"
_OV_MUTED = "#526981"
_OV_ROAD = "#f4f6f8"
_OV_BORDER = "#718498"
_OV_SWEPT = "#d9e9f6"
_OV_SWEEP_EDGE = "#578cc3"
_OV_CARGO = "#146b5d"
_OV_TOLERANCE = "#967246"
_OV_FONT = "Microsoft YaHei"


def _draw_road_centerline(ax, res):
    m = res.metrics
    if res.scene != "arc" and (not res.travel_path or "corner_point" not in m):
        return
    angle = math.radians(m["turn_deg"])
    if res.scene == "arc":
        radius = m["r_centerline"]
        cx, cy = m["turn_center"]
        points = [(cx + radius, cy - 6)]
        points += [(cx + radius * math.cos(angle * i / 100),
                    cy + radius * math.sin(angle * i / 100)) for i in range(101)]
        points.append((points[-1][0] - 6 * math.sin(angle), points[-1][1] + 6 * math.cos(angle)))
    else:
        px, py = m["corner_point"]
        # 把走线两端投影到原道路中心线，偏移量变化时参照线保持在路中。
        dx, dy = -math.sin(angle), math.cos(angle)
        x, y = res.travel_path[-1]
        distance = (x - px) * dx + (y - py) * dy
        points = [(px, res.travel_path[0][1]), (px, py), (px + dx * distance, py + dy * distance)]
    ax.plot(*zip(*points), color=ROAD_CENTER_COLOR, lw=.85, ls=":", zorder=3,
            gid="road-centerline", label="道路中心线")


def _draw_tractor(ax, towing, color):
    if towing is None:
        return
    if "drawbar" in towing:
        hitch, rear = towing["drawbar"]
        ax.plot(*zip(hitch, rear), color=color, lw=1.1, zorder=8)
        first, second, tip = towing["fork"]
        ax.plot(*zip(first, tip, second), color=color, lw=1.05, zorder=8)
        ax.plot(*rear, "o", color=color, ms=2, zorder=9)
    for wheels in towing["axles"]:
        ax.plot(*zip(*(wheel.center for wheel in wheels)), color="#95a6b5", lw=.65, zorder=8)
    for rail in towing["rails"]:
        _draw_polygons(ax, rail, fc="#b6c3ce", ec=color, lw=.6, zorder=8)
    _draw_polygons(ax, towing["rear_crossmember"], fc="#b6c3ce", ec=color, lw=.6, zorder=8)
    _draw_polygons(ax, towing["ballast"], fc="#d8e2ea", ec=color, lw=.7, zorder=8)
    if "gooseneck" in towing:
        _draw_polygons(ax, towing["gooseneck"], fc="#dfbe80", ec="#94651d", lw=.8, zorder=9)
        ax.plot(*towing["kingpin"], "o", color="#94651d", ms=3, zorder=10)
    _draw_polygons(ax, towing["roof"], fc="#e6eef5", ec=color, lw=.45, zorder=10)
    _draw_polygons(ax, towing["bumper"], fc="#b6c3ce", ec=color, lw=.5, zorder=10)
    _draw_polygons(ax, towing["cab"], fc="#f8fbff", ec=color, lw=1.05, zorder=9)
    _draw_polygons(ax, towing["windshield"], fc="#8baac4", ec=color, lw=.5, zorder=10)
    for wheel in towing["wheels"]:
        _draw_polygons(ax, wheel, fc="#3f4d59", ec=color, lw=.45, zorder=10)


def _draw_deck_structure(ax, frame, color):
    deck, info = frame[3], frame[5]
    cx, cy = deck.centroid.coords[0]
    psi = info["psi"]
    points = list(deck.exterior.coords)
    lengths = [math.dist(a, b) for a, b in zip(points, points[1:])]
    length, width = max(lengths), min(lengths)
    for side in (-1, 1):
        offset = side * width * .37
        ends = [(cx + x * math.cos(psi) - offset * math.sin(psi),
                 cy + x * math.sin(psi) + offset * math.cos(psi))
                for x in (-length / 2, length / 2)]
        ax.plot(*zip(*ends), color=color, lw=.55, zorder=6)


def _draw_full_trailer(ax, frame):
    info = frame[5]
    hitch, front, _ = info["full_trailer_joints"]
    _draw_polygons(ax, info["drawbar"], fc="#dfbe80", ec="#94651d", lw=.8, zorder=8)
    ax.plot(*zip(hitch, front), color="#94651d", marker="o", mfc="white",
            ms=4, lw=.8, zorder=9)


def _draw_semitrailer_kingpin(ax, frame, color):
    x, y = semitrailer_kingpin(frame)
    ax.plot(x, y, marker="o", ms=4, mfc="white", mec=color, mew=1., zorder=12)


def draw_overview_pose(ax, frame, hydraulic, *, wheel_axles=(), metrics=None):
    """画出一个仿真姿态，并返回可在回放中替换的图元。"""
    patch_start, line_start = len(ax.patches), len(ax.lines)
    _, _, body, deck, cargo = frame[:5]
    _draw_polygons(ax, deck, facecolor="white", edgecolor=_OV_INK,
                   linewidth=1.4, zorder=5)
    _draw_polygons(ax, cargo, facecolor="#e8f1ee", edgecolor=_OV_CARGO,
                   linewidth=.85, alpha=.46, zorder=6)
    metrics = metrics or {}
    _draw_tractor(ax, display_tractor(frame, metrics, wheel_axles), _OV_INK)
    if not hydraulic and body.geom_type == "MultiPolygon":
        if len(frame) > 5 and frame[5] and "full_trailer_joints" in frame[5]:
            _draw_full_trailer(ax, frame)
        else:
            _draw_semitrailer_kingpin(ax, frame, _OV_INK)
        _plot_mechanical_axles(ax, frame, metrics, wheel_axles)
    if hydraulic and len(frame) > 5 and frame[5]:
        _draw_deck_structure(ax, frame, "#768b9d")
        _plot_hydraulic_axles(ax, frame[5], zorder=7)
    return [*ax.patches[patch_start:], *ax.lines[line_start:]]


def _draw_travel_direction(ax, res):
    path = res.travel_path
    if len(path) < 2:
        return
    xs, ys = zip(*path)
    ax.plot(xs, ys, color=TRAVEL_PATH_COLOR, lw=1.8, zorder=4.5, gid="travel-path")
    for fraction in (0.14, 0.48, 0.84):
        end = min(len(path) - 1, max(1, round(fraction * (len(path) - 1))))
        # 箭头沿相邻帧切向放置，避免用长弦切过转弯轨迹。
        dx, dy = (a - b for a, b in zip(path[end], path[end - 1]))
        angle = math.degrees(math.atan2(dy, -dx if ax.xaxis_inverted() else dx))
        ax.plot(*path[end], marker=(3, 0, angle - 90), ms=10, color=TRAVEL_PATH_COLOR,
                zorder=4.6)


def _playback_note(fig, label, color, y=.30):
    fig.text(.945, y, label, ha="right", va="center",
             color=color, fontsize=13, family=_OV_FONT)


def _overview_arc_clearance(fig, ax, res):
    m = res.metrics
    if m["sim_unstable"]:
        return
    side = min(("inner", "outer"), key=lambda edge: m[f"clearance_{edge}"])
    inner = side == "inner"
    swept_radius = m["R_i"] if inner else m["R_o"]
    road_radius = m["road_outer"] - (m["road_lane"] if inner else 0)
    center = m["turn_center"]
    turn = m["turn_deg"]
    angle = _band_angle_avoiding(res.playback_frames[:1], center, m["R_i"], m["R_o"], turn)
    angle = math.radians(angle if angle is not None else turn / 2)
    dx, dy = math.cos(angle), math.sin(angle)
    sweep = (center[0] + swept_radius * dx, center[1] + swept_radius * dy)
    road = (center[0] + road_radius * dx, center[1] + road_radius * dy)
    color = _OV_INK if m[f"{side}_clearance_ok"] else OVERRUN_COLOR
    ax.plot((sweep[0], road[0]), (sweep[1], road[1]), color=color, lw=2.2,
            marker="o", markersize=3.8, zorder=4, gid="steady-clearance-guide")
    edge = "内缘" if inner else "外缘"
    _playback_note(fig, f"● {edge}稳态净空 {m[f'clearance_{side}']:.3f} m"
                        f"  ·  要求 ≥ {m['sigma']:.2f} m", color)


def road_invasion(res):
    """返回回放标记的侵入点，优先定位超限的对象。"""
    m = res.metrics
    if m.get("split_error"):
        return None
    candidates = [(key, m[f"{key}_depth"], m[f"{key}_depth_point"], not m[f"split_{key}_ok"])
                  for key in ("vehicle", "cargo") if m.get(f"{key}_depth_point") is not None]
    return max(candidates, key=lambda item: (item[3], item[1]), default=None)


def _overview_road_invasion(fig, ax, res):
    m = res.metrics
    handles = []
    for key, overrun in (("vehicle", res.vehicle_overrun), ("cargo", res.cargo_overrun)):
        ok = m[f"split_{key}_ok"]
        hatch = "..." if ok else "////"
        color = _OV_TOLERANCE if ok else OVERRUN_COLOR
        fill = "#faeddb" if ok else "#fae0e0"
        if _draw_polygons(ax, overrun, facecolor=fill, edgecolor=color,
                          hatch=hatch, linewidth=1.1, zorder=9 if ok else 10):
            handle_label = "容差内侵入" if ok else "超限区域"
            if not any(handle.get_label() == handle_label for handle in handles):
                handles.append(Patch(fc=fill, ec=color, hatch=hatch, label=handle_label))
    contact = road_invasion(res)
    if contact is not None:
        key, depth, point, failed = contact
        label = "车辆" if key == "vehicle" else "货物"
        color = OVERRUN_COLOR if failed else _OV_TOLERANCE
        ax.plot(*point, marker="D" if failed else "o", mfc="white", mec=color,
                ms=6, mew=1.5, zorder=11)
        suffix = "" if failed else "（容差内）"
        marker = "◇" if failed else "○"
        source = "参数路面" if res.cad_road is not None else ""
        _playback_note(fig, f"{marker} {source}{label}最大侵入 {depth_value(depth)}{suffix}", color)
    return handles


def _overview_footer(fig, res):
    m = res.metrics
    if res.scene == "arc":
        width_label = "通道宽度（参考）" if m["lookup"] == "pass" else "转弯通道宽度"
        width_value = f"{m['turn_channel_w']:.3f} m"
        if m["sim_unstable"]:
            detail_label, detail_value = "轨迹校核", "超出铰接模型适用范围"
        elif not m["steering_ok"]:
            detail_label, detail_value = "挂车转向", "所需转角超限"
        else:
            detail_label = "最小稳态横向净空"
            detail_value = f"{min(m['clearance_inner'], m['clearance_outer']):.3f} m"
    else:
        width_label, width_value = "所需净宽", f"{m['required_w']:.3f} m"
        keys = ("section_net_w", "lturn_net_w") if m["turn_direction"] == "左转" else (
            "entry_net_w", "exit_net_w")
        detail_label, detail_value = "最小可用净宽", f"{min(m[key] for key in keys):.3f} m"
    gap = m["vertical_clearance_gap"]
    color = clearance_color(res, _OV_INK)
    if m.get("pending_reason"):
        fig.text(.055, .005, m["pending_reason"], va="bottom", color=color, fontsize=9.5, family=_OV_FONT)
    for x, label, value in ((0.055, width_label, width_value),
                            (0.34, detail_label, detail_value)):
        fig.text(x, 0.133, label, va="top", color=_OV_MUTED, fontsize=11, family=_OV_FONT)
        fig.text(x, 0.087, value, va="top", color=_OV_INK, fontsize=14 if m.get("pending_reason") else 16,
                 family=_OV_FONT, weight="bold")
    if gap is None:
        fig.text(0.68, 0.133, "顶部净空", va="top", color=_OV_MUTED, fontsize=11, family=_OV_FONT)
        fig.text(0.68, 0.087, m["vertical_clearance_status"], va="top", color=color,
                 fontsize=16, family=_OV_FONT, weight="bold")
    else:
        total = m["total_height"]
        section = fig.add_axes((0.60, 0.048, 0.06, 0.078), xlim=(0, 1), ylim=(0, 1))
        section.axis("off")
        section.fill_between((0.17, 0.83), 0.09, 0.60, fc=_OV_SWEPT, ec=_OV_SWEEP_EDGE)
        section.plot((0.02, 0.98), (0.07, 0.07), color=_OV_BORDER, lw=1.4)
        roof = 0.90 if gap > 0 else 0.60 if gap == 0 else 0.47
        section.plot((0.02, 0.98), (roof, roof), color=_OV_BORDER, lw=1.4, zorder=4)
        if gap < 0:
            section.fill_between((0.17, 0.83), roof, 0.60, fc="#fae0e0", ec=color,
                                 hatch="///", zorder=3)
        elif gap > 0:
            section.annotate("", (0.50, roof), (0.50, 0.61),
                             arrowprops=dict(arrowstyle="<->", color=color, shrinkA=0, shrinkB=0))
        gap_name = "顶部间隙" if m.get("tractor_height") else "货顶间隙"
        fig.text(0.68, 0.14, f"{gap_name} · {m['vertical_clearance_status']}",
                 color=color, va="top", fontsize=10, family=_OV_FONT)
        fig.text(0.68, 0.10, f"{gap:.3f} m", va="top", color=color, fontsize=14,
                 family=_OV_FONT, weight="bold")
        height_name = "总高" if m.get("tractor_height") else "货顶"
        fig.text(0.68, 0.047, f"净空 {total + gap:.3f} m / {height_name} {total:.3f} m",
                 color=_OV_MUTED, va="top", fontsize=9.5, family=_OV_FONT)


def update_playback_scale(ax, previous=None):
    """Keep the displayed scale bar in metres when the map limits change."""
    left, right = ax.get_xlim()
    bottom, top = ax.get_ylim()
    span = max(abs(right - left), top - bottom)
    scale = next((length for length in (20, 10, 5, 2, 1) if length <= span / 5), .5)
    if previous is not None:
        if previous[0] == scale:
            return previous
        previous[1].remove()
    fig = ax.figure
    bar = fig.add_artist(AnchoredSizeBar(
        ax.transData, scale, f"{scale:g} m", "center left",
        bbox_to_anchor=(.055, .30), bbox_transform=fig.transFigure,
        pad=0, borderpad=0, sep=4, frameon=False, color=_OV_INK,
        fontproperties=dict(family=_OV_FONT, size=12)))
    return scale, bar


def build_playback_figure(res, figsize=(12, 9), *, include_scale=True):
    """绘制静态道路和全程扫掠底图，供回放叠加当前姿态。"""
    fig = Figure(figsize=figsize, facecolor="white")
    ax = fig.add_axes((0.05, 0.35, 0.90, 0.435 if res.hydraulic else 0.482))
    ax.set_aspect("equal", "box")
    ax.set_axis_off()
    m = res.metrics
    scenario = "圆弧弯道" if res.scene == "arc" else f"直角弯道 · {m['turn_direction']}"
    scope = f"液压轴线板车 · {m.get('coupling_mode', '全挂')} · {HYDRAULIC_SCOPE}" if res.hydraulic else (
        "机械全挂 · 圆点标出尾钩与前转盘" if res.full_trailer else "机械半挂 · 圆点标出牵引销")
    if "drawbar_length" in m:
        scope += ("\n" if res.hydraulic else " · ") + towing_size_label(m)
    if m.get("kingpin_setback"):
        scope += f" · 退距 {m['kingpin_setback']:+.3f} m"
    fig.text(0.055, 0.966, f"{scenario}  /  扫掠回放", color=_OV_INK,
             family=_OV_FONT, fontsize=21, weight="bold", va="top")
    selection = turn_selection_label(m, res.scene)
    if selection:
        scope += f" · {selection}"
    fig.text(0.055, 0.881, scope, color=_OV_MUTED, family=_OV_FONT,
             fontsize=10.5 if res.hydraulic else 12, va="top")
    badge_color = verdict_color(res.verdict)
    fig.text(0.942, 0.945, res.verdict, color=badge_color, family=_OV_FONT, fontsize=16,
             weight="bold", ha="right", va="top",
             bbox=dict(boxstyle="round,pad=.43", fc="#f3f6fa", ec="none"))

    _draw_polygons(ax, res.road, facecolor=_OV_ROAD, edgecolor="none", zorder=1)
    _draw_polygons(ax, res.swept, facecolor=_OV_SWEPT, edgecolor=_OV_SWEEP_EDGE,
                   linewidth=1.0, zorder=2)
    _draw_polygons(ax, res.road, facecolor="none", edgecolor=_OV_BORDER,
                   linewidth=1.4, zorder=3)
    handles = [
        Patch(fc=_OV_ROAD, ec=_OV_BORDER, label="道路边界"),
        Patch(fc=_OV_SWEPT, ec=_OV_SWEEP_EDGE,
              label="板车及货物扫掠" if res.hydraulic else "车货扫掠范围"),
        travel_path_legend(res),
    ]
    if _draw_polygons(ax, res.cargo_sweep, facecolor="none", edgecolor=_OV_CARGO,
                      linestyle="--", linewidth=1.3, zorder=4):
        handles.append(Line2D([0], [0], color=_OV_CARGO, ls="--", label="外伸货物扫掠"))
    if res.hydraulic:
        handles.append(Line2D([0], [0], color="#4b6074", lw=1.5, label="液压转向轮"))
        handles.append(Patch(fc="#f8fbff", ec=_OV_INK, label="牵引车（示意）"))
    else:
        handles.append(Patch(fc="#f8fbff", ec=_OV_INK, label="牵引车"))
        handles.append(Line2D([0], [0], color=AXLE_COLOR, lw=1.3, label="参考轴与轮向"))
        if res.full_trailer:
            handles.append(Line2D([0], [0], marker="o", color="#94651d", label="牵引杆 / 铰接点"))
        if res.playback_frames:
            centers = [frame[3].centroid.coords[0] for frame in res.playback_frames]
            deck_path, = ax.plot(*zip(*centers), color=_OV_CARGO, lw=1.05, ls="-.", zorder=4,
                                label="车板中心走线")
            handles.append(deck_path)
    _draw_road_centerline(ax, res)
    handles.append(Line2D([0], [0], color=ROAD_CENTER_COLOR, ls=":", label="道路中心线"))

    heads = [f[6] for f in res.playback_frames if len(f) > 6]
    x0, x1, y0, y1 = _extents(res.road, res.swept, *heads)
    pad = 0.06 * max(x1 - x0, y1 - y0)
    ax.set_xlim(x0 - pad, x1 + pad)
    ax.set_ylim(y0 - pad, y1 + pad)
    if m.get("turn_direction") == "右转":
        ax.invert_xaxis()
    _draw_travel_direction(ax, res)
    if m.get("split_error"):
        _playback_note(fig, "扫掠越界校核未完成", OVERRUN_COLOR)
    elif res.scene == "arc" and road_invasion(res) is None:
        _overview_arc_clearance(fig, ax, res)
    else:
        handles += _overview_road_invasion(fig, ax, res)
    if res.obstacle_checks:
        _draw_road_obstacles(ax, res)
        handles.append(Patch(fc="#fae7c5", ec="#9c6721", hatch="///", label="路内障碍"))
    if res.cad_road is not None:
        _draw_cad_road(ax, res.cad_road)
        handles.append(Line2D([0], [0], color="#21697b", ls="--", label="DXF 路面"))
        other_note = m.get("split_error") or res.scene == "arc" or road_invasion(res) is not None
        _playback_note(fig, cad_summary(res), _OV_INK if res.cad_road.ok else OVERRUN_COLOR,
                       y=.338 if other_note else .30)
    if include_scale:
        update_playback_scale(ax)
    # 窗口缩至 640 × 400 时，图例仍需在比例尺和底部指标之间放下两行。
    columns = max(4, math.ceil(len(handles) / 2))
    fig.legend(handles=handles, loc="upper left", bbox_to_anchor=(.055, .254),
               ncol=columns, frameon=False, prop={"family": _OV_FONT, "size": 40 / columns},
               handlelength=1.5, handletextpad=.5, borderaxespad=0, borderpad=0,
               labelspacing=.35, columnspacing=.85)
    fig.add_artist(Line2D([.055, .945], [.147, .147], transform=fig.transFigure,
                          color="#d5e0ed", lw=1.0))
    _overview_footer(fig, res)
    return fig, ax


def build_figure(res: SweepScenarioResult, figsize=(12, 10), *, style="classic"):
    """构建指定风格的 (fig, ax)，供预览和各导出入口共用。"""
    if style == "classic":
        return _build_classic(res, figsize)
    if style == "3d":
        return build_3d_figure(res, figsize)
    if style == "playback":
        fig, ax = build_playback_figure(res, figsize)
        if res.playback_frames:
            frame = res.playback_frames[0]
            draw_overview_pose(ax, frame, res.hydraulic, wheel_axles=mechanical_axles(frame, res.metrics),
                               metrics=res.metrics)
        return fig, ax
    raise ValueError(f"未知绘图风格：{style}")


def draw_sweep_view(res: SweepScenarioResult, out_path, dpi=PLOT_DPI,
                    figsize=(12, 10), *, style="classic"):
    """保存指定风格的扫掠图到路径或 PNG 二进制流。"""
    fig, _ = build_figure(res, figsize, style=style)
    try:
        if style == "classic":
            fig.tight_layout()
        fig.savefig(out_path, dpi=dpi, bbox_inches="tight" if style == "classic" else None)
    finally:
        fig.clear()
    return out_path
