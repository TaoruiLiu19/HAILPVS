"""Plan view of a front-axle comparison with the radial measurement overlaid."""

from matplotlib.figure import Figure
from matplotlib.patches import Patch
from matplotlib.ticker import MaxNLocator

from app.core.mechanical_wheels import mechanical_axles
from .plot_geometry import polygon_patches, vehicle_footprint
from .sweep_view import draw_overview_pose


_FONT = "Microsoft YaHei"


def build_front_axle_figure(review, *, include_comparison=False, tire_sweep=None):
    figure = Figure(figsize=(9.6, 5.4), facecolor="white", layout="constrained")
    axes = figure.add_subplot()
    axes.set_axisbelow(True)
    axes.grid(color="#e9eff5", linewidth=.75)
    axes.set_aspect("equal", adjustable="box")
    for name in ("top", "right"):
        axes.spines[name].set_visible(False)
    for name in ("bottom", "left"):
        axes.spines[name].set_color("#a9bacb")
    axes.tick_params(colors="#566a7d", labelsize=9)
    axes.set(xlabel="X (m)", ylabel="Y (m)")
    axes.xaxis.set_major_locator(MaxNLocator(8))
    axes.yaxis.set_major_locator(MaxNLocator(6))

    bend, measure = review.bend, review.measure
    for patch in polygon_patches(review.swept, facecolor="#e9f1fc", edgecolor="#91accd", lw=.9, zorder=1):
        axes.add_patch(patch)
    patches = [Patch(fc="#e9f1fc", ec="#91accd", label="车货扫掠")]
    if tire_sweep is not None:
        for patch in polygon_patches(tire_sweep.footprint, facecolor="#b9e4dc", edgecolor="#3b8f7e", lw=.65, zorder=2):
            axes.add_patch(patch)
        patches.append(Patch(fc="#b9e4dc", ec="#3b8f7e", label="轮胎外缘扫掠"))
    full = review.turntable_deg is not None
    axes.plot(*zip(*bend.front_path), color="#275ba5", lw=1.7, zorder=3, label=review.reference_label)
    if full:
        front_axle = [frame[5]["full_trailer_joints"][1] for frame in review.geometry]
        axes.plot(*zip(*front_axle), color="#94651d", lw=1.25, ls="-.", zorder=3, label="全挂前转盘中心")
    axes.plot(*zip(*(frame[3:5] for frame in bend.frames)), color="#187c66", lw=1.35,
              ls="--", zorder=3, label="全挂后轴中心" if full else "挂车有效轴中心")
    if review.fixed_offsets_m != (0., 0.):
        inside_label = ("后轴内侧固定点" if review.fixed_offsets_m is not None else
                        "全挂后轴内侧轮心" if full else "挂车内侧轮心")
        axes.plot(*zip(*measure.inside_path), color="#187c66", lw=1.05, zorder=3, label=inside_label)
    if tire_sweep is not None:
        section = tire_sweep.peak
        points, label = (section.inner, section.outer), "最大轮胎扫掠断面"
    else:
        points = measure.front_point, measure.inside_path[measure.frame]
        label = review.measure_label if full else "峰值量测线（含半轮距）"
    axes.plot(*zip(*points), color="#b34b34", marker="o", mfc="white", ms=4.5, lw=1.65, zorder=15, label=label)

    turn = "左转" if bend.turn_deg > 0 else "右转"
    reference = "参考半径" if full else "前轴半径"
    title = f"{review.title} · {turn} {abs(bend.turn_deg):g}° · {reference} {bend.radius:.3f} m"
    if include_comparison:
        title += (f"\n轮胎最大扫掠宽度 {tire_sweep.peak.width:.3f} m" if tire_sweep is not None else
                  f"\n{review.measure_label} {measure.meters:.3f} m")
        if full:
            title += f" · 转盘峰值 {review.turntable_max_deg:.2f}°"
            if review.turntable_limit_deg is not None:
                title += f" / 限位 {review.turntable_limit_deg:.2f}°"
        if review.published_m is not None:
            difference = (measure.meters - review.published_m) * 1000
            title += f" · {review.published_label} {review.published_m:.3f} m · 偏差 {difference:+.1f} mm"
    axes.set_title(title, loc="left", fontfamily=_FONT, color="#19334f", fontsize=12, pad=10)
    lines, _ = axes.get_legend_handles_labels()
    axes.legend(handles=[*patches, *lines],
                loc="best", framealpha=.95, edgecolor="#dce5ee", ncol=1,
                prop={"family": _FONT, "size": 9})
    return figure, axes


def show_front_axle_pose(axes, review, index, *, full_view, tire_sweep=None):
    frame = review.geometry[index]
    wheels = mechanical_axles(frame, review.wheel_metrics)
    artists = draw_overview_pose(axes, frame, False, wheel_axles=wheels, metrics=review.wheel_metrics)
    if review.fixed_offsets_m is not None:
        for point, color in ((review.bend.front_path[index], "#275ba5"), (review.measure.inside_path[index], "#187c66")):
            artists.extend(axes.plot(*point, marker="o", color=color, mfc="white", ms=5, zorder=14))
    if full_view:
        x0, y0, x1, y1 = review.swept.bounds
        if tire_sweep is not None:
            tx0, ty0, tx1, ty1 = tire_sweep.footprint.bounds
            x0, y0, x1, y1 = min(x0, tx0), min(y0, ty0), max(x1, tx1), max(y1, ty1)
    else:
        entry, leave = review.bend.turn_frames
        points = review.bend.front_path[entry:leave + 1]
        bx0, by0, bx1, by1 = vehicle_footprint(frame, review.wheel_metrics).bounds
        xs, ys = zip(*points)
        x0, y0, x1, y1 = min(min(xs), bx0), min(min(ys), by0), max(max(xs), bx1), max(max(ys), by1)
        if tire_sweep is not None:
            px, py = zip(tire_sweep.peak.inner, tire_sweep.peak.outer)
            x0, y0, x1, y1 = min(x0, *px), min(y0, *py), max(x1, *px), max(y1, *py)
        elif review.fixed_offsets_m is not None:
            px, py = zip(review.measure.front_point, review.measure.inside_path[review.measure.frame])
            x0, y0, x1, y1 = min(x0, *px), min(y0, *py), max(x1, *px), max(y1, *py)
    padding = max(1.4, .075 * max(x1 - x0, y1 - y0))
    axes.set_xlim(x0 - padding, x1 + padding)
    axes.set_ylim(y0 - padding, y1 + padding)
    return artists
