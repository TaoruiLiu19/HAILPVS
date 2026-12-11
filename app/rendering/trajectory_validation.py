"""Draw the field/reference overlay and deviation by simulated station."""

from matplotlib.figure import Figure
from matplotlib.ticker import MaxNLocator
from shapely.affinity import scale

from .plot_geometry import polygon_patches

_FONT = "Microsoft YaHei"
_BLUE = "#275d97"
_GREEN = "#147c6b"
_RED = "#bf473c"


def build_trajectory_figure(result, comparison, figsize=(8, 6)):
    fig = Figure(figsize=figsize, facecolor="white", layout="constrained")
    ax, residuals = fig.subplots(2, 1, gridspec_kw={"height_ratios": (3, 1)})
    road = result.road
    if result.metrics.get("turn_direction") == "右转":
        road = scale(road, xfact=-1, origin=(result.metrics["corner_point"][0], 0))
    for patch in polygon_patches(road, facecolor="#eef3f8", edgecolor="#9aafc5", linewidth=1):
        ax.add_patch(patch)
    if result.cad_road is not None:
        boundary = result.cad_road.boundary
        if result.metrics.get("turn_direction") == "右转":
            boundary = scale(boundary, xfact=-1, origin=(result.metrics["corner_point"][0], 0))
        for patch in polygon_patches(boundary, facecolor="none", edgecolor="#217b8e",
                                     linestyle="--", label="DXF 路面"):
            ax.add_patch(patch)
    ax.plot(*comparison.reference.T, linestyle="--", color=_BLUE, lw=1.5, label="仿真参考线")
    ax.plot(*comparison.measured.T, color=_GREEN, marker=".", ms=4, lw=1.15, label="实测轨迹")
    i = comparison.worst
    point, projection = comparison.measured[i], comparison.projected[i]
    ax.plot(*zip(point, projection), color=_RED, marker="o", ms=4, zorder=6, label="最大偏差")
    ax.set(aspect="equal", xlabel="X (m)", ylabel="Y (m)")
    ax.set_title(comparison.reference_label, loc="left", fontfamily=_FONT, fontsize=12)
    ax.legend(loc="best", prop={"family": _FONT, "size": 9}, framealpha=.95)

    residuals.scatter(comparison.stations, comparison.errors, color=_GREEN, s=13)
    residuals.scatter(comparison.stations[i], comparison.errors[i], color=_RED, s=24, zorder=3)
    residuals.set(xlim=(0, comparison.reference_length), ylim=(0, max(.01, comparison.errors[i] * 1.08)))
    residuals.set_xlabel("沿仿真参考线的桩位 (m)", fontfamily=_FONT)
    residuals.set_ylabel("点到线距离 (m)", fontfamily=_FONT)
    for axes in (ax, residuals):
        axes.spines[["top", "right"]].set_visible(False)
        axes.spines[["bottom", "left"]].set_color("#c2cedb")
        axes.tick_params(colors="#526780", labelsize=9)
        axes.xaxis.set_major_locator(MaxNLocator(7))
        axes.yaxis.set_major_locator(MaxNLocator(5))
        axes.grid(color="#e9eef5", linewidth=.7)
        axes.set_axisbelow(True)
    return fig
