"""Compare ordered field coordinates with a saved simulation reference line."""

import csv
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
import shapely
from shapely import STRtree

from .mechanical_wheels import tractor_forward
from .road_obstacles import displayed_x


_REFERENCE_LABELS = {
    "rear_axle": "牵引车后轴中心",
    "front_axle": "牵引车前轴中心",
    "front_left_wheel": "牵引车左前轮中心",
    "front_right_wheel": "牵引车右前轮中心",
    "deck_center": "车板中心",
}


def trajectory_reference_options(result):
    """Offer wheel centres only when the actual front track was entered."""
    if result.hydraulic:
        keys = ["deck_center"]
    else:
        keys = ["rear_axle"]
        if result.metrics.get("tractor_wheelbase"):
            keys.append("front_axle")
            if result.metrics.get("tractor_front_track"):
                keys.extend(("front_left_wheel", "front_right_wheel"))
        keys.append("deck_center")
    return {key: _REFERENCE_LABELS[key] for key in keys}


def load_trace_csv(path):
    """Read X/Y coordinates in metres from a UTF-8 CSV in travel order."""
    path = Path(path)
    if path.stat().st_size > 8_000_000:
        raise ValueError("轨迹文件须小于 8 MB。")
    points = []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.reader(stream, strict=True)
        columns = [name.strip().casefold() for name in next(reader, [])]
        if columns.count("x") != 1 or columns.count("y") != 1:
            raise ValueError("CSV 首行应各包含一个 X、Y 列，单位为米。")
        ix, iy = columns.index("x"), columns.index("y")
        for row in reader:
            if not row or all(not value.strip() for value in row):
                continue
            try:
                point = float(row[ix].strip()), float(row[iy].strip())
            except (IndexError, ValueError) as exc:
                raise ValueError(f"第 {reader.line_num} 行缺少有效的 X、Y 坐标。") from exc
            if not all(math.isfinite(value) and abs(value) <= 100_000 for value in point):
                raise ValueError(f"第 {reader.line_num} 行的坐标须为 ±100000 m 内的有限数值。")
            points.append(point)
            if len(points) > 20000:
                raise ValueError("一次最多比较 20000 个实测点。")
    if len(points) < 2:
        raise ValueError("请提供至少两个实测轨迹点。")
    return tuple(points)


def reference_trajectory(result, reference):
    """Reconstruct the requested reference in the coordinates printed on the drawing."""
    if reference not in _REFERENCE_LABELS:
        raise ValueError("未知的轨迹参考点。")
    if reference not in trajectory_reference_options(result):
        if result.hydraulic:
            raise ValueError("液压轴线板车当前以车板中心作为运动学参考。")
        raise ValueError("该参考点需要牵引车轴距，前轮中心还需要输入前轮轮距。")

    metrics = result.metrics
    wheel_side = {"front_left_wheel": 1, "front_right_wheel": -1}.get(reference, 0)
    lateral = wheel_side * (metrics.get("tractor_front_track") or 0.) / 2
    mirror = -1 if metrics.get("turn_direction") == "右转" else 1
    points = []
    for frame in result.playback_frames:
        if reference == "deck_center":
            x, y = frame[3].centroid.coords[0]
        else:
            x, y = frame[:2]
        x = displayed_x(x, metrics)
        if reference.startswith("front_"):
            # Both mechanical frame types store the tractor last and its first edge
            # runs rear to front. Reflect the heading before choosing vehicle left/right.
            ux, uy = tractor_forward(frame)
            ux *= mirror
            wheelbase = metrics["tractor_wheelbase"]
            x += wheelbase * ux - lateral * uy
            y += wheelbase * uy + lateral * ux
        points.append((x, y))
    return points


@dataclass(frozen=True)
class TrajectoryComparison:
    source: str
    reference_label: str
    reference: np.ndarray
    measured: np.ndarray
    projected: np.ndarray
    stations: np.ndarray
    errors: np.ndarray
    lateral: np.ndarray
    reference_length: float

    @property
    def worst(self):
        return int(self.errors.argmax())

    def statistics(self):
        from_station = float(self.stations.min())
        to_station = float(self.stations.max())
        return (
            ("参考点 / 实测点数", f"{self.reference_label} / {len(self.measured)}"),
            ("均方根距离 / 95% 分位", f"{np.sqrt(np.mean(self.errors**2)):.3f} / "
                                        f"{np.percentile(self.errors, 95):.3f} m"),
            ("最大距离 / 实测点序号", f"{self.errors[self.worst]:.3f} m / 第 {self.worst + 1} 点"),
            ("平均横向偏移", f"{self.lateral.mean():+.3f} m（左正右负）"),
            ("匹配桩位跨度", f"{from_station:.2f}–{to_station:.2f} m / "
                            f"全程 {self.reference_length:.2f} m"),
            ("跨度内最大点间缺口", f"{np.diff(np.sort(self.stations)).max():.2f} m"),
            ("相邻匹配桩位倒退次数", str(np.count_nonzero(np.diff(self.stations) < -1e-6))),
        )


def compare_trajectory(result, points, reference, source=""):
    """Project onto continuous segments rather than rounding to simulated frames."""
    line = np.asarray(reference_trajectory(result, reference), dtype=float).reshape(-1, 2)
    measured = np.asarray(points, dtype=float)
    if measured.ndim != 2 or measured.shape[1] != 2 or len(measured) < 2 or not np.isfinite(measured).all():
        raise ValueError("轨迹需要至少两个有限的 X、Y 点。")
    if not np.isfinite(line).all():
        raise ValueError("仿真轨迹含无效坐标。")
    vectors = np.diff(line, axis=0)
    lengths = np.linalg.norm(vectors, axis=1)
    usable = lengths > 1e-9
    if not usable.any():
        raise ValueError("仿真轨迹缺少可比较的有效线段。")
    starts = line[:-1][usable]
    directions = vectors[usable] / lengths[usable, None]
    lengths = lengths[usable]
    station_start = np.cumsum(np.r_[0.0, lengths[:-1]])
    segments = shapely.linestrings(np.stack((starts, starts + directions * lengths[:, None]), axis=1))
    tree = STRtree(segments)
    rows, segment_ids = tree.query_nearest(shapely.points(measured))
    # At equidistant segments choose the earliest station deterministically.
    match = np.full(len(measured), len(segments), dtype=int)
    np.minimum.at(match, rows, segment_ids)
    relative = measured - starts[match]
    along = np.clip(np.sum(relative * directions[match], axis=1), 0.0, lengths[match])
    projected = starts[match] + along[:, None] * directions[match]
    errors = np.linalg.norm(measured - projected, axis=1)
    lateral = directions[match, 0] * relative[:, 1] - directions[match, 1] * relative[:, 0]
    return TrajectoryComparison(
        source, _REFERENCE_LABELS[reference],
        line, measured, projected, station_start[match] + along, errors, lateral, float(lengths.sum()))
