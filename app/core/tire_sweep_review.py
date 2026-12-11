"""Radial sections of the effective rolling tyre strips in a prescribed bend."""

import csv
import math
from dataclasses import dataclass

import numpy as np
import shapely
from shapely.geometry import Point
from shapely.geometry.base import BaseGeometry

from .mechanical_wheels import mechanical_axles


@dataclass(frozen=True)
class TireSweepDimensions:
    towing_rear_track: float
    towing_front_width: float
    towing_rear_width: float
    trailer_front_width: float
    trailer_rear_width: float


@dataclass(frozen=True)
class TireSweepSection:
    bearing_deg: float
    inner: tuple[float, float]
    outer: tuple[float, float]

    @property
    def width(self):
        return math.dist(self.inner, self.outer)


@dataclass(frozen=True)
class TireSweepReview:
    footprint: BaseGeometry
    sections: list[TireSweepSection]
    peak_index: int

    @property
    def peak(self):
        return self.sections[self.peak_index]


def measure_full_trailer_tire_sweep(review, dimensions):
    """Use one effective tyre bank per side of each of the four axle groups."""
    front_track = review.wheel_metrics["tractor_front_track"]
    if front_track is None:
        raise ValueError("轮胎扫掠须在车型表单填写牵引车前轮轮距。")
    trailer_track = review.wheel_metrics["trailer_track"]
    tracks = (front_track, dimensions.towing_rear_track, trailer_track, trailer_track)
    widths = (dimensions.towing_front_width, dimensions.towing_rear_width,
              dimensions.trailer_front_width, dimensions.trailer_rear_width)
    for name, track, width in zip(("牵引车前轴", "牵引车后轴", "全挂前轴", "全挂后轴"), tracks, widths):
        if not math.isfinite(track) or not math.isfinite(width) or not 0 < width < track:
            raise ValueError(f"{name}的轮距须为有限正数，且单侧胎组宽度须小于轮距。")

    # At each pose, a bank occupies a transverse contact segment centred on its wheel centre.
    frames = [mechanical_axles(frame, review.wheel_metrics, towing_rear_track=dimensions.towing_rear_track)
              for frame in review.geometry]
    centers = np.asarray([[wheel.center for pair in frame for wheel in pair] for frame in frames])
    angles = np.asarray([[wheel.heading for pair in frame for wheel in pair] for frame in frames])
    half = np.repeat(widths, 2) / 2
    offsets = np.stack((-np.sin(angles), np.cos(angles)), axis=-1) * half[:, None]
    a, b = centers + offsets, centers - offsets
    strips = [_rolling_strip(left, right) for left, right in zip(a.swapaxes(0, 1), b.swapaxes(0, 1))]
    swept = shapely.union_all(strips)
    areas = [part for part in shapely.get_parts(swept) if part.geom_type == "Polygon"]
    return radial_tire_sections(shapely.union_all(areas), review.bend.turn_deg)


def _rolling_strip(left, right):
    ring = shapely.polygons(np.concatenate((left, right[::-1])))
    quads = np.stack((left[:-1], right[:-1], right[1:], left[1:]), axis=1)
    # A simple ring of consistently convex quads already describes their union.
    edges = np.roll(quads, -1, axis=1) - quads
    next_edges = np.roll(edges, -1, axis=1)
    turns = edges[..., 0] * next_edges[..., 1] - edges[..., 1] * next_edges[..., 0]
    if ring.is_valid and np.all(turns >= 0):
        return ring
    return shapely.union_all(shapely.convex_hull(shapely.multipoints(quads)))


def radial_tire_sections(footprint, turn_deg, *, max_angle_step_deg=.25):
    """Intersect radial rays with all exterior and interior boundaries of the sweep."""
    if not (0 < abs(turn_deg) < 180 and math.isfinite(max_angle_step_deg) and max_angle_step_deg > 0):
        raise ValueError("量测角域绝对值须在 0° 与 180° 之间，方位步长须为有限正数。")
    rings = shapely.get_rings(shapely.get_parts(footprint))
    vertices, ring = shapely.get_coordinates(rings, return_index=True)
    if not len(vertices):
        raise ValueError("当前走线没有可量测的轮胎扫掠面。")
    same_ring = ring[1:] == ring[:-1]
    edges = shapely.linestrings(np.stack((vertices[:-1][same_ring], vertices[1:][same_ring]), axis=1))
    sense = math.copysign(1., turn_deg)
    end = abs(math.radians(turn_deg))
    vertex_angles = np.arctan2(sense * vertices[:, 1], vertices[:, 0])
    bearings = np.unique(np.concatenate((np.linspace(0., end, math.ceil(abs(turn_deg) / max_angle_step_deg) + 1),
                                         vertex_angles[(0 < vertex_angles) & (vertex_angles < end)])))
    directions = np.column_stack((np.cos(bearings), sense * np.sin(bearings)))
    reach = float(np.hypot(*vertices.T).max()) + 1.
    rays = shapely.linestrings(np.stack((np.zeros_like(directions), reach * directions), axis=1))
    ray_ids, edge_ids = _radial_candidates(bearings, vertex_angles, same_ring)
    intersections = shapely.intersection(rays[ray_ids], edges[edge_ids])
    points, owners = shapely.get_coordinates(intersections, return_index=True)
    inner, outer = np.full(len(rays), np.inf), np.full(len(rays), -np.inf)
    radii = np.hypot(*points.T)
    np.minimum.at(inner, ray_ids[owners], radii)
    np.maximum.at(outer, ray_ids[owners], radii)
    if footprint.covers(Point(0, 0)):
        inner.fill(0.)
    valid = np.isfinite(outer)
    sections = [TireSweepSection(float(angle), tuple(direction * low), tuple(direction * high))
                for angle, direction, low, high in zip(np.degrees(sense * bearings[valid]), directions[valid],
                                                       inner[valid], outer[valid])]
    if not sections:
        raise ValueError("轮胎扫掠面未进入指定圆弧的量测角域。")
    return TireSweepReview(footprint, sections, max(range(len(sections)), key=lambda i: sections[i].width))


def _radial_candidates(bearings, vertex_angles, same_ring):
    """A straight edge can intersect only rays in the angular span of its endpoints."""
    a, b = vertex_angles[:-1][same_ring], vertex_angles[1:][same_ring]
    lower, upper = np.minimum(a, b), np.maximum(a, b)
    crosses_seam = upper - lower > math.pi
    first = np.searchsorted(bearings, np.where(crosses_seam, upper, lower) - 1e-12)
    end = np.searchsorted(bearings, np.where(crosses_seam, lower + math.tau, upper) + 1e-12, side="right")
    counts = end - first
    edge_ids = np.repeat(np.arange(len(a)), counts)
    starts = np.repeat(np.cumsum(counts) - counts, counts)
    ray_ids = first[edge_ids] + np.arange(len(edge_ids)) - starts
    return ray_ids, edge_ids


def save_tire_sweep_csv(result, path):
    with open(path, "w", encoding="utf-8-sig", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("bearing_deg", "inner_x_m", "inner_y_m", "outer_x_m", "outer_y_m", "width_m", "peak"))
        for i, section in enumerate(result.sections):
            values = (section.bearing_deg, *section.inner, *section.outer, section.width)
            writer.writerow([*(f"{value:.6f}" for value in values), int(i == result.peak_index)])
