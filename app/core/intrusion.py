"""Bound the largest point-to-road distance over a polygonal sweep overrun."""

from dataclasses import dataclass

import numpy as np
import shapely


# Maximum gap between the displayed witness and the upper bound in normal cases.
_PRECISION_M = .0005
_THRESHOLD_REFINEMENT_M = .00001
_ROUNDING_M = 1e-9
_MAX_SUBDIVISIONS = 32768


def _surfaces(geometry):
    if geometry.geom_type == "Polygon":
        if not geometry.is_empty:
            yield geometry
    else:
        for part in getattr(geometry, "geoms", ()):
            yield from _surfaces(part)


@dataclass(frozen=True)
class Intrusion:
    depth: float
    upper: float
    point: tuple[float, float] | None

    def within(self, limit):
        return self.upper <= limit + _ROUNDING_M


class RoadIntrusion:
    """Reuse a road boundary index across the vehicle, cargo and playback frames."""

    def __init__(self, road):
        self.road = road
        self._tree = None

    def _measure_triangles(self, triangles):
        samples = np.concatenate((triangles, triangles.mean(axis=1)[:, None, :]), axis=1)
        # Neighbouring triangles reuse vertices. Look up each distinct point once
        # and expand back to the original order, including witness tie-breaking.
        coords, inverse = np.unique(samples.reshape(-1, 2), axis=0, return_inverse=True)
        points = shapely.points(coords)
        nearest_indices = self._tree.nearest(points)
        nearest = self._tree.geometries[nearest_indices]
        distances = shapely.distance(points, nearest)[inverse].reshape(samples.shape[:2])
        witness = np.unravel_index(np.argmax(distances), distances.shape)

        # Distance to any single road segment is convex, so its maximum over
        # a triangle is attained at a vertex. The best of these segment bounds
        # still bounds distance to the entire road.
        grouped_points = points[inverse].reshape(samples.shape[:2])
        grouped_segments = nearest[inverse].reshape(samples.shape[:2])
        candidate_distances = shapely.distance(grouped_points[:, None, :3], grouped_segments[:, :, None])
        upper = candidate_distances.max(axis=2).min(axis=1)
        return float(distances[witness]), tuple(map(float, samples[witness])), upper

    def measure(self, outside, *, limit=None, depth_floor=0.):
        """Measure a witness and upper bound, allowing playback to stop below a known depth."""
        if outside is None or outside.is_empty:
            return Intrusion(0., 0., None)
        surfaces = list(_surfaces(outside))
        if not surfaces:
            return Intrusion(0., 0., None)
        triangles = shapely.get_parts(shapely.constrained_delaunay_triangles(surfaces))
        if len(triangles) == 0:
            raise ValueError("越界区域未能生成有效三角网。")
        if self._tree is None:
            xy, ring = shapely.get_coordinates(shapely.get_parts(self.road.boundary), return_index=True)
            keep = (ring[:-1] == ring[1:]) & (xy[:-1] != xy[1:]).any(axis=1)
            self._tree = shapely.STRtree(shapely.linestrings(np.stack((xy[:-1][keep], xy[1:][keep]), axis=1)))

        cells = shapely.get_coordinates(triangles).reshape(-1, 4, 2)[:, :3]
        depth, point = -1., None
        retained_upper = 0.
        subdivisions = 0
        while len(cells):
            measured, witness, upper = self._measure_triangles(cells)
            if measured > depth:
                depth, point = measured, witness
            cutoff = max(depth + _PRECISION_M, depth_floor)
            if limit is not None and depth <= limit:
                cutoff = min(cutoff, max(limit, depth + _THRESHOLD_REFINEMENT_M))
            refine = upper > cutoff + _ROUNDING_M
            retained_upper = max(retained_upper, float(upper[~refine].max(initial=0.)))
            if not refine.any():
                break
            cells = cells[refine]
            subdivisions += len(cells)
            if subdivisions > _MAX_SUBDIVISIONS:
                retained_upper = max(retained_upper, float(upper.max()))
                break
            # Bisect the longest edge to reduce each unresolved triangle.
            edges = np.roll(cells, -1, axis=1) - cells
            longest = np.argmax(np.sum(edges * edges, axis=2), axis=1)
            rows = np.arange(len(cells))
            a, b, c = (cells[rows, (longest + offset) % 3] for offset in range(3))
            mid = (a + b) / 2
            cells = np.concatenate((np.stack((a, mid, c), axis=1), np.stack((mid, b, c), axis=1)))
        return Intrusion(depth, max(depth, retained_upper), point)
