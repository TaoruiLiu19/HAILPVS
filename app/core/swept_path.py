"""Connect individual rigid bodies between saved poses to build swept areas."""
from __future__ import annotations

import numpy as np
import shapely
from shapely.ops import unary_union


def connect_sweep_poses(poses):
    """Fill gaps between adjacent polygon poses of one rigid component."""
    if len(poses) < 2:
        return poses
    # Repeated adjacent polygons are valid inputs to the per-pair convex hull.
    polygons = np.asarray(poses, dtype=object)
    pairs = shapely.multipolygons(np.column_stack((polygons[:-1], polygons[1:])))
    return shapely.convex_hull(pairs).tolist()


def polylist_to_multipoly(frames_geoms, simplify_tol=0.02):
    """把 [{x,y,geom}...] 逐帧滚动求并后合并。

    geom 为有效 Polygon/MultiPolygon（由 build_trajectory_geoms 保证）。
    """
    polys = []
    chunk = []
    for _x, _y, geom, *_rest in frames_geoms:
        if geom is None or geom.is_empty:
            continue
        chunk.append(geom)
        if len(chunk) >= 40:
            polys.append(unary_union(chunk))
            chunk = []
    if chunk:
        polys.append(unary_union(chunk))
    if not polys:
        return None
    merged = unary_union(polys)
    if simplify_tol and merged is not None and merged.geom_type in (
            "Polygon", "MultiPolygon") and hasattr(merged, "simplify"):
        merged = merged.simplify(simplify_tol)
    return merged


def vehicle_and_cargo_sweep(frames):
    """Return the vehicle and cargo areas for a semi-trailer or hydraulic platform."""
    decks, tractors, loads = [], [], []
    for _, _, envelope, deck, cargo, *_ in frames:
        decks.append(deck)
        loads.append(cargo)
        if envelope.geom_type == "MultiPolygon":
            tractors.append(envelope.geoms[-1])
    vehicle = unary_union(connect_sweep_poses(decks) + connect_sweep_poses(tractors))
    return vehicle, unary_union(connect_sweep_poses(loads))
