"""Stationary clearance intervals and bounded refinement of tested radius grids."""

import heapq


def _feasible_end(outside, inside, passes):
    """Return the feasible side of a monotone boundary, in either direction."""
    if passes(outside):
        return outside
    for _ in range(64):
        if abs(inside - outside) <= 1e-7:
            break
        middle = outside + (inside - outside) / 2
        if middle in (outside, inside):
            break
        if passes(middle):
            inside = middle
        else:
            outside = middle
    return inside


def steady_clearance_band(low, high, extents, min_inner, max_outer):
    """Intersect the monotone inner and outer radius requirements."""
    if low > high or extents(high)[1] < min_inner or extents(low)[0] > max_outer:
        return None
    first = _feasible_end(low, high, lambda radius: extents(radius)[1] >= min_inner)
    last = _feasible_end(high, low, lambda radius: extents(radius)[0] <= max_outer)
    return (first, last) if first <= last else None


def radius_gap_probes(anchors, *, limit=24, min_gap=.05):
    """Subdivide the largest remaining interval first, preferring the wider turn on ties."""
    gaps = []

    def add(low, high):
        if high - low > min_gap:
            heapq.heappush(gaps, (-round(high - low, 12), -high, low))

    ordered = sorted(set(anchors))
    for low, high in zip(ordered, ordered[1:]):
        add(low, high)
    for _ in range(limit):
        if not gaps:
            return
        _, negative_high, low = heapq.heappop(gaps)
        high = -negative_high
        radius = low + (high - low) / 2
        yield radius
        add(low, radius)
        add(radius, high)
