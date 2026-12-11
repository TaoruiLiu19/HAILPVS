"""Shared plan geometry for the tractor in bend drawings."""

import math

from shapely.geometry import Polygon

from .mechanical_wheels import _wheel_pair


def wheel_drawing_metrics(tractor, trailer, *, hydraulic=False, full=False):
    metrics = dict(tractor_axle_count=tractor.axle_count or (3 if hydraulic else 2),
                   tractor_wheel_columns=tractor.wheel_columns, tractor_wheelbase=tractor.wheelbase,
                   tractor_front_track=tractor.track_width, tractor_body_width=tractor.width,
                   trailer_axle_count=trailer.axle_count, trailer_track=trailer.track_width,
                   trailer_front_axle_count=trailer.front_axle_count, trailer_axle_spacing=trailer.axle_spacing,
                   trailer_column_count=trailer.column_count)
    if not hydraulic and not full and tractor.rear_overhang is None:
        metrics["tractor_display_length"] = tractor.length
    if not hydraulic and not full and trailer.kingpin_to_axle is None:
        metrics["trailer_axles_estimated"] = True
    return metrics


def paired_tire_rows(start, end, columns, max_width, heading_at):
    """Space dual-tire group centres uniformly across the reference axle."""
    track = math.dist(start, end)
    width = min(max_width, track / (2.8 * columns))
    half_pair = .55 * width
    pitch = (track - 2 * half_pair) / (columns - 1)
    for column in range(columns):
        fraction = (half_pair + column * pitch) / track
        x = start[0] + (end[0] - start[0]) * fraction
        y = start[1] + (end[1] - start[1]) * fraction
        yaw = heading_at(fraction)
        for offset in (-half_pair, half_pair):
            yield x - math.sin(yaw) * offset, y + math.cos(yaw) * offset, yaw, width


def tractor_drawing(rear, heading, length, width, count, columns, *, front=None, rear_axle=None,
                    front_curvature=0., wheelbase=0., ballast=False):
    """Draw a detailed cab and exactly count axles inside the supplied body length."""
    ux, uy = math.cos(heading), math.sin(heading)

    def moved(x, y=0.0):
        return rear[0] + x * ux - y * uy, rear[1] + x * uy + y * ux

    def polygon(points):
        return Polygon([moved(x, y) for x, y in points])

    def rectangle(cx, size, span, lateral=0.0):
        x, y = size / 2, span / 2
        return polygon(((cx-x, lateral-y), (cx+x, lateral-y), (cx+x, lateral+y), (cx-x, lateral+y)))

    half = width / 2
    cab_length = min(2.28, length * .4)
    back = length - cab_length
    bevel = min(.28, width * .12, cab_length * .2)
    cab = polygon(((back, -half), (length-bevel, -half), (length, -half+bevel),
                   (length, half-bevel), (length-bevel, half), (back, half)))
    glass_back = length - cab_length * .30
    glass_front = length - cab_length * .10
    windshield = polygon(((glass_back, -.82*half), (glass_front, -.64*half),
                          (glass_front, .64*half), (glass_back, .82*half)))
    axle_end = length * .82 if front is None else sum(
        (wheel.center[0] - rear[0]) * ux + (wheel.center[1] - rear[1]) * uy for wheel in front) / 2
    rear_start = min(length * .18, axle_end * .56)
    pitch = min(1.35, (axle_end - rear_start) / (count - .75))
    if rear_axle is not None:
        station = (rear_axle[0] - rear[0]) * ux + (rear_axle[1] - rear[1]) * uy
        rear_start = max(0., station - (count - 2) * pitch / 2)
    wheel_length = min(.9, length * .22, pitch * .90 if count > 2 else length)
    wheel_width = min(.32, width * .16)
    track = width - wheel_width
    axles = [front or _wheel_pair(moved(axle_end), heading, track)]
    axles.extend(_wheel_pair(moved(rear_start + (count - 2 - i) * pitch), heading, track)
                 for i in range(count - 1))
    tires = []
    for index, (left, right) in enumerate(axles):
        if columns == 1:
            tires.extend((*wheel.center, wheel.heading, wheel_width) for wheel in (left, right))
            continue
        axle_track = math.dist(left.center, right.center)
        curvature = front_curvature if index == 0 else 0.

        def yaw_at(fraction):
            lateral = (.5 - fraction) * axle_track
            return heading + math.atan2(wheelbase * curvature, 1 - lateral * curvature)

        tires.extend(paired_tire_rows(left.center, right.center, 2 * columns, wheel_width, yaw_at))
    wheels = []
    for x, y, yaw, tread in tires:
        c, s = math.cos(yaw), math.sin(yaw)
        wheels.append(Polygon([(x + a*c - b*s, y + a*s + b*c)
                               for a, b in ((-wheel_length/2, -tread/2), (wheel_length/2, -tread/2),
                                            (wheel_length/2, tread/2), (-wheel_length/2, tread/2))]))
    bar = min(.16, back)
    bumper = min(.12, cab_length * .12)
    return dict(outline=rectangle(length / 2, length, width), cab=cab, windshield=windshield,
                roof=rectangle(back + cab_length * .30, cab_length * .34, width * .70),
                bumper=rectangle(length - bumper / 2, bumper, width * .85),
                rails=[rectangle(back / 2, back, min(.15, width * .18), side * width * .23) for side in (-1, 1)],
                rear_crossmember=rectangle(bar / 2, bar, width * .56),
                ballast=rectangle(back * .55, back * .45, width * (.83 if ballast else .58)),
                axles=tuple(axles), tires=tires, wheels=wheels, heading=heading,
                wheel_length=wheel_length, wheel_width=wheel_width)
