"""Bounds on excursions beyond the chords joining simulated poses."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SweepMargins:
    deck: float = 0.
    cargo: float = 0.
    tractor: float = 0.
    drawbar: float = 0.

    @property
    def vehicle(self):
        return max(self.deck, self.tractor, self.drawbar)


@dataclass(frozen=True)
class SamplingCheck:
    area_upper: float
    depth_upper: float
    ok: bool


def check_sampling_clearance(shape, observed_outside, observed_depth, measure, margin, area_limit, depth_limit):
    """Check the inter-pose bound only when the sampled envelope appears eligible."""
    if not margin or observed_outside.area > area_limit or not observed_depth.within(depth_limit):
        return None
    if observed_outside.is_empty and measure.road.boundary.distance(shape) >= margin:
        return SamplingCheck(0., 0., True)

    # Use round offsets; inflate the radius for the inscribed buffer segments.
    outer = shape.buffer(margin / math.cos(math.pi / 16), quad_segs=8)
    outside = outer.difference(measure.road)
    if outside.is_empty:
        return SamplingCheck(0., 0., True)
    # Distance to the road is 1-Lipschitz. A direct bounded-envelope measurement
    # can tighten this estimate where a near-parallel boundary is very close.
    depth_upper = observed_depth.upper + margin
    if depth_upper > depth_limit:
        depth_upper = min(depth_upper, measure.measure(outside, limit=depth_limit).upper)
    area_upper = outside.area
    return SamplingCheck(area_upper, depth_upper, area_upper <= area_limit and depth_upper <= depth_limit)


def _reach(length, width, longitudinal_offset=0.):
    return math.hypot(length / 2 + abs(longitudinal_offset), width / 2)


def _chord_error(step, translation_accel, yaw_rate, yaw_accel, reach):
    # The angular and centripetal contributions for a vertex are orthogonal.
    vertex_accel = translation_accel + reach * math.hypot(yaw_rate**2, yaw_accel)
    return step**2 * vertex_accel / 8


def hydraulic_sweep_margins(bundle, radius, delta_heading):
    """Exact circular sagitta of the furthest vertex in each rectangle."""
    sagitta_factor = 2 * math.sin(delta_heading / 4)**2

    def sagitta(body):
        vertex_radius = math.hypot(radius + body.width / 2, body.length / 2)
        return vertex_radius * sagitta_factor

    return SweepMargins(deck=sagitta(bundle.trailer), cargo=sagitta(bundle.cargo))


def mechanical_sweep_margins(kin, radius, max_step):
    """Bound the tractor and pin-referenced trailer along the towing-axle path."""
    k = 1 / radius
    hitch_speed = math.hypot(1, kin.fifth_wheel * k)
    hitch_accel = k * hitch_speed
    step = min(max_step, radius / 16, kin.loop_len / (8 * hitch_speed))
    yaw_rate = hitch_speed / kin.loop_len
    yaw_accel = (hitch_accel + hitch_speed * yaw_rate) / kin.loop_len

    def trailer_margin(body, offset):
        return _chord_error(step, hitch_accel, yaw_rate, yaw_accel,
                            _reach(body.length, body.width, offset))

    return SweepMargins(deck=trailer_margin(kin.b.trailer, kin.deck_offset_from_pin),
                        cargo=trailer_margin(kin.b.cargo, kin.cargo_offset_from_pin),
                        tractor=_chord_error(step, k, k, 0., _reach(
                            kin.tractor_body_length, kin.b.tractor.width, kin.tractor_body_offset)))


def full_trailer_sweep_margins(geometry, dimensions, radius, max_step):
    """Bound drawbar, trailer and towing corners for a constant-curvature phase."""
    k = 1 / radius
    d = geometry.drawbar_length
    step = min(max_step, radius / 16, d / 8, geometry.trailer_wheelbase / 8)
    hitch_speed = math.hypot(1, geometry.hitch_setback * k)
    hitch_accel = k * hitch_speed
    drawbar_rate = hitch_speed / d
    drawbar_accel = (hitch_accel + hitch_speed * drawbar_rate) / d
    front_accel = hitch_accel + d * math.hypot(drawbar_rate**2, drawbar_accel)
    trailer_rate = hitch_speed / geometry.trailer_wheelbase
    trailer_accel = (front_accel + hitch_speed * trailer_rate) / geometry.trailer_wheelbase
    deck_offset = dimensions.trailer_front_overhang - dimensions.trailer_length / 2
    tractor_offset = dimensions.towing_length / 2 - dimensions.towing_rear_overhang
    return SweepMargins(
        deck=_chord_error(step, front_accel, trailer_rate, trailer_accel,
                          _reach(dimensions.trailer_length, dimensions.trailer_width, deck_offset)),
        cargo=_chord_error(step, front_accel, trailer_rate, trailer_accel,
                           _reach(dimensions.cargo_length, dimensions.cargo_width, deck_offset + dimensions.cargo_offset)),
        tractor=_chord_error(step, k, k, 0., _reach(dimensions.towing_length, dimensions.towing_width, tractor_offset)),
        drawbar=_chord_error(step, hitch_accel, drawbar_rate, drawbar_accel, math.hypot(d, dimensions.drawbar_width / 2)),
    )
