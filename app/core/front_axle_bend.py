"""Low-speed semitrailer reconstruction for a prescribed front-axle path."""

from dataclasses import dataclass
import math

from .kinematics import advance_axle


@dataclass(frozen=True)
class FrontAxleBend:
    radius: float
    turn_deg: float
    front_path: list[tuple[float, float]]
    front_headings: list[float]
    front_stations: list[float]
    frames: list[tuple[float, float, float, float, float]]
    turn_frames: tuple[int, int]


@dataclass(frozen=True)
class RadialOfftracking:
    meters: float
    frame: int
    front_point: tuple[float, float]
    inside_path: list[tuple[float, float]]


def simulate_front_axle_bend(kin, radius, turn_deg, *, approach=6., departure=None, max_step=.05):
    """Follow a tangent–arc–tangent at the steering axle centre.

    Frames use the same (rear_x, rear_y, yaw, trailer_axle_x, trailer_axle_y)
    convention as the rear-axle-driven model. The arc centre is (0, 0).
    A positive angle turns left. This prescribed path is used for external
    comparisons and does not apply steering limits or roadway criteria.
    """
    if not all(math.isfinite(value) and value > 0 for value in (radius, max_step)):
        raise ValueError("前轴走行半径与采样步距须为有限正数。")
    if not math.isfinite(turn_deg) or not 0 < abs(turn_deg) < 180:
        raise ValueError("弯道转角绝对值须在 0° 与 180° 之间。")
    front_to_pin = kin.wheelbase - kin.fifth_wheel
    if departure is None:
        departure = 2 * (abs(front_to_pin) + kin.wheelbase + kin.loop_len)
    if not all(math.isfinite(value) and value >= 0 for value in (approach, departure)):
        raise ValueError("出入弯直道长度须为有限非负数。")

    sense = math.copysign(1., turn_deg)
    sweep = math.radians(turn_deg)
    step_limit = min(max_step, kin.wheelbase / 8, kin.loop_len / 8, radius / 16)
    phases = ((approach, 0.), (radius * abs(sweep), sweep), (departure, 0.))
    if step_limit == 0 or sum(length for length, _ in phases) / step_limit > 39997:
        raise ValueError("前轴规定走线采样超出最大步数，请核查弯道及车辆尺寸。")
    theta = psi = alpha = sense * math.pi / 2
    x, y = radius, -sense * approach
    front_path, front_headings, front_stations, frames, boundaries = [], [], [], [], []

    def record(station):
        ux, uy = math.cos(theta), math.sin(theta)
        front_path.append((x, y))
        front_headings.append(alpha)
        front_stations.append(station)
        frames.append((x - kin.wheelbase * ux, y - kin.wheelbase * uy, theta,
                       x - front_to_pin * ux - kin.loop_len * math.cos(psi),
                       y - front_to_pin * uy - kin.loop_len * math.sin(psi)))

    def rates(front_heading, tractor_heading, trailer_heading):
        # Per metre travelled by the front axle. Hitch velocity is along
        # the front tangent minus the rotational motion on the front-to-pin link.
        tractor_rate = math.sin(front_heading - tractor_heading) / kin.wheelbase
        rotation = front_to_pin * tractor_rate * math.cos(tractor_heading - trailer_heading)
        trailer_rate = (math.sin(front_heading - trailer_heading) - rotation) / kin.loop_len
        return tractor_rate, trailer_rate

    station = 0.
    record(station)
    for length, yaw in phases:
        if length == 0:
            boundaries.append(len(frames) - 1)
            continue
        steps = math.ceil(length / step_limit)
        distance, turn = length / steps, yaw / steps
        x0, y0, heading0 = x, y, alpha
        for i in range(steps):
            k1, p1 = rates(alpha, theta, psi)
            k2, p2 = rates(alpha + turn / 2, theta + k1 * distance / 2, psi + p1 * distance / 2)
            k3, p3 = rates(alpha + turn / 2, theta + k2 * distance / 2, psi + p2 * distance / 2)
            k4, p4 = rates(alpha + turn, theta + k3 * distance, psi + p3 * distance)
            theta += distance / 6 * (k1 + 2 * k2 + 2 * k3 + k4)
            psi += distance / 6 * (p1 + 2 * p2 + 2 * p3 + p4)
            x, y, alpha = advance_axle(x0, y0, heading0, distance * (i + 1), turn * (i + 1))
            record(station + distance * (i + 1))
        station += length
        boundaries.append(len(frames) - 1)
    return FrontAxleBend(radius, turn_deg, front_path, front_headings, front_stations,
                         frames, (boundaries[0], boundaries[1]))


def radial_offtracking(kin, bend):
    return measure_radial_offtracking(kin, bend).meters


def measure_radial_offtracking(kin, bend):
    """Estimate reference offtracking by the NCHRP 505 Appendix C convention."""
    sense = math.copysign(1., bend.turn_deg)
    half_track = kin.b.trailer.track_width / 2
    inside_path = []
    for rear_x, rear_y, theta, axle_x, axle_y in bend.frames:
        hitch_x = rear_x + kin.fifth_wheel * math.cos(theta)
        hitch_y = rear_y + kin.fifth_wheel * math.sin(theta)
        # A 90-degree rotation of the trailer's axle-to-hitch unit vector.
        x = axle_x - sense * half_track * (hitch_y - axle_y) / kin.loop_len
        y = axle_y + sense * half_track * (hitch_x - axle_x) / kin.loop_len
        inside_path.append((x, y))
    return measure_radial_gap(bend, inside_path, subtract=half_track)


def measure_radial_gap(bend, inside_path, *, subtract=0.):
    """Measure from the prescribed arc to the innermost saved point within its sector."""
    sense = math.copysign(1., bend.turn_deg)
    angle = abs(math.radians(bend.turn_deg))
    closest = math.inf
    peak = None
    for index, (x, y) in enumerate(inside_path):
        radial = math.hypot(x, y)
        if radial < closest and 0 <= math.atan2(sense * y, x) <= angle:
            closest, peak = radial, index
    if peak is None:
        raise ValueError("挂车内侧轮迹未进入量测圆弧范围。")
    x, y = inside_path[peak]
    bearing = math.atan2(y, x)
    front = bend.radius * math.cos(bearing), bend.radius * math.sin(bearing)
    return RadialOfftracking(bend.radius - closest - subtract, peak, front, inside_path)
