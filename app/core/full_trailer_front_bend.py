"""Prescribed tractor front reference for a turntable drawbar full trailer."""

from dataclasses import dataclass
import math

from .front_axle_bend import FrontAxleBend
from .full_trailer import FullTrailerPose, full_trailer_axle_points
from .kinematics import advance_axle


@dataclass(frozen=True)
class FullTrailerFrontBend:
    bend: FrontAxleBend
    poses: list[FullTrailerPose]
    curvatures: list[float]


def simulate_full_trailer_front_bend(geometry, radius, turn_deg, *, outside_track=None,
                                     outside_reference_m=0., approach=6., departure=None, max_step=.05):
    """Drive a prescribed arc at the front axle centre or at a fixed lateral offset."""
    if not all(math.isfinite(value) and value > 0 for value in (radius, max_step)):
        raise ValueError("走行半径与采样步距须为有限正数。")
    if not math.isfinite(turn_deg) or not 0 < abs(turn_deg) < 180:
        raise ValueError("弯道转角绝对值须在 0° 与 180° 之间。")
    if outside_track is not None and (not math.isfinite(outside_track) or outside_track <= 0):
        raise ValueError("外侧前轮走线须提供有效的牵引车前轮轮距。")
    if not math.isfinite(outside_reference_m) or outside_reference_m < 0:
        raise ValueError("外侧参考点偏距须为有限非负数。")
    if outside_track is not None and outside_reference_m:
        raise ValueError("请在外侧前轮和轴线固定点中选择一种走线参考。")
    wheelbase = geometry.towing_wheelbase
    front_to_hitch = wheelbase + geometry.hitch_setback
    drawbar, trailer_wheelbase = geometry.drawbar_length, geometry.trailer_wheelbase
    if departure is None:
        departure = 2 * (front_to_hitch + drawbar + trailer_wheelbase)
    if not all(math.isfinite(value) and value >= 0 for value in (approach, departure)):
        raise ValueError("出入弯直道长度须为有限非负数。")

    sense = math.copysign(1., turn_deg)
    offset = -sense * (outside_reference_m or (outside_track or 0.) / 2)
    sweep = math.radians(turn_deg)
    phases = ((approach, 0.), (radius * abs(sweep), sweep), (departure, 0.))
    step_limit = min(max_step, radius / 16, wheelbase / 8, drawbar / 8, trailer_wheelbase / 8)
    if step_limit == 0 or sum(length for length, _ in phases) / step_limit > 39997:
        raise ValueError("全挂规定走线采样超出最大步数，请核查连接尺寸与走行半径。")

    alpha = sense * math.pi / 2
    headings = (alpha, alpha, alpha)
    x, y = radius, -sense * approach
    points, tangents, stations, poses, frames, curvatures, bounds = [], [], [], [], [], [], []

    def rates(tangent, theta, phi, psi):
        # Differentiate the reference-point offset and project the resulting hitch velocity.
        yaw = math.sin(tangent - theta) / wheelbase
        rear_speed = math.cos(tangent - theta) + offset * yaw
        delta = theta - phi
        front_speed = (math.cos(tangent - phi) + yaw *
                       (offset * math.cos(delta) + front_to_hitch * math.sin(delta)))
        rear_group_speed = front_speed * math.cos(phi - psi)
        if min(rear_speed, front_speed, rear_group_speed) <= 1e-10:
            raise ValueError("该走线会导致牵引车或全挂轴组停止前进，请增大走行半径。")
        front_yaw = (math.sin(tangent - phi) + yaw *
                     (offset * math.sin(delta) - front_to_hitch * math.cos(delta))) / drawbar
        return (yaw, front_yaw, front_speed * math.sin(phi - psi) / trailer_wheelbase), yaw / rear_speed

    def record(station):
        theta, phi, psi = headings
        ux, uy = math.cos(theta), math.sin(theta)
        pose = FullTrailerPose(x - wheelbase * ux + offset * uy,
                               y - wheelbase * uy - offset * ux, theta, phi, psi)
        _, _, rear = full_trailer_axle_points(geometry, pose)
        poses.append(pose)
        frames.append((pose.x, pose.y, theta, *rear))
        curvatures.append(rates(alpha, *headings)[1])
        points.append((x, y))
        tangents.append(alpha)
        stations.append(station)

    station = 0.
    record(station)
    for length, yaw in phases:
        if length > 0:
            steps = math.ceil(length / step_limit)
            step, turn = length / steps, yaw / steps
            start_x, start_y, start_alpha = x, y, alpha
            for i in range(1, steps + 1):
                k1, _ = rates(alpha, *headings)
                k2, _ = rates(alpha + turn / 2, *(a + step * k / 2 for a, k in zip(headings, k1)))
                k3, _ = rates(alpha + turn / 2, *(a + step * k / 2 for a, k in zip(headings, k2)))
                k4, _ = rates(alpha + turn, *(a + step * k for a, k in zip(headings, k3)))
                headings = tuple(a + step * (p + 2*q + 2*r + s) / 6
                                 for a, p, q, r, s in zip(headings, k1, k2, k3, k4))
                x, y, alpha = advance_axle(start_x, start_y, start_alpha, step * i, turn * i)
                record(station + step * i)
        station += length
        bounds.append(len(frames) - 1)

    return FullTrailerFrontBend(FrontAxleBend(radius, turn_deg, points, tangents, stations, frames,
                                             (bounds[0], bounds[1])), poses, curvatures)
