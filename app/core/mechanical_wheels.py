"""Rolling directions for the effective axles of mechanical combinations."""

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class WheelPose:
    center: tuple[float, float]
    heading: float
    steer_deg: float


def tractor_forward(frame):
    """The first longitudinal edge of the tractor polygon runs rear to front."""
    rear, front = frame[2].geoms[-1].exterior.coords[:2]
    dx, dy = front[0] - rear[0], front[1] - rear[1]
    length = math.hypot(dx, dy)
    return dx / length, dy / length


def _wheel_pair(center, heading, track, wheelbase=0., curvature=0.):
    """Left then right, where left is relative to the model's forward heading."""
    nx, ny = -math.sin(heading), math.cos(heading)
    wheels = []
    for offset in (track / 2, -track / 2):
        # Velocity of the wheel centre: (1 - offset κ)·u + Lκ·n.
        steer = math.atan2(wheelbase * curvature, 1 - offset * curvature)
        wheels.append(WheelPose((center[0] + offset * nx, center[1] + offset * ny),
                               heading + steer, math.degrees(steer)))
    return tuple(wheels)


def mechanical_axles(frame, metrics, *, towing_rear_track=None):
    """Towing axles, then one semi axle or both drawbar trailer axles."""
    if len(frame) <= 5 or not frame[5] or "towing_curvature" not in frame[5]:
        return ()
    info = frame[5]
    ux, uy = tractor_forward(frame)
    wheelbase = metrics["tractor_wheelbase"]
    front = frame[0] + wheelbase * ux, frame[1] + wheelbase * uy
    front_track = metrics["tractor_front_track"] or metrics["tractor_body_width"]
    heading = math.atan2(uy, ux)
    towing = (_wheel_pair(front, heading, front_track, wheelbase, info["towing_curvature"]),)
    if towing_rear_track is not None:
        towing += (_wheel_pair(frame[:2], heading, towing_rear_track),)
    track = metrics["trailer_track"]
    if "full_trailer_joints" in info:
        _, front, rear = info["full_trailer_joints"]
        return (*towing, _wheel_pair(front, info["front_heading"], track), _wheel_pair(rear, info["psi"], track))
    return (*towing, _wheel_pair(info["trailer_effective_axle"], info["psi"], track))
