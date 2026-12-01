"""ROS-independent saturated Lyapunov tracking in estimated map/body frames."""
from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class TrackingSample:
    valid: bool = False
    reference: tuple = (0.0, 0.0)
    error: tuple = (0.0, 0.0)  # map-frame p - p_ref
    velocity: tuple = (0.0, 0.0, 0.0)  # body frame
    value: float = 0.0
    nominal_derivative: float = 0.0  # fixed-reference, ideal velocity only


def compute_tracking_sample(points, x, y, yaw, speed=0.3, lookahead=0.5, gain=0.8):
    """Track a known-free lookahead; Vdot assumes a fixed reference and ideal velocity tracking."""
    try:
        valid = (bool(points) and all(math.isfinite(v) for v in (x, y, yaw, speed, lookahead, gain))
                 and speed > 0 and lookahead > 0 and gain > 0
                 and all(len(p) == 2 and all(math.isfinite(v) for v in p) for p in points))
    except (TypeError, ValueError):
        valid = False
    if not valid:
        return TrackingSample()
    distances = [math.hypot(px-x, py-y) for px, py in points]
    index = int(np.argmin(distances))
    while index < len(points)-1 and math.hypot(points[index][0]-x, points[index][1]-y) < lookahead:
        index += 1
    dx, dy = points[index][0]-x, points[index][1]-y
    distance = math.hypot(dx, dy)
    if not math.isfinite(distance) or not math.isfinite(0.5*distance*distance):
        return TrackingSample()
    scale = min(speed, gain*distance)/distance if distance >= 0.03 else 0.0
    # Omni needs no rotate-in-place precondition. Keep yaw fixed: all directions observed.
    velocity = (scale*(math.cos(yaw)*dx+math.sin(yaw)*dy),
                scale*(-math.sin(yaw)*dx+math.cos(yaw)*dy), 0.0)
    return TrackingSample(True, tuple(points[index]), (-dx, -dy), velocity,
                          0.5*distance*distance, -scale*distance*distance)


def compute_body_velocity(points, x, y, yaw, speed=0.3, lookahead=0.5):
    """Return the body-frame velocity from the Lyapunov tracking sample."""
    return compute_tracking_sample(points, x, y, yaw, speed, lookahead).velocity