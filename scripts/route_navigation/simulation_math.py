"""Geometry shared by virtual-chassis motion, sensor synthesis, and scoring."""
import math
from dataclasses import dataclass


@dataclass(frozen=True)
class Pose:
    x: float
    y: float
    yaw: float
    z: float = 0.0


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def compose(a, b):
    c, s = math.cos(a.yaw), math.sin(a.yaw)
    return Pose(a.x + c * b.x - s * b.y, a.y + s * b.x + c * b.y,
                wrap(a.yaw + b.yaw), a.z + b.z)


def inverse(pose):
    c, s = math.cos(pose.yaw), math.sin(pose.yaw)
    return Pose(-c * pose.x - s * pose.y, s * pose.x - c * pose.y,
                -pose.yaw, -pose.z)


def advance(pose, linear, angular, dt):
    change = angular * dt
    half = 0.5 * change
    arc_factor = math.sin(half) / half if abs(half) > 1e-10 else 1.
    length = linear * dt * arc_factor
    return Pose(pose.x + length * math.cos(pose.yaw + half),
                pose.y + length * math.sin(pose.yaw + half), wrap(pose.yaw + change), pose.z)


def length(points):
    return sum(math.hypot(b.x - a.x, b.y - a.y) for a, b in zip(points, points[1:]))


def project(pose, points):
    """Directed arc length, distance to the nearest segment, and heading error."""
    best_dist = math.inf
    offset = 0.
    best = (0., 0., 0.)
    for a, b in zip(points, points[1:]):
        dx, dy = b.x - a.x, b.y - a.y
        span = math.hypot(dx, dy)
        if span == 0.:
            continue
        fraction = min(1., max(0., ((pose.x - a.x) * dx + (pose.y - a.y) * dy) / (span * span)))
        dist = math.hypot(pose.x - a.x - fraction * dx, pose.y - a.y - fraction * dy)
        if dist < best_dist:
            reference_heading = a.yaw + fraction * wrap(b.yaw - a.yaw)
            best_dist = dist
            best = (offset + fraction * span, dist, wrap(pose.yaw - reference_heading))
        offset += span
    if not math.isfinite(best_dist):
        raise ValueError('path needs two distinct points')
    return best


def ray_circle(x, y, dx, dy, cx, cy, radius):
    """Nearest forward intersection of a unit ray and a solid disk."""
    a, b = cx - x, cy - y
    along = a * dx + b * dy
    delta = radius * radius - (a * a + b * b - along * along)
    if along < 0. or delta < 0.:
        return None
    return max(0., along - math.sqrt(delta))
