"""Fixed route validation and directed, segment-local arclength."""

from bisect import bisect_right
from dataclasses import dataclass
import json
import math
from pathlib import Path


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def yaw_from_quaternion(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


@dataclass(frozen=True)
class Segment:
    name: str
    direction: int
    speed: float
    points: tuple
    lengths: tuple
    dwell_s: float

    @property
    def length(self):
        return self.lengths[-1]

    def pose_at(self, distance):
        distance = min(max(distance, 0.0), self.length)
        i = min(len(self.points) - 2, bisect_right(self.lengths, distance) - 1)
        a, b = self.points[i:i + 2]
        fraction = (distance - self.lengths[i]) / (self.lengths[i + 1] - self.lengths[i])
        return (a[0] + fraction * (b[0] - a[0]), a[1] + fraction * (b[1] - a[1]),
                wrap(a[2] + fraction * wrap(b[2] - a[2])))

    def project(self, x, y, lower=0.0, upper=None):
        upper = self.length if upper is None else min(upper, self.length)
        lower = max(0.0, min(lower, upper))
        best = (math.inf, lower)
        first = max(0, bisect_right(self.lengths, lower) - 1)
        last = min(len(self.points) - 2, bisect_right(self.lengths, upper) - 1)
        for i in range(first, last + 1):
            a, b = self.points[i:i + 2]
            dx, dy = b[0] - a[0], b[1] - a[1]
            along = self.lengths[i + 1] - self.lengths[i]
            t_min = max(0.0, (lower - self.lengths[i]) / along)
            t_max = min(1.0, (upper - self.lengths[i]) / along)
            t = min(t_max, max(t_min, ((x - a[0]) * dx + (y - a[1]) * dy) / along ** 2))
            best = min(best, (math.hypot(x - a[0] - t * dx, y - a[1] - t * dy),
                              self.lengths[i] + t * along))
        return best

    def remaining(self, distance):
        start = min(distance, self.length - min(0.08, self.length))
        return (self.pose_at(start),) + self.points[bisect_right(self.lengths, start):]


def load_route(path):
    route = json.loads(Path(path).read_text(encoding="utf-8"))
    if route.get("frame") != "map" or not route.get("id") or not route.get("segments"):
        raise ValueError("route requires frame map, id and directed segments")
    segments = []
    for entry in route["segments"]:
        direction = entry["direction"]
        speed = float(entry["speed"])
        dwell_s = float(entry.get("dwell_s", 0.35))
        points = tuple(tuple(float(value) for value in point) for point in entry["points"])
        if (direction not in (-1, 1) or not 0.0 < speed <= 0.25 or
                not 0.0 <= dwell_s <= 120.0 or len(points) < 2 or
                any(len(p) != 3 or not all(map(math.isfinite, p)) for p in points)):
            raise ValueError(f"malformed segment {entry['name']}")
        lengths = [0.0]
        for a, b in zip(points, points[1:]):
            dx, dy = b[0] - a[0], b[1] - a[1]
            distance = math.hypot(dx, dy)
            bearing = math.atan2(dy, dx) + (math.pi if direction < 0 else 0.0)
            if distance < 1e-5 or any(abs(wrap(p[2] - bearing)) > 0.70 for p in (a, b)):
                raise ValueError(f"pose order or body heading disagrees with {entry['name']}")
            lengths.append(lengths[-1] + distance)
        if segments:
            previous = segments[-1].points[-1]
            if math.hypot(points[0][0] - previous[0], points[0][1] - previous[1]) > 0.04:
                raise ValueError("segment boundaries must connect")
            if abs(wrap(points[0][2] - previous[2])) > 0.18:
                raise ValueError("segment boundary would require a heading change at standstill")
        segments.append(Segment(entry["name"], direction, speed, points, tuple(lengths), dwell_s))
    if len({segment.name for segment in segments}) != len(segments):
        raise ValueError("segment names must be unique")
    return route["id"], tuple(segments)


class StaticGrid:
    def __init__(self, width, height, resolution, origin, data):
        self.width, self.height, self.resolution = width, height, resolution
        self.x, self.y, self.yaw = origin
        self.data = data
        if width <= 0 or height <= 0 or resolution <= 0.0 or width * height != len(data):
            raise ValueError("malformed OccupancyGrid")

    def footprint_free(self, pose, half_length=0.21, half_width=0.16):
        x, y, yaw = pose
        dx, dy = x - self.x, y - self.y
        c0, s0 = math.cos(self.yaw), math.sin(self.yaw)
        x, y = c0 * dx + s0 * dy, -s0 * dx + c0 * dy
        c, s = math.cos(yaw - self.yaw), math.sin(yaw - self.yaw)
        box_x = abs(c) * half_length + abs(s) * half_width
        box_y = abs(s) * half_length + abs(c) * half_width
        res = self.resolution
        cell_extent = 0.5 * res * (abs(c) + abs(s))
        for j in range(math.floor((y - box_y) / res), math.floor((y + box_y) / res) + 1):
            for i in range(math.floor((x - box_x) / res), math.floor((x + box_x) / res) + 1):
                dx, dy = (i + 0.5) * res - x, (j + 0.5) * res - y
                if (abs(dx * c + dy * s) > half_length + cell_extent or
                        abs(-dx * s + dy * c) > half_width + cell_extent):
                    continue
                if (not (0 <= i < self.width and 0 <= j < self.height) or
                        self.data[j * self.width + i] != 0):
                    return False
        return True

    def validate(self, segments):
        for segment in segments:
            for start, end in zip(segment.lengths, segment.lengths[1:]):
                a, b = segment.pose_at(start), segment.pose_at(end)
                sweep = end - start + 0.27 * abs(wrap(b[2] - a[2]))
                samples = max(1, math.ceil(sweep / min(self.resolution * 0.35, 0.015)))
                for index in range(samples + 1):
                    distance = start + (end - start) * index / samples
                    if not self.footprint_free(segment.pose_at(distance), 0.218, 0.168):
                        return f"{segment.name}: unsafe static footprint at {distance:.3f} m"
        return ""
