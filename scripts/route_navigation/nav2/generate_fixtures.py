#!/usr/bin/env python3
"""Generate the small maps and fixed routes used by the board experiments."""

import json
import math
from pathlib import Path


RESOLUTION = 0.05
CLEAR = 254
OCCUPIED = 0
UNKNOWN = 205


def samples(length):
    count = math.ceil(length / RESOLUTION)
    return [length * index / count for index in range(count + 1)]


def line(x, y, yaw, length):
    return [
        (x + distance * math.cos(yaw), y + distance * math.sin(yaw), yaw)
        for distance in samples(length)
    ]


def left_turn(x, y, radius):
    arc = math.pi * radius / 2
    return [
        (x + radius * math.sin(distance / radius),
         y + radius * (1 - math.cos(distance / radius)), distance / radius)
        for distance in samples(arc)
    ]


def segment(name, direction, speed, points):
    return {
        "name": name,
        "direction": direction,
        "speed": speed,
        "points": [[round(value, 6) for value in row] for row in points],
    }


def test_hall(x, y, limits=(-0.9, -1.0, 4.0, 2.5)):
    min_x, min_y, max_x, max_y = limits
    margins = [x - min_x, y - min_y, max_x - x, max_y - y]
    if min(margins) < 0:
        return UNKNOWN
    if min(margins) < 0.1:
        return OCCUPIED
    return CLEAR


def narrow_branch(x, y):
    if x < 0:
        return test_hall(x, y, (-1, -1, 0.1, 1)) if abs(y) > 0.5 else (
            test_hall(x, y, (-1, -1, 5, 1))
        )
    if x >= 3.5 or abs(y) >= 0.50:
        return UNKNOWN
    if x >= 3.40 or abs(y) >= 0.40:
        return OCCUPIED
    return CLEAR


def write_fixture(directory, name, origin, size, occupancy, segments):
    fixture = directory / name
    fixture.mkdir(parents=True, exist_ok=True)
    width, height = size
    origin_x, origin_y = origin
    raster = bytes(
        occupancy(origin_x + (column + 0.5) * RESOLUTION,
                  origin_y + (row + 0.5) * RESOLUTION)
        for row in range(height - 1, -1, -1)
        for column in range(width)
    )
    (fixture / "map.pgm").write_bytes(f"P5\n{width} {height}\n255\n".encode("ascii") + raster)
    (fixture / "map.yaml").write_text(
        "image: map.pgm\n"
        "mode: trinary\n"
        f"resolution: {RESOLUTION}\n"
        f"origin: [{origin_x}, {origin_y}, 0.0]\n"
        "negate: 0\n"
        "occupied_thresh: 0.65\n"
        "free_thresh: 0.196\n",
        encoding="utf-8",
        newline="\n",
    )
    (fixture / "route.json").write_text(
        json.dumps({"id": name, "frame": "map", "segments": segments}, indent=2) + "\n",
        encoding="utf-8",
        newline="\n",
    )


def main():
    directory = Path(__file__).resolve().parent / "fixtures"
    write_fixture(directory, "straight", (-1.2, -1.25), (112, 80), test_hall, [
        segment("straight_forward", 1, 0.25, line(0.0, 0.0, 0.0, 3.0)),
    ])
    curve = (
        line(0.0, 0.0, 0.0, 0.90)
        + left_turn(0.90, 0.0, 0.85)[1:]
        + line(1.75, 0.85, math.pi / 2, 0.95)[1:]
    )
    write_fixture(directory, "curve", (-1.2, -1.25), (112, 80), test_hall, [
        segment("curve_forward", 1, 0.25, curve),
    ])
    branch = line(0.0, 0.0, 0.0, 2.50)
    write_fixture(directory, "branch", (-1.2, -1.25), (104, 50), narrow_branch, [
        segment("branch_advance", 1, 0.20, branch),
        segment("branch_reverse", -1, 0.15, list(reversed(branch))),
    ])


if __name__ == "__main__":
    main()
