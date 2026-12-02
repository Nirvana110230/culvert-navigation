"""Virtual occupancy rays and sensor extrinsics for the ROS test chassis."""
import math
import re
from pathlib import Path

import yaml

from simulation_math import Pose, ray_circle


def planar(transform, name):
    x, y, z = transform[name + '_xyz_m']
    qx, qy, qz, qw = transform[name + '_xyzw']
    if abs(qx) + abs(qy) > 1e-9:
        raise ValueError(f'{name} must use the planar virtual sensor fixture')
    return Pose(x, y, 2. * math.atan2(qz, qw), z)


def pgm(path):
    raw = path.read_bytes()
    header = re.finditer(rb'#[^\r\n]*|[^\s#]+', raw)
    tokens = []
    for match in header:
        if not match.group().startswith(b'#'):
            tokens.append(match.group())
        if len(tokens) == 4:
            break
    mode, width, height, maximum = tokens
    width, height, maximum = int(width), int(height), int(maximum)
    if mode == b'P5' and maximum <= 255:
        start = match.end()
        separator = 2 if raw[start:start + 2] == b'\r\n' else 1
        samples = raw[start + separator:]
    elif mode == b'P2':
        samples = [int(token.group()) for token in header if not token.group().startswith(b'#')]
    else:
        raise ValueError(f'{path} must be an 8-bit PGM')
    if width <= 0 or height <= 0 or maximum <= 0 or len(samples) != width * height:
        raise ValueError(f'{path} has invalid PGM size or range')
    return width, height, maximum, samples


class ObstacleWorld:
    CLEAR_MAX_M = 3.1

    def __init__(self, metadata_path):
        metadata = yaml.safe_load(metadata_path.read_text(encoding='utf-8'))
        if metadata.get('mode', 'trinary') != 'trinary':
            raise ValueError('virtual raycasting requires a trinary occupancy map')
        image = metadata_path.parent / Path(metadata['image'])
        self.width, self.height, maximum, pixels = pgm(image)
        self.scale = 1. / float(metadata['resolution'])
        self.step = min(.03, .55 / self.scale)
        self.x, self.y, yaw = metadata['origin']
        self.c, self.s = math.cos(yaw), math.sin(yaw)
        self.grid = bytearray(len(pixels))
        negate = int(metadata['negate'])
        occupied, free = metadata['occupied_thresh'], metadata['free_thresh']
        levels = [1 if p > occupied else 0 if p < free else 2
                  for p in ((i / maximum if negate else 1. - i / maximum)
                            for i in range(maximum + 1))]
        for cell, pixel in enumerate(pixels):
            self.grid[cell] = levels[pixel]
        self.directions = [(math.cos(math.radians(a)), math.sin(math.radians(a)))
                           for a in range(0, 360, 3)]

    def returns(self, base, disk):
        """Simulated 360° observations in base frame, clipped by unknown or an occupied cell."""
        c, s = math.cos(base.yaw), math.sin(base.yaw)
        mx, my = base.x - self.x, base.y - self.y
        gx = (self.c * mx + self.s * my) * self.scale
        gy = (-self.s * mx + self.c * my) * self.scale
        grid = self.grid
        width, height, step, scale = self.width, self.height, self.step, self.scale
        for lx, ly in self.directions:
            dx, dy = c * lx - s * ly, s * lx + c * ly
            hit = ray_circle(base.x, base.y, dx, dy, *disk) if disk is not None else None
            distance = min(hit, self.CLEAR_MAX_M) if hit is not None else self.CLEAR_MAX_M
            rx = (self.c * dx + self.s * dy) * scale
            ry = (-self.s * dx + self.c * dy) * scale
            end = step
            while end <= distance:
                col, row = math.floor(gx + rx * end), math.floor(gy + ry * end)
                if not (0 <= col < width and 0 <= row < height):
                    end = 0.
                    break
                cell = grid[(height - row - 1) * width + col]
                if cell == 2:
                    end = 0.
                    break
                if cell == 1:
                    break
                end += step
            if 0. < end <= distance:
                distance = end
            elif end <= 0.:
                continue
            # The obstacle layer treats nearby returns as occupied and farther range endpoints as free rays.
            if distance < .06:
                continue
            yield lx * distance, ly * distance, .18
