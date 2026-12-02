#!/usr/bin/env python3
"""Build a known/occupied/unknown Nav2 map from third-round C survey evidence."""
import argparse
import csv
import hashlib
import json
import math
from dataclasses import dataclass
from pathlib import Path

import numpy as np
from scipy.ndimage import binary_closing, binary_dilation
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


@dataclass(frozen=True)
class Grid:
    origin: np.ndarray
    resolution: float
    width: int
    height: int

    @classmethod
    def covering(cls, xyz, resolution):
        origin = np.floor((xyz[:, :2].min(axis=0) - .50) / (2 * resolution)) * (2 * resolution)
        size = np.ceil((xyz[:, :2].max(axis=0) + .50 - origin) / (2 * resolution)).astype(int) * 2
        return cls(origin, resolution, int(size[0]), int(size[1]))

    def indices(self, xy):
        return np.floor((xy - self.origin) / self.resolution).astype(np.int32)

    def flat(self, xy):
        ij = self.indices(xy)
        in_bounds = ((ij >= 0) & (ij < (self.width, self.height))).all(axis=-1)
        return np.where(in_bounds, ij[..., 1] * self.width + ij[..., 0], -1)


def digest(path):
    sha = hashlib.sha256()
    with path.open("rb") as source:
        for block in iter(lambda: source.read(1024 * 1024), b""):
            sha.update(block)
    return sha.hexdigest()


def read_pcd(path):
    with path.open("rb") as source:
        header = {}
        while True:
            line = source.readline(4096)
            if not line or len(line) >= 4096:
                raise ValueError(f"invalid PCD header in {path}")
            parts = line.decode("ascii").strip().split()
            if not parts or parts[0].startswith("#"):
                continue
            header[parts[0]] = parts[1:]
            if parts[0] == "DATA":
                break
        fields = header["FIELDS"]
        if (header["DATA"] != ["binary"] or fields[:3] != list("xyz") or
                header["SIZE"] != ["4"] * len(fields) or header["TYPE"] != ["F"] * len(fields) or
                header.get("COUNT", ["1"] * len(fields)) != ["1"] * len(fields)):
            raise ValueError(f"unsupported PCD fields in {path}")
        count = int(header["POINTS"][0])
        xyz = np.fromfile(source, dtype="<f4", count=count * len(fields))
        if xyz.size != count * len(fields) or source.read(1):
            raise ValueError(f"invalid PCD payload in {path}")
    xyz = xyz.reshape(count, len(fields))[:, :3]
    return xyz[np.isfinite(xyz).all(axis=1)]


def read_trajectory(path):
    data = np.loadtxt(path)
    if (data.ndim != 2 or data.shape[1] != 8 or len(data) < 3 or
            not np.isfinite(data).all() or np.any(np.diff(data[:, 0]) <= 0) or
            np.any(np.abs(np.linalg.norm(data[:, 4:], axis=1) - 1) > .01)):
        raise ValueError(f"invalid TUM trajectory {path}")
    return data


def make_ground_model(points, sensor_trace, ground_gap):
    """Fit observed local floor tiles in the expected sensor-to-floor height band."""
    survey_tree = cKDTree(sensor_trace[:, :2])
    distance, nearest = survey_tree.query(points[:, :2], workers=2)
    reference_height = sensor_trace[nearest, 2] - ground_gap
    candidate = (distance <= 3.0) & (np.abs(points[:, 2] - reference_height) <= .10)
    near_floor = points[candidate]
    tiles = Grid.covering(points, .30)
    indices = tiles.flat(near_floor[:, :2])
    order = indices.argsort(kind="stable")
    _, first, count = np.unique(indices[order], return_index=True, return_counts=True)
    ordered = near_floor[order]
    samples = np.array([np.median(ordered[i:i + n], axis=0)
                        for i, n in zip(first, count) if n >= 5])
    if not len(samples):
        raise ValueError("no supported ground tiles")
    ground_tree = cKDTree(samples[:, :2])
    distance, near = ground_tree.query(near_floor[:, :2], workers=2)
    consistent = (distance <= .40) & (np.abs(near_floor[:, 2] - samples[near, 2]) <= .06)
    return samples, ground_tree, near_floor[consistent]


def project_obstacles(grid, points, ground_tree, ground_z, lo, hi):
    distance, near = ground_tree.query(points[:, :2], workers=2)
    height = points[:, 2] - ground_z[near]
    selected = (distance <= 1.35) & (height >= lo) & (height <= hi)
    occupied = np.zeros(grid.width * grid.height, dtype=bool)
    occupied[grid.flat(points[selected, :2])] = True
    occupied = occupied.reshape(grid.height, grid.width)
    occupied |= binary_closing(occupied, structure=np.ones((3, 3), dtype=bool))
    return occupied, selected


def original_scans(index, path, stride):
    with index.with_name("metadata.txt").open(encoding="utf8") as source:
        metadata = dict(line.strip().split("=", 1) for line in source if "=" in line)
    if (metadata.get("cloud_frame") != "imu" or
            metadata.get("reference") != "post_LIO_at_deskew_end"):
        raise ValueError("input scan coordinate/time convention differs from C reconstruction")
    lidar_offset = np.fromstring(metadata["t_imu_lidar_m"], sep=",")
    if lidar_offset.shape != (3,) or not np.isfinite(lidar_offset).all():
        raise ValueError("invalid original LiDAR extrinsic translation")
    with index.open(newline="", encoding="utf-8-sig") as source:
        indexed = {int(row["stamp_ns"]): row["cloud"] for row in csv.DictReader(source)}
    matched = 0
    with path.open(encoding="utf8") as poses:
        for number, line in enumerate(poses):
            stamp, *values = line.split()
            seconds, fraction = stamp.split(".")
            stamp_ns = int(seconds) * 10**9 + int(fraction.ljust(9, "0"))
            if stamp_ns not in indexed or len(fraction) > 9:
                raise ValueError(f"C keyframe stamp {stamp} missing from source index")
            matched += 1
            if number % stride:
                continue
            pose = np.array(values, dtype=float)
            rotation = Rotation.from_quat(pose[3:]).as_matrix()
            lidar = rotation @ lidar_offset + pose[:3]
            path_from_index = (index.parent / indexed[stamp_ns]).resolve()
            if not path_from_index.is_relative_to(index.parent.resolve()):
                raise ValueError("indexed cloud outside keyframe directory")
            endpoints = read_pcd(path_from_index) @ rotation.T + pose[:3]
            yield lidar, endpoints
    if matched != len(indexed):
        raise ValueError("C keyframe/index sample counts differ")


def ray_support(grid, occupied, ground_tree, ground_z, scans, ray_height):
    """Count scans with a traced clear ray, never clearing projected occupancy."""
    counts = np.zeros(grid.width * grid.height, dtype=np.uint16)
    blocked = occupied.ravel()
    num_scans = num_rays = 0
    distance_step = grid.resolution * .45
    for origin, endpoints in scans:
        num_scans += 1
        distance, nearest = ground_tree.query(endpoints[:, :2])
        height = endpoints[:, 2] - ground_z[nearest]
        range_xy = np.linalg.norm(endpoints[:, :2] - origin[:2], axis=1)
        close = ((distance <= .85) & (height >= -.07) & (height <= ray_height) &
                 (range_xy >= .15) & (range_xy <= 4.5))
        endpoints = endpoints[close]
        # One ray per 10 cm endpoint voxel within each observed scan.
        _, first = np.unique(np.floor(endpoints / .10).astype(np.int16), axis=0, return_index=True)
        endpoints = endpoints[first]
        if not len(endpoints):
            continue
        num_rays += len(endpoints)
        vectors = endpoints - origin
        lengths = np.linalg.norm(vectors[:, :2], axis=1)
        samples = np.arange(distance_step, lengths.max(), distance_step)
        travel = samples[None, :] / lengths[:, None]
        xy = origin[None, None, :2] + vectors[:, None, :2] * travel[:, :, None]
        cells = grid.flat(xy)
        clear_step = (cells >= 0) & (~blocked[cells])
        clear_prefix = np.logical_and.accumulate(clear_step, axis=1)
        before_hit = travel < (1 - grid.resolution / lengths[:, None])
        sample_z = origin[2] + vectors[:, None, 2] * travel
        evidence = clear_prefix & before_hit
        if not evidence.any():
            continue
        local_xy, local_z = xy[evidence], sample_z[evidence]
        distance, nearest = ground_tree.query(local_xy)
        relative_z = local_z - ground_z[nearest]
        evidence_cells = cells[evidence][(distance <= .55) & (relative_z >= .04) &
                                          (relative_z <= ray_height)]
        counts[np.unique(evidence_cells)] += 1
    return counts.reshape(occupied.shape), num_scans, num_rays


def map_state(grid, floor_points, trace, occupied, rays, trace_radius):
    near_floor_grid = np.zeros(grid.width * grid.height, dtype=bool)
    near_floor_grid[grid.flat(floor_points[:, :2])] = True
    # Color a cell free only where the local floor itself is supported.
    # The two evidentiary sources have different range and coverage.
    floor_tree = cKDTree(floor_points[:, :2])
    trace_tree = cKDTree(trace[:, :2])
    halo = 2 * math.ceil(.12 / grid.resolution) + 1
    supported = binary_dilation(near_floor_grid.reshape(occupied.shape),
                                 structure=np.ones((halo, halo), dtype=bool)).ravel()
    cells = np.flatnonzero(supported)
    xy = grid.origin + grid.resolution * (np.column_stack((cells % grid.width, cells // grid.width)) + .5)
    floor_distance = floor_tree.query(xy, workers=2)[0]
    trace_distance = trace_tree.query(xy, workers=2)[0]
    floor_supported = floor_distance <= .12
    history_supported = trace_distance <= trace_radius
    ray_supported = rays.ravel()[cells] >= 2
    by_history = floor_supported & history_supported & (~occupied.ravel()[cells])
    by_ray = floor_supported & ray_supported & (~occupied.ravel()[cells])
    flat = np.full_like(supported, -1, dtype=np.int8)
    flat[cells[by_history | by_ray]] = 0
    flat[occupied.ravel()] = 100
    stats = dict(occupied=int((flat == 100).sum()), free=int((flat == 0).sum()),
                 unknown=int((flat == -1).sum()), by_historical_trace=int(by_history.sum()),
                 by_observation_rays=int(by_ray.sum()), both=int((by_history & by_ray).sum()))
    return flat.reshape(occupied.shape), stats


def raster_footprint(grid, state, x, y, yaw, margin=0.0, half_size=(.21, .16)):
    """Exact rectangle-versus-grid-square intersection over four separating axes."""
    center = np.array((x, y))
    c, s = math.cos(yaw), math.sin(yaw)
    a, b = np.asarray(half_size) + margin
    au, av = abs(c), abs(s)
    cell_radius = grid.resolution / 2
    extent = np.array((au * a + av * b, av * a + au * b))
    edge = grid.origin + grid.resolution * np.array((grid.width, grid.height))
    if np.any(center - extent < grid.origin) or np.any(center + extent >= edge):
        return False
    lo, hi = grid.indices(np.array((center - extent, center + extent)))
    gy, gx = np.mgrid[lo[1]:hi[1] + 1, lo[0]:hi[0] + 1]
    dx = grid.origin[0] + grid.resolution * (gx + .5) - x
    dy = grid.origin[1] + grid.resolution * (gy + .5) - y
    inside = ((np.abs(dx * c + dy * s) <= a + cell_radius * (au + av)) &
              (np.abs(dy * c - dx * s) <= b + cell_radius * (au + av)))
    return bool((state[gy[inside], gx[inside]] == 0).all())


def select_path(grid, state, trace, start, end, length):
    """Fit straight candidates inside one forward historic passage, then reject unsafe fits."""
    section = trace[(trace[:, 0] >= start) & (trace[:, 0] <= end)]
    if len(section) < 10:
        raise ValueError("insufficient trajectory samples in the selected history interval")
    tree = cKDTree(section[:, 1:3])
    candidates = []
    last = np.array((math.inf, math.inf))
    for i in range(len(section) - 8):
        xy0 = section[i, 1:3]
        if np.linalg.norm(xy0 - last) < .40:
            continue
        last = xy0
        j = i + 1
        while j < len(section) and np.linalg.norm(section[j, 1:3] - xy0) < length:
            j += 1
        if j == len(section):
            continue
        window = section[i:j + 1]
        xy = window[:, 1:3]
        increments = np.diff(xy, axis=0)
        mean = xy.mean(axis=0)
        _, _, v = np.linalg.svd(xy - mean, full_matrices=False)
        axis = v[0]
        if (xy[-1] - xy[0]) @ axis < 0:
            axis = -axis
        line_yaw = math.atan2(axis[1], axis[0])
        forward = increments @ axis
        if np.maximum(-forward, 0).sum() > .10:
            continue
        yaw_error = np.abs(np.angle(np.exp(1j * (window[:, 3] - line_yaw))))
        if np.quantile(yaw_error, .9) > math.radians(62):
            continue
        cross = (xy - mean) @ np.array((-axis[1], axis[0]))
        rms = float(np.sqrt(np.mean(cross**2)))
        if rms > .48:
            continue
        start_on_line = mean + ((xy[0] - mean) @ axis) * axis
        coords = start_on_line + np.linspace(0, length, int(np.ceil(length / .05)) + 1)[:, None] * axis
        if tree.query(coords)[0].max() > .60:
            continue
        sample = start_on_line + np.linspace(0, length, int(np.ceil(length / .02)) + 1)[:, None] * axis
        candidates.append((rms, sample, coords, line_yaw, window[0, 0], window[-1, 0]))
    candidates.sort(key=lambda item: item[0])
    # Try progressively tighter clearance; all candidates use the same checks.
    for margin in (.12, .08, .05, .03):
        for rms, sample, coords, yaw, start_s, end_s in candidates:
            if not all(raster_footprint(grid, state, *pt, yaw, margin=margin) for pt in sample):
                continue
            left = np.array((-math.sin(yaw), math.cos(yaw))) * .03
            if not all(raster_footprint(grid, state, *(coords[0] + sign * left),
                                        yaw + angle) for sign in (-1, 1)
                       for angle in (-.12, 0, .12)):
                continue
            return {
                "name": "main_corridor_candidate",
                "kind": "main_corridor",
                "direction": 1,
                "speed": .20,
                "end_behavior": "stop",
                "samples_from_c_seconds": [float(start_s), float(end_s)],
                "source_fit_rms_m": rms,
                "checked_additional_polygon_margin_m": margin,
                "max_validation_spacing_m": .02,
                "points": [[round(float(x), 8), round(float(y), 8), round(yaw, 8)] for x, y in coords],
            }
    raise ValueError("no candidate passes the footprint and known-free checks")


def encode_map(out, grid, state):
    shade = np.full(state.shape, 205, dtype=np.uint8)
    shade[state == 0] = 254
    shade[state == 100] = 0
    header = f"P5\n{grid.width} {grid.height}\n255\n".encode("ascii")
    (out / "corridor.pgm").write_bytes(header + shade[::-1].tobytes())
    x, y = map(float, grid.origin)
    (out / "corridor.yaml").write_text(
        f"image: corridor.pgm\nmode: trinary\nresolution: {grid.resolution}\n"
        f"origin: [{x}, {y}, 0.0]\nnegate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n",
        encoding="utf8",
    )


def coarser_map(state):
    """Preserve occupancy and require every constituent cell to be free."""
    blocks = state.reshape(state.shape[0] // 2, 2, state.shape[1] // 2, 2)
    obstacle = (blocks == 100).any(axis=(1, 3))
    free = (blocks == 0).all(axis=(1, 3))
    return np.where(obstacle, 100, np.where(free, 0, -1)).astype(np.int8)


def save_json(path, value):
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False) + "\n", encoding="utf8")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--prior", required=True, type=Path)
    parser.add_argument("--manifest", required=True, type=Path)
    parser.add_argument("--trajectory", required=True, type=Path, help="C optimized dense TUM")
    parser.add_argument("--keyframe-trajectory", type=Path, help="C optimized keyframe TUM")
    parser.add_argument("--keyframe-index", type=Path, help="original keyframes/index.csv")
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("--resolution", type=float, default=.05)
    parser.add_argument("--ground-gap", type=float, default=.58,
                        help="initial vertical gap in m, estimated from survey points")
    parser.add_argument("--obstacle-min", type=float, default=.085)
    parser.add_argument("--obstacle-max", type=float, default=.72)
    parser.add_argument("--trace-radius", type=float, default=.42)
    parser.add_argument("--scan-stride", type=int, default=2)
    parser.add_argument("--start", type=float, default=405.0)
    parser.add_argument("--end", type=float, default=620.0)
    parser.add_argument("--length", type=float, default=4.8)
    parser.add_argument("--base-in-imu", nargs=3, type=float, default=[.15, .02, -.08])
    parser.add_argument("--base-yaw-in-imu", type=float, default=.10)
    args = parser.parse_args()
    if bool(args.keyframe_index) != bool(args.keyframe_trajectory):
        parser.error("the native index and optimized keyframe trajectory must be paired")
    if (not .025 <= args.resolution <= .10 or not .06 <= args.obstacle_min < args.obstacle_max or
            args.scan_stride < 1 or not 0 < args.trace_radius <= .65 or args.length <= 0 or
            not np.isfinite([args.resolution, args.obstacle_min, args.obstacle_max, args.ground_gap,
                             args.trace_radius, args.start, args.end, args.length,
                             *args.base_in_imu, args.base_yaw_in_imu]).all()):
        parser.error("invalid map, height, trace or route parameter")

    manifest = json.loads(args.manifest.read_text(encoding="utf8"))
    prior_sha = digest(args.prior)
    if manifest["frame"] != "map_gravity" or manifest["sha256"] != prior_sha:
        raise ValueError("fixed prior identity or coordinate frame differs from manifest")
    points = read_pcd(args.prior)
    survey = read_trajectory(args.trajectory)
    imu_to_map = Rotation.from_quat(survey[:, 4:])
    base = survey[:, 1:4] + imu_to_map.apply(args.base_in_imu)
    yaw = (imu_to_map * Rotation.from_euler("z", args.base_yaw_in_imu)).as_euler("xyz")[:, 2]
    route_trace = np.column_stack((survey[:, 0] - survey[0, 0], base[:, :2], yaw))
    grid = Grid.covering(points, args.resolution)
    floor, ground_tree, floor_points = make_ground_model(points, survey[::4, 1:4], args.ground_gap)
    occupied, selected = project_obstacles(grid, points, ground_tree, floor[:, 2],
                                           args.obstacle_min, args.obstacle_max)
    print(f"{len(points)} prior points, {len(floor)} floor patches, {selected.sum()} obstacle points",
          flush=True)
    if args.keyframe_index:
        scans = original_scans(args.keyframe_index, args.keyframe_trajectory, args.scan_stride)
        rays, n_scans, n_rays = ray_support(grid, occupied, ground_tree, floor[:, 2], scans, .72)
    else:
        rays, n_scans, n_rays = np.zeros(occupied.shape, dtype=np.uint16), 0, 0
    state, counts = map_state(grid, floor_points, base[:, :2], occupied, rays, args.trace_radius)
    route = select_path(grid, state, route_trace, args.start, args.end, args.length)
    coarser = coarser_map(state)
    coarse_grid = Grid(grid.origin, grid.resolution * 2, grid.width // 2, grid.height // 2)
    selected_route = np.asarray(route["points"])
    samples = np.linspace(selected_route[0], selected_route[-1],
                          int(np.ceil(args.length / .02)) + 1)
    coarse_fails = sum(not raster_footprint(coarse_grid, coarser, *pt,
                                            margin=route["checked_additional_polygon_margin_m"])
                       for pt in samples)
    args.out.mkdir(parents=True, exist_ok=False)
    encode_map(args.out, grid, state)
    save_json(args.out / "route.json", {
        "id": "r3_c_main_corridor_candidate",
        "frame": "map",
        "qualification": "offline_candidate_synthetic_base_extrinsics",
        "map_prior_version": manifest["version"],
        "segments": [route],
    })
    save_json(args.out / "map_evidence.json", {
        "prior": manifest,
        "map_yaw_rad": 0,
        "origin_xy_m": grid.origin.tolist(),
        "resolution_m": grid.resolution,
        "width": grid.width,
        "height": grid.height,
        "cell_counts": counts,
        "pcd_points": len(points),
        "floor_patch_count": len(floor),
        "floor_points": len(floor_points),
        "projected_obstacle_points": int(selected.sum()),
        "obstacle_height_from_ground_m": [args.obstacle_min, args.obstacle_max],
        "initial_imu_above_ground_m": args.ground_gap,
        "assumed_base_in_imu_xyz_m": args.base_in_imu,
        "assumed_base_in_imu_yaw_rad": args.base_yaw_in_imu,
        "assumed_footprint_m": [.40, .30],
        "footprint_padding_m": .01,
        "historical_trace_support_radius_m": args.trace_radius,
        "native_keyframe_scans": n_scans,
        "native_keyframe_rays": n_rays,
        "native_keyframe_stride": args.scan_stride if n_scans else None,
        "native_keyframe_index_sha256": digest(args.keyframe_index) if n_scans else None,
        "C_dense_trajectory_sha256": digest(args.trajectory),
        "C_keyframe_trajectory_sha256": digest(args.keyframe_trajectory) if n_scans else None,
        "coarser_comparison": {
            "resolution_m": coarse_grid.resolution,
            "width": coarse_grid.width, "height": coarse_grid.height,
            "occupied": int((coarser == 100).sum()), "free": int((coarser == 0).sum()),
            "unknown": int((coarser == -1).sum()),
            "same_route_samples_with_insufficient_clearance": coarse_fails,
            "same_route_validation_samples": len(samples),
        },
        "output_sha256": {name: digest(args.out / name) for name in ("corridor.pgm", "corridor.yaml", "route.json")},
    })
    print(json.dumps({"scans": n_scans, "rays": n_rays, "start": route["points"][0],
                      "goal": route["points"][-1], "cells": counts, "coarser_failed": coarse_fails},
                     ensure_ascii=False), flush=True)


if __name__ == "__main__":
    main()
