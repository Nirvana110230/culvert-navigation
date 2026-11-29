"""Audit one first-frame entrance hint against the frozen map, independently of a later trajectory."""
import argparse
import json
import math
from pathlib import Path

import numpy as np
from scipy import ndimage, signal
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from map_entry import first_frame
from map_prior import sha256, voxels, write_json, xyz_memmap


CELL = 0.25
HEIGHT_BREAKS = [-0.35, 0.20, 0.75, 1.30, 1.85, 2.40, 2.85]


def rz(yaw_deg):
    return Rotation.from_euler("z", yaw_deg, degrees=True).as_matrix()


def angle_distance(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


def score_map_layers(target):
    low = np.floor(target[:, :2].min(0) / CELL).astype(int) - 1
    high = np.ceil(target[:, :2].max(0) / CELL).astype(int) + 1
    size = tuple(high - low + 1)
    xy = np.rint(target[:, :2] / CELL).astype(int) - low
    layers = []
    for bottom, top in zip(HEIGHT_BREAKS, HEIGHT_BREAKS[1:]):
        selected = (target[:, 2] >= bottom - 0.12) & (target[:, 2] < top + 0.12)
        occupied = np.zeros(size, dtype=bool)
        occupied[tuple(xy[selected].T)] = True
        distance = ndimage.distance_transform_edt(~occupied) * CELL
        reward = np.exp(-0.5 * (distance / 0.30) ** 2)
        reward[distance > 0.9] = 0.0
        layers.append(reward.astype(np.float32))
    return low, layers


def coarse_search(scan, target):
    low, layers = score_map_layers(target)
    half = int(np.ceil(np.linalg.norm(scan[:, :2], axis=1).max() / CELL)) + 1
    hypotheses = []
    for yaw in range(-180, 180, 10):
        shifted = scan @ rz(yaw).T
        cells = np.rint(shifted[:, :2] / CELL).astype(int) + half
        score = np.zeros_like(layers[0])
        occupied_count = 0
        for layer, bottom, top in zip(layers, HEIGHT_BREAKS, HEIGHT_BREAKS[1:]):
            selected = (shifted[:, 2] >= bottom) & (shifted[:, 2] < top)
            kernel = np.zeros((2 * half + 1, 2 * half + 1), dtype=np.float32)
            kernel[tuple(cells[selected].T)] = 1.0
            occupied_count += int(kernel.sum())
            score += signal.correlate(layer, kernel, mode="same", method="fft")
        score /= occupied_count
        peaks = np.where(score == ndimage.maximum_filter(score, size=11))
        rank = np.argsort(score[peaks])[::-1][:8]
        for k in rank:
            index = (peaks[0][k], peaks[1][k])
            xy = (np.array(index) + low) * CELL
            hypotheses.append({"coarse_score": float(score[index]), "xy_m": xy.tolist(), "yaw_deg": float(yaw)})
    diverse = []
    for item in sorted(hypotheses, key=lambda v: -v["coarse_score"]):
        if any(np.linalg.norm(np.subtract(item["xy_m"], old["xy_m"])) < 2.0 and
               angle_distance(item["yaw_deg"], old["yaw_deg"]) < 25 for old in diverse):
            continue
        diverse.append(item)
        if len(diverse) == 20:
            break
    return diverse, {"map_xy_min_m": (low * CELL).tolist(),
                     "map_xy_max_m": ((low + np.array(layers[0].shape) - 1) * CELL).tolist(),
                     "center_cells_per_yaw": int(layers[0].size), "yaw_candidates": 36,
                     "cell_m": CELL, "initial_z_m": 0.0, "height_breaks_m": HEIGHT_BREAKS,
                     "height_padding_m": 0.12, "correlation_width_m": 0.30,
                     "retained_distinct_coarse_seeds": len(diverse)}


def refine(scan, tree, xyz, yaw):
    shift = np.asarray(xyz, dtype=float)
    rounds = 0
    for limit, count in ((0.85, 32), (0.36, 24)):
        for _ in range(count):
            moved = scan @ rz(yaw).T + shift
            distance, index = tree.query(moved, distance_upper_bound=limit)
            keep = np.isfinite(distance)
            if np.count_nonzero(keep) < 24:
                return shift, yaw, rounds
            a, b = scan[keep], tree.data[index[keep]]
            weight = np.minimum(1.0, 0.09 / np.maximum(distance[keep], 1.0e-8))
            center_a = np.average(a, axis=0, weights=weight)
            center_b = np.average(b, axis=0, weights=weight)
            x, y = a[:, :2] - center_a[:2], b[:, :2] - center_b[:2]
            cross = np.dot(weight, x[:, 0] * y[:, 1] - x[:, 1] * y[:, 0])
            dot = np.dot(weight, np.sum(x * y, axis=1))
            next_yaw = math.degrees(math.atan2(cross, dot))
            next_shift = center_b - rz(next_yaw) @ center_a
            change = np.linalg.norm(next_shift - shift)
            delta_yaw = angle_distance(yaw, next_yaw)
            shift, yaw = next_shift, next_yaw
            rounds += 1
            if change < 0.0004 and delta_yaw < 0.004:
                break
    return shift, yaw, rounds


def evaluate(scan, tree, xyz, yaw):
    moved = scan @ rz(yaw).T + np.asarray(xyz)
    d = tree.query(moved)[0]
    return {"points": len(d), "median_m": float(np.median(d)), "p90_m": float(np.quantile(d, 0.9)),
            "fraction_lt_0_10m": float(np.mean(d < 0.10)), "fraction_lt_0_20m": float(np.mean(d < 0.20)),
            "mean_truncated_0_60m": float(np.minimum(d, 0.60).mean())}


def inspect(frontend, directory):
    first, local, gravity, _ = first_frame(frontend)
    index = json.loads((directory / "map_index.json").read_text(encoding="utf-8"))
    prior = directory / index["result"]["file"]
    if sha256(prior) != index["result"]["sha256"]:
        raise ValueError("Prior checksum mismatch")
    target = xyz_memmap(prior)
    source_file = frontend / "keyframes" / first["cloud"]
    source = xyz_memmap(source_file)
    local_level = gravity @ local
    tilt = Rotation.from_matrix(local_level[:3, :3]).as_euler("xyz", degrees=True)
    zero_yaw = rz(-tilt[2]) @ local_level[:3, :3]
    projected = np.asarray(source, dtype=np.float64) @ zero_yaw.T
    # Raw-index split is done before voxel averaging. It is a same-scan internal check.
    held = np.arange(len(projected)) % 3 == 0
    train = voxels(projected[~held], 0.12)
    validation = voxels(projected[held], 0.12)
    candidates, design = coarse_search(train, target)
    coarse_tree = cKDTree(voxels(target, 0.13))
    full_tree = cKDTree(target)
    ranked = []
    for seed in candidates:
        shift, yaw, n = refine(train, coarse_tree, [*seed["xy_m"], 0.0], seed["yaw_deg"])
        ranked.append({"seed": seed, "center_m": shift.tolist(), "yaw_deg": yaw,
                       "iterations": n, "same_scan_withheld_points": evaluate(validation, full_tree, shift, yaw)})
    ranked.sort(key=lambda v: v["same_scan_withheld_points"]["mean_truncated_0_60m"])
    best = ranked[0]
    map_imu = np.eye(4)
    map_imu[:3, :3] = rz(best["yaw_deg"]) @ zero_yaw
    map_imu[:3, 3] = best["center_m"]
    comparison = index["C_trajectory_first_pose"]
    third = np.eye(4)
    third[:3, :3] = Rotation.from_quat(comparison["xyz_m_qxyzw"][3:7]).as_matrix()
    third[:3, 3] = comparison["xyz_m_qxyzw"][:3]
    delta = np.linalg.inv(third) @ map_imu
    direct = {str(deg): evaluate(validation, full_tree, [0, 0, 0], deg) for deg in [0, 45, 90, 180]}
    return {"schema": "culvert_navigation.single_scan_entrance_audit.v1",
            "source": {"stamp_ns": int(first["stamp_ns"]), "cloud_relative_to_frontend": "keyframes/" + first["cloud"],
                       "cloud_sha256": sha256(source_file), "target_sha256": index["result"]["sha256"],
                       "source_points": len(source), "training_raw_points": int((~held).sum()),
                       "heldout_raw_points": int(held.sum()), "training_voxels": len(train),
                       "heldout_voxels": len(validation), "fit_voxel_m": 0.12},
            "method": {"search": "six height-band XY correlations over the complete prior, 0.25 m / 10 deg grid",
                       "refine": "20 separated coarse peaks, robust XY yaw and 3D translation ICP; fixed causal gravity tilt, 0.13 m target",
                       "heldout": "every third raw point excluded from correlation and fitting, voxelize separately; evaluate on full 6 cm prior",
                       "ranking": "mean one-way NN distance truncated at 0.60 m on the reserved same-frame points; listed ranks are diagnostic",
                       "scope": "Hypotheses conditional on z~0 at initialization. Search is discrete, and only 20 peaks are refined. No surveyed reference."},
            "coarse_search": design, "ranked": ranked,
            "rounded_manual_imu_center_m": [0, 0, 0], "manual_yaw_offsets_deg_vs_supported_geometry": direct,
            "C_map_reference": {"stamp_s_text": comparison["stamp_s_text"], "T_G3_I0": third.tolist(),
                                "initial_roll_pitch_yaw_deg": Rotation.from_matrix(third[:3, :3]).as_euler("xyz", degrees=True).tolist()},
            "second_geometry_in_C": {"T_G3_I0_fitted": map_imu.tolist(), "T_G3_W2_estimated": (map_imu @ np.linalg.inv(local)).tolist(),
                                     "T_G3_G2_estimated": (map_imu @ np.linalg.inv(local_level)).tolist(),
                                     "first_IMU_positions_separation_m": float(np.linalg.norm(delta[:3, 3])),
                                     "first_IMU_orientation_separation_deg": float(np.rad2deg(Rotation.from_matrix(delta[:3, :3]).magnitude()))},
            "runtime_entry": "Independent rounded center and yaw. No fitted matrix or later second-run pose is supplied to runtime."}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frontend", type=Path, required=True)
    parser.add_argument("--map-dir", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    args = parser.parse_args()
    write_json(args.out, inspect(args.frontend, args.map_dir))
