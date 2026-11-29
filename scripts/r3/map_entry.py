"""Prepare the rounded historical entrance hint using only the first second-run IMU state."""
import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from map_prior import sha256, write_json


def first_frame(frontend):
    keyframes = frontend / "keyframes"
    with (keyframes / "index.csv").open(encoding="utf-8", newline="") as file:
        first = next(csv.DictReader(file))
    if first["id"] != "0" or first["selection"] != "first" or first["cloud"] != "clouds/0.pcd":
        raise ValueError("Unsupported first-frame format")
    metadata = dict(line.split("=", 1) for line in (keyframes / "metadata.txt").read_text().splitlines())
    if metadata["cloud_frame"] != "imu" or metadata["pose"] != "T_odom_imu":
        raise ValueError("Expected scan and local pose in IMU frame")
    gravity = json.loads((frontend / "gravity_transform.json").read_text())["transform"]
    if (gravity["parent"], gravity["child"]) != ("map_gravity", "camera_init"):
        raise ValueError("Unexpected second-run gravity frame")
    local = np.eye(4)
    local[:3, :3] = Rotation.from_quat([float(first[key]) for key in ("qx", "qy", "qz", "qw")]).as_matrix()
    local[:3, 3] = [float(first[key]) for key in ("x", "y", "z")]
    gravity_from_odom = np.eye(4)
    gravity_from_odom[:3, :3] = gravity["R_GC"]
    gravity_from_odom[:3, 3] = gravity["translation_m"]
    imu_from_lidar = np.eye(4)
    imu_from_lidar[:3, :3] = np.fromstring(metadata["R_imu_lidar_row_major"], sep=",").reshape(3, 3)
    imu_from_lidar[:3, 3] = np.fromstring(metadata["t_imu_lidar_m"], sep=",")
    return first, local, gravity_from_odom, imu_from_lidar


def write_entries(frontend, directory):
    first, local, gravity_from_odom, imu_from_lidar = first_frame(frontend)
    manifest = json.loads((directory / "manifest.json").read_text(encoding="utf-8"))
    second_level_pose = gravity_from_odom @ local
    tilt = Rotation.from_matrix(second_level_pose[:3, :3]).as_euler("xyz", degrees=True)
    center_m = [0.0, 0.0, 0.0]

    def hypothesis(name, position, yaw):
        map_from_imu = np.eye(4)
        map_from_imu[:3, :3] = Rotation.from_euler("xyz", [tilt[0], tilt[1], yaw], degrees=True).as_matrix()
        map_from_imu[:3, 3] = position
        return {"id": name, "place_id": "third_run_start_room", "matrix": (map_from_imu @ imu_from_lidar).tolist()}

    binding = {"map_id": manifest["id"], "map_version": manifest["version"], "map_sha256": manifest["sha256"],
               "T_I_L": imu_from_lidar.tolist()}
    central = hypothesis("start_room_center", center_m, 0.0)
    write_json(directory / "entry_second.json", {**binding, "entries": [central]})
    alternate = hypothesis("start_room_offset", [0.5, -0.2, 0.0], 8.0)
    write_json(directory / "entry_second_multi.json", {**binding, "entries": [central, alternate]})
    return {
        "second_first_stamp_ns": int(first["stamp_ns"]), "T_W2_I0": local.tolist(),
        "T_G2_W2": gravity_from_odom.tolist(), "T_G2_I0": second_level_pose.tolist(),
        "initial_roll_pitch_yaw_degrees_in_G2": tilt.tolist(), "T_I_L": imu_from_lidar.tolist(),
        "central_T_G3_L0": central["matrix"], "map_IMU_center_m": center_m,
        "map_IMU_yaw_center_deg": 0.0, "manual_prior_scope": {
            "map_IMU_xy_box_m": [[-1.0, -1.0], [1.0, 1.0]], "z_limits_m": [-0.35, 0.35],
            "yaw_limits_deg": [-15.0, 15.0],
            "meaning": "Bounded same-room operating assumption. Representative offsets share one place_id."},
        "definition": "Runtime matrices map first LiDAR coordinates to G3. T_G3_L0 = T_G3_I0 @ T_I_L.",
        "input_epoch": "first same-stamp second-run IMU cloud and local state, fixed initialization gravity",
        "operational_seed": "rounded IMU position and yaw; preserve measured initial roll and pitch",
        "source_hashes": {str(path.relative_to(frontend)).replace(chr(92), "/"): sha256(path)
                          for path in [frontend / "gravity_transform.json", frontend / "keyframes/metadata.txt",
                                       frontend / "keyframes/index.csv", frontend / "keyframes/clouds/0.pcd"]}}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--frontend", type=Path, required=True)
    parser.add_argument("--map-dir", type=Path, required=True)
    parser.add_argument("--metadata", type=Path, required=True)
    args = parser.parse_args()
    write_json(args.metadata, write_entries(args.frontend, args.map_dir))
