"""对比同一张实测扫描在已发布位姿和事后结构位姿下的地图表面距离。"""
import argparse
import hashlib
import json
from decimal import Decimal
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from reference_check import apply, pcd_xyz
from view_run import save_cloud, write_json


def reference_poses(trajectory, alignment, lever, requested):
    poses = {}
    with trajectory.open(encoding="ascii") as stream:
        for line in stream:
            if not line.strip() or line.startswith("#"):
                continue
            stamp, *values = line.split()
            ns = int(Decimal(stamp) * 10**9)
            if ns not in requested:
                continue
            row = np.array(values, dtype=float)
            pose = np.eye(4)
            pose[:3, :3] = Rotation.from_quat(row[3:]).as_matrix()
            pose[:3, 3] = row[:3]
            poses[ns] = alignment @ pose @ lever
    if set(poses) != requested:
        raise ValueError("selected stamps must coincide with the dense structural trajectory")
    return poses


def compare(args):
    scans = {int(p.stem): p for p in args.scans.glob("*.pcd")}
    if not scans:
        raise ValueError("no selected measurements")
    def read(path):
        return json.loads(path.read_bytes())
    with (args.run / "localization.jsonl").open(encoding="utf8") as stream:
        records = [r for line in stream if (r := json.loads(line))["kind"] == "match"
                   and r["stamp_ns"] in scans and r["accepted"] and r["localization_valid"]]
    if {r["stamp_ns"] for r in records} != set(scans) or len(records) != len(scans):
        raise ValueError("expected exactly one published map pose at each selected stamp")
    alignment = np.asarray(read(args.alignment)["T"])
    lever = np.asarray(read(args.run / "entry_used.json")["T_I_L"])
    poses = reference_poses(args.reference, alignment, lever, set(scans))
    target = pcd_xyz(args.map)
    tree = cKDTree(target)
    args.out.mkdir(parents=True, exist_ok=True)
    report = []
    for record in records:
        stamp = record["stamp_ns"]
        measurement = pcd_xyz(scans[stamp])
        xyz = np.ascontiguousarray(measurement[::max(1, int(np.ceil(len(measurement)/12000)))], dtype="<f4")
        digest = hashlib.sha256(xyz.tobytes()).hexdigest()
        if digest != record["scan_fingerprint"] or len(xyz) != record["submitted_points"]:
            raise ValueError(f"point array differs from the original joint run at {stamp}")
        published = np.asarray(record["T_map_source"])
        target_pose = poses[stamp]
        case = dict(stamp_ns=stamp, points=len(xyz), original_xyz_sha256=digest,
                    map_sha256=record["map_sha256"], original_state=record["state"],
                    online_rmse_m=record["result"]["rmse"], online_inlier_ratio=record["result"]["inlier_ratio"],
                    T_map_L_published=published.tolist(), T_map_L_retrospective=target_pose.tolist(),
                    position_difference_m=float(np.linalg.norm(published[:3, 3]-target_pose[:3, 3])),
                    orientation_difference_deg=float(np.rad2deg(Rotation.from_matrix(
                        published[:3, :3].T @ target_pose[:3, :3]).magnitude())))
        for name, pose in (("predicted", np.asarray(record["result"]["initial"])),
                           ("published", published), ("retrospective", target_pose)):
            points = apply(pose, xyz)
            distance = tree.query(points, k=1)[0]
            inside = distance <= .20
            case[name] = dict(nearest_p50_m=float(np.median(distance)),
                              nearest_p90_m=float(np.quantile(distance, .9)),
                              fraction_within_0_20m=float(inside.mean()))
            save_cloud(args.out / f"{stamp}_{name}.pcd", points)
        report.append(case)
    write_json(args.out / "comparison.json", dict(run=args.run.name, geometry="all submitted XYZ to frozen 6 cm map",
               reference="same-stamp archived structural trajectory, used only after replay", cases=report))


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    for key in ("run", "scans", "map", "reference", "alignment", "out"):
        p.add_argument(key, type=Path)
    compare(p.parse_args())
