"""Check paired native replies, exact retrospective stamps, CloudCompare outputs, and transformed scans."""
import csv
from decimal import Decimal
import re
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from extended_evaluate import arguments, read_json, read_trial
from map_prior import sha256, write_json, xyz_memmap


def pcd_from_log(log):
    current = None
    found = {}
    for line in log.read_text(encoding="utf-8-sig").splitlines():
        if "Opening file:" in line:
            current = line.split("Opening file: '", 1)[1].rsplit("'", 1)[0].replace(chr(92), "/")
        match = re.search(r"Found one cloud with ([0-9]+) points", line)
        if match:
            key = current.rsplit("/extended/", 1)[1]
            if key in found:
                raise ValueError(f"Duplicate CloudCompare load record {key}")
            found[key] = int(match.group(1))
    return found


def check(args):
    evidence = args.evidence
    artifacts = args.extended
    idx = read_json(args.map_dir / "map_index.json")
    prior = xyz_memmap(args.map_dir / idx["result"]["file"])
    gallery = read_json(evidence / "extended_gallery.json")
    metrics = read_json(evidence / "extended_metrics.json")
    if not metrics["same_input_pair_checked"]:
        raise ValueError("Both native backends required")
    with (evidence / "extended_frames.csv").open(encoding="utf-8-sig", newline="") as stream:
        table = list(csv.DictReader(stream))
    if len(table) != metrics["paired"]["N"] * 2:
        raise ValueError("Frame table size mismatch")
    reference_txt = args.second / "front_structure/trajectory_after.tum"
    fixed = np.asarray(read_json(args.alignment)["T"])
    ref = {}
    for line in reference_txt.read_text(encoding="ascii").splitlines():
        stamp, *values = line.split()
        ref[int(Decimal(stamp)*10**9)] = fixed[:3, :3] @ np.asarray(values[:3], dtype=float) + fixed[:3, 3]
    distinct = {}
    max_ref_delta = 0.0
    for backend in ("icp", "gicp"):
        entry = metrics["sources"][backend]
        path = artifacts / entry["file"]
        if sha256(path) != entry["sha256"]:
            raise ValueError(f"JSONL checksum mismatch {backend}")
        head, samples = read_trial(path, backend, idx["result"])
        recorded = {int(r["stamp_ns"]): r for r in table if r["backend"] == backend}
        distinct[backend] = sum("backend" in sample for _, sample in samples)
        for event, sample in samples:
            stamp = event["stamp_ns"]
            candidate = sample["T_target_source"]
            row = recorded[stamp]
            if row["reason"] != sample["reason"] or (row["accepted"] == "True") != sample["accepted"]:
                raise ValueError("Candidate decision mismatch")
            if candidate is not None:
                gap = np.linalg.norm(np.asarray(candidate)[:3,3] - ref[stamp])
                max_ref_delta = max(max_ref_delta, abs(gap - float(row["candidate_position_ref_m"])))
                if max_ref_delta > 1e-8:
                    raise ValueError("Position discrepancy recomputation failed")
        if len(samples) != len(recorded) or head["source"] != "imu":
            raise ValueError("Trial count/frame mismatch")
    bad_trial = artifacts / "common_icp.jsonl"
    try:
        read_trial(bad_trial, "icp", idx["result"])
    except ValueError:
        mislabeled_rejected = True
    else:
        raise ValueError("Mislabeled GICP duplicate was admitted as ICP")
    observed = pcd_from_log(evidence / "extended_cloudcompare.log")
    expected = {}
    def verify_file(rel, digest, count):
        path = artifacts / rel
        pts = xyz_memmap(path)
        if len(pts) != count or sha256(path) != digest:
            raise ValueError(f"Cloud provenance mismatch {rel}")
        expected[rel] = count
        return pts

    transform_worst = 0.0
    for case in gallery["case_overlays"]:
        raw_file = args.second / "front_static/keyframes/clouds" / f"{case['frame_id']}.pcd"
        src = np.asarray(xyz_memmap(raw_file)).astype(float)
        if len(src) != case["raw_scan_points"] or sha256(raw_file) != case["raw_sha256"]:
            raise ValueError("Example source identity mismatch")
        for name, f in case["clouds"].items():
            xyz = verify_file(f["file"], f["sha256"], f["points"])
            if name == "prior_local_6cm":
                distance = np.linalg.norm(prior - np.array(case["target_center_m"]), axis=1)
                if not np.array_equal(prior[distance <= case["target_effective_radius_m"]], xyz):
                    raise ValueError("Local target sphere differs")
            else:
                transform = np.array(case["T_G3_I"][name])
                restored = Rotation.from_matrix(transform[:3,:3]).apply(src) + transform[:3,3]
                deviation = float(np.abs(restored - xyz).max())
                transform_worst = max(transform_worst, deviation)
                if deviation > 1e-5:
                    raise ValueError(f"Transformed sample differs {case['frame_id']} {name}")
    for f in gallery["trajectory_files"].values():
        points = verify_file(f["pcd"], f["pcd_sha256"], f["points"])
        path = artifacts / f["tum"]
        if sha256(path) != f["tum_sha256"]:
            raise ValueError("Trajectory checksum mismatch")
        text = np.loadtxt(path)
        if len(text) != len(points) or np.max(np.abs(points - text[:,1:4])) > 1e-5:
            raise ValueError("TUM and PCD path coordinates differ")
    if observed != expected:
        raise ValueError("CloudCompare loaded counts do not match complete gallery inventory")
    result = {"matched_pairs": metrics["paired"]["N"], "native_replies": len(table), "explicit_backend_fields": distinct,
              "all_reference_stamps_exact": True, "max_recomputed_position_difference_m": max_ref_delta,
              "mislabeled_trial_rejected": mislabeled_rejected, "mislabeled_trial_sha256": sha256(bad_trial),
              "trajectory_clouds": len(gallery["trajectory_files"]), "examples": len(gallery["case_overlays"]),
              "cloudcompare_checked_pcd_files": len(expected), "checked_cloud_points_total": sum(expected.values()),
              "max_full_scan_float32_coordinate_roundoff_m": transform_worst, "all_checks_passed": True}
    write_json(evidence / "extended_verification.json", result)
    print(result)


if __name__ == "__main__":
    check(arguments().parse_args())
