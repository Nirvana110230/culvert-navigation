"""Compare fixed, independently initialized R2 matches against an evaluation-only structural reference."""
import argparse
import ast
from collections import Counter
import csv
from decimal import Decimal
import json
import os
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from map_prior import HASHES, sha256, write_json


PROJECT = Path(os.environ.get("CULVERT_DATA_PROJECT", Path(__file__).resolve().parents[2])).resolve()
WORKSPACE = PROJECT.parent
ARTIFACTS = PROJECT / "artifacts/R3_2026-11-29"
EVIDENCE = PROJECT / "docs/R3_2026-11-29/evidence"
GEOMETRY_SCRIPT = WORKSPACE / "docs/mainline/2026-11-28/third_corridor_test/geometry/evaluate.py"
THIRD_TRAJECTORY = WORKSPACE / "data/corridor_runs/20261128_third_mapping/structure/trajectory_after.tum"
SECOND = Path("E:/FAST-LIVO2_历史实验数据归档_20261129/第二轮走廊建图实验/板端原始目录/data/robot/livo_pgo_dev/z_geometry_20261128")
GROUPS = {"entrance": "起始房间原点附近", "main": "主干直廊", "other_straight": "其他具名直廊",
          "corner": "具名转角", "unknown": "未确认路段"}


def read_json(path):
    return json.loads(path.read_text(encoding="utf-8"))


def write_rows(path, rows):
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def matrices(trajectory):
    stamps, poses = [], []
    with trajectory.open(encoding="ascii") as stream:
        for line in stream:
            if not line.strip() or line.startswith("#"):
                continue
            stamp, *data = line.split()
            xyzq = np.array(data, dtype=float)
            pose = np.eye(4)
            pose[:3, 3] = xyzq[:3]
            pose[:3, :3] = Rotation.from_quat(xyzq[3:]).as_matrix()
            stamps.append(int(Decimal(stamp) * 10 ** 9))
            poses.append(pose)
    if any(a >= b for a, b in zip(stamps, stamps[1:])):
        raise ValueError(f"Nonmonotone reference stamps: {trajectory}")
    return stamps, np.stack(poses)


def line_distance(position, path):
    edge = np.diff(path, axis=0)
    length = np.linalg.norm(edge, axis=1)
    projection = np.clip(np.sum((position - path[:-1]) * edge, axis=1) /
                         np.maximum(length * length, 1.0e-12), 0.0, 1.0)
    distance = np.linalg.norm(position - (path[:-1] + projection[:, None] * edge), axis=1)
    k = int(np.argmin(distance))
    return float(distance[k]), float(length[:k].sum() + projection[k] * length[k])


def definitions(third, script):
    assignments = {node.targets[0].id: ast.literal_eval(node.value) for node in ast.parse(script.read_text(encoding="utf-8")).body
                   if isinstance(node, ast.Assign) and isinstance(node.targets[0], ast.Name) and node.targets[0].id in ("SEG", "CORNERS")}
    xy = third[:, :2, 3]
    segments = {}
    for key, (title, ranges, endpoints) in assignments["SEG"].items():
        axis = xy[endpoints[1]] - xy[endpoints[0]]
        segments[key] = (title, [xy[a:b + 1] for a, b in ranges], axis / np.linalg.norm(axis))
    corners = {}
    for key, (title, ids, center) in assignments["CORNERS"].items():
        path = xy[ids]
        arc = np.linalg.norm(np.diff(path, axis=0), axis=1)[:ids.index(center)].sum()
        corners[key] = (title, path, arc)
    return xy[0], segments, corners


def place(reference, i, definition):
    start, segments, corners = definition
    xy = reference[i, :2, 3]
    corner_candidates = []
    for key, (title, path, center) in corners.items():
        lateral, s = line_distance(xy, path)
        if lateral <= 2.3 and abs(s - center) <= 4.0:
            corner_candidates.append((np.hypot(lateral, s - center), key))
    if corner_candidates:
        _, key = min(corner_candidates)
        return "corner", key, "not_straight", None
    if np.linalg.norm(xy - start) <= 3.0:
        return "entrance", "start_room_3m", "not_straight", None
    distances = sorted((min(line_distance(xy, line)[0] for line in paths), key)
                       for key, (_, paths, _) in segments.items())
    closest, key = distances[0]
    if closest > 2.3 or distances[1][0] - closest < 0.45:
        return "unknown", "unassigned", "unconfirmed", None
    axis = segments[key][2]
    chord = reference[min(len(reference) - 1, i + 2), :2, 3] - reference[max(0, i - 2), :2, 3]
    distance = np.linalg.norm(chord)
    direction = "motion_uncertain"
    if distance >= 0.8:
        dot = (chord @ axis) / distance
        direction = "oblique"
        if abs(dot) >= np.cos(np.deg2rad(35)):
            direction = "forward" if dot > 0 else "reverse"
    return "main" if key == "main" else "other_straight", key, direction, axis


def read_trial(path, backend, prior):
    with path.open(encoding="utf-8") as f:
        header = json.loads(next(f))
        events = [json.loads(row) for row in f]
    if ((header["backend"], header["policy"], header["source"]) != (backend, "common", "imu")
            or header["result"]["map"]["sha256"] != prior["sha256"]):
        raise ValueError(f"Backend/policy/frame/prior mismatch in {path}")
    requests = []
    for event in events:
        if event["kind"] != "scan" or len(event["candidates"]) != 1 or event["decision"]:
            raise ValueError("Expected independent single-candidate evaluations")
        reply = next(iter(event["candidates"].values()))
        if ("backend" in reply and reply["backend"] != backend) or (backend == "icp" and reply.get("backend") != "icp"):
            raise ValueError(f"Wrong reply backend at {event['stamp_ns']}")
        if backend == "icp" and (reply.get("reason", "").startswith("gicp") or "target_preprocess_ms" in reply):
            raise ValueError(f"GICP evidence in claimed ICP reply at {event['stamp_ns']}")
        if backend == "gicp" and reply.get("T_target_source") is not None and "target_preprocess_ms" not in reply:
            raise ValueError(f"GICP final candidate lacks GICP stage evidence at {event['stamp_ns']}")
        if reply["map_sha256"] != prior["sha256"] or reply["stamp_ns"] != event["stamp_ns"]:
            raise ValueError(f"Returned identity mismatch at {event['stamp_ns']}")
        requests.append((event, reply))
    return header, requests


def rigid_errors(candidate, reference):
    delta = candidate[:3, 3] - reference[:3, 3]
    angle = Rotation.from_matrix(reference[:3, :3].T @ candidate[:3, :3]).magnitude()
    return delta, float(np.linalg.norm(delta)), float(np.rad2deg(angle))


def dist_stats(values):
    vals = [v for v in values if v is not None and np.isfinite(v)]
    if not vals:
        return {"n": 0}
    return {"n": len(vals), **{k: float(v) for k, v in zip(
        ("min", "p50", "p90", "p95", "max"), np.quantile(vals, [0, 0.5, 0.9, 0.95, 1]))}}


def aggregate(rows):
    accepted = [r for r in rows if r["accepted"]]
    return {"total": len(rows), "accepted": len(accepted),
            "first_reason": dict(Counter(r["reason"] for r in rows)),
            "failed_gates": dict(Counter(g for r in rows for g in r["failed_gates"].split("|") if g)),
            "initial_position_m_all": dist_stats(r["initial_position_ref_m"] for r in rows),
            "initial_position_m_accepted": dist_stats(r["initial_position_ref_m"] for r in accepted),
            "candidate_position_m_accepted": dist_stats(r["candidate_position_ref_m"] for r in accepted),
            "candidate_angle_deg_accepted": dist_stats(r["candidate_angle_ref_deg"] for r in accepted),
            "candidate_position_m_rejected": dist_stats(r["candidate_position_ref_m"] for r in rows if not r["accepted"]),
            "abs_along_axis_m_accepted": dist_stats(abs(r["along_ref_m"]) for r in accepted if r["along_ref_m"] is not None),
            "abs_lateral_m_accepted": dist_stats(abs(r["lateral_ref_m"]) for r in accepted if r["lateral_ref_m"] is not None),
            "accepted_within_0_3m_of_reference": sum(r["candidate_position_ref_m"] <= .3 for r in accepted),
            "accepted_over_1m_from_reference": sum(r["candidate_position_ref_m"] > 1.0 for r in accepted),
            "accepted_over_2m_from_reference": sum(r["candidate_position_ref_m"] > 2.0 for r in accepted),
            "closer_to_reference_after_match": sum(r["candidate_position_ref_m"] < r["initial_position_ref_m"] for r in accepted),
            "worker_elapsed_ms_all": dist_stats(r["worker_ms"] for r in rows),
            "worker_cpu_ms_all": dist_stats(r["worker_cpu_ms"] for r in rows),
            "rss_process_high_water_kib": max((r["rss_kib"] for r in rows), default=None)}


def compare(args):
    out, data = args.evidence, args.extended
    out.mkdir(parents=True, exist_ok=True)
    if sha256(args.third) != HASHES["trajectory_after.tum"]:
        raise ValueError("Expected frozen third-run C trajectory")
    post = args.second / "front_structure/trajectory_after.tum"
    second_stamps, native_reference = matrices(post)
    _, third = matrices(args.third)
    reference = np.asarray(read_json(args.alignment)["T"]) @ native_reference
    lookup = {stamp: k for k, stamp in enumerate(second_stamps)}
    definition = definitions(third, args.geometry_script)
    index = read_json(args.map_dir / "map_index.json")
    prior = index["result"]
    front = args.second / "front_static/keyframes"
    with (front / "index.csv").open(newline="", encoding="utf-8") as file:
        native_index = {int(row["stamp_ns"]): row for row in csv.DictReader(file)}
    paths = {"gicp": data / "common_gicp.jsonl"}
    if args.icp:
        paths["icp"] = args.icp
    headers, runs, rows, all_poses = {}, {}, [], {}
    comparison_checked = False
    for backend, path in paths.items():
        headers[backend], runs[backend] = read_trial(path, backend, prior)
    if len(runs) == 2:
        for field in ("source", "index", "policy", "entry", "radius_m", "budget_ms"):
            if headers["icp"][field] != headers["gicp"][field]:
                raise ValueError(f"Different common-input header: {field}")
        if len(runs["gicp"]) != len(runs["icp"]):
            raise ValueError("Different scan counts")
        for (ea, a), (eb, b) in zip(runs["gicp"], runs["icp"]):
            if (any(ea[k] != eb[k] for k in ("stamp_ns", "pcd", "T_W_source")) or
                    not np.array_equal(a["initial"], b["initial"]) or a["scan_points"] != b["scan_points"] or
                    a["generation"] != b["generation"] or a["map_sha256"] != b["map_sha256"]):
                raise ValueError("Paired frame, geometry, generation, or shared initial differs")
        comparison_checked = True
    for backend, pairs in runs.items():
        t0 = pairs[0][0]["stamp_ns"]
        observed_ids = []
        for event, reply in pairs:
            stamp = event["stamp_ns"]
            position = lookup[stamp]
            native = native_index[stamp]
            k = int(native["id"])
            observed_ids.append(k)
            if Path(event["pcd"]).name != Path(native["cloud"]).name:
                raise ValueError(f"Source cloud mismatch {k}")
            ref = reference[position]
            key = (stamp, backend)
            init = np.array(reply["initial"])
            candidate = np.array(reply["T_target_source"]) if reply["T_target_source"] is not None else None
            all_poses[key] = (ref, init, candidate, event, reply)
            _, init_dist, init_angle = rigid_errors(init, ref)
            delta, err, angle = (None, None, None) if candidate is None else rigid_errors(candidate, ref)
            group, region, direction, axis = place(reference, position, definition)
            useful_axis = axis is not None and delta is not None
            sub = reply.get("submap", {})
            rows.append({"backend": backend, "frame_id": k, "stamp_ns": stamp, "elapsed_s": (stamp-t0) * 1e-9,
                "region_group": group, "region": region, "travel_direction": direction,
                "accepted": reply["accepted"], "reason": reply["reason"], "failed_gates": "|".join(reply.get("failed_gates") or []),
                "reference_x_m": ref[0, 3], "reference_y_m": ref[1, 3], "reference_z_m": ref[2, 3],
                "initial_position_ref_m": init_dist, "initial_angle_ref_deg": init_angle,
                "candidate_position_ref_m": err, "candidate_angle_ref_deg": angle,
                "along_ref_m": float(delta[:2] @ axis) if useful_axis else None,
                "lateral_ref_m": float(delta[:2] @ [-axis[1], axis[0]]) if useful_axis else None,
                "z_ref_m": None if delta is None else delta[2],
                "rmse_m": reply.get("rmse"), "inlier_ratio": reply.get("inlier_ratio"),
                "weak_ratio": reply.get("weak_ratio"), "weak_ratio_se3": reply.get("weak_ratio_se3"),
                "correction_m": reply.get("correction_translation_m"), "worker_ms": reply["elapsed_ms"],
                "worker_cpu_ms": reply["cpu_ms"], "rss_kib": reply["peak_rss_kib_process"],
                "cache_hit": sub.get("cached"), "target_fine_points": sub.get("fine_points"), "scan_points": reply["scan_points"]})
        if observed_ids != list(range(0, len(native_index), 8)):
            raise ValueError("Source rows are not the declared complete stride-8 selection")
    summary = {"policy": "independent single candidate, every eighth archived IMU keyframe, same odometry-propagated entrance prior per backend",
               "not_state_machine": True, "same_input_pair_checked": comparison_checked,
               "time_join": "exact integer nanoseconds, TUM text via Decimal, no interpolation",
               "reference": {"path": str(post), "sha256": sha256(post), "alignment_sha256": sha256(args.alignment),
                            "T_G3_G2ref": read_json(args.alignment)["T"],
                            "scope": "second front_structure posterior aligned to third C. Internal consistency only; no absolute or independent truth."},
               "sources": {k: {"file": p.name, "sha256": sha256(p), "reported_backend": headers[k]["backend"],
                               "radius_m": headers[k]["radius_m"], "budget_ms": headers[k]["budget_ms"],
                               "explicit_reply_backend_count": sum("backend" in b for _, b in runs[k])}
                           for k, p in paths.items()},
               "frozen_C_traj_sha256": sha256(args.third), "prior_sha256": prior["sha256"],
               "region_definition_script_sha256": sha256(args.geometry_script),
               "region_rules": {"origin_radius_m": 3.0, "corridor_lateral_m": 2.3, "competing_margin_m": .45,
                                "corner_center_arclength_abs_m": 4.0, "motion_chord_min_m": .8,
                                "motion_chord": "full second reference i-2 to i+2",
                                "axis_direction_tolerance_deg": 35,
                                "direction_reference": "ordered third C endpoint frames from published SEG definitions",
                                "selection": "use aligned second reference positions only. Corner arcs first, then start, then closest unambiguous named C path."},
               "totals": {}, "by_region": {}, "by_travel": {}}
    for backend in paths:
        selected = [r for r in rows if r["backend"] == backend]
        summary["totals"][backend] = aggregate(selected)
        summary["by_region"][backend] = {key: aggregate([r for r in selected if r["region_group"] == key]) for key in GROUPS}
        summary["by_travel"][backend] = {key: aggregate([r for r in selected if r["travel_direction"] == key])
                                         for key in sorted({r["travel_direction"] for r in selected})}
    if comparison_checked:
        paired = list(zip([r for r in rows if r["backend"] == "gicp"], [r for r in rows if r["backend"] == "icp"]))
        both = [(g, i) for g, i in paired if g["accepted"] and i["accepted"]]
        summary["paired"] = {"N": len(paired), "both_accepted": len(both),
            "only_icp": sum(i["accepted"] and not g["accepted"] for g, i in paired),
            "only_gicp": sum(g["accepted"] and not i["accepted"] for g, i in paired),
            "both_rejected": sum(not g["accepted"] and not i["accepted"] for g, i in paired),
            "common_accepted_gicp_ref_m": dist_stats(g["candidate_position_ref_m"] for g, i in both),
            "common_accepted_icp_ref_m": dist_stats(i["candidate_position_ref_m"] for g, i in both),
            "common_accepted_backend_separation_m": dist_stats(np.linalg.norm(all_poses[(g["stamp_ns"], "gicp")][2][:3, 3] -
                                    all_poses[(i["stamp_ns"], "icp")][2][:3, 3]) for g, i in both)}
    write_rows(out / "extended_frames.csv", rows)
    group_rows = []
    for backend in paths:
        for family in ("by_region", "by_travel"):
            for group, s in summary[family][backend].items():
                group_rows.append({"backend": backend, "family": family, "group": group, "frames": s["total"],
                    "accepted": s["accepted"], "accepted_fraction": s["accepted"] / s["total"] if s["total"] else None,
                    "accepted_ref_distance_p50_m": s["candidate_position_m_accepted"].get("p50"),
                    "accepted_ref_distance_p95_m": s["candidate_position_m_accepted"].get("p95"),
                    "accepted_ref_angle_p50_deg": s["candidate_angle_deg_accepted"].get("p50"),
                    "accepted_ref_angle_p95_deg": s["candidate_angle_deg_accepted"].get("p95"),
                    "accepted_ref_along_abs_p95_m": s["abs_along_axis_m_accepted"].get("p95"),
                    "accepted_ref_lateral_abs_p95_m": s["abs_lateral_m_accepted"].get("p95"),
                    "accepted_over_1m_from_reference": s["accepted_over_1m_from_reference"]})
    write_rows(out / "extended_groups.csv", group_rows)
    write_json(out / "extended_metrics.json", summary)
    return rows, runs, all_poses, summary, reference


def arguments():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--second", type=Path, default=SECOND)
    parser.add_argument("--third", type=Path, default=THIRD_TRAJECTORY)
    parser.add_argument("--alignment", type=Path, default=EVIDENCE / "reference_alignment.json")
    parser.add_argument("--geometry-script", type=Path, default=GEOMETRY_SCRIPT)
    parser.add_argument("--extended", type=Path, default=ARTIFACTS / "extended")
    parser.add_argument("--map-dir", type=Path, default=ARTIFACTS / "map")
    parser.add_argument("--evidence", type=Path, default=EVIDENCE)
    parser.add_argument("--icp", type=Path, help="Validated ICP JSONL; the historical mislabeled second GICP file is rejected")
    return parser


if __name__ == "__main__":
    args = arguments().parse_args()
    results = compare(args)
    print({k: (v["accepted"], v["total"]) for k, v in results[3]["totals"].items()})
