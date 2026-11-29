"""在板端让固定扫描走同一个 R2 工作器，支持共同初值对照和 R3 状态机。"""
import argparse
import csv
import hashlib
import json
import time
import sys
from itertools import islice
from pathlib import Path

import numpy as np
from types import SimpleNamespace

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "src/culvert_localization/scripts"))
from localization_io import Server, map_request, pose_matrix, se3


def matrix(position, xyzw):
    return pose_matrix(SimpleNamespace(position=SimpleNamespace(**dict(zip("xyz", position))),
                                       orientation=SimpleNamespace(**dict(zip("xyzw", xyzw)))))


def iter_scans(index, keyframes):
    with index.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            pos = [float(row[k]) for k in (("x", "y", "z") if keyframes else ("tx", "ty", "tz"))]
            quat = [float(row[k]) for k in ("qx", "qy", "qz", "qw")]
            yield int(row["stamp_ns"]), index.parent / row["cloud" if keyframes else "pcd"], matrix(pos, quat)


def pair_history(index, extrinsic):
    run = index.parent.parent
    proof = json.loads((run/"frontend_capture.json").read_text())
    if not (proof["assertions"]["source_exact_nonempty"] and
            proof["source_exact_pairs"] == proof["streams"]["state"]["count"] == proof["streams"]["scan"]["count"]):
        raise ValueError("dense states do not all have matching scans")
    with (run/"source_states.csv").open(newline="") as f:
        for r in csv.DictReader(f):
            pose=matrix([float(r[k]) for k in ("tx","ty","tz")],[float(r[k]) for k in ("qx","qy","qz","qw")])
            yield int(r["stamp_ns"]), pose@extrinsic


def compact(reply):
    keys = ("backend", "ok", "accepted", "reason", "failed_gates", "converged", "initial", "T_target_source",
            "T_map_W", "stamp_ns", "map_sha256", "generation", "rmse", "inlier_ratio",
            "weak_ratio", "weak_ratio_se3", "correction_translation_m", "correction_angle_deg",
            "scan_points", "backend_ms", "elapsed_ms", "evaluation_ms", "cpu_ms",
            "peak_rss_kib_process", "submap")
    result = {k: reply[k] for k in keys if k in reply}
    if "quality" in reply:
        result["quality"] = {k: reply["quality"][k] for k in ("cell_coverage", "plane_support",
            "weak_direction_xy_scaled_yaw", "weak_direction_se3") if k in reply["quality"]}
    if "gicp" in reply.get("stages", {}):
        result["target_preprocess_ms"] = reply["stages"]["gicp"]["target_preprocess_ms"]
    return result


def encode(obj):
    if isinstance(obj, np.ndarray):
        return obj.tolist()
    if isinstance(obj, np.generic):
        return obj.item()
    raise TypeError(type(obj).__name__)


def run(args):
    meta = map_request(args.map)
    spec = json.loads(args.entry.read_text(encoding="utf-8"))
    if (meta["id"], meta["version"], meta["sha256"]) != (spec["map_id"], spec["map_version"], spec["map_sha256"]):
        raise ValueError("entry map binding differs from manifest")
    entries = spec["entries"]
    if args.keyframes:
        # 归档关键帧中点和状态均为 IMU 系。入口文件则定义首帧 LiDAR 位姿。
        lidar_from_imu = np.linalg.inv(se3(spec["T_I_L"]))
        entries = [dict(row, matrix=(se3(row["matrix"]) @ lidar_from_imu).tolist()) for row in entries]
    source = "imu" if args.keyframes else "livo_lidar"
    worker = Server(str(args.server))
    try:
        loaded = worker.transact(meta)
        if not loaded["ok"]:
            raise ValueError(loaded["reason"])
        version = loaded["generation"]
        if args.policy == "track":
            from localization_state import Gates, LocalizationState
            state = LocalizationState(Gates(validity_s=args.validity_s))
            state.bind(meta, version, entries, source, args.backend)
            history = iter(()) if args.keyframes else pair_history(args.index,se3(spec["T_I_L"]))
            next_pair = next(history,None)
            def advance_pairs(until_ns):
                nonlocal next_pair
                while next_pair is not None and next_pair[0]<=until_ns:
                    ns,pose=next_pair
                    state.note_pair(ns,pose,(ns-ref_stamp)*1.e-9)
                    next_pair=next(history,None)
        scans = iter_scans(args.index, args.keyframes)
        args.out.parent.mkdir(parents=True, exist_ok=True)
        with args.out.open("x", encoding="utf8", buffering=1) as out:
            def emit(row):
                out.write(json.dumps(row, ensure_ascii=False, allow_nan=False, default=encode, separators=(",", ":")) + "\n")
            emit(dict(kind="load", source=source, index=str(args.index), policy=args.policy, backend=args.backend,
                      radius_m=args.radius, budget_ms=args.budget_ms, entry=entries, result=loaded))
            ref_stamp = None
            completed_ns = 0
            for stamp, path, local in islice(scans, 0, args.limit, args.stride):
                if ref_stamp is None:
                    ref_stamp = stamp
                    anchor = np.linalg.inv(local)
                if args.policy == "common":
                    guesses = {e["id"]: se3(e["matrix"]) @ anchor @ local for e in entries}
                else:
                    now_ns = max(completed_ns, stamp)
                    advance_pairs(now_ns)
                    state.tick(now_ns, (now_ns-ref_stamp)*1.e-9)
                    state.note_pair(stamp, local, (now_ns-ref_stamp)*1.e-9)
                    guesses = state.predictions(local)
                started = time.monotonic()
                replies = {}
                total_budget = args.budget_ms if len(guesses) <= 1 else args.search_budget_ms
                for name, transform in guesses.items():
                    remaining = total_budget - (time.monotonic() - started) * 1000
                    if remaining <= 0:
                        break
                    request = dict(op="match", generation=version, backend=args.backend, threads=2,
                                   source_frame=source, stamp_ns=stamp, scan_id=str(stamp),
                                   initial=np.asarray(transform).tolist(), local=local.tolist(),
                                   scan_path=str(path.resolve()), radius=args.radius, budget_ms=min(args.budget_ms,remaining))
                    replies[name] = worker.transact(request)
                    if replies[name].get("backend") != args.backend:
                        raise ValueError("worker returned an unexpected backend")
                wall_ms = (time.monotonic() - started) * 1000
                decision = {}
                if args.policy == "track":
                    completed_ns = now_ns + int(wall_ms*1.e6)
                    advance_pairs(completed_ns)
                    fingerprint = hashlib.sha256(path.read_bytes()).hexdigest()
                    decision = state.observe(stamp, str(stamp), local, replies, completed_ns,
                                             (completed_ns-ref_stamp)*1.e-9, fingerprint,
                                             submitted_predictions=guesses)
                emit(dict(kind="scan", stamp_ns=stamp, pcd=str(path), T_W_source=local,
                          wall_ms=wall_ms, candidates={k: compact(v) for k,v in replies.items()}, decision=decision))
    finally:
        worker.close()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("map", type=Path)
    parser.add_argument("entry", type=Path)
    parser.add_argument("index", type=Path)
    parser.add_argument("out", type=Path)
    parser.add_argument("--server", type=Path, default=ROOT/"install/culvert_registration/lib/culvert_registration/registration_server")
    parser.add_argument("--backend", choices=("gicp", "icp"), default="gicp")
    parser.add_argument("--policy", choices=("common", "track"), default="track")
    parser.add_argument("--keyframes", action="store_true", help="输入同刻 IMU 关键帧，入口仍为 LiDAR 位姿")
    parser.add_argument("--radius", type=float, default=10.)
    parser.add_argument("--budget-ms", type=float, default=500.)
    parser.add_argument("--search-budget-ms", type=float, default=1500.)
    parser.add_argument("--validity-s", type=float, default=1.25)
    parser.add_argument("--limit", type=int)
    parser.add_argument("--stride", type=int, default=1)
    run(parser.parse_args())
