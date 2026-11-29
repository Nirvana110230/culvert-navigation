"""Validate the frozen prior and R2 bounded runtime spatial queries on the board."""
import argparse
from datetime import datetime, timezone
import importlib.util
import json
from pathlib import Path
import platform

import numpy as np

from map_entry import first_frame
from map_prior import sha256, write_json, xyz_memmap


def old_io(path):
    spec = importlib.util.spec_from_file_location("validated_localization_io", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def validate(args):
    directory = args.map_dir
    index = json.loads((directory / "map_index.json").read_text())
    io = old_io(args.io)
    request = io.map_request(directory / "manifest.json")
    if request != dict(index["worker_load"], path=str((directory / index["result"]["file"]).resolve())):
        raise ValueError("Flat manifest and index disagree")
    started = datetime.now(timezone.utc).isoformat()
    raw_hashes = {}
    for file in [index["result"], *index["inspection_samples"]]:
        path = directory / file["file"]
        digest = sha256(path)
        if (digest != file["sha256"] or path.stat().st_size != file["bytes"]
                or len(xyz_memmap(path)) != file["points"]):
            raise ValueError(f"Artifact hash/layout/size mismatch: {path}")
        raw_hashes[file["file"]] = digest
    for filename in ("manifest.json", "map_index.json", "entry_second.json", "entry_second_multi.json"):
        raw_hashes[filename] = sha256(directory / filename)

    first, local, _, extrinsic = first_frame(args.frontend)
    policy = json.loads((directory / "entry_second.json").read_text())
    initial_imu = io.se3(policy["entries"][0]["matrix"]) @ np.linalg.inv(extrinsic)
    worker = io.Server(str(args.server))
    queries = []
    positions = {site["id"]: site["center_m"] for site in index["inspection_samples"]}
    cases = [("room", [0., 0., 0.], 10.0), ("same_cell", [0.2, 0., 0.], 10.0),
             ("adjacent_cell", [0.8, 0., 0.], 10.0),
             ("junction", positions["room_corridor_junction"], 10.0),
             ("straight", positions["straight_corridor"], 10.0), ("north", positions["north_turn"], 10.0),
             ("room_after_eviction", [0., 0., 0.], 10.0),
             ("unmapped", [200., 200., 0.], 10.0), ("oversized", [0., 0., 0.], 100.0)]
    try:
        loaded = worker.transact(request)
        if not loaded["ok"]:
            raise ValueError(f"Worker load failed: {loaded}")
        match = dict(op="match", source_frame="imu", scan_id=first["id"], stamp_ns=int(first["stamp_ns"]),
                     generation=loaded["generation"], local=local.tolist(), threads=1,
                     scan_path=str(args.frontend / "keyframes" / first["cloud"]), backend="icp")
        # R2 offers its spatial query inside match. A deliberately tiny budget stops after lookup.
        for name, center, radius in cases:
            initial = initial_imu.copy()
            initial[:3, 3] = center
            reply = worker.transact(dict(match, initial=initial.tolist(), radius=radius, budget_ms=0.0001))
            queries.append({"name": name, "request_center_m": center, "requested_radius_m": radius,
                            "reply": reply})
        first_match = worker.transact(dict(match, initial=initial_imu.tolist(), radius=10., budget_ms=3000.0))
    finally:
        worker.close()

    # Cross-check the common footprint of adjacent actual cache anchors on the independent 6 cm master.
    prior = xyz_memmap(directory / index["result"]["file"])
    membership = []
    for i in [0, 2]:
        sub = queries[i]["reply"]["submap"]
        delta = prior - np.asarray(sub["cache_center_m"])
        membership.append(np.einsum("ij,ij->i", delta, delta) <= sub["effective_radius_m"] ** 2)
    overlap = {
        "point_layer": "6 cm prior; runtime uses its 10 cm and 25 cm layers",
        "n_A": int(np.sum(membership[0])), "n_B": int(np.sum(membership[1])),
        "n_shared": int(np.sum(membership[0] & membership[1])),
        "jaccard": float(np.sum(membership[0] & membership[1]) / np.sum(membership[0] | membership[1]))}
    bounded = queries[:7]
    checks = {
        "source_hashes": True,
        "worker_raw_points_match": loaded["map"]["raw_points"] == index["result"]["points"],
        "normal_queries_successful": all(row["reply"].get("submap", {}).get("fine_points", 0) >= 24 and
                                         row["reply"]["reason"] == "time_budget" for row in bounded),
        "two_item_limit": all(row["reply"].get("submap", {}).get("entries", 3) <= 2 for row in bounded),
        "same_grid_hit": queries[1]["reply"].get("submap", {}).get("cached", False),
        "moved_cell_miss": queries[2]["reply"].get("submap", {}).get("cached") is False,
        "return_to_room_rebuilt": queries[6]["reply"].get("submap", {}).get("cached") is False,
        "unmapped_rejected": queries[7]["reply"]["reason"] == "insufficient_submap",
        "oversized_rejected": queries[8]["reply"]["reason"] == "submap_point_limit",
        "overlap_present": overlap["n_shared"] > 0, "independent_scan_match_accepted": first_match["accepted"]}
    evidence = {"device_arch": platform.machine(), "started_utc_board_clock": started,
                "finished_utc_board_clock": datetime.now(timezone.utc).isoformat(),
                "server": str(args.server), "server_sha256": sha256(args.server),
                "R2_localization_io_sha256": sha256(args.io), "files": raw_hashes,
                "load": loaded, "queries": queries,
                "query_design": "Lookup-only match probes intentionally exit on budget after query; no pose from these probes is used.",
                "adjacent_anchors_overlap": overlap, "real_second_run_scan_match": first_match,
                "checks": checks, "passed": all(checks.values())}
    write_json(args.out, evidence)
    if not evidence["passed"]:
        raise ValueError(f"Validation checks failed: {checks}")
    print(json.dumps(checks))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--map-dir", type=Path, required=True)
    parser.add_argument("--frontend", type=Path, required=True)
    parser.add_argument("--server", type=Path, required=True)
    parser.add_argument("--io", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    validate(parser.parse_args())
