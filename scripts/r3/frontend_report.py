"""Recompute front-end timing, resource and delivery summaries from one isolated run."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml


def stats(x):
    a = np.asarray(x, dtype=float)
    return (dict(zip(("min", "p50", "p95", "p99", "max"),
                     map(float, np.percentile(a, [0, 50, 95, 99, 100])))) if a.size else {})


def report(run):
    read = lambda name: json.loads((run / name).read_text())
    replay = read("replay.json")
    captured = read("frontend_capture.json")
    input_counts = read("Log/input_counters.json")
    active = read("active_parameters.json")
    raw_counts = {"/livox/lidar": input_counts["lidar_rx"], "/livox/imu": input_counts["imu_rx"],
                  "/hik_camera/image_timeshare": input_counts["image_rx"]}
    with (run / "Log/processing.csv").open() as stream:
        processing = list(csv.DictReader(stream))
    processing_stats = {k:stats([r[k] for r in processing]) for k in
                        ("processing_ms", "cycle_ms", "lidar_queue", "imu_queue", "image_queue")}
    samples = [json.loads(line) for line in (run / "system.jsonl").read_text().splitlines()]
    process_names = sorted({k for row in samples for k in row["processes"]})
    resource = {}
    for name in process_names:
        rows = [(r["wall_s"],r["processes"][name]) for r in samples if name in r["processes"]]
        cpus = [100*(b["cpu_s"]-a["cpu_s"])/(t-s) for (s,a),(t,b) in zip(rows,rows[1:]) if t>s]
        resource[name] = dict(cpu_percent_one_core=stats(cpus), rss_mib=stats([p["rss_kib"]/1024 for _,p in rows]),
                              threads=stats([p["threads"] for _,p in rows]), fd=stats([p["fd"] for _,p in rows]))
    system_cpu = [100*(1-(b["idle_ticks"]-a["idle_ticks"])/(b["cpu_ticks"]-a["cpu_ticks"]))
                  for a,b in zip(samples,samples[1:]) if b["cpu_ticks"]>a["cpu_ticks"]]
    params = active["parameters"]
    original = yaml.safe_load((run / "original_live_parameters.yaml").read_bytes())["/**"]["ros__parameters"]
    snap = yaml.safe_load((run / "resolved.yaml").read_bytes())["/**"]["ros__parameters"]
    changes = {k:[original.get(k),snap.get(k)] for k in set(snap)|set(original) if original.get(k)!=snap.get(k)}
    window = json.loads((Path(replay["path"]) / "slice.json").read_bytes())
    span = (window["storage_end_ns"]-window["storage_start_ns"])/1e9
    elapsed=float((run/"playback_end_wall.txt").read_text())-float((run/"playback_start_wall.txt").read_text())
    src = read("frontend_capture.json")["streams"].get("state",{})
    with (run/"source_states.csv").open() as stream:
        poses = list(csv.DictReader(stream))
    trajectory = {}
    if len(poses)>1:
        xyz = np.array([[float(p[k]) for k in ("tx","ty","tz")] for p in poses])
        quaternion = np.array([[float(p[k]) for k in ("qx","qy","qz","qw")] for p in poses])
        cos_half = np.clip(np.abs(quaternion @ quaternion[0]),0,1)
        trajectory = dict(max_displacement_from_first_m=float(np.linalg.norm(xyz-xyz[0],axis=1).max()),
                          max_orientation_from_first_deg=float(np.degrees(2*np.arccos(cos_half)).max()),
                          xyz_min_m=xyz.min(axis=0).tolist(),xyz_max_m=xyz.max(axis=0).tolist())
    with (run/"freeze/frames.csv").open() as stream:
        frozen=list(csv.DictReader(stream))
    manifest=hashlib.sha256()
    for row in frozen:
        with (run/"freeze"/row["pcd"]).open("rb") as stream:
            pc_sha=hashlib.sha256(stream.read()).hexdigest()
        manifest.update(f'{pc_sha}  {row["pcd"]}\n'.encode("ascii"))
    evidence = dict(run=str(run),bag=replay["path"],stored_duration_s=span,playback_wall_s=elapsed,
        realized_storage_rate=span/elapsed,replay_rate=replay["rate"], raw_mapper_input_counts=raw_counts,
        source_rate=src, source_exact_pairs=captured["source_exact_pairs"],
        adapter_exact_output_triples=captured["adapter_exact_output_triples"],frozen_frames=len(frozen),
        trajectory=trajectory, freeze_csv_sha256=hashlib.sha256((run/"freeze/frames.csv").read_bytes()).hexdigest(),
        freeze_sha256_of_pcd_checksum_lines=manifest.hexdigest(),
        observed_errors=captured["geometry_max_error_per_frame"], source_only_pairs=captured["source_only_pairs"],
        processing_periodic_samples=len(processing), processing_periodic_snapshot=processing_stats,
        processes=resource, system_cpu_percent=stats(system_cpu), max_thermal_zone_c=stats([r["temp_c"] for r in samples]),
        mem_available_mib=stats([r["available_kib"]/1024 for r in samples]), resource_measurement_samples=len(samples),
        parameter_changes_from_live=changes,diagnostics=read("Log/input_counters.json"),
        validation=dict(mapper_counts_match_stored_and_sent=raw_counts==replay["stored_counts"]==replay["published"],
                        eof_and_dds_ack=bool(replay["eof"] and all(replay["dds_acks"].values())),
                        checked_active_parameters=not active["missing_required"] and not active["mismatches"]
                          and all(params.get(k) is True for k in ("imu.interval_deskew","imu.static_rate_update","use_sim_time")),
                        config_diff=changes=={"use_sim_time":[False,True]},
                        **captured["assertions"]))
    (run/"frontend_summary.json").write_text(json.dumps(evidence,indent=2)+"\n")
    if not all(evidence["validation"].values()):
        raise RuntimeError(f'front-end validation: {evidence["validation"]}')
    print(json.dumps({k:evidence[k] for k in ("run","stored_duration_s","realized_storage_rate",
                      "source_exact_pairs","adapter_exact_output_triples","frozen_frames","trajectory")}))


if __name__ == "__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("run",type=Path)
    report(parser.parse_args().run)
