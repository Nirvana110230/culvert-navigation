"""Compare a completed 1x front-end baseline with the same raw-bag, running-GICP condition."""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

import numpy as np
import yaml


def read_json(path):
    return json.loads(path.read_bytes())


def lines(path):
    with path.open(encoding="utf-8") as stream:
        return [json.loads(line) for line in stream if line.strip()]


def percentile(values):
    if not len(values):
        return {}
    return dict(zip(("min", "p50", "p95", "p99", "max"),
                    map(float, np.percentile(values, [0, 50, 95, 99, 100]))))


def resources(samples):
    # Only delta CPU times from the same Linux PID; a restarted child must not produce a negative delta.
    names=sorted({k for r in samples for k in r["processes"]})
    out={}
    for name in names:
        cpu,dt=[],[]
        rows=[r["processes"][name] for r in samples if name in r["processes"]]
        for a,b in zip(samples,samples[1:]):
            p=a["processes"].get(name)
            q=b["processes"].get(name)
            if p is not None and q is not None and p["pid"]==q["pid"]:
                cpu.append(q["cpu_s"]-p["cpu_s"])
                dt.append(b["wall_s"]-a["wall_s"])
        out[name]=dict(pids=sorted({r["pid"] for r in rows}),samples=len(rows),
            sampled_cpu_s=sum(cpu),sampled_duration_s=sum(dt),
            cpu_one_core_percent_time_weighted=100*sum(cpu)/sum(dt) if dt else None,
            cpu_one_core_percent_window=percentile([100*c/t for c,t in zip(cpu,dt)]),
            rss_mib=percentile([r["rss_kib"]/1024 for r in rows]),
            threads=percentile([r["threads"] for r in rows]),file_descriptors=percentile([r["fd"] for r in rows]))
    total_delta=sum(b["cpu_ticks"]-a["cpu_ticks"] for a,b in zip(samples,samples[1:]))
    idle_delta=sum(b["idle_ticks"]-a["idle_ticks"] for a,b in zip(samples,samples[1:]))
    cpu_windows=[100*(1-(b["idle_ticks"]-a["idle_ticks"])/(b["cpu_ticks"]-a["cpu_ticks"]))
                 for a,b in zip(samples,samples[1:]) if b["cpu_ticks"]>a["cpu_ticks"]]
    return dict(processes=out, samples=len(samples), monitor_seconds=samples[-1]["wall_s"]-samples[0]["wall_s"],
        linux_total_cpu_busy_percent=percentile(cpu_windows),
        linux_total_cpu_busy_percent_time_weighted=100*(1-idle_delta/total_delta),
        max_thermal_zone_c=percentile([r["temp_c"] for r in samples]),
        first_and_last_temperature_c=[samples[0]["temp_c"],samples[-1]["temp_c"]],
        mem_available_mib=percentile([r["available_kib"]/1024 for r in samples]))


def from_sha(run):
    result={}
    for line in (run/"sha256.txt").read_text().splitlines():
        h,p=line.split("  ",1)
        name=Path(p).name
        if name=="resolved.yaml":
            name="field_yaml" if "/maps/fast_livo2/runs/" in p else "replay_yaml"
        result[name]=h
    return result


def freeze_hashes(run):
    hashes={}
    for line in (run/"freeze/SHA256SUMS").read_text().splitlines():
        h,p=line.split("  ",1)
        if p.startswith("scans/"):
            hashes[int(Path(p).stem)]=h
    return hashes


def capture(run):
    if not (run/"completed").exists():
        raise ValueError(f"incomplete run: {run}")
    evidence=read_json(run/"frontend_summary.json")
    obs=read_json(run/"frontend_capture.json")
    replay=read_json(run/"replay.json")
    with (run/"source_states.csv").open() as stream:
        states=list(csv.DictReader(stream))
    with (run/"Log/processing.csv").open() as stream:
        processing=list(csv.DictReader(stream))
    stamps=[int(r["stamp_ns"]) for r in states]
    wall=[float(r["wall_monotonic_s"]) for r in states]
    if len(stamps)!=len(set(stamps)) or sorted(stamps)!=stamps or not all(evidence["validation"].values()):
        raise ValueError(f"failed source/adapter contract: {run}")
    samples=lines(run/"system.jsonl")
    # This fixed middle monitor interval is measured on each monitor's own wall clock.
    # It avoids startup/drain while preserving comparable resource distributions.
    middle=[r for r in samples if 10 <= r["wall_s"] <= 140]
    if len(middle)<2:
        raise ValueError("same 150 s bag is required for the fixed 10..140 s monitor interval")
    metrics=dict(board_run=evidence["run"],bag=replay["path"],input_messages=replay["published"],
        eof_and_all_acked_default_clock=bool(replay["eof"] and all(replay["dds_acks"].values())),
        requested_rate=replay["rate"],bag_storage_seconds=evidence["stored_duration_s"],
        player_wall_seconds_including_process_start_and_discovery=evidence["playback_wall_s"],
        storage_seconds_per_player_wall_second=evidence["realized_storage_rate"],
        input_messages_per_stored_second={k:v/evidence["stored_duration_s"] for k,v in replay["published"].items()},
        source_exact_pairs=len(stamps),adapter_exact_triples=obs["adapter_exact_output_triples"],
        source_stamp_first_ns=stamps[0],source_stamp_last_ns=stamps[-1],
        source_measurement_span_s=(stamps[-1]-stamps[0])*1e-9,
        source_monotonic_arrival_span_s=wall[-1]-wall[0],source_sensor_hz=(len(stamps)-1)*1e9/(stamps[-1]-stamps[0]),
        source_arrival_hz=(len(wall)-1)/(wall[-1]-wall[0]),
        source_arrival_interval_ms=percentile(np.diff(wall)*1000),frozen_frames=obs["frozen_frames"],
        processing_periodic_snapshot_samples=len(processing),processing_periodic_snapshot_ms=percentile([float(r["processing_ms"]) for r in processing]),
        cycle_periodic_snapshot_ms=percentile([float(r["cycle_ms"]) for r in processing]),
        sampled_max_queues={k:max(int(r[k]) for r in processing) for k in ("lidar_queue","imu_queue","image_queue")},
        final_mapper_counters=evidence["diagnostics"], whole_monitor_window=resources(samples),fixed_middle_monitor_window=resources(middle),
        raw_input_sha256={s:hashlib.sha256((run/s).read_bytes()).hexdigest() for s in
            ("sha256.txt","source_states.csv","Log/processing.csv","system.jsonl","frontend_capture.json","replay.json")})
    return metrics,set(stamps),freeze_hashes(run),from_sha(run),read_json(run/"active_parameters.json")["parameters"]


def workload(run, joint):
    config=yaml.safe_load((run/"localizer.yaml").read_bytes())["culvert_localization_r3"]["ros__parameters"]
    rows=lines(run/"localization.jsonl")
    if config.get("backend")!="gicp" or any(r["backend"]!="gicp" for r in rows if "backend" in r):
        raise ValueError("joint condition is not GICP")
    submits=[r["stamp_ns"] for r in rows if r["kind"]=="submit"]
    submitted_wall=[r["monotonic_ns"]*1e-9 for r in rows if r["kind"]=="submit"]
    matched=[r for r in rows if r["kind"]=="match"]
    first=joint["source_stamp_first_ns"]
    duration=joint["source_measurement_span_s"]
    # Four equal occupied time bands expose early LOST conditions that idle most of the bag.
    quartiles=[0]*4
    for stamp in submits:
        quartiles[min(3,max(0,int(4*(stamp-first)*1e-9/duration)))]+=1
    return dict(backend=config["backend"],requested_threads=config["threads"],requested_match_hz=config["match_hz"],
        match_groups_submitted=len(submits),match_groups_terminal=len(matched),
        numeric_candidate_replies=sum(len(r.get("replies",[])) for r in matched),
        submits_in_equal_source_time_quarters=quartiles,
        submit_measured_span_s=(max(submits)-min(submits))*1e-9 if submits else 0.,
        inter_submit_monotonic_s=percentile(np.diff(submitted_wall)),
        observed_enqueue_through_last_quarter=all(quartiles),
        decision_log_sha256=hashlib.sha256((run/"localization.jsonl").read_bytes()).hexdigest())


def matching_interval(base,joint):
    events=[r for r in lines(joint/"localization.jsonl") if r["kind"]=="submit"]
    if len(events)<2:
        return dict(available=False,reason="fewer_than_two_submissions")
    inputs=[]
    for run in (base,joint):
        with (run/"source_states.csv").open() as stream:
            arrivals={int(r["stamp_ns"]):float(r["wall_monotonic_s"]) for r in csv.DictReader(stream)}
        inputs.append((run,arrivals,lines(run/"system.jsonl")))
    shared=[e for e in events if all(e["stamp_ns"] in arrival for _,arrival,_ in inputs)]
    if len(shared)<2:
        return dict(available=False,reason="fewer_than_two_common_submitted_source_stamps")
    first,last=shared[0]["stamp_ns"],shared[-1]["stamp_ns"]
    bounds=[]
    state_coverage=[]
    for run,arrival,samples in inputs:
        t_first,t_last=arrival[min(arrival)],arrival[max(arrival)]
        # The monitor starts before any source input and samples after capture has drained at EOF.
        # Its first-source instant in relative monitor seconds therefore has these finite bounds.
        low=samples[0]["wall_s"]
        high=samples[-1]["wall_s"]-(t_last-t_first)
        if high<low:
            raise ValueError("monitor interval cannot contain source arrival span")
        start=arrival[first] if run==base else shared[0]["monotonic_ns"]*1e-9
        end=arrival[last] if run==base else shared[-1]["monotonic_ns"]*1e-9
        bounds.append([high+start-t_first,low+end-t_first])
        state_coverage.append([low,high])
    begin=math.ceil(max(b[0] for b in bounds))
    end=math.floor(min(b[1] for b in bounds))
    header=dict(source_stamp_bounds_ns=[first,last], shared_submitted_stamps=len(shared),
                first_source_in_relative_monitor_seconds_bounds=state_coverage,
                source_span_s=(last-first)*1e-9,
                maximum_inter_submit_monotonic_s=max(np.diff([e["monotonic_ns"] for e in shared]))*1e-9)
    if begin>=end:
        return dict(header,available=False,reason="no_common_intersection_under_clock_bounds")
    data={}
    for key,(run,arrival,samples) in zip(("baseline","joint"),inputs):
        with (run/"Log/processing.csv").open() as stream:
            ms=[float(r["processing_ms"]) for r in csv.DictReader(stream)
                if first/1e9<=float(r["state_s"])<=last/1e9]
        common_rows=[r for r in samples if begin<=r["wall_s"]<=end]
        source_subset=[t for t in arrival if first<=t<=last]
        data[key]=dict(resource=resources(common_rows),processing_snapshot_samples_in_sensor_span=len(ms),
                       processing_snapshot_ms_in_sensor_span=percentile(ms),source_frames_in_sensor_span=len(source_subset),
                       sensor_span_source_arrival_hz=(len(source_subset)-1)/(arrival[last]-arrival[first]))
    return dict(header,available=True,common_inner_monitor_seconds=[begin,end],**data,
                alignment="The shared monitor-time interval is rounded inwards and lies inside both runs' matched span for every possible offset of source first arrival in the recorded monitor windows.")


def compare(base_path,joint_path):
    baseline,sa,ha,locks_a,params_a=capture(base_path)
    joint,sb,hb,locks_b,params_b=capture(joint_path)
    lock_keys=("fastlivo_mapping","culvert_livo_adapter_node","isolated_test.yaml","field_yaml","replay_yaml",
               "monitor.py","freeze_scans.py","play_measurement_clock.py","metadata.yaml","slice.json")
    common={k:locks_a[k] for k in lock_keys if locks_a[k]==locks_b.get(k)}
    if (len(common)!=len(lock_keys) or params_a!=params_b or baseline["bag"]!=joint["bag"]
            or baseline["requested_rate"]!=1 or joint["requested_rate"]!=1 or baseline["input_messages"]!=joint["input_messages"]
            or "localizer" in baseline["whole_monitor_window"]["processes"]
            or "localizer" not in joint["whole_monitor_window"]["processes"]):
        raise ValueError("bag payload index, measurements, configuration, clocks, monitor or comparison conditions disagree")
    load=workload(joint_path,joint)
    overlap=sorted(sa & sb)
    hc=ha.keys() & hb.keys()
    middle_a,middle_b=baseline["fixed_middle_monitor_window"],joint["fixed_middle_monitor_window"]
    def mapper(m):
        return m["processes"]["mapper"]
    delta=dict(source_pairs=joint["source_exact_pairs"]-baseline["source_exact_pairs"],
        adapter_triples=joint["adapter_exact_triples"]-baseline["adapter_exact_triples"],
        source_arrival_hz=joint["source_arrival_hz"]-baseline["source_arrival_hz"],
        source_arrival_period_p95_ms=joint["source_arrival_interval_ms"]["p95"]-baseline["source_arrival_interval_ms"]["p95"],
        processing_snapshot_p50_ms=joint["processing_periodic_snapshot_ms"]["p50"]-baseline["processing_periodic_snapshot_ms"]["p50"],
        processing_snapshot_p95_ms=joint["processing_periodic_snapshot_ms"]["p95"]-baseline["processing_periodic_snapshot_ms"]["p95"],
        middle_mapper_cpu_one_core_percentage_points=mapper(middle_b)["cpu_one_core_percent_time_weighted"]-mapper(middle_a)["cpu_one_core_percent_time_weighted"],
        middle_mapper_peak_rss_mib=mapper(middle_b)["rss_mib"]["max"]-mapper(middle_a)["rss_mib"]["max"],
        middle_linux_busy_percentage_points=middle_b["linux_total_cpu_busy_percent_time_weighted"]-middle_a["linux_total_cpu_busy_percent_time_weighted"],
        middle_max_temperature_c=middle_b["max_thermal_zone_c"]["max"]-middle_a["max_thermal_zone_c"]["max"],
        middle_min_mem_available_mib=middle_b["mem_available_mib"]["min"]-middle_a["mem_available_mib"]["min"])
    return dict(baseline=baseline,joint=joint,joint_matching_workload=load,matching_interval=matching_interval(base_path,joint_path),
        delivered_source_stamp_comparison=dict(
        common=len(overlap),baseline_only=sorted(sa-sb),joint_only=sorted(sb-sa),common_frozen_pcd_stamps=len(hc),
        bit_identical_frozen_pcd_at_common_stamps=sum(ha[k]==hb[k] for k in hc)),verified_common_sha256=common,
        active_parameter_count=len(params_a),wrapper_sha256_by_condition=[locks_a["frontend_replay.sh"],locks_b["frontend_replay.sh"]],
        joint_minus_baseline=delta,
        measurement_notes=["输入速率按 Bag 存储时长。源输出速率分别按估计器戳与观察器单调到达时刻，均取首末间隔。",
            "播放器墙时含进程启动、DDS 发现、首个时钟建立、输入发送和确认。进程监测还覆盖前端启动与 EOF 后 drain。",
            "processing.csv 约每秒抽一个最近计算周期，混有 LIO 与 VIO。该分位的样本量与所有逐帧耗时不同。",
            "中段资源统一用监测器墙钟第 10 至 140 秒。CPU 取同一 PID 的 /proc 计数差。100% 对应使用一个核。",
            "RSS 含共享页，各 PID 单列。系统忙碌率、热区最高温度和 MemAvailable 覆盖整板；两条件各一次。"])


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("baseline",type=Path)
    p.add_argument("joint",type=Path)
    p.add_argument("output",type=Path)
    a=p.parse_args()
    result=compare(a.baseline,a.joint)
    a.output.parent.mkdir(parents=True,exist_ok=True)
    a.output.write_text(json.dumps(result,ensure_ascii=False,indent=2,allow_nan=False)+"\n",encoding="utf-8")
    print(a.output, result["joint_matching_workload"])
