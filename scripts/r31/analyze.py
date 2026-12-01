"""全路线 R3 基线的离线评价；原始 Bag、定位程序和运行配置只读。"""
import argparse
from bisect import bisect_right
from collections import Counter
import hashlib
import json
from pathlib import Path
from itertools import pairwise

import numpy as np
import yaml

from route_data import (NS, MAP, MAP_SHA, BASELINE, EVIDENCE, Regions, color_cloud, delta,
                        interpolate, pcd_xyz, poses_and_reference, read, read_csv,
                        save_track, stats, write_csv, write_json)
from geometry import directional, map_axes
from time_metrics import blocks, coverage, exceedances, health_timeline, route_coverage


def parameters(run):
    p=yaml.safe_load((run/"localizer.yaml").read_bytes())["culvert_localization_r3"]["ros__parameters"]
    entry=json.loads(p["entry_priors_json"])
    del entry["cue_id"],p["record_path"]
    p["entry_priors_json"]=entry
    return p


def result_for(frame):
    replies=frame["replies"]
    current=frame.get("quality_stamp_ns")==frame["stamp_ns"]
    key=frame.get("candidate_id") if current else None
    if key not in replies:
        key=next(iter(replies),None)
    candidates=frame["candidates"] if current else []
    return key,replies.get(key,{}),next((c for c in candidates if c["id"]==key),{})


def chain_checks(events):
    latest=None
    response,feedback=[],[]
    for r in events:
        if r["kind"]=="match" and r["accepted"]:
            if not r["localization_valid"] or r["stamp_ns"]!=r["last_valid_stamp_ns"]:
                raise ValueError("invalid accepted state")
            latest=np.array(r["T_map_W"])
            response.append(np.max(abs(latest @ r["local"]-r["T_map_source"])))
        if r["kind"]=="submit" and r["submitted_state"]=="TRACKING":
            if len(r["predictions"])!=1 or latest is None:
                raise ValueError("unexpected tracking candidate set")
            feedback.append(np.max(abs(latest @ r["local"]-np.asarray(r["initial"]))))
    if max(response+feedback,default=0)>1e-5:
        raise ValueError("correction composition mismatch")
    return dict(trusted_reconstructions=len(response),tracking_predictions=len(feedback),
                max_pose_matrix_difference=max(response,default=None),max_prediction_difference=max(feedback,default=None))


def paired_history(ns,poses,block,lever,ref_ns,ref,origin):
    # 旧候选是 IMU 姿态。先统一到 IMU 原点，再在历史关键帧的同一时刻比较。
    old=[r for r in read_csv(EVIDENCE/"extended_frames.csv") if r["backend"]=="gicp"]
    t=np.array([int(r["stamp_ns"]) for r in old])
    online,supported=interpolate(ns,poses @ np.linalg.inv(lever),t,1.25)
    rpose,rok=interpolate(ref_ns,ref @ np.linalg.inv(lever),t)
    rid=np.clip(np.searchsorted(ns,t),1,len(ns)-1)
    supported &= rok & ((block[rid]==block[rid-1]) | (ns[rid]==t) | (ns[rid-1]==t))
    _,distance,_,angle=delta(online,rpose)
    rows=[]
    for i,r in enumerate(old):
        rows.append(dict(frame_id=int(r["frame_id"]),stamp_ns=int(t[i]),seconds=(t[i]-origin)/NS,
                         region=r["region"],historical_accepted=r["accepted"]=="True",
                         historical_m=float(r["candidate_position_ref_m"]) if r["candidate_position_ref_m"] else None,
                         historical_angle_deg=float(r["candidate_angle_ref_deg"]) if r["candidate_angle_ref_deg"] else None,
                         continuous_supported=bool(supported[i]),continuous_m=float(distance[i]) if supported[i] else None,
                         continuous_angle_deg=float(angle[i]) if supported[i] else None))
    both=[r for r in rows if r["historical_accepted"] and r["continuous_supported"]]
    large=[r for r in rows if r["historical_accepted"] and r["historical_m"]>1]
    return rows,dict(total=len(rows),historical_accepted=sum(r["historical_accepted"] for r in rows),
                     continuous_supported=int(supported.sum()),common=len(both),
                     old_m=stats(r["historical_m"] for r in both),continuous_m=stats(r["continuous_m"] for r in both),
                     common_old_above1=sum(r["historical_m"]>1 for r in both),
                     common_continuous_above1=sum(r["continuous_m"]>1 for r in both),
                     old_over1=len(large),old_over1_continuous_unavailable=sum(not r["continuous_supported"] for r in large),
                     old_over1_now_over1=sum(r["continuous_m"]>1 for r in large if r["continuous_supported"]),
                     old_over1_now_within03=sum(r["continuous_m"]<=.3 for r in large if r["continuous_supported"]),
                     historical_common_angle_deg=stats(r["historical_angle_deg"] for r in both),
                     continuous_common_angle_deg=stats(r["continuous_angle_deg"] for r in both))


def resources(run):
    rows=read_csv(run/"worker_player.csv")
    out={}
    for role in sorted({r["role"] for r in rows}):
        samples=[r for r in rows if r["role"]==role]
        cpu=[100*(float(b["cpu_s"])-float(a["cpu_s"]))/(float(b["elapsed_s"])-float(a["elapsed_s"]))
             for a,b in pairwise(samples) if a["pid"]==b["pid"] and b["elapsed_s"]!=a["elapsed_s"]]
        elapsed=[float(r["elapsed_s"]) for r in samples]
        rss=np.array([float(r["rss_mib"]) for r in samples])
        begin=[i for i,t in enumerate(elapsed) if elapsed[0]+30<=t<=elapsed[0]+90]
        end=[i for i,t in enumerate(elapsed) if elapsed[-1]-90<=t<=elapsed[-1]-30]
        out[role]=dict(cpu_percent_one_core=stats(cpu),rss_mib=stats(rss),early_median_rss_mib=float(np.median(rss[begin])),
                       late_median_rss_mib=float(np.median(rss[end])),
                       samples=len(samples),pids=sorted({int(r["pid"]) for r in samples}))
    return out


def group_summary(rows):
    def field(k,absolute=False):
        return stats(abs(r[k]) if absolute else r[k] for r in rows if r.get(k) is not None)
    return dict(n=len(rows),gicp=field("gicp_m"),odom=field("odom_m"),
                along_abs=field("along_m",True),lateral_abs=field("lateral_m",True),yaw_abs=field("yaw_deg",True),
                along_signed=field("along_m"),lateral_signed=field("lateral_m"),yaw_signed=field("yaw_deg"),
                odom_along_abs=field("odom_along_m",True),odom_lateral_abs=field("odom_lateral_m",True),
                dz_abs=field("dz_m",True),orient=field("orientation_deg"),odom_orient=field("odom_orientation_deg"),
                configured_long=field("configured_long_ratio"),actual_long=field("actual_long_ratio"),
                actual_lat=field("actual_lat_ratio"),weak_axis_angle=field("weak_to_real_axis_deg"),
                over1=sum(r["gicp_m"]>1 for r in rows),over2=sum(r["gicp_m"]>2 for r in rows))


def analyze(run,out,viewer):
    out.mkdir(parents=True,exist_ok=True)
    viewer.mkdir(parents=True,exist_ok=True)
    cfg=parameters(run)
    if cfg!=parameters(BASELINE) or (run/"resolved.yaml").read_bytes()!=(BASELINE/"resolved.yaml").read_bytes():
        raise ValueError("R3 final parameters differ")
    front=read(run/"frontend_summary.json")
    replay=read(run/"replay.json")
    if replay["rate"]!=1 or not replay["eof"] or not all(replay["dds_acks"].values()):
        raise ValueError("original replay did not finish")
    view=read(run/"slice.json")
    first,last=view["first_imu_storage_measurement_ns"][1],view["last_imu_storage_measurement_ns"][1]
    t,local,odom,rns,ref,lever=poses_and_reference(run)
    origin=int(t[0])
    order=Regions(rns,ref)
    events=[json.loads(l) for l in (run/"localization.jsonl").open(encoding="utf8")]
    frames=[r for r in events if r["kind"]=="match"]
    valid=[r for r in frames if r["accepted"]]
    if any(r.get("navigation_permit") for r in events) or {r["map_sha256"] for r in frames}!={MAP_SHA}:
        raise ValueError("run identity or interlock mismatch")
    ns=np.array([r["stamp_ns"] for r in valid],dtype=np.int64)
    poses=np.array([r["T_map_source"] for r in valid])
    idx=np.searchsorted(t,ns)
    if not np.array_equal(ns,t[idx]) or not np.all(np.diff(ns)>0):
        raise ValueError("trusted frame missing from ordered local state")
    time_spans,invalid_wall,heartbeat=health_timeline(run,first,last)
    block=np.asarray(blocks(valid,invalid_wall))
    source_only=[]
    for s in time_spans:
        a,b=max(s["start_ns"],origin),min(s["end_ns"],int(t[-1]))
        if b>a:
            source_only.append(dict(s,start_ns=a,end_ns=b,duration_s=(b-a)/NS))
    state_changes=[]
    previous=""
    for r in heartbeat:
        if r["state"]==previous:
            continue
        previous=r["state"]
        now=int(r["measurement_clock_ns"])
        phase=("before_clock" if now==0 else "initialization" if now<origin else "with_source" if now<=t[-1]
               else "after_source" if now<last else "at_eof_clock")
        state_changes.append(dict(measurement_ns=now,seconds=(now-origin)/NS if now else None,monotonic_ns=int(r["monotonic_ns"]),
                                  state=r["state"],reason=r["reason"],phase=phase))
    write_csv(out/"published_transitions.csv",state_changes)
    for s in time_spans:
        s.update(start_s=(s["start_ns"]-origin)/NS,end_s=(s["end_ns"]-origin)/NS)
    write_csv(out/"states.csv",time_spans)
    cover,visits=route_coverage(first,last,time_spans,order)
    reference,ok=interpolate(rns,ref,ns)
    xyz,distance,yaw,angle=delta(poses,reference)
    raw_xyz,raw_dist,raw_yaw,raw_angle=delta(odom[idx],reference)
    raw_ref,raw_ok=interpolate(rns,ref,t)
    whole_delta,all_raw,all_yaw,all_raw_angle=delta(odom,raw_ref)
    whole_odom=[]
    odom_blocks=np.r_[0,np.cumsum(np.diff(t)>1.25*NS)]
    for i in np.flatnonzero(raw_ok):
        _,key,direction,axis=order.label(t[i],raw_ref[i])
        d=whole_delta[i]
        whole_odom.append(dict(stamp_ns=int(t[i]),seconds=(t[i]-origin)/NS,seq=int(i),block=int(odom_blocks[i]),region=key,travel=direction,
                               odom_m=all_raw[i],odom_z_m=d[2],odom_yaw_deg=all_yaw[i],odom_orientation_deg=all_raw_angle[i],
                               odom_along_m=d[:2]@axis if axis is not None else None,
                               odom_lateral_m=d[:2]@[-axis[1],axis[0]] if axis is not None else None))
    write_csv(out/"all_odom_comparison.csv",whole_odom)
    sample=[]
    for i,r in enumerate(valid):
        if not ok[i]:
            continue
        group,key,direction,axis=order.label(ns[i],reference[i])
        _,online_key,_,_=order.label(ns[i],poses[i])
        _,reply,candidate=result_for(r)
        d=xyz[i]
        a,l,ra,rl=(None,)*4 if axis is None else (
            float(d[:2]@axis),float(d[:2]@[-axis[1],axis[0]]),
            float(raw_xyz[i,:2]@axis),float(raw_xyz[i,:2]@[-axis[1],axis[0]]))
        sample.append(dict(seq=i,stamp_ns=int(ns[i]),seconds=(ns[i]-origin)/NS,block=int(block[i]),
                           group=group,region=key,online_region=online_key,travel=direction,gicp_m=distance[i],odom_m=raw_dist[i],
                           dx_m=d[0],dy_m=d[1],dz_m=d[2],along_m=a,lateral_m=l,yaw_deg=yaw[i],orientation_deg=angle[i],
                           odom_along_m=ra,odom_lateral_m=rl,odom_yaw_deg=raw_yaw[i],odom_orientation_deg=raw_angle[i],
                           inlier=reply.get("inlier_ratio"),rmse_m=reply.get("rmse"),innovation_m=reply.get("correction_translation_m"),
                           **directional(reply,candidate,axis)))
    write_csv(out/"trusted_comparison.csv",sample)
    supported,episodes,levels=exceedances(sample)
    _,raw_episodes,raw_levels=exceedances(sample,value_field="odom_m")
    whole_supported,whole_episodes,whole_levels=exceedances(whole_odom,value_field="odom_m")
    write_csv(out/"threshold_intervals.csv",episodes,
              ("threshold_m","block","region","start_s","end_s","peak_m","duration_s"))
    write_csv(out/"odom_threshold_intervals.csv",raw_episodes,
              ("threshold_m","block","region","start_s","end_s","peak_m","duration_s"))
    write_csv(out/"full_odom_threshold_intervals.csv",whole_episodes,
              ("threshold_m","block","region","start_s","end_s","peak_m","duration_s"))
    historical,h_summary=paired_history(ns,poses,block,lever,rns,ref,origin)
    write_csv(out/"historical_191.csv",historical)
    frame_rows=[]
    match_ns=[r["stamp_ns"] for r in frames]
    frame_ref,frame_ok=interpolate(rns,ref,match_ns)
    for r,rpose,good in zip(frames,frame_ref,frame_ok):
        name,reply,candidate=result_for(r)
        sub=reply.get("submap",{})
        stage=reply.get("stages",{}).get("gicp",{})
        group,key,direction,axis=order.label(r["stamp_ns"],rpose) if good else ("unknown","outside_reference","unknown",None)
        frame_rows.append(dict(stamp_ns=r["stamp_ns"],seconds=(r["stamp_ns"]-origin)/NS,state=r["state"],
                               reason=r["reason"],accepted=r["accepted"],region=key,candidate=name,group_size=len(r["replies"]),
                               backend_reason=reply.get("reason"),gate=candidate.get("state_gate_reason"),rmse_m=reply.get("rmse"),
                               inlier=reply.get("inlier_ratio"),innovation_m=reply.get("correction_translation_m"),
                               group_ms=r["wall_match_ms"],end_to_end_ms=r["end_to_end_ms"],backend_ms=reply.get("backend_ms"),
                               evaluation_ms=reply.get("evaluation_ms"),cache_hit=sub.get("cached"),
                               gicp_cache_hit=stage.get("target_cache_hit"),target_preprocess_ms=stage.get("target_preprocess_ms"),
                               cache_entries=sub.get("entries"),evictions=sub.get("evictions"),gicp_threads=reply.get("threads_effective"),
                               center=str(sub["cache_center_m"]) if sub else None,submap_points=sub.get("fine_points"),
                               **directional(reply,candidate,axis)))
    write_csv(out/"all_matches.csv",frame_rows)
    points=pcd_xyz(MAP)
    if hashlib.sha256(MAP.read_bytes()).hexdigest()!=MAP_SHA:
        raise ValueError("visualization map mismatch")
    raw_color,online_color,ref_color=(0,171,191),(242,60,57),(155,61,202)
    for name,st,p,rgb in [("01_entry_only",t,odom,raw_color),("02_gicp_trusted",ns,poses,online_color),
                          ("03_structural_reference",rns,ref,ref_color)]:
        save_track(viewer,name,st,p,rgb)
    color_cloud(viewer/"00_full_map_and_tracks.pcd",[(points,(156,163,168)),(odom[:,:3,3],raw_color),
                                                     (ref[:,:3,3],ref_color),(poses[:,:3,3],online_color)])
    axes=map_axes(out)
    groups={key:group_summary([r for r in sample if r["region"]==key]) for key in cover}
    directed={key:group_summary([r for r in sample if r["travel"]==key]) for key in sorted({r["travel"] for r in sample})}
    region_rows=[]
    for key,clock in cover.items():
        g=groups[key]
        regional_odom=[r for r in whole_odom if r["region"]==key]
        whole=stats(r["odom_m"] for r in regional_odom)
        odom_axes={}
        for component,unit in (("along","m"),("lateral","m"),("z","m"),("yaw","deg")):
            field=f"odom_{component}_{unit}"
            absolute=(abs(row[field]) for row in regional_odom if row[field] is not None)
            odom_axes[f"odom_whole_route_{component}_abs_p95_{unit}"]=stats(absolute).get("p95")
        region_rows.append(dict(region=key,name=order.title[key],**clock,effective_fraction=clock["valid_s"]/clock["total_s"],
                                odom_whole_route_n=whole["n"],odom_whole_route_p50_m=whole.get("p50"),odom_whole_route_p95_m=whole.get("p95"),
                                **odom_axes,trusted_compared=g["n"],**{f"{name}_{q}":g[name].get(q) for name in (
                                    "gicp","odom","along_abs","lateral_abs","yaw_abs","along_signed","lateral_signed","yaw_signed")
                                    for q in ("p50","p95")},over1=g["over1"],over2=g["over2"]))
    write_csv(out/"regions.csv",region_rows)
    visits_table=[]
    for visit in visits:
        a,b=visit["start_ns"],visit["end_ns"]
        subset=[r for r in sample if a<=r["stamp_ns"]<b and r["region"]==visit["region"]]
        gg=group_summary(subset)
        visits_table.append(dict(region=visit["region"],name=order.title[visit["region"]],start_s=(a-origin)/NS,
                                 end_s=(b-origin)/NS,duration_s=(b-a)/NS,valid_s=visit["valid_s"],
                                 predominant_travel=visit["directions"].most_common(1)[0][0],
                                 forward_s=visit["directions"]["forward"],reverse_s=visit["directions"]["reverse"],
                                 trusted_compared=gg["n"],gicp_p95_m=gg["gicp"].get("p95"),
                                 gicp_max_m=gg["gicp"].get("max"),odom_p95_m=gg["odom"].get("p95"),
                                 along_signed_p50_m=gg["along_signed"].get("p50")))
    write_csv(out/"route_visits.csv",visits_table)
    threshold_rows=[dict(threshold_m=key,region=r,samples=meas["samples_by_region"].get(r,0),
                         duration_s=meas["by_region_s"].get(r,0.))
                    for key,meas in levels.items() for r in cover]
    write_csv(out/"threshold_by_region.csv",threshold_rows)
    straight=[r for r in frame_rows if r.get("actual_long_ratio") is not None]
    gates=Counter()
    for r in straight:
        a,b=r["configured_long_ratio"]<.015,r["actual_long_ratio"]<.015
        gates[f"configured_{int(a)}_route_{int(b)}"]+=1
    systems=read(run/"frontend_summary.json")
    measure=(last-first)/NS
    stops=[dict(seconds=(r["measurement_clock_ns"]-origin)/NS,state=r["state"],reason=r["reason"])
           for r in events if r["kind"]=="transition"]
    metrics=dict(run=run.name,first_imu_ns=first,last_imu_ns=last,origin_ns=origin,imu_span_s=measure,
                 stored_s=front["stored_duration_s"],source_span_s=(int(t[-1])-origin)/NS,source_pairs=len(t),
                 state_samples=len(heartbeat),coverage=coverage(time_spans),source_window_coverage=coverage(source_only),route_coverage=cover,
                 count_by_kind=dict(Counter(r["kind"] for r in events)),match_states=dict(Counter(r["state"] for r in frames)),
                 match_reasons=dict(Counter(r["reason"] for r in frames)),drop_reasons=dict(Counter(
                     r["reason"] for r in events if r["kind"]=="drop")),transitions=stops,
                 first_lock_scan_from_source_s=(int(ns[0])-origin)/NS,
                 first_lock_publication_from_imu_s=(valid[0]["measurement_clock_ns"]-first)/NS,
                 last_trusted_scan_s=(int(ns[-1])-origin)/NS,
                 last_source_s=(int(t[-1])-origin)/NS,valid_updates=len(ns),effective_hz=len(ns)/measure,
                 updates_per_source_span_hz=len(ns)/((t[-1]-t[0])/NS),matched_ref_n=len(sample),
                 exact_dense_reference_stamps=int(np.isin(ns,rns).sum()),all=group_summary(sample),by_region=groups,by_travel=directed,
                 odom_all_ref=stats(all_raw[raw_ok]),odom_all_orientation_deg=stats(all_raw_angle[raw_ok]),
                 threshold_supported_s=supported,exceedances=levels,entry_odom_exceedances_on_same_intervals=raw_levels,
                 full_odom_threshold_supported_s=whole_supported,full_odom_exceedances=whole_levels,
                 history=h_summary,feedback=chain_checks(events),
                 fixed_and_route_weak_counts=dict(gates),wall_axes=axes,axis_ratio_threshold=.015,
                 processing={k:stats(r[k] for r in frame_rows) for k in
                             ("end_to_end_ms","group_ms","backend_ms","evaluation_ms","submap_points")},
                 cache_hits=sum(r["cache_hit"] is True for r in frame_rows),
                 cache_centers=len({r["center"] for r in frame_rows if r["center"]}),
                 maximum_cache_entries=max((r["cache_entries"] or 0) for r in frame_rows),
                 cumulative_evictions=max((r["evictions"] or 0) for r in frame_rows),
                 observed_gicp_threads=sorted({r["gicp_threads"] for r in frame_rows if r["gicp_threads"]}),
                 cold_end_to_end_ms=stats(r["end_to_end_ms"] for r in frame_rows if r["cache_hit"] is False),
                 hot_end_to_end_ms=stats(r["end_to_end_ms"] for r in frame_rows if r["cache_hit"] is True),
                 worker_player=resources(run),route_names=order.title,map_points=len(points),reference_points=len(ref),
                 map_sha256=MAP_SHA,realized_storage_rate=systems["realized_storage_rate"],
                 full_route_odom_length_1s_m=None)
    grid=np.arange(t[0],t[-1]+1,NS,dtype=np.int64)
    xy=np.stack([np.interp((grid-origin)/NS,(t-origin)/NS,odom[:,i,3]) for i in range(3)],axis=1)
    step=np.linalg.norm(np.diff(xy,axis=0),axis=1)
    metrics["full_route_odom_length_1s_m"]=float(step.sum())
    metrics["odom_length_after_last_update_1s_m"]=float(step[grid[1:]>ns[-1]].sum())
    metrics["prefix_update_hz"]=len(ns)/((ns[-1]-origin)/NS)
    with (run/"system.jsonl").open() as f:
        sys_rows=[json.loads(line) for line in f]
    end_wall=sys_rows[-1]["wall_s"]
    resource_rows=read_csv(run/"worker_player.csv")
    last_fix=(ns[-1]-origin)/NS
    metrics["resource_phases"]={}
    for phase,lo,hi in [("matching",30.,last_fix-20.),("after_terminal_loss",last_fix+30.,min(measure,end_wall)-30.)]:
        if hi-lo<10:
            continue
        rr=[r for r in sys_rows if lo<=r["wall_s"]<=hi]
        proc={}
        for role in ("mapper","localizer","adapter","capture"):
            samples=[(r["wall_s"],r["processes"][role]) for r in rr if role in r["processes"]]
            proc[role]=dict(cpu=stats(100*(b["cpu_s"]-a["cpu_s"])/(tb-ta) for (ta,a),(tb,b) in pairwise(samples)),
                            rss=stats(a["rss_kib"]/1024 for _,a in samples))
        for role in ("registration_server","play_measurement_clock.py"):
            samples=[r for r in resource_rows if r["role"]==role and lo<=float(r["elapsed_s"])<=hi]
            proc[role]=dict(cpu=stats(100*(float(b["cpu_s"])-float(a["cpu_s"]))/(float(b["elapsed_s"])-float(a["elapsed_s"]))
                       for a,b in pairwise(samples) if a["pid"]==b["pid"]),rss=stats(float(r["rss_mib"]) for r in samples))
        metrics["resource_phases"][phase]=dict(window_monitor_s=[lo,hi],processes=proc,temp_c=stats(r["temp_c"] for r in rr),
                     system_cpu=stats(100*(1-(b["idle_ticks"]-a["idle_ticks"])/(b["cpu_ticks"]-a["cpu_ticks"]))
                                     for a,b in pairwise(rr) if b["cpu_ticks"]>a["cpu_ticks"]))
    metrics["rss_windows_mib"]={}
    for role in ("mapper","localizer","capture","adapter"):
        windows=[]
        for lo,hi in [(30.,90.),(end_wall-90.,end_wall-30.)]:
            values=[r["processes"][role]["rss_kib"]/1024 for r in sys_rows
                    if lo<=r["wall_s"]<=hi and role in r["processes"]]
            windows.append(dict(monitor_start_s=lo,monitor_end_s=hi,median_mib=float(np.median(values))))
        metrics["rss_windows_mib"][role]=windows
    fixed_first=np.asarray(valid[0]["T_map_W"]) @ local[idx]
    _,first_fix,_,_=delta(fixed_first,reference)
    metrics["odom_with_first_trusted_alignment_only_m"]=stats(first_fix[ok])
    metrics["final_trusted"]=dict(seconds=(ns[-1]-origin)/NS,region=sample[-1]["region"] if ok[-1] else None,
                    gicp_to_ref_m=distance[-1] if ok[-1] else None,odom_to_ref_m=raw_dist[-1] if ok[-1] else None,
                    final_imu_minus_trusted_s=(last-ns[-1])/NS)
    metrics["named_identity"]=dict(same=sum(r["region"]==r["online_region"] and r["region"]!="unassigned" for r in sample),
                    different_named=sum(r["region"]!=r["online_region"] and "unassigned" not in
                                        (r["region"],r["online_region"]) for r in sample),
                    uncertain=sum("unassigned" in (r["region"],r["online_region"]) for r in sample))
    write_json(out/"metrics.json",metrics)
    from loss import diagnose
    diagnose(run,out)
    print(run.name,len(frames),len(valid),metrics["coverage"],flush=True)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for name in ("run","out","viewer"):
        p.add_argument(name,type=Path)
    a=p.parse_args()
    analyze(a.run,a.out,a.viewer)
