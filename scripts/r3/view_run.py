"""从板端真实联合回放的测量戳、原始状态和决策日志导出 CloudCompare 与 PNG。"""
import argparse
import csv
import json
import sys
from collections import Counter
from pathlib import Path

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt
import numpy as np
from scipy.spatial.transform import Rotation, Slerp

from reference_check import apply, pcd_xyz
sys.path.insert(0, str(Path(__file__).resolve().parents[2]/"benchmarks/r2"))
from common import save_cloud, write_json


def stat(values):
    values = [v for v in values if v is not None and np.isfinite(v)]
    return dict(zip(("min","p50","p95","max"), map(float,np.percentile(values,[0,50,95,100])))) if values else {}


def color_cloud(path, layers):
    rows = []
    for points, rgb in layers:
        item = np.empty(len(points), dtype=[("xyz","<f4",(3,)),("rgb","<u4")])
        item["xyz"] = points
        item["rgb"] = (rgb[0]<<16) + (rgb[1]<<8) + rgb[2]
        rows.append(item)
    data = np.concatenate(rows)
    head = ("VERSION .7\nFIELDS x y z rgb\nSIZE 4 4 4 4\nTYPE F F F U\nCOUNT 1 1 1 1\n"
            f"WIDTH {len(data)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {len(data)}\nDATA binary\n")
    path.write_bytes(head.encode("ascii") + data.tobytes())


def reference_at(stamps, trajectory, alignment, lever):
    a = np.loadtxt(trajectory)
    relative = np.asarray(stamps,dtype=np.float64)*1e-9 - a[0,0]
    times = a[:,0]-a[0,0]
    supported = (relative >= -1e-5) & (relative <= times[-1] + 1e-5)
    t = np.clip(relative,0,times[-1])
    p = np.column_stack([np.interp(t, times, a[:,j]) for j in (1,2,3)])
    p += Slerp(times,Rotation.from_quat(a[:,4:]))(t).apply(lever)
    p = apply(alignment,p)
    p[~supported] = np.nan
    return p


def main(args):
    out,run = args.out,args.run
    out.mkdir(parents=True,exist_ok=True)
    records = [json.loads(s) for s in (run/"localization.jsonl").read_text(encoding="utf8").splitlines()]
    frames = [r for r in records if r["kind"] == "match"]
    submitted = [r for r in records if r["kind"]=="submit"]
    valid = [r for r in frames if r["accepted"] and r["localization_valid"] and r["last_valid_stamp_ns"]==r["stamp_ns"]]
    if not valid:
        raise ValueError("no trusted map measurements in this run")
    if any(r.get("navigation_permit") for r in records):
        raise ValueError("R3 motion interlock violated")
    composition_error=max(float(np.max(np.abs(np.asarray(f["T_map_W"])@np.asarray(f["local"])-
                                               np.asarray(f["T_map_source"])))) for f in valid)
    if composition_error > 1.e-5:
        raise ValueError("map correction does not reconstruct the same-stamp LiDAR pose")
    entry=json.loads((run/"entry_used.json").read_text(encoding="utf8"))
    with (run/"source_states.csv").open(newline="") as file:
        states=list(csv.DictReader(file))
    stamp = np.array([int(r["stamp_ns"]) for r in states],dtype=np.int64)
    pos=np.array([[float(r[k]) for k in ("tx","ty","tz")] for r in states])
    rot=Rotation.from_quat([[float(r[k]) for k in ("qx","qy","qz","qw")] for r in states])
    extrinsic = np.asarray(entry["T_I_L"])
    pos += rot.apply(extrinsic[:3,3])
    init = np.eye(4)
    init[:3,:3],init[:3,3]=rot[0].as_matrix()@extrinsic[:3,:3],pos[0]
    prior=np.asarray(entry["entries"][0]["matrix"])@np.linalg.inv(init)
    odom_in_map=apply(prior,pos)
    corrected=np.array([np.asarray(r["T_map_source"])[:3,3] for r in valid])
    vt=np.array([r["stamp_ns"] for r in valid],dtype=np.int64)
    t0=stamp[0]
    save_cloud(out/"01_lidar_local_W.pcd",pos)
    save_cloud(out/"02_lidar_initial_alignment_only_in_map.pcd",odom_in_map)
    save_cloud(out/"03_lidar_GICP_trusted_in_map.pcd",corrected)
    backdrop=np.asarray(pcd_xyz(args.map)[::6])
    color_cloud(out/"04_map_and_tracks.pcd",[(backdrop,(130,137,143)),(odom_in_map,(25,185,195)),(corrected,(239,67,57))])
    ref_diff,raw_diff={},{}
    if args.reference:
        ref=reference_at(vt,args.reference,np.array(json.loads(args.alignment.read_text(encoding="utf8"))["T"]),extrinsic[:3,3])
        idx=np.searchsorted(stamp,vt)
        if not np.array_equal(stamp[idx],vt):
            raise ValueError("missing exact local state for trusted measurement")
        for key,v,raw in zip(vt,np.linalg.norm(corrected-ref,axis=1),np.linalg.norm(odom_in_map[idx]-ref,axis=1)):
            if np.isfinite(v):
                ref_diff[int(key)],raw_diff[int(key)]=float(v),float(raw)
    rows=[]
    for f in frames:
        results=list(f["replies"].values())
        rep=f.get("result") or (results[0] if results else {})
        actual=f["stamp_ns"]
        accepted=bool(f["accepted"])
        xyz=np.asarray(f["T_map_source"])[:3,3] if accepted else [None]*3
        sm=rep.get("submap",{})
        rows.append(dict(stamp_ns=actual,seconds=(actual-t0)*1e-9,state=f["state"],reason=f["reason"],
            trusted=accepted,x=xyz[0],y=xyz[1],z=xyz[2],candidate=f.get("candidate_id"),group_size=len(results),
            rmse_m=rep.get("rmse"),inlier_ratio=rep.get("inlier_ratio"),weak_ratio=rep.get("weak_ratio"),
            innovation_m=rep.get("correction_translation_m"),innovation_deg=rep.get("correction_angle_deg"),
            submap_xyz_m=",".join(map(str,sm.get("cache_center_m",[]))),submap_points=sm.get("fine_points"),
            cache_hit=sm.get("cached"),backend_ms=rep.get("backend_ms"),evaluation_ms=rep.get("evaluation_ms"),
            group_ms=f["wall_match_ms"],end_to_end_ms=f["end_to_end_ms"],reference_difference_m=ref_diff.get(actual),
            raw_reference_difference_m=raw_diff.get(actual),valid_until_ns=f.get("valid_until_ns"),
            navigation_permit=f.get("navigation_permit")))
    with (out/"frames.csv").open("w",newline="",encoding="utf-8") as stream:
        writer=csv.DictWriter(stream,fieldnames=rows[0].keys());writer.writeheader();writer.writerows(rows)
    def times(name,predicate=lambda r: True):
        return stat([r[name] for r in rows if predicate(r)])
    span=(stamp[-1]-stamp[0])*1.e-9
    last_reason=Counter(f["reason"] for f in frames)
    summary=dict(run=run.name,source_pairs=len(stamp),span_s=span,requests=len(submitted),completed=len(frames),
        max_T_map_W_times_T_W_L_component_difference=composition_error,
        matched_accepts=len(valid),effective_updates_hz=len(valid)/span,first_lock_s=(vt[0]-t0)*1e-9,
        median_update_interval_s=float(np.median(np.diff(vt)))*1e-9 if len(vt)>1 else None,
        longest_valid_update_gap_s=float(np.max(np.diff(vt)))*1.e-9 if len(vt)>1 else None,
        source_path_1s_m=float(np.linalg.norm(np.diff(np.column_stack([np.interp(np.arange(0,span+.001,1),(stamp-t0)*1e-9,pos[:,k]) for k in range(3)]),axis=0),axis=1).sum()),
        accepted_position_min=corrected.min(axis=0).tolist(),accepted_position_max=corrected.max(axis=0).tolist(),
        status_counts=dict(Counter(r["state"] for r in rows)),reasons=dict(last_reason),
        group_ms=times("group_ms"),end_to_end_ms=times("end_to_end_ms"),backend_ms=times("backend_ms"),evaluation_ms=times("evaluation_ms"),
        innovation_m=times("innovation_m",lambda r:r["trusted"]),inlier_ratio=times("inlier_ratio",lambda r:r["trusted"]),
        rmse_m=times("rmse_m",lambda r:r["trusted"]),submap_points=times("submap_points"),
        cache_hits=sum(r["cache_hit"] is True for r in rows),submap_centers=len({r["submap_xyz_m"] for r in rows if r["submap_xyz_m"]}),
        cold_group_ms=times("group_ms",lambda r:r["cache_hit"] is False),hot_group_ms=times("group_ms",lambda r:r["cache_hit"] is True),
        multi_group_ms=times("group_ms",lambda r:r["group_size"]>1),map_ref_difference_m=stat(ref_diff.values()),
        odom_ref_difference_m=stat(raw_diff.values()),deadline_events=sum(r["kind"]=="deadline" for r in records),
        transitions=[dict(state=r["state"],reason=r["reason"],measurement_clock_ns=r["measurement_clock_ns"]) for r in records if r["kind"]=="transition"])
    write_json(out/"summary.json",summary)
    plt.rcParams["font.sans-serif"]=["Microsoft YaHei","Noto Sans CJK SC","DejaVu Sans"]
    plt.rcParams["axes.unicode_minus"]=False
    xy=(vt-t0)*1.e-9
    fig,axes=plt.subplots(1,2,figsize=(11,6),layout="constrained")
    for ax in axes:
        ax.scatter(backdrop[:,0],backdrop[:,1],s=.18,c="#b5babf",linewidths=0,rasterized=True)
        ax.plot(*odom_in_map[:,:2].T,c="#007f89",lw=1,label="局部里程计，仅按入口初值对齐")
        ax.scatter(*corrected[:,:2].T,s=7,c=xy,cmap="plasma",label="有效地图定位")
        ax.set(xlabel="地图 X（m）",ylabel="地图 Y（m）",aspect="equal")
    axes[0].set_title("第三轮 C 图与第二轮轨迹")
    axes[1].set_title("实际查询范围")
    axes[1].set_xlim(corrected[:,0].min()-2,corrected[:,0].max()+2)
    axes[1].set_ylim(corrected[:,1].min()-2,corrected[:,1].max()+2)
    axes[1].legend(loc="best",fontsize=8)
    fig.colorbar(axes[1].collections[-1],ax=axes[1],label="测量时间（s）",shrink=.65)
    fig.savefig(out/"route.png",dpi=155);plt.close(fig)
    fig,ax=plt.subplots(4,1,sharex=True,figsize=(10,7.5),layout="constrained")
    x=[r["seconds"] for r in rows]
    ax[0].plot(x,[r["rmse_m"] for r in rows],color="#365c99",lw=.85);ax[0].set_ylabel("内点 RMS（m）")
    ax[1].plot(x,[r["innovation_m"] for r in rows],color="#897431",lw=.85);ax[1].set_ylabel("预测修正（m）")
    ax[2].plot(x,[r["end_to_end_ms"] for r in rows],color="#266f61",lw=.9);ax[2].axhline(500,color="#bb4b47",ls="--",lw=.8);ax[2].set_ylabel("整组耗时（ms）")
    order=["UNINITIALIZED","INITIALIZING","TRACKING","DEGRADED","LOST","RECOVERING"]
    ax[3].step(x,[order.index(r["state"]) for r in rows],where="post",color="#473473");ax[3].set_yticks(range(6),order,fontsize=8);ax[3].set_xlabel("距首个源测量（s）")
    fig.savefig(out/"quality.png",dpi=155);plt.close(fig)
    examples=[f for f in valid if (run/"freeze"/"scans"/(str(f["stamp_ns"])+".pcd")).is_file()]
    if examples:
        f=max(examples,key=lambda f:f["result"].get("correction_translation_m",0))
        raw=pcd_xyz(run/"freeze"/"scans"/(str(f["stamp_ns"])+".pcd"))
        raw=raw[::max(1,int(np.ceil(len(raw)/12000)))]
        if len(raw)!=f["submitted_points"]:
            raise ValueError("scan export differs from online input size")
        reply=f["result"]; center=np.array(reply["submap"]["cache_center_m"])
        target=pcd_xyz(args.map);radius=reply["submap"]["effective_radius_m"]
        target=target[np.sum((target-center)**2,axis=1)<=radius*radius]
        save_cloud(out/"05_target_crop.pcd",target)
        save_cloud(out/"06_scan_predicted.pcd",apply(np.asarray(reply["initial"]),raw))
        save_cloud(out/"07_scan_registered.pcd",apply(np.asarray(reply["T_target_source"]),raw))
        write_json(out/"example.json",dict(stamp_ns=f["stamp_ns"],candidate=f["candidate_id"],
            target="raw frozen map points in worker cache sphere before internal voxel and covariance filters",
            initial=reply["initial"],result=reply["T_target_source"],rmse_m=reply["rmse"],inlier_ratio=reply["inlier_ratio"]))


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for k in ("run","map","out"): p.add_argument(k,type=Path)
    p.add_argument("--reference",type=Path,help="第二轮 front_structure/trajectory_dense_after.tum，仅在评价使用")
    p.add_argument("--alignment",type=Path)
    main(p.parse_args())
