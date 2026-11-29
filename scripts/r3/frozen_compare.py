"""核对相同输入、初值与后端身份，汇总真实原始 Bag 冻结扫描的配准对照。"""
import argparse
import csv
import json
from collections import Counter
from pathlib import Path

import numpy as np

from view_run import reference_at, stat


def records(path, method):
    header,*rows = [json.loads(s) for s in path.read_text(encoding="utf8").splitlines()]
    if not (header["backend"] == method and header["policy"] == "common" and header["source"]=="livo_lidar"):
        raise ValueError("unexpected backend, scan frame or search policy")
    return header, rows


def run(args):
    methods = ("gicp","icp")
    hg,g = records(args.gicp, "gicp"); hi,i = records(args.icp, "icp")
    for key in ("index","source","policy","radius_m","budget_ms","entry"):
        if hg[key]!=hi[key]: raise ValueError("different input: "+key)
    for key in ("id","version","frame","sha256"):
        if hg["result"]["map"][key]!=hi["result"]["map"][key]: raise ValueError("different map: "+key)
    if len(g)!=len(i) or not g: raise ValueError("different scan counts")
    stamps=np.array([x["stamp_ns"] for x in g],dtype=np.int64)
    if np.any(np.diff(stamps)<=0): raise ValueError("invalid time order")
    lever=np.asarray(json.loads(args.entry.read_text(encoding="utf8"))["T_I_L"])[:3,3]
    ref=reference_at(stamps,args.reference,np.asarray(json.loads(args.alignment.read_text(encoding="utf8"))["T"]),lever)
    output=[]
    for a,b,xyz in zip(g,i,ref):
        if any(a[k]!=b[k] for k in ("stamp_ns","pcd","T_W_source")) or list(a["candidates"])!=list(b["candidates"]):
            raise ValueError("scan/odometry mismatch")
        for name,x in a["candidates"].items():
            y=b["candidates"][name]
            if x["initial"]!=y["initial"] or x["scan_points"]!=y["scan_points"]:
                raise ValueError("initial pose or scan size mismatch")
            for method,r in zip(methods,(x,y)):
                if r["backend"]!=method: raise ValueError("backend mismatch")
                pose=r["T_target_source"]
                dist=float(np.linalg.norm(np.asarray(pose)[:3,3]-xyz)) if pose is not None and np.isfinite(xyz).all() else None
                output.append(dict(stamp_ns=a["stamp_ns"],scan=Path(a["pcd"]).name,points=r["scan_points"],candidate=name,
                    backend=method,accepted=r["accepted"],reason=r["reason"],rmse_m=r.get("rmse"),
                    overlap=r.get("inlier_ratio"),elapsed_ms=r["elapsed_ms"],reference_difference_m=dist))
    args.out.mkdir(exist_ok=True,parents=True)
    with (args.out/"paired_frames.csv").open("w",encoding="utf8",newline="") as fp:
        writer=csv.DictWriter(fp,fieldnames=list(output[0]));writer.writeheader();writer.writerows(output)
    both=set.intersection(*[{(r["stamp_ns"],r["candidate"]) for r in output if r["accepted"] and r["backend"]==m} for m in methods])
    summary=dict(scan_pairs=len(stamps),span_s=float((stamps[-1]-stamps[0])*1e-9),common_accepted=len(both),
                 initial="T_map_L_at_entry @ inverse(T_W_L_first) @ T_W_L_current",source_index=hg["index"],
                 map_sha256=hg["result"]["map"]["sha256"],radius_m=hg["radius_m"],methods={})
    for method in methods:
        rows=[r for r in output if r["backend"]==method]
        accepted=[r for r in rows if r["accepted"]]
        summary["methods"][method]=dict(attempts=len(rows),accepted=len(accepted),reasons=dict(Counter(r["reason"] for r in rows)),
            elapsed_ms=stat(r["elapsed_ms"] for r in rows),accepted_rmse_m=stat(r["rmse_m"] for r in accepted),
            accepted_reference_difference_m=stat(r["reference_difference_m"] for r in accepted),
            common_reference_difference_m=stat(r["reference_difference_m"] for r in accepted if (r["stamp_ns"],r["candidate"]) in both))
    (args.out/"paired_summary.json").write_text(json.dumps(summary,indent=2,allow_nan=False)+"\n",encoding="utf8")


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for key in ("gicp","icp","entry","reference","alignment","out"):
        p.add_argument(key,type=Path)
    run(p.parse_args())
