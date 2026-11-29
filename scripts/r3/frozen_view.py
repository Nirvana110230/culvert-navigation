"""导出冻结帧经 R3 状态机连续处理后得到的可信轨迹；与实时联合回放分开保存。"""
import argparse
import csv
import json
from pathlib import Path

import numpy as np

from view_run import color_cloud, pcd_xyz, save_cloud


def export(matches, map_file, out):
    head,*frames=[json.loads(x) for x in matches.read_text(encoding="utf8").splitlines()]
    if head.get("policy")!="track" or head.get("source")!="livo_lidar":
        raise ValueError("expected a stateful frozen LiDAR replay")
    first_local=np.asarray(frames[0]["T_W_source"])
    anchor=np.asarray(head["entry"][0]["matrix"])@np.linalg.inv(first_local)
    local=np.array([np.asarray(f["T_W_source"])[:3,3] for f in frames])
    raw=local@anchor[:3,:3].T+anchor[:3,3]
    accepted=[];table=[]
    for f in frames:
        d=f["decision"]
        xyz=[None]*3
        if d["accepted"]:
            if not d["localization_valid"] or d["last_valid_stamp_ns"]!=f["stamp_ns"]:
                raise ValueError("trusted stamp differs from measurement")
            xyz=np.asarray(d["T_map_source"])[:3,3]
            accepted.append(xyz)
        table.append([f["stamp_ns"],d["state"],d["reason"],d["accepted"],*xyz,d["last_valid_stamp_ns"]])
    out.mkdir(parents=True,exist_ok=True)
    save_cloud(out/"frozen_local_W.pcd",local)
    save_cloud(out/"frozen_trusted_C.pcd",accepted)
    color_cloud(out/"frozen_overlay.pcd",[(pcd_xyz(map_file)[::6],(130,137,143)),(raw,(25,185,195)),(accepted,(239,67,57))])
    with (out/"frozen_track.csv").open("w",encoding="utf8",newline="") as f:
        w=csv.writer(f);w.writerow(["stamp_ns","state","reason","accepted","x","y","z","last_valid_stamp_ns"]);w.writerows(table)


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    for k in ("matches","map","out"): p.add_argument(k,type=Path)
    args=p.parse_args()
    export(args.matches,args.map,args.out)
