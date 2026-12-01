"""袋尾以后，在香橙派对指定的失锁扫描单次求解。每次初值只由最后可信校正传播。"""
import csv
import hashlib
import json
from pathlib import Path
import re
import sys
from tempfile import TemporaryDirectory

import numpy as np

WS=Path("/home/orangepi/culvert_navigation_ws/r3_20261129")
DATA=Path("/data/robot/navigation_dev/r3_20261129")
sys.path.insert(0,str(WS/"scripts/r3"))
sys.path.insert(0,str(WS/"install/culvert_localization/lib/culvert_localization"))
from frozen_match import matrix
from localization_io import Server, map_request
from r3_workers import write_scan


def probe(name,stamps):
    if not re.fullmatch(r"(round2_full_gicp|r32_round2_full)_[a-zA-Z0-9]+",name) or not 1<=len(stamps)<=5:
        raise ValueError("invalid forensic selection")
    run=DATA/"runs"/name
    if not (run/"completed").is_file():
        raise ValueError("forensics require a finished baseline")
    anchor=None
    with (run/"localization.jsonl").open() as f:
        for l in f:
            r=json.loads(l)
            if r["kind"]=="match" and r["accepted"]:
                anchor=r
    if anchor is None or min(stamps)<=anchor["stamp_ns"]:
        raise ValueError("expected a terminal loss followed by the selected scans")
    with (run/"freeze/frames.csv").open() as f:
        selected={int(r["stamp_ns"]):r for r in csv.DictReader(f) if int(r["stamp_ns"]) in stamps}
    worker=Server(str(WS/"install/culvert_registration/lib/culvert_registration/registration_server"))
    meta=map_request(str(DATA/"map/manifest.json"))
    results=[]
    try:
        loaded=worker.transact(meta)
        if not loaded["ok"] or loaded["map"]["sha256"]!=anchor["map_sha256"]:
            raise ValueError("map binding mismatch")
        with TemporaryDirectory(prefix="r31_forensic_",dir="/dev/shm") as folder:
            path=Path(folder)/"scan.pcd"
            for stamp in stamps:
                row=selected[stamp]
                local=matrix([float(row[k]) for k in ("tx","ty","tz")],[float(row[k]) for k in ("qx","qy","qz","qw")])
                initial=np.asarray(anchor["T_map_W"]) @ local
                head,mark,body=(run/"freeze"/row["pcd"]).read_bytes().partition(b"DATA binary\n")
                if not mark or b"FIELDS x y z intensity\n" not in head or len(body)!=int(row["points"])*16:
                    raise ValueError("unexpected frozen XYZI scan")
                raw=np.frombuffer(body,dtype="<f4").reshape(-1,4)[:,:3]
                xyz=np.ascontiguousarray(raw[::max(1,int(np.ceil(len(raw)/12000)))],dtype="<f4")
                write_scan(path,xyz)
                reply=worker.transact(dict(op="match",backend="gicp",threads=2,radius=8.,budget_ms=500.,
                    stamp_ns=stamp,scan_id=str(stamp),local=local.tolist(),initial=initial.tolist(),
                    scan_path=str(path),source_frame="livo_lidar",generation=loaded["generation"],
                    map_id=meta["id"],version=meta["version"],sha256=meta["sha256"],target_frame=meta["frame"]))
                results.append(dict(stamp_ns=stamp,xyz_sha256=hashlib.sha256(xyz.tobytes()).hexdigest(),
                                    initial=initial.tolist(),reply=reply))
    finally:
        worker.close()
    return dict(baseline=name,anchor_stamp=anchor["stamp_ns"],phase="after EOF, never published",results=results)


if __name__=="__main__":
    print(json.dumps(probe(sys.argv[1],list(map(int,sys.argv[2:]))),allow_nan=False))
