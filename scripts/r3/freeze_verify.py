"""Independently check every frozen PCD and T_W_L against the complete same-stamp source trajectory."""
import argparse
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml


def rotation(v):
    x,y,z,w = v/np.linalg.norm(v)
    return np.array([[1-2*(y*y+z*z), 2*(x*y-z*w), 2*(x*z+y*w)],
                     [2*(x*y+z*w), 1-2*(x*x+z*z), 2*(y*z-x*w)],
                     [2*(x*z-y*w), 2*(y*z+x*w), 1-2*(x*x+y*y)]])


def pose(row):
    t = np.array([float(row[k]) for k in ("tx","ty","tz")])
    q = np.array([float(row[k]) for k in ("qx","qy","qz","qw")])
    if not np.isfinite(t).all() or not np.isclose(np.linalg.norm(q), 1., atol=1e-8, rtol=0):
        raise ValueError("nonfinite or unnormalized pose")
    p = np.eye(4)
    p[:3,:3] = rotation(q)
    p[:3,3] = t
    return p


def verify(run, write=False):
    directory=run/"freeze"
    with (run/"source_states.csv").open() as stream:
        states={int(r["stamp_ns"]):r for r in csv.DictReader(stream)}
    with (directory/"frames.csv").open() as stream:
        rows=list(csv.DictReader(stream))
    cap=json.loads((run/"frontend_capture.json").read_text())
    if not cap["assertions"]["source_exact_nonempty"] or len(states)!=cap["source_exact_pairs"]:
        raise ValueError("source stamp audit missing")
    params=yaml.safe_load((run/"resolved.yaml").read_bytes())["/**"]["ros__parameters"]
    il=np.eye(4)
    il[:3,:3]=np.array(params["extrin_calib.extrinsic_R"]).reshape(3,3)
    il[:3,3]=params["extrin_calib.extrinsic_T"]
    expected=[]
    first=min(states)
    for stamp in sorted(states):
        if (stamp-first)*1e-9 < cap["freeze_from_first_source_s"]:
            continue
        if not expected or stamp//500000000>expected[-1]//500000000:
            expected.append(stamp)
    if [int(r["stamp_ns"]) for r in rows]!=expected or len(rows)!=cap["frozen_frames"]:
        raise ValueError("frozen selection does not reproduce the occupied half-second bins")
    position_error, rotation_error, counts = [], [], []
    hashes = []
    for row,stamp in zip(rows,expected):
        if row["pcd"]!=f"scans/{stamp}.pcd":
            raise ValueError("unexpected scan path")
        observed=pose(row)
        reference=pose(states[stamp])@il
        position_error.append(np.max(np.abs(observed[:3,3]-reference[:3,3])))
        rotation_error.append(np.max(np.abs(observed[:3,:3]-reference[:3,:3])))
        content=(directory/row["pcd"]).read_bytes()
        header,marker,payload=content.partition(b"DATA binary\n")
        n=int(row["points"])
        lines=header.decode("ascii").splitlines()
        required={"FIELDS x y z intensity","SIZE 4 4 4 4","TYPE F F F F",
                  "COUNT 1 1 1 1",f"WIDTH {n}","HEIGHT 1",f"POINTS {n}"}
        if (not marker or not required.issubset(lines) or n<1 or len(payload)!=16*n
                or not np.isfinite(np.frombuffer(payload, dtype="<f4")).all()):
            raise ValueError(f"invalid binary XYZI cloud: {stamp}")
        counts.append(n)
        hashes.append(f'{hashlib.sha256(content).hexdigest()}  {row["pcd"]}\n')
    matches={row["pcd"] for row in rows}=={p.relative_to(directory).as_posix() for p in (directory/"scans").glob("*.pcd")}
    if not matches or max(position_error,default=0.)>1e-10 or max(rotation_error,default=0.)>1e-10:
        raise ValueError("unexpected extra/missing PCD or T_W_L reconstruction mismatch")
    hashes.insert(0,f'{hashlib.sha256((directory/"frames.csv").read_bytes()).hexdigest()}  frames.csv\n')
    digest_lines="".join(hashes).encode("ascii")
    result=dict(frozen_frames=len(rows), whole_scan_point_count=sum(counts), minimum_points=min(counts,default=0),
                maximum_points=max(counts,default=0), max_T_W_L_translation_component_error_m=float(max(position_error,default=0.)),
                max_T_W_L_rotation_matrix_error=float(max(rotation_error,default=0.)),
                individually_verified_sha256=len(hashes), SHA256SUMS_sha256=hashlib.sha256(digest_lines).hexdigest())
    if write:
        (directory/"SHA256SUMS").write_bytes(digest_lines)
        (run/"freeze_verification.json").write_text(json.dumps(result,indent=2)+"\n")
    else:
        if (directory/"SHA256SUMS").read_bytes()!=digest_lines:
            raise ValueError("frozen checksum manifest changed")
    return result


if __name__ == "__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    p.add_argument("--write",action="store_true")
    a=p.parse_args()
    print(json.dumps(verify(a.run,a.write)))
