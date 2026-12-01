"""R3.1 离线评价的测量时轴、同参考点轨迹和第三轮路段定义。"""
from bisect import bisect_left
import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial.transform import Rotation, Slerp

PROJECT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(PROJECT / "scripts/r3"))
from extended_evaluate import (EVIDENCE, ARTIFACTS, SECOND, THIRD_TRAJECTORY, GEOMETRY_SCRIPT,
                               definitions, matrices, place)
from reference_check import pcd_xyz, apply
from view_run import color_cloud, trajectory
# 旧绘图工具导入时会前置 benchmarks/r2（其中也有 analyze.py）。
sys.path.insert(0, str(Path(__file__).resolve().parent))

NS = 10**9
MAP = ARTIFACTS / "map/prior_xyz_006m.pcd"
MAP_SHA = "fd40af24e478a4897cca398bb824c555cff79df2557f63dc39dae36634a25fc4"
BASELINE = ARTIFACTS/"round2_362_gicp_7w6iqXwT"
STATE_ORDER = ("UNINITIALIZED","INITIALIZING","TRACKING","DEGRADED","LOST","RECOVERING")


def read(path):
    return json.loads(path.read_bytes())


def read_csv(path):
    with path.open(encoding="utf-8-sig", newline="") as f:
        return list(csv.DictReader(f))


def write_csv(path, rows, fields=()):
    with path.open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=fields or list(dict.fromkeys(k for r in rows for k in r)))
        writer.writeheader()
        writer.writerows(rows)


def write_json(path, value):
    def native(item):
        if isinstance(item,np.generic):
            return item.item()
        raise TypeError(type(item).__name__)
    path.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False,default=native)+"\n", encoding="utf8")


def stats(values):
    v = np.array([float(x) for x in values if x is not None and np.isfinite(x)])
    if not len(v):
        return {"n":0}
    return dict(n=len(v), **dict(zip(("min","p50","p90","p95","max"),map(float,np.quantile(v,[0,.5,.9,.95,1])))),
                rms=float(np.sqrt(np.mean(v*v))))


def matrix_array(positions, quats):
    poses = np.tile(np.eye(4), (len(positions),1,1))
    poses[:, :3, 3] = positions
    poses[:, :3, :3] = Rotation.from_quat(quats).as_matrix()
    return poses


def interpolate(ns, poses, stamps, gap_s=.51):
    """仅在原测量时域内采样。旋转使用 Slerp，精确同戳无需跨间隙。"""
    ns = np.asarray(ns, dtype=np.int64)
    stamps = np.asarray(stamps, dtype=np.int64)
    if len(ns)<2 or not np.all(np.diff(ns)>0):
        raise ValueError("interpolation requires strictly ordered poses")
    right = np.clip(np.searchsorted(ns, stamps),1,len(ns)-1)
    ok = ((stamps>=ns[0]) & (stamps<=ns[-1]) &
          ((ns[right]-ns[right-1]<=gap_s*NS) | (ns[right]==stamps) | (ns[right-1]==stamps)))
    t = (ns-ns[0])/NS
    query = np.clip((stamps-ns[0])/NS,0,t[-1])
    xyz = np.column_stack([np.interp(query,t,poses[:,i,3]) for i in range(3)])
    q = Slerp(t,Rotation.from_matrix(poses[:,:3,:3]))(query).as_quat()
    return matrix_array(xyz,q), ok


def poses_and_reference(run):
    states = read_csv(run/"source_states.csv")
    ns = np.array([int(r["stamp_ns"]) for r in states],dtype=np.int64)
    if not np.all(np.diff(ns)>0):
        raise ValueError("unordered frontend states")
    raw = np.array([[float(r[k]) for k in ("tx","ty","tz","qx","qy","qz","qw")] for r in states])
    entry = read(run/"entry_used.json")
    lever = np.array(entry["T_I_L"])
    local = matrix_array(raw[:,:3],raw[:,3:]) @ lever
    entrance = np.asarray(entry["entries"][0]["matrix"]) @ np.linalg.inv(local[0])
    ref_ns, ref_imu = matrices(SECOND/"front_structure/trajectory_dense_after.tum")
    align = np.asarray(read(EVIDENCE/"reference_alignment.json")["T"])
    return ns, local, entrance @ local, np.asarray(ref_ns), align @ ref_imu @ lever, lever


def degrees(p):
    return np.rad2deg(np.arctan2(p[...,1,0],p[...,0,0]))


def delta(poses, ref):
    xyz = poses[:,:3,3]-ref[:,:3,3]
    return xyz, np.linalg.norm(xyz,axis=1), ((degrees(poses)-degrees(ref)+180)%360)-180, np.rad2deg(
        Rotation.from_matrix(np.swapaxes(ref[:,:3,:3],1,2) @ poses[:,:3,:3]).magnitude())


def signed_axis_angle(axis):
    return float(np.rad2deg(np.arctan2(axis[1],axis[0])))


def acute(a,b):
    return abs((a-b+90)%180-90)


class Regions:
    def __init__(self, ref_ns, reference):
        _, third = matrices(THIRD_TRAJECTORY)
        self.definition = definitions(third, GEOMETRY_SCRIPT)
        self.title = {k:v[0] for group in self.definition[1:] for k,v in group.items()}
        self.title.update(start_room_3m="起始房间",unassigned="路段未确认",outside_reference="无结构参考")
        self.ns,self.ref = ref_ns,reference

    def label(self, stamp, pose):
        if not self.ns[0] <= stamp <= self.ns[-1]:
            return "outside_reference","outside_reference","unknown",None
        group, key, _, axis = place(pose[None],0,self.definition)
        direction = "not_straight"
        if axis is not None:
            lo = min(bisect_left(self.ns,stamp-2*NS),len(self.ns)-1)
            hi = min(bisect_left(self.ns,stamp+2*NS),len(self.ns)-1)
            chord = self.ref[hi,:2,3]-self.ref[lo,:2,3]
            length = np.linalg.norm(chord)
            direction = "motion_uncertain"
            if length >= .8:
                dot = chord @ axis / length
                direction = ("forward" if dot>0 else "reverse") if abs(dot)>=np.cos(np.deg2rad(35)) else "oblique"
        return group,key,direction,axis


def save_track(folder,name,ns,poses,rgb):
    color_cloud(folder/(name+".pcd"), [(poses[:,:3,3],rgb)])
    trajectory(folder/(name+".tum"),ns,poses[:,:3,3],Rotation.from_matrix(poses[:,:3,:3]).as_quat())
