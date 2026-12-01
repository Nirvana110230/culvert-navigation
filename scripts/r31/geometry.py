"""用实际路段方向重投影记录的点面信息矩阵，并独立检查冻结图的墙面方向。"""
import argparse
import hashlib
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree

from route_data import (GEOMETRY_SCRIPT, MAP, MAP_SHA, THIRD_TRAJECTORY, acute, definitions, matrices,
                        pcd_xyz, read, signed_axis_angle, write_csv, write_json)


def directional(reply, candidate, axis):
    if axis is None or not reply or not reply.get("quality",{}).get("H_xy_scaled_yaw"):
        return {}
    H=np.asarray(reply["quality"]["H_xy_scaled_yaw"])
    values,V=np.linalg.eigh(H)
    if values[-1]<=0:
        return {}
    theta=signed_axis_angle(axis)
    def marginal(unit):
        projection=V.T @ unit
        if any((values<=1e-12) & (np.abs(projection)>1e-6)):
            return 0.
        return float(1/(values[-1]*np.sum(projection**2/np.maximum(values,1e-12))))
    xy_norm=np.linalg.norm(V[:2,0])
    config=float(candidate.get("axis_yaw_in_map_deg",0.))
    rad=np.deg2rad(config)
    original=marginal([np.cos(rad),np.sin(rad),0.])
    reported=candidate.get("marginal_ratio",{}).get("longitudinal")
    if reported is not None and abs(original-reported)>1e-5:
        raise ValueError("offline configured-axis projection disagrees with state manager")
    return dict(real_axis_deg=theta,configured_axis_deg=config,axis_mismatch_deg=acute(config,theta),
                configured_long_ratio=original,actual_long_ratio=marginal([*axis,0.]),
                actual_lat_ratio=marginal([-axis[1],axis[0],0.]),weak_xy_norm=float(xy_norm),
                weak_to_real_axis_deg=acute(signed_axis_angle(V[:2,0]),theta) if xy_norm>=.70 else None)


def wall_axes(points,segments):
    """在第三轮路线中段从竖直平面估计走廊切线，角度统计不区分正反向。"""
    tree=cKDTree(points[:,:2])
    near=cKDTree(points)
    out=[]
    for key,(title,paths,axis) in segments.items():
        path=max(paths,key=len)
        arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1))]
        centers=np.stack([np.interp(np.linspace(.15,.85,9)*arc[-1],arc,path[:,k]) for k in (0,1)],axis=1)
        tiles=set()
        for center in centers:
            tiles.update(tree.query_ball_point(center,3.6))
        ids=np.array(sorted(tiles),dtype=int)
        # 两侧墙面以局部 3-D 法向识别，地面和顶面由法向及平面性过滤。
        rng=np.random.default_rng(316)
        if len(ids)>9000:
            ids=rng.choice(ids,9000,replace=False)
        _,nn=near.query(points[ids],k=24,workers=4)
        patches=points[nn].astype(float)
        patches-=patches.mean(axis=1,keepdims=True)
        ev,vec=np.linalg.eigh(np.swapaxes(patches,1,2)@patches)
        normals=vec[:,:,0]
        reliable=(ev[:,0]<.13*ev[:,1]) & (ev[:,1]>.12*ev[:,2]) & (abs(normals[:,2])<.24)
        angles=(np.rad2deg(np.arctan2(normals[reliable,1],normals[reliable,0]))+90)%180
        angles.sort()
        if not len(angles):
            continue
        bins=np.arange(180.)
        within=np.abs((angles[:,None]-bins+90)%180-90)<=12.
        mode=bins[np.argmax(within.sum(axis=0))]
        residual=(angles-mode+90)%180-90
        cluster=residual[abs(residual)<=12.]
        wall=float((mode+np.median(cluster))%180)
        out.append(dict(region=key,name=title,route_axis_deg=signed_axis_angle(axis),wall_axis_deg=wall,
                        route_wall_offset_deg=acute(wall,signed_axis_angle(axis)),fixed_X_wall_offset_deg=acute(wall,0.),
                        vertical_patches=len(angles),wall_mode_fraction=len(cluster)/len(angles)))
    return out


def map_axes(out):
    out.mkdir(parents=True,exist_ok=True)
    identity=dict(prior_sha256=MAP_SHA,third_trajectory_sha256=hashlib.sha256(THIRD_TRAJECTORY.read_bytes()).hexdigest(),
                  section_definition_sha256=hashlib.sha256(GEOMETRY_SCRIPT.read_bytes()).hexdigest())
    cache=out/"wall_geometry.json"
    if cache.exists() and read(cache)["inputs"]==identity:
        return read(cache)["rows"]
    if hashlib.sha256(MAP.read_bytes()).hexdigest()!=MAP_SHA:
        raise ValueError("unexpected prior")
    _,third=matrices(THIRD_TRAJECTORY)
    rows=wall_axes(pcd_xyz(MAP),definitions(third,GEOMETRY_SCRIPT)[1])
    write_json(cache,dict(inputs=identity,rows=rows))
    write_csv(out/"wall_axes.csv",rows)
    return rows


if __name__=="__main__":
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("out",type=Path)
    for row in map_axes(p.parse_args().out):
        print(row["region"],round(row["wall_axis_deg"],2),round(row["route_wall_offset_deg"],2),row["vertical_patches"])
