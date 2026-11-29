"""仅在实验评价阶段将第二轮结构优化成果与第三轮 C 图对齐。"""
import argparse
import json
from pathlib import Path

import numpy as np
from scipy.spatial import cKDTree


def pcd_xyz(path):
    with path.open("rb") as stream:
        header = {}
        while True:
            line = stream.readline()
            if not line or stream.tell() > 8192:
                raise ValueError(f"invalid PCD header in {path}")
            fields = line.split()
            if fields:
                header[fields[0]] = fields[1:]
            if fields[:1] == [b"DATA"]:
                break
        if (header[b"DATA"] != [b"binary"] or header[b"FIELDS"][:3] != [b"x", b"y", b"z"] or
                any(x != b"4" for x in header[b"SIZE"]) or any(x != b"F" for x in header[b"TYPE"])):
            raise ValueError(f"expected float32 binary XYZ or XYZI in {path}")
        return np.memmap(path, mode="r", dtype="<f4", offset=stream.tell(),
                         shape=(int(header[b"POINTS"][0]), len(header[b"FIELDS"])))[:, :3]


def grid_points(path, leaf):
    cloud = pcd_xyz(path)
    # 上游 C 地图在重复访问区更密，按空间体素等权选点。
    samples = np.asarray(cloud[::max(1, len(cloud) // 650000)], dtype=float)
    cells = np.floor(samples / leaf).astype(np.int32)
    _, i = np.unique(cells, return_index=True, axis=0)
    return samples[i]


def rigid_yaw(points, target):
    center, center_target = points.mean(axis=0), target.mean(axis=0)
    a, b = points[:, :2] - center[:2], target[:, :2] - center_target[:2]
    ang = np.arctan2(np.sum(a[:,0]*b[:,1] - a[:,1]*b[:,0]), np.sum(a*b))
    c,s = np.cos(ang),np.sin(ang)
    r = np.array([[c,-s,0], [s,c,0], [0,0,1.]])
    result = np.eye(4)
    result[:3,:3] = r
    result[:3,3] = center_target - r @ center
    return result


def apply(transform, points):
    return points @ transform[:3,:3].T + transform[:3,3]


def run(args):
    source = grid_points(args.round2_map, .24)
    target = grid_points(args.round3_prior, .16)
    tree = cKDTree(target)
    tile = np.floor(source[:,:2]/5).astype(int)
    fit = (tile[:,0] + tile[:,1]) % 2 == 0
    tr = np.eye(4)
    iterations = []
    for limit in (.9, .50, .30, .22):
        for i in range(50):
            ds, ids = tree.query(apply(tr, source[fit]), workers=4)
            use = ds < min(limit, np.quantile(ds, .80))
            if np.sum(use) < 100:
                raise ValueError("insufficient overlapping geometry")
            next_tr = rigid_yaw(source[fit][use], target[ids[use]])
            delta = np.linalg.norm(next_tr - tr)
            tr = next_tr
            if delta < 1e-5:
                break
        iterations.append(dict(distance_limit_m=limit, iterations=i+1, used=int(use.sum())))
    withheld = source[~fit]
    d0, _ = tree.query(withheld, workers=4)
    d1, _ = tree.query(apply(tr, withheld), workers=4)
    def stats(d):
        return dict(points=len(d), median_m=float(np.median(d)), p90_m=float(np.quantile(d,.90)),
                    within_030=float(np.mean(d<.30)))
    args.out.mkdir(exist_ok=True, parents=True)
    (args.out/"reference_alignment.json").write_text(json.dumps(dict(
        purpose="Retrospective structural-map reference only; never read by localization.",
        round2_stage=str(args.round2_map), round3_prior=str(args.round3_prior),
        init="Identity hypothesis in the two independently levelled maps, supported by entry scan.",
        transform="T_round3map_round2map", T=tr.tolist(), yaw_deg=float(np.degrees(np.arctan2(tr[1,0],tr[0,0]))),
        fit_tiles="5m XY checkerboard even tiles; 4-DOF yaw/translation; trimmed nearest neighbours.",
        fit_points=int(fit.sum()), analysis_target_points=len(target), passes=iterations,
        other_tiles_input=stats(d0), other_tiles_aligned=stats(d1)), ensure_ascii=False, indent=2)+"\n", encoding="utf8")


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("round2_map",type=Path)
    parser.add_argument("round3_prior",type=Path)
    parser.add_argument("out",type=Path)
    run(parser.parse_args())
