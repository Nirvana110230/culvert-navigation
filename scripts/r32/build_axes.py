"""从冻结先验的竖直表面制作位置索引。无需查询会话或轨迹。"""
import argparse
import hashlib
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "r3"))
from map_prior import voxels, xyz_memmap


def build(manifest, output):
    meta = json.loads(manifest.read_bytes())
    source = manifest.parent / meta["path"]
    if hashlib.sha256(source.read_bytes()).hexdigest() != meta["sha256"]:
        raise ValueError("prior map checksum mismatch")
    xyz = voxels(xyz_memmap(source), .18).astype(float)
    tree = cKDTree(xyz)
    centers, votes = [], []
    for block in np.array_split(xyz, max(1, len(xyz)//8000)):
        dist, ids = tree.query(block, k=16, workers=4)
        patches = xyz[ids]
        patches -= patches.mean(axis=1, keepdims=True)
        eig, vec = np.linalg.eigh(patches.transpose(0, 2, 1) @ patches)
        normal = vec[:, :, 0]
        good = ((dist[:, -1] < .95) & (eig[:, 0] < .15*eig[:, 1]) &
                (eig[:, 1] > .12*eig[:, 2]) & (np.abs(normal[:, 2]) < .30))
        # A wall tangent is axial: angles 180 degrees apart cast the same vote.
        theta = 2*(np.arctan2(normal[good, 1], normal[good, 0]) + np.pi/2)
        centers.append(block[good])
        votes.append(np.column_stack((np.cos(theta), np.sin(theta))))
    walls, votes = np.concatenate(centers), np.concatenate(votes)
    size = np.array([1., 1., 1.5])
    # Include empty cells between opposing walls and near the occupied map.
    cells = np.unique(np.floor(xyz / size).astype(int), axis=0)
    offsets = np.array([[x,y,0] for x in range(-2,3) for y in range(-2,3)])
    cells = np.unique((cells[:,None,:]+offsets).reshape(-1,3),axis=0)
    near = cKDTree(walls)
    saved = []
    for cell in cells:
        pos = (cell + .5)*size
        ids = near.query_ball_point(pos, 4.2)
        if len(ids) < 32:
            continue
        d = walls[ids]-pos
        weights = np.exp(-np.sum(d[:,:2]**2,axis=1)/8. - d[:,2]**2/2.)
        mean = weights @ votes[ids] / weights.sum()
        saved.append([*cell, .5*np.rad2deg(np.arctan2(mean[1],mean[0])),
                      np.linalg.norm(mean), len(ids)])
    output.parent.mkdir(parents=True,exist_ok=True)
    np.savez_compressed(output, map_sha256=meta["sha256"],cell_size=size,rows=np.asarray(saved))
    print(json.dumps(dict(map=meta["id"],cells=len(saved),wall_patches=len(walls),
                          output_bytes=output.stat().st_size)))


if __name__ == "__main__":
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument("manifest",type=Path)
    parser.add_argument("output",type=Path)
    args=parser.parse_args()
    build(args.manifest,args.output)
