"""用第三轮 C 轨迹的路段中段和 R3.1 墙面实测检查地图方向索引。"""
import argparse
from pathlib import Path
import sys

import numpy as np

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'src/culvert_localization/scripts'))
from corridor_geometry import WallAtlas
sys.path.insert(0,str(ROOT/'scripts/r31'))
from route_data import (MAP_SHA,GEOMETRY_SCRIPT,THIRD_TRAJECTORY,acute,definitions,matrices,
                        read_csv,stats,write_csv,write_json)


def check(old,out):
    atlas=WallAtlas(ROOT/'configs/corridor03_wall_axes.npz',MAP_SHA)
    _,poses=matrices(THIRD_TRAJECTORY)
    xyz=poses[:,:3,3]
    routes=definitions(poses,GEOMETRY_SCRIPT)[1]
    walls={r['region']:float(r['wall_axis_deg']) for r in read_csv(old/'wall_axes.csv')}
    rows=[]
    for region,(name,paths,_) in routes.items():
        path=max(paths,key=len)
        arc=np.r_[0.,np.cumsum(np.linalg.norm(np.diff(path,axis=0),axis=1))]
        nodes=xyz[[np.argmin(np.linalg.norm(xyz[:,:2]-xy,axis=1)) for xy in path]]
        for progress in np.linspace(.15,.85,9):
            point=np.array([np.interp(arc[-1]*progress,arc,nodes[:,j]) for j in range(3)])
            field=atlas.lookup(point)
            if field:
                rows.append(dict(region=region,arc_fraction=progress,x=point[0],y=point[1],z=point[2],
                                 prior_axis_deg=field[0],wall_axis_deg=walls[region],concentration=field[1],
                                 prior_usable=bool(field[1]>=.52),delta_deg=acute(field[0],walls[region])))
    write_csv(out/'prior_axis_check.csv',rows)
    result={}
    for reg in routes:
        r=[row for row in rows if row['region']==reg]
        result[reg]=dict(n=len(r),above_concentration=sum(x['prior_usable'] for x in r),
                         angle_deg=stats(x['delta_deg'] for x in r),
                         usable_angle_deg=stats(x['delta_deg'] for x in r if x['prior_usable']))
    write_json(out/'prior_axis_check.json',result)


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('r31_evidence',type=Path)
    parser.add_argument('output',type=Path)
    args=parser.parse_args()
    check(args.r31_evidence,args.output)
