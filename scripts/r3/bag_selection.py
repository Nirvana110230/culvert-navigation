"""Sample an existing field TUM trajectory against original Bag storage time to document shard selection."""
import argparse
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("metadata",type=Path)
    p.add_argument("trajectory",type=Path)
    p.add_argument("output",type=Path)
    p.add_argument("offsets",nargs="+",type=float)
    args=p.parse_args()
    info=yaml.safe_load(args.metadata.read_bytes())["rosbag2_bagfile_information"]
    start=info["starting_time"]["nanoseconds_since_epoch"]
    data=np.loadtxt(args.trajectory,ndmin=2)
    if data.shape[1]!=8 or not np.isfinite(data).all() or np.any(np.diff(data[:,0])<0):
        raise ValueError("invalid TUM trajectory")
    rows=[]
    for offset in args.offsets:
        target=start*1e-9+offset
        if not data[0,0]<=target<=data[-1,0]:
            raise ValueError("requested sample outside field TUM time support")
        row=data[np.argmin(abs(data[:,0]-target))]
        x,y,z,w=row[4:]
        heading=np.degrees(np.arctan2(2*(x*y+w*z),1-2*(y*y+z*z)))
        rows.append(dict(requested_storage_offset_s=offset,actual_storage_offset_s=float(row[0]-start*1e-9),
                         xyz_m=row[1:4].tolist(),yaw_zyx_deg=float(heading)))
    evidence=dict(source_trajectory=str(args.trajectory.resolve()),source_bag_metadata=str(args.metadata.resolve()),
                  trajectory_sha256=hashlib.sha256(args.trajectory.read_bytes()).hexdigest(),
                  metadata_sha256=hashlib.sha256(args.metadata.read_bytes()).hexdigest(),bag_storage_start_ns=start,
                  label="historical field mapper trajectory sampled by storage-wall epoch, no independent ground truth",
                  samples=rows)
    args.output.write_text(json.dumps(evidence,ensure_ascii=False,indent=2)+"\n",encoding="utf-8")


if __name__=="__main__":
    main()
