"""Cross-check propagated poses against a same-scan separate local refit."""
import argparse
from bisect import bisect_right
import csv
import json
from pathlib import Path
import sys

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation

from probe_windows import pose, xyz_pcd
from place_evidence import PlaceEvidence


def audit(run, out, r4_scripts):
    sys.path.insert(0,str(r4_scripts))
    from scene import geomscore, refine_six
    from r4_data import E, MAP, NS, read_csv, write_csv, xyz_memmap

    reference = read_csv(E/'held_scan_audit.csv')
    known = {int(r['stamp_ns']): r for r in reference}
    selected = [r for r in reference
                if any(abs(float(r['field_s'])-s) < .002 for s in (232.9,250.4,250.9,384.5,384.9))]
    target = [int(r['stamp_ns']) for r in selected]
    with (run/'freeze/frames.csv').open() as f:
        scans = list(csv.DictReader(f))
    with (run/'published_states.csv').open() as f:
        actual = {int(r['measurement_clock_ns']): r for r in csv.DictReader(f)}
    clock = sorted(actual)
    with (run/'localization.jsonl').open() as f:
        transforms = {r['stamp_ns']: np.array(r['T_map_W']) for r in map(json.loads,f) if r['accepted']}
    tree = cKDTree(xyz_memmap(MAP))
    evidence = PlaceEvidence.__new__(PlaceEvidence)
    evidence.tree = tree
    results = []
    options = [r for r in scans if (run/'freeze'/r['pcd']).exists()]
    for requested in target:
        sample = min(options,key=lambda r: abs(int(r['stamp_ns'])-requested))
        stamp = int(sample['stamp_ns'])
        if abs(stamp-requested) > .35*NS:
            raise ValueError('missing_same_window_freeze')
        publication = clock[bisect_right(clock,stamp)-1]
        h = actual[publication]
        recent = int(h['last_valid_stamp_ns'] or 0)
        valid = (h['localization_valid']=='True' and stamp < int(h['valid_until_ns'] or 0)
                 and stamp < publication+round(float(h['remaining_validity_s'])*NS) and recent in transforms)
        base = known[requested]
        row = dict(requested_ns=requested, stamp_ns=stamp, field_s=float(base['field_s'])+(stamp-requested)/NS,
                   elapsed_from_r4_s=(stamp-requested)/NS, valid=valid, reason=h['reason'],
                   r4_baseline_xy_m=base['global_xy_m'], r4_baseline_z_m=base['global_dz_m'],
                   r4_baseline_yaw_deg=base['global_yaw_deg'])
        if valid:
            point = xyz_pcd(run/'freeze'/sample['pcd'])
            train, hold = evidence.split(point)
            training = train[np.linalg.norm(train,axis=1) < 11.][::2]
            propagated = transforms[recent] @ pose(sample)
            refined = refine_six(training,tree,propagated)
            initial, after = geomscore(tree,hold,propagated), geomscore(tree,hold,refined)
            diff = propagated[:3,3]-refined[:3,3]
            yaw = Rotation.from_matrix(propagated[:3,:3] @ refined[:3,:3].T).as_euler('xyz',degrees=True)[2]
            n, cost, overlap, alternative = evidence.guard(point,propagated)
            row.update(xy_m=np.linalg.norm(diff[:2]), z_m=diff[2], yaw_deg=yaw,
                       position_difference_m=np.linalg.norm(diff), published_age_s=(stamp-recent)/NS,
                       propagated_cost_m=initial['cost'], refit_cost_m=after['cost'], guard_points=n,
                       guard_cost_m=cost, guard_hit20=overlap, guard_alternative_cost_m=alternative)
        results.append(row)
    write_csv(out,results)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run',type=Path)
    parser.add_argument('output',type=Path)
    parser.add_argument('--r4-scripts',type=Path,required=True)
    args = parser.parse_args()
    audit(args.run,args.output,args.r4_scripts)
