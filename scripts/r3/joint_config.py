"""把带版本的入口资产转成 R3 ROS 参数。第三轮同袋回归使用 C 轨迹首姿。"""
import argparse
import json
from pathlib import Path

import numpy as np
import yaml

from frozen_match import matrix
from localization_io import se3


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("run", type=Path)
    parser.add_argument("manifest", type=Path)
    parser.add_argument("entry", type=Path)
    parser.add_argument("backend", choices=("gicp", "icp"))
    parser.add_argument("--same-bag-c-trajectory", type=Path)
    args = parser.parse_args()
    manifest = json.loads(args.manifest.read_text())
    spec = json.loads(args.entry.read_text())
    keys = (spec["map_id"], spec["map_version"], spec["map_sha256"])
    if keys != (manifest["id"], manifest["version"], manifest["sha256"]):
        raise ValueError("entry_map_mismatch")
    T_I_L = se3(spec["T_I_L"])
    if args.same_bag_c_trajectory:
        row = np.loadtxt(args.same_bag_c_trajectory, max_rows=1)
        seed = matrix(row[1:4], row[4:8]) @ T_I_L
        spec = dict(spec, entries=[dict(id="C_first_static", place_id="third_run_start_room", matrix=seed.tolist())])
    ros_entry = dict(map_id=keys[0], version=keys[1], sha256=keys[2], cue_id="start-"+args.run.name,
                     entries=spec["entries"])
    params = dict(mode="A", use_sim_time=True, backend=args.backend, map_manifest=str(args.manifest.resolve()),
                  entry_priors_json=json.dumps(ros_entry), imu_from_lidar_json=json.dumps(T_I_L.tolist()),
                  threads=2, match_hz=2., radius=8., budget_ms=500., validity_s=1.25, group_max_stamp_age_s=1.10,
                  record_path=str(args.run.resolve()/"localization.jsonl"),
                  save_inputs=False, publish_test_tf=False)
    (args.run/"entry_used.json").write_text(json.dumps(spec, indent=2)+"\n")
    (args.run/"localizer.yaml").write_text(yaml.safe_dump({"culvert_localization_r3":{"ros__parameters":params}}))


if __name__ == "__main__":
    main()
