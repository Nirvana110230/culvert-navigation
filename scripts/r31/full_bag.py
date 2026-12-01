"""给板端已有的第二轮完整分片建立只读路径视图，保留原始 rosbag2 元数据。"""
import json
import os
from pathlib import Path
import sqlite3
import struct
import tempfile

import yaml


BASE = Path("/data/robot/navigation_dev/r3_20261129/bags")


def imu_stamp(path, last=False):
    with sqlite3.connect(path.as_uri() + "?mode=ro&immutable=1", uri=True) as db:
        topic, = db.execute("SELECT id FROM topics WHERE name='/livox/imu'").fetchone()
        order = "DESC" if last else "ASC"
        stamp, data = db.execute(f"SELECT timestamp,data FROM messages WHERE topic_id=? "
                                 f"ORDER BY timestamp {order} LIMIT 1", (topic,)).fetchone()
    if data[:2] != b"\x00\x01":
        raise ValueError("unexpected IMU encoding")
    sec, ns = struct.unpack_from("<iI", data, 4)
    return stamp, sec * 10**9 + ns


def main():
    pool = BASE / "round2_pool"
    target = BASE / "round2_full"
    meta = pool / "metadata.yaml"
    info = yaml.safe_load(meta.read_bytes())["rosbag2_bagfile_information"]
    names = info["relative_file_paths"]
    if names != [f"raw_bag_{i}.db3" for i in range(148)] or sum(
            item["message_count"] for item in info["files"]) != info["message_count"]:
        raise ValueError("incomplete or reordered round-two original manifest")
    sizes = [(pool / name).stat().st_size for name in names]
    start, duration = info["starting_time"]["nanoseconds_since_epoch"], info["duration"]["nanoseconds"]
    result = dict(source=str(pool), first_index=0, last_index=len(names)-1,
                  storage_start_ns=start, storage_end_ns=start+duration, source_bag_start_ns=start,
                  offset_from_original_s=[0., duration/1e9], message_count=info["message_count"],
                  first_imu_storage_measurement_ns=imu_stamp(pool/names[0]),
                  last_imu_storage_measurement_ns=imu_stamp(pool/names[-1], last=True),
                  shard_bytes=sum(sizes), copied_files=False)
    if target.exists():
        if not all((target/n).resolve() == pool/n for n in [*names,meta.name]) or (
                json.loads((target/"slice.json").read_bytes()) != json.loads(json.dumps(result))):
            raise ValueError("existing bag view differs")
    else:
        stage = Path(tempfile.mkdtemp(prefix="round2_full_stage_", dir=BASE))
        for name in [*names, meta.name]:
            (stage / name).symlink_to(pool / name)
        (stage / "slice.json").write_text(json.dumps(result, indent=2)+"\n")
        os.rename(stage, target)
    print(target, json.dumps(result), flush=True)


if __name__ == "__main__":
    main()
