"""Build a replayable, contiguous whole-shard view and preserve original serialized messages."""
import argparse
import collections
import datetime
import hashlib
import json
import os
import shutil
import sqlite3
import tempfile
from pathlib import Path

import yaml


def digest(path):
    value = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(4 * 1024 * 1024), b""):
            value.update(block)
    return value.hexdigest()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--first", required=True, type=int)
    parser.add_argument("--last", required=True, type=int)
    parser.add_argument("--copy", action="store_true", help="copy from protected on-board original")
    args = parser.parse_args()
    source = args.source.resolve(strict=True)
    if not args.copy and source != Path("/data/robot/navigation_dev/r3_20261129/bags/round2_pool"):
        parser.error("links are permitted only to the isolated transferred shard pool")
    out = args.output.absolute()
    if out.exists():
        parser.error(f"output already exists: {out}")
    original = source / "metadata.yaml"
    meta = yaml.safe_load(original.read_bytes())
    info = meta["rosbag2_bagfile_information"]
    files = info["relative_file_paths"]
    if not 0 <= args.first <= args.last < len(files):
        parser.error("invalid shard range")
    out.parent.mkdir(parents=True, exist_ok=True)
    stage = Path(tempfile.mkdtemp(prefix=out.name + "_building_", dir=out.parent))
    counts = collections.Counter()
    entries, provenance = [], []
    first_ns, last_ns = None, None
    bag_origin = info["starting_time"]["nanoseconds_since_epoch"]
    for name in files[args.first:args.last + 1]:
        if Path(name).name != name:
            raise ValueError(name)
        src = source / name
        dst = stage / name
        if args.copy:
            shutil.copyfile(src, dst)
            dst.chmod(0o444)
        else:
            dst.symlink_to(src)
        sha = digest(dst)
        if args.copy and sha != digest(src):
            raise ValueError(f"copied SHA256 mismatch: {name}")
        with sqlite3.connect(dst.as_uri() + "?mode=ro&immutable=1", uri=True) as db:
            if db.execute("PRAGMA quick_check").fetchall() != [("ok",)]:
                raise ValueError(f"invalid SQLite file: {name}")
            low, high = db.execute("SELECT min(timestamp),max(timestamp) FROM messages").fetchone()
            group = dict(db.execute("SELECT t.name,count(*) FROM messages m JOIN topics t"
                                    " ON t.id=m.topic_id GROUP BY t.id"))
        n = sum(group.values())
        counts.update(group)
        first_ns = low if first_ns is None else min(low, first_ns)
        last_ns = high if last_ns is None else max(high, last_ns)
        entries.append(dict(path=name, starting_time={"nanoseconds_since_epoch": low},
                            duration={"nanoseconds": high - low}, message_count=n))
        provenance.append(dict(name=name, bytes=dst.stat().st_size, sha256=sha, counts=group,
                               first_storage_ns=low, last_storage_ns=high, sqlite_quick_check="ok"))
    for row in info["topics_with_message_count"]:
        row["message_count"] = counts.pop(row["topic_metadata"]["name"], 0)
    if counts:
        raise ValueError(f"unexpected topics: {list(counts)}")
    info.update(relative_file_paths=[e["path"] for e in entries], files=entries,
                message_count=sum(e["message_count"] for e in entries),
                starting_time={"nanoseconds_since_epoch": first_ns},
                duration={"nanoseconds": last_ns - first_ns})
    (stage / "metadata.yaml").write_text(yaml.safe_dump(meta, sort_keys=False))
    evidence = dict(source=str(source), source_metadata_sha256=digest(original), first_index=args.first,
                    last_index=args.last, copied_files=args.copy, storage_start_ns=first_ns,
                    storage_end_ns=last_ns, source_bag_start_ns=bag_origin,
                    offset_from_original_s=[(first_ns-bag_origin)/1e9, (last_ns-bag_origin)/1e9],
                    message_count=info["message_count"], files=provenance,
                    created_at=datetime.datetime.now(datetime.timezone.utc).isoformat())
    (stage / "slice.json").write_text(json.dumps(evidence, indent=2) + "\n")
    os.rename(stage, out)
    print(out, evidence["offset_from_original_s"], evidence["message_count"], flush=True)


if __name__ == "__main__":
    main()
