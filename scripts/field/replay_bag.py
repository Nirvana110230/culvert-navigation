"""为已关闭的现场 SQLite Bag 建立独立回放视图，短测仅复制末尾半个分片内选定的记录。"""
import argparse
from collections import Counter
from contextlib import closing
import hashlib
import json
import math
from pathlib import Path
import sqlite3
import struct
import tempfile

import yaml


INPUTS = {
    '/livox/imu': 'sensor_msgs/msg/Imu',
    '/livox/lidar': 'livox_ros_driver2/msg/CustomMsg',
    '/hik_camera/image_timeshare': 'sensor_msgs/msg/Image',
}
BASE = Path('/data/robot/navigation_dev/r3_20261129/bags')


def digest(path):
    value = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(4 << 20), b''):
            value.update(block)
    return value.hexdigest()


def readonly(path):
    return closing(sqlite3.connect(path.as_uri() + '?mode=ro&immutable=1', uri=True))


def imu_pair(row):
    if row is None:
        return None
    stored, data = row
    if len(data) < 12 or data[:2] != b'\x00\x01':
        raise ValueError('unexpected IMU encoding')
    sec, ns = struct.unpack_from('<iI', data, 4)
    if not 0 <= ns < 10**9:
        raise ValueError('invalid IMU header nanoseconds')
    return [stored, sec * 10**9 + ns]


def inspect(path):
    with readonly(path) as db:
        low, high = db.execute('SELECT min(timestamp),max(timestamp) FROM messages').fetchone()
        counts = dict(db.execute('SELECT name,count(*) FROM messages JOIN topics ON topic_id=topics.id GROUP BY name'))
        sql = ("SELECT timestamp,data FROM messages WHERE topic_id=(SELECT id FROM topics WHERE name='/livox/imu') "
               "ORDER BY timestamp {} LIMIT 1")
        return low, high, counts, [imu_pair(db.execute(sql.format(order)).fetchone()) for order in ('ASC', 'DESC')]


def copy_prefix(source, target, cutoff):
    # Humble 的 rosbag2 SQLite 文件可能包含 schema、metadata 等附表。保留源库表结构和全部静态表。
    with closing(sqlite3.connect(target.as_uri(), uri=True)) as db:
        db.execute('ATTACH DATABASE ? AS original', (source.as_uri() + '?mode=ro&immutable=1',))
        schema = db.execute("SELECT type,name,sql FROM original.sqlite_master WHERE sql IS NOT NULL "
                            "AND name NOT LIKE 'sqlite_%' ORDER BY type='table' DESC,rowid").fetchall()
        for kind, name, ddl in schema:
            db.execute(ddl)
            if kind == 'table':
                quoted = '"' + name.replace('"', '""') + '"'
                query = f'INSERT INTO main.{quoted} SELECT * FROM original.{quoted}'
                if name == 'messages':
                    db.execute(query + ' WHERE timestamp <= ? ORDER BY id', (cutoff,))
                else:
                    db.execute(query)
        db.commit()


def make_view(raw_bag, parent, seconds=None, *, hash_shards=True):
    raw_bag = raw_bag.resolve(strict=True)
    if seconds is not None and (not math.isfinite(seconds) or seconds <= 0):
        raise ValueError('seconds must be finite and positive')
    original = raw_bag / 'metadata.yaml'
    metadata = yaml.safe_load(original.read_bytes())
    info = metadata['rosbag2_bagfile_information']
    if info['storage_identifier'] != 'sqlite3' or info.get('compression_mode') or info.get('compression_format'):
        raise ValueError('expected uncompressed SQLite3 rosbag2 input')
    names = info['relative_file_paths']
    if (not names or len(set(names)) != len(names) or any(
            Path(n).name != n or not n.endswith('.db3') for n in names)
            or names != [f['path'] for f in info['files']]
            or set(names) != {p.name for p in raw_bag.glob('*.db3')}):
        raise ValueError('inconsistent SQLite shard inventory')
    if any(raw_bag.glob('*.db3-*')):
        raise ValueError('SQLite sidecar present; provide a finalized bag')
    topic_rows = info['topics_with_message_count']
    types = {t['topic_metadata']['name']: t['topic_metadata']['type'] for t in topic_rows}
    expected = {t['topic_metadata']['name']: t['message_count'] for t in topic_rows}
    if (any(types.get(k) != v or expected[k] <= 0 for k, v in INPUTS.items())
            or sum(expected.values()) != info['message_count']
            or sum(f['message_count'] for f in info['files']) != info['message_count']):
        raise ValueError('bag metadata has inconsistent counts or missing P1 inputs')
    parent = parent.resolve(strict=True)
    if parent == raw_bag or raw_bag in parent.parents:
        raise ValueError('view directory must be outside the input bag')
    view = Path(tempfile.mkdtemp(prefix='field_replay_', dir=parent))
    origin = info['starting_time']['nanoseconds_since_epoch']
    cutoff = origin + round(seconds * 1e9) if seconds is not None else None
    counts, files, identities = Counter(), [], []
    first_imu = last_imu = first_stored = last_stored = None
    for name, entry in zip(names, info['files']):
        original_db = raw_bag / name
        # 短测不访问截止时间之后的分片载荷。
        if cutoff is not None and entry['starting_time']['nanoseconds_since_epoch'] > cutoff:
            break
        with readonly(original_db) as db:
            maximum, = db.execute('SELECT max(timestamp) FROM messages').fetchone()
        subset = cutoff is not None and maximum is not None and maximum > cutoff
        target = view / name
        if subset:
            copy_prefix(original_db, target, cutoff)
        else:
            target.symlink_to(original_db)
        low, high, group, imu = inspect(target)
        n = sum(group.values())
        if not subset and n != entry['message_count']:
            raise ValueError(f'stored message count differs from metadata: {name}')
        counts.update(group)
        if low is not None:
            first_stored = low if first_stored is None else min(first_stored, low)
            last_stored = high if last_stored is None else max(last_stored, high)
        if imu[0] is not None:
            first_imu = first_imu or imu[0]
            last_imu = imu[1]
        files.append(dict(path=name, starting_time={'nanoseconds_since_epoch': low if n else origin},
                          duration={'nanoseconds': high-low if n else 0}, message_count=n))
        identities.append(dict(name=name, source_bytes=original_db.stat().st_size,
                               source_sha256=digest(original_db) if hash_shards else None, prefix_copy=subset,
                               **({'view_sha256': digest(target)} if subset else {})))
    if not first_imu or first_imu[1] >= last_imu[1] or any(counts[k] == 0 for k in INPUTS):
        raise ValueError('selection has insufficient IMU or P1 inputs')
    if cutoff is None and (len(files) != len(names) or counts != Counter(expected)):
        raise ValueError('full bag storage counts differ from recorder metadata')
    selected = [f['path'] for f in files]
    selected_count = sum(counts.values())
    if cutoff is None:
        (view/'metadata.yaml').symlink_to(original)
    else:
        for row in topic_rows:
            row['message_count'] = counts[row['topic_metadata']['name']]
        info.update(files=files, relative_file_paths=selected, message_count=selected_count,
                    starting_time={'nanoseconds_since_epoch': first_stored},
                    duration={'nanoseconds': last_stored-first_stored})
        (view/'metadata.yaml').write_text(yaml.safe_dump(metadata, sort_keys=False), encoding='utf8')
    description = dict(source=str(raw_bag), source_metadata_sha256=digest(original),
                       source_shard_count=len(names), first_index=0, last_index=len(files)-1,
                       seconds_requested=seconds, scope='full_bag' if cutoff is None else 'prefix',
                       storage_start_ns=first_stored, storage_end_ns=last_stored,
                       source_bag_start_ns=origin, offset_from_original_s=[(first_stored-origin)/1e9,
                                                                           (last_stored-origin)/1e9],
                       first_imu_storage_measurement_ns=first_imu, last_imu_storage_measurement_ns=last_imu,
                       message_count=selected_count, selected_topic_counts=dict(counts),
                       source_shards_hashed=hash_shards, shards=identities)
    (view/'slice.json').write_text(json.dumps(description, indent=2)+'\n', encoding='utf8')
    return view


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('bag', type=Path)
    parser.add_argument('--seconds', type=float)
    parser.add_argument('--parent', type=Path, default=BASE)
    parser.add_argument('--skip-source-shard-hashes', action='store_true')
    args = parser.parse_args()
    print(make_view(args.bag, args.parent, args.seconds, hash_shards=not args.skip_source_shard_hashes))
