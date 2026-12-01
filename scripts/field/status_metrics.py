#!/usr/bin/env python3
"""旁听 R3.4 实际公布的状态和位姿。无 ROS 环境也可读已落盘状态。"""
import argparse
import csv
import json
import math
import signal
import time
from collections import deque
from pathlib import Path

PREFIX = '/culvert_test/localization/'
LATEST = Path('/data/robot/maps/fast_livo2/field_r34/latest')
BOOT = Path('/proc/sys/kernel/random/boot_id')
STATE_FIELDS = ['measurement_clock_ns', 'monotonic_ns', 'state', 'reason', 'localization_valid',
                'last_valid_stamp_ns', 'valid_until_ns', 'remaining_validity_s', 'navigation_permit',
                'clock_status', 'observer_monotonic_ns', 'observer_wall_ns']
POSE_FIELDS = ['stamp_ns', 'observer_monotonic_ns', 'observer_wall_ns', 'frame', 'source',
               'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw']


def public_status(run):
    path = run / 'localization_status.json'
    if not path.exists():
        return {'current': False, 'state': 'WAITING', 'reason': 'waiting_for_observer'}
    data = json.loads(path.read_text())
    now = time.monotonic_ns()
    same_boot = data['boot_id'] == BOOT.read_text().strip()
    current = same_boot and not data['closed'] and 0 <= now - data['updated_monotonic_ns'] < 2_000_000_000
    valid = bool(current and data.get('localization_valid') and now < data['lease_deadline_monotonic_ns']
                 and 0 <= now - data['heartbeat_monotonic_ns'] <= 500_000_000)
    data.update(current=current, localization_valid=valid)
    if not valid:
        data['current_pose'] = None
    if not current:
        data.update(state='STOPPED' if data['closed'] else 'NO_OBSERVER', reason='observer_closed_or_stale')
    elif now - data['heartbeat_monotonic_ns'] > 500_000_000 and data['heartbeat_monotonic_ns']:
        data.update(state='NO_HEARTBEAT', reason='state_heartbeat_stale')
    return data


class Coverage:
    """从首条正测量钟状态按发布者单调时间积分，心跳空窗不传递有效性。"""
    def __init__(self):
        self.start = self.last = self.end = self.valid_ns = self.longest = 0
        self.invalid_since = None

    def add(self, data):
        if not data['measurement_clock_ns']:
            return
        stamp = data['monotonic_ns']
        if self.last and stamp < self.last:
            return
        if not self.start:
            self.start = stamp
        if self.last:
            credited = max(0, min(stamp, self.end) - self.last)
            self.valid_ns += credited
            if stamp > max(self.last, self.end) and self.invalid_since is None:
                self.invalid_since = max(self.last, self.end)
        valid = data['localization_valid'] and data['remaining_validity_s'] > 0
        if self.invalid_since is not None:
            self.longest = max(self.longest, stamp - self.invalid_since)
        if valid:
            self.invalid_since = None
        elif self.invalid_since is None:
            self.invalid_since = stamp
        self.last = stamp
        self.end = stamp + min(500_000_000, round(data['remaining_validity_s'] * 1e9)) if valid else stamp

    def fields(self):
        elapsed = self.last - self.start
        return dict(observed_s=elapsed/1e9, valid_s=self.valid_ns/1e9,
                    valid_percent=100 * self.valid_ns / elapsed if elapsed else None,
                    longest_invalid_s=self.longest/1e9)


def observe(run):
    import rclpy
    from geometry_msgs.msg import PoseStamped
    from rclpy.signals import SignalHandlerOptions
    from std_msgs.msg import String

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('r34_field_observer')
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    clock = Coverage()
    state = {}
    # DDS 可先送达下一条 map_pose，再送达对应状态。按相同测量戳取已签发的位姿。
    recent_poses = deque(maxlen=8)
    counts = dict(heartbeats=0, poses=0, matches=0, accepted=0, permits=0)
    ever_valid = was_valid = False
    recoveries = 0
    latest_channel = latest_accepted_channel = None
    latencies = deque(maxlen=2048)
    boot = BOOT.read_text().strip()
    status_file = run / 'localization_status.json'
    temp = run / '.localization_status.tmp'

    def update(closed=False):
        now = time.monotonic_ns()
        heartbeat = state.get('monotonic_ns', 0)
        ttl = min(round(1e9 * state.get('remaining_validity_s', 0)),
                  max(0, (state.get('valid_until_ns') or 0) - state.get('measurement_clock_ns', 0)))
        deadline = heartbeat + ttl
        valid = bool(state.get('localization_valid') and now < deadline and 0 <= now-heartbeat <= 500_000_000)
        published = next((p for p in reversed(recent_poses) if p['stamp_ns'] == state.get('last_valid_stamp_ns')),
                         None) if valid else None
        values = sorted(latencies)
        last = state.get('last_valid_stamp_ns')
        data = dict(state=state.get('state', 'WAITING'), reason=state.get('reason', 'waiting_for_state'),
                    clock_status=state.get('clock_status'), current_pose=published, closed=closed,
                    localization_valid=valid, boot_id=boot, counts=counts, input_counts=state.get('counts', {}),
                    updated_monotonic_ns=now, heartbeat_monotonic_ns=heartbeat, lease_deadline_monotonic_ns=deadline,
                    last_valid_stamp_ns=last, latest_valid_stamp_ns=last, map=state.get('map'),
                    measurement_age_s=(state['measurement_clock_ns']-last)/1e9 if last else None,
                    latest_channel=latest_channel, latest_accepted_channel=latest_accepted_channel,
                    recoveries=recoveries,
                    navigation_permit=state.get('navigation_permit'), utc_epoch_ns=time.time_ns(),
                    recent_latency_n=len(values), recent_end_to_end_p95_ms=values[math.ceil(.95*len(values))-1] if values else None,
                    **clock.fields())
        temp.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False)+'\n')
        temp.replace(status_file)

    try:
        with (run / 'published_states.csv').open('x', buffering=1) as sf, (
                run / 'global_trajectory.csv').open('x', buffering=1) as pf:
            states = csv.DictWriter(sf, STATE_FIELDS, extrasaction='ignore')
            poses = csv.DictWriter(pf, POSE_FIELDS)
            states.writeheader()
            poses.writeheader()

            def state_msg(msg):
                nonlocal state, was_valid, ever_valid, recoveries
                state = json.loads(msg.data)
                valid = bool(state['localization_valid'])
                if valid and not was_valid and ever_valid:
                    recoveries += 1
                was_valid, ever_valid = valid, ever_valid or valid
                state.update(observer_monotonic_ns=time.monotonic_ns(), observer_wall_ns=time.time_ns())
                states.writerow(state)
                clock.add(state)
                counts['heartbeats'] += 1
                counts['permits'] += int(state['navigation_permit'])

            def map_pose(msg):
                if msg.header.frame_id != 'map_gravity':
                    raise RuntimeError(f'位姿坐标系异常 {msg.header.frame_id}')
                p, q, stamp = msg.pose.position, msg.pose.orientation, msg.header.stamp
                pose = dict(zip(POSE_FIELDS, [stamp.sec * 10**9 + stamp.nanosec, time.monotonic_ns(), time.time_ns(),
                                               msg.header.frame_id, 'livo_lidar', p.x, p.y, p.z, q.x, q.y, q.z, q.w]))
                poses.writerow(pose)
                recent_poses.append(pose)
                counts['poses'] += 1

            def decision(msg):
                nonlocal latest_channel, latest_accepted_channel
                data = json.loads(msg.data)
                if data['kind'] == 'match':
                    latest_channel = data.get('channel')
                    if data['accepted']:
                        latest_accepted_channel = latest_channel
                    counts['matches'] += 1
                    counts['accepted'] += int(data['accepted'])
                    latency = data.get('end_to_end_ms')
                    if latency is not None and math.isfinite(latency):
                        latencies.append(latency)

            node.create_subscription(String, PREFIX+'state', state_msg, 100)
            node.create_subscription(PoseStamped, PREFIX+'map_pose', map_pose, 100)
            node.create_subscription(String, PREFIX+'decision', decision, 100)
            update()
            (run / 'observer.ready').touch(exist_ok=False)
            due = time.monotonic()
            while rclpy.ok() and not stopping:
                rclpy.spin_once(node, timeout_sec=.1)
                if time.monotonic() >= due:
                    update()
                    due = time.monotonic() + .2
            update(closed=True)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('run', nargs='?', type=Path, default=LATEST)
    parser.add_argument('--observe', action='store_true')
    args = parser.parse_args()
    if args.observe:
        observe(args.run)
    else:
        print(json.dumps(public_status(args.run), ensure_ascii=False, indent=2))
