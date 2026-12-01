"""Suspend the owned native process during real DDS scan/pose playback."""
import argparse
import csv
import json
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

import numpy as np
import rclpy
import yaml
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2, PointField
from std_msgs.msg import String

from probe_windows import ROOT, pose, xyz_pcd
from localization_io import assign_transform
from localizer import rostime


def child_process(parent):
    children = set()
    for path in Path(f'/proc/{parent}/task').glob('*/children'):
        children.update(map(int, path.read_text().split()))
    workers = [pid for pid in children if Path(f'/proc/{pid}/comm').read_text().startswith('registration_se')]
    return min(workers, key=lambda pid: int(Path(f'/proc/{pid}/stat').read_text().rsplit(')', 1)[1].split()[19]))


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('r33_run', type=Path)
    p.add_argument('frozen', type=Path)
    p.add_argument('output', type=Path)
    a = p.parse_args()
    if os.environ.get('ROS_LOCALHOST_ONLY') != '1' or os.environ.get('ROS_DOMAIN_ID') != '97':
        raise ValueError('fault test requires isolated ROS domain 97')
    a.output.mkdir()
    cfg = yaml.safe_load((a.r33_run/'localizer.yaml').read_bytes())
    params = cfg['culvert_localization_r3']['ros__parameters']
    params.update(record_path=str(a.output/'localization.jsonl'), ready_file=str(a.output/'ready'))
    config = a.output/'params.yaml'
    config.write_text(yaml.safe_dump(cfg))
    inv_extrinsic = np.linalg.inv(np.array(json.loads(params['imu_from_lidar_json'])))
    with (a.frozen/'frames.csv').open() as f:
        scans = list(csv.DictReader(f))
    start = int(scans[0]['stamp_ns'])
    scans = [r for r in scans if 12. <= (int(r['stamp_ns'])-start)/1e9 <= 31.]
    origin = int(scans[0]['stamp_ns'])
    rclpy.init()
    node = rclpy.create_node('r33_worker_restart_probe')
    meter = node.create_publisher(Clock, '/clock', 32)
    odom_pub = node.create_publisher(Odometry, '/culvert_source/state', 8)
    scan_pub = node.create_publisher(PointCloud2, '/culvert_source/scan', 8)
    events = []
    node.create_subscription(String, '/culvert_test/localization/decision',
                             lambda msg: events.append(json.loads(msg.data)), 64)
    log = (a.output/'node.log').open('w')
    process = subprocess.Popen([sys.executable, str(ROOT/'src/culvert_localization/scripts/localizer_r3.py'),
                                '--ros-args', '--params-file', str(config)], stdout=log, stderr=log)
    stopped_pid = None
    try:
        deadline = time.monotonic() + 25.
        while not (a.output/'ready').exists() and process.poll() is None and time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.1)
        if not (a.output/'ready').exists():
            raise RuntimeError('fault_probe_localizer_not_ready')
        wall_start = time.monotonic() + .5
        for row in scans:
            stamp = int(row['stamp_ns'])
            target = wall_start + (stamp-origin)/1e9
            while time.monotonic() < target:
                elapsed = max(0., time.monotonic()-wall_start)
                meter.publish(Clock(clock=rostime(min(stamp, origin + round(elapsed*1e9)))))
                rclpy.spin_once(node, timeout_sec=.02)
            ts = rostime(stamp)
            meter.publish(Clock(clock=ts))
            rclpy.spin_once(node, timeout_sec=.02)
            odom = Odometry()
            odom.header.stamp, odom.header.frame_id, odom.child_frame_id = ts, 'camera_init', 'imu'
            assign_transform(pose(row) @ inv_extrinsic, odom.pose.pose.position, odom.pose.pose.orientation)
            xyz = np.ascontiguousarray(xyz_pcd(a.frozen/row['pcd']))
            cloud = PointCloud2()
            cloud.header.stamp, cloud.header.frame_id = ts, 'livo_lidar'
            cloud.width, cloud.height, cloud.point_step, cloud.row_step = len(xyz), 1, 12, xyz.nbytes
            cloud.fields = [PointField(name=k, offset=i*4, datatype=PointField.FLOAT32, count=1)
                            for i,k in enumerate('xyz')]
            cloud.data = xyz.tobytes()
            odom_pub.publish(odom)
            scan_pub.publish(cloud)
            if stopped_pid is None and sum(e['accepted'] for e in events) >= 4:
                stopped_pid = child_process(process.pid)
                os.kill(stopped_pid, signal.SIGSTOP)
    finally:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=8.)
        log.close()
        node.destroy_node()
        rclpy.shutdown()
    errors = [e for e in events if e['kind'] == 'worker_error']
    reloaded = [e for e in events if e['kind'] == 'worker_reloaded']
    accepted = [e for e in events if e['accepted']]
    assert stopped_pid and len(errors) == len(reloaded) == 1, (stopped_pid, errors, reloaded)
    assert errors[0]['detail'] == 'worker_stopping'
    reload = reloaded[0]
    before = [e for e in accepted if e['epoch'] < reload['epoch']]
    after = [e for e in accepted if e['epoch'] == reload['epoch']]
    assert before and after and after[0]['generation'] == before[-1]['generation'] + 1
    assert all(e['generation'] == reload['generation'] and e['stamp_ns'] > reload['measurement_clock_ns'] for e in after)
    assert not any(errors[0]['monotonic_ns'] < e['monotonic_ns'] < reload['monotonic_ns'] for e in accepted)
    result = dict(stopped_pid=stopped_pid, initial_generation=before[-1]['generation'],
                  rebuilt_generation=reload['generation'], from_error_to_bound_s=(
                      reload['monotonic_ns']-errors[0]['monotonic_ns'])/1e9,
                  from_error_to_fix_s=(after[0]['monotonic_ns']-errors[0]['monotonic_ns'])/1e9,
                  accepted_before=len(before), accepted_after=len(after), permit_count=0)
    assert not any(e.get('navigation_permit') for e in events)
    (a.output/'result.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result))


if __name__ == '__main__':
    main()
