#!/usr/bin/env python3
"""Record one real P1 playback and the concurrent registration/manager outputs."""
import argparse
import csv
import json
from contextlib import ExitStack
from pathlib import Path
import signal
import sys
import time

from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock
from std_msgs.msg import String

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT / 'field'), str(ROOT / 'continuous')]
from status_metrics import POSE_FIELDS, PREFIX, STATE_FIELDS


def nanos(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def values(pose):
    p, q = pose.position, pose.orientation
    return p.x, p.y, p.z, q.x, q.y, q.z, q.w


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--manager', action='append', choices=('c1', 'c11', 'c11_default'), default=[])
    args = parser.parse_args()
    out = args.out
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('localization_comparison_observer')
    stopping = False
    events = []
    clock_stamp = first_clock = clock_wall = first_wall = 0

    def stop(*_):
        nonlocal stopping
        stopping = True

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        with ExitStack() as stack:
            def writer(path, columns):
                result = csv.writer(stack.enter_context(path.open('x', newline='')))
                result.writerow(columns)
                return result

            clock_out = writer(out / 'clock_samples.csv', ('observer_monotonic_ns', 'measurement_clock_ns'))
            state_columns = STATE_FIELDS + [
                'observation_kind', 'full_observation_stamp_ns', 'directional_valid', 'directional_valid_until_ns',
                'directional_remaining_validity_s', 'longitudinal_uncertainty_m', 'directional_axis_yaw_deg']
            states = writer(out / 'published_states.csv', state_columns)
            full_out = writer(out / 'global_trajectory.csv', POSE_FIELDS)
            directional_out = writer(out / 'directional_trajectory.csv', POSE_FIELDS)
            locals_out = writer(out / 'source_states.csv', ('stamp_ns', 'observer_monotonic_ns',
                                'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'))

            def clock(msg):
                nonlocal clock_stamp, first_clock, clock_wall, first_wall
                current = nanos(msg.clock)
                if current < clock_stamp:
                    raise RuntimeError('measurement clock reversed during replay')
                now = time.monotonic_ns()
                if not first_clock:
                    first_clock, first_wall = current, now
                clock_stamp = current
                if now-clock_wall > 12_000_000:
                    clock_out.writerow([now, current])
                    clock_wall = now

            def state(msg):
                data = json.loads(msg.data)
                if data['navigation_permit'] or (data['localization_valid'] and data.get('directional_valid')):
                    raise RuntimeError('inconsistent R3.5 state or motion permission')
                data.update(observer_monotonic_ns=time.monotonic_ns(), observer_wall_ns=time.time_ns())
                states.writerow([data.get(key) for key in state_columns])

            def fix(msg, directional=False):
                if msg.header.frame_id != 'map_gravity':
                    raise RuntimeError('unexpected map frame')
                t, now, pose = nanos(msg.header.stamp), time.monotonic_ns(), values(msg.pose)
                stream = directional_out if directional else full_out
                stream.writerow([t, now, time.time_ns(), 'map_gravity', 'livo_lidar', *pose])
                if not directional:
                    events.append((now, 'fix', t, pose, clock_stamp))

            def local(msg):
                if (msg.header.frame_id, msg.child_frame_id) != ('camera_init', 'imu'):
                    raise RuntimeError('unexpected P1 frame')
                t, now, pose = nanos(msg.header.stamp), time.monotonic_ns(), values(msg.pose.pose)
                locals_out.writerow([t, now, *pose])
                events.append((now, 'local', t, pose, clock_stamp))

            node.create_subscription(Clock, '/clock', clock,
                                     QoSProfile(depth=32, reliability=ReliabilityPolicy.BEST_EFFORT))
            node.create_subscription(String, PREFIX+'state', state, 100)
            node.create_subscription(PoseStamped, PREFIX+'map_pose', fix, 100)
            node.create_subscription(PoseStamped, PREFIX+'directional_pose', lambda msg: fix(msg, True), 100)
            node.create_subscription(Odometry, '/culvert_source/state', local, qos_profile_sensor_data)

            runs = []
            if args.manager:
                from culvert_livo_adapter.msg import LocalizationStatus
                from replay_audit import Observe
                heartbeat_columns = ('arrival_mono_ns clock_ns local_ns correction_ns state reason fix_decision '
                                     'eligible motion_allowed lease_ms speed_mps correction_age_s distance_m '
                                     'input_age_s published local_rejected global_applied global_rejected').split()

                def heartbeat(msg, stream):
                    stream.writerow((time.monotonic_ns(), nanos(msg.header.stamp), nanos(msg.local_stamp),
                                     nanos(msg.correction_stamp), msg.state, msg.reason, msg.fix_decision,
                                     msg.localization_eligible, msg.motion_allowed, msg.lease_ms,
                                     msg.localization_speed_ceiling_mps, msg.correction_age_s,
                                     msg.propagated_distance_m, msg.correction_input_age_s, msg.local_published,
                                     msg.local_rejected, msg.global_applied, msg.global_rejected))

                for version in args.manager:
                    target, root = out / version, '/comparison/' + version
                    target.mkdir()
                    observer = Observe(node, target, False, topic_root=root)
                    stream = writer(target / 'heartbeat.csv', heartbeat_columns)
                    node.create_subscription(LocalizationStatus, root + '/culvert/localization/status',
                                             lambda msg, stream=stream: heartbeat(msg, stream), 100)
                    runs.append((target, observer))

            (out / 'observer.ready').touch(exist_ok=False)
            while rclpy.ok() and not stopping:
                rclpy.spin_once(node, timeout_sec=.08)
            if not events or first_clock >= clock_stamp:
                raise RuntimeError('replay observer has insufficient input')
            for target, observer in runs:
                with (target / 'dispatch.csv').open('x', newline='') as stream:
                    dispatch = csv.writer(stream)
                    dispatch.writerow(('kind', 'stamp_ns', 'historical_mono_ns', 'sent_mono_ns',
                                       'historical_dispatch_clock_ns'))
                    dispatch.writerows((k, t, w, w, c) for w, k, t, _, c in events)
                (target / 'clock_origin.json').write_text(json.dumps(dict(
                    replay_mono_ns=first_wall, historical_mono_ns=first_wall, first_imu_ns=first_clock,
                    last_imu_ns=clock_stamp, historical_end_mono_ns=clock_wall,
                    clock_sample_path='../clock_samples.csv', source='live_imu_measurement_clock')))
                observer.save([e[:4] for e in events], first_clock, clock_stamp)
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
