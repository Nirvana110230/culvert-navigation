#!/usr/bin/env python3
"""Publish one archived input stream at 1x to two isolated C1.1 replay processes."""
import argparse
from collections import Counter
from contextlib import ExitStack
import csv
import hashlib
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time
from typing import NamedTuple

from export_events import NS, POSE, csv_rows


CHECKOUT = Path(__file__).resolve().parents[2]
MANAGERS = {'c11_off': False, 'c11_directional': True}
TOPICS = {'clock': '/clock', 'local': '/culvert_source/state',
          'full': '/culvert_test/localization/map_pose',
          'directional': '/culvert_test/localization/directional_fix'}
HEARTBEAT_COLUMNS = (
    'arrival_mono_ns clock_ns local_ns correction_ns state reason fix_decision '
    'eligible motion_allowed lease_ms speed_mps correction_age_s distance_m '
    'input_age_s published local_rejected global_applied global_rejected').split()
DIAGNOSTIC_KEYS = ('profile', 'allow_delayed_replay_p1', 'motion_allowed',
                   'directional_fix_decision', 'directional_applied', 'directional_rejected')


class Event(NamedTuple):
    mono: int
    kind: str
    stamp: int
    clock: int
    pose: tuple
    direction: tuple


def read_events(path, seconds):
    latest_clock = latest_full = 0
    cutoff = None
    result = []
    for row in csv_rows(path):
        mono, kind, stamp, clock = int(row['mono_ns']), row['kind'], int(row['stamp_ns']), int(row['clock_ns'])
        if kind not in TOPICS or not 0 < stamp < (2**31) * NS:
            raise ValueError(f'invalid event kind or ROS stamp at {mono}')
        if mono <= 0 or (result and mono <= result[-1].mono):
            raise ValueError(f'non-increasing capture time at {mono}')
        if kind == 'clock':
            if stamp < latest_clock:
                raise ValueError(f'measurement clock reverted at {mono}')
            if not result and seconds is not None:
                cutoff = stamp + round(seconds * NS)
            latest_clock = stamp
        if cutoff is not None and latest_clock > cutoff:
            break
        if not latest_clock or clock != latest_clock:
            raise ValueError(f'event was not preceded by its recorded clock at {mono}')
        pose, direction = (), ()
        if kind != 'clock':
            pose = tuple(float(row[key]) for key in POSE)
            if not all(map(math.isfinite, pose)) or abs(math.hypot(*pose[3:]) - 1.) > .05:
                raise ValueError(f'invalid pose at {stamp}')
        if kind == 'full':
            latest_full = stamp
        if kind == 'directional':
            axis = tuple(float(row[key]) for key in ('ax', 'ay', 'az'))
            full, until = int(row['full_anchor_stamp_ns']), int(row['valid_until_ns'])
            uncertainty = float(row['longitudinal_uncertainty_m'])
            if (not latest_full or full != latest_full or not 0 < stamp - full < 6 * NS
                    or not max(clock, stamp) < until <= min(stamp + 1_050_000_000, full + 6 * NS)
                    or until >= (2**31) * NS or not 0. <= uncertainty <= .22
                    or not all(map(math.isfinite, axis))
                    or abs(axis[2]) > .10 or abs(math.hypot(*axis) - 1.) > .05):
                raise ValueError(f'invalid directional contract at {stamp}')
            direction = (axis, full, until, uncertainty)
        result.append(Event(mono, kind, stamp, clock, pose, direction))
    if not result or result[-1].clock <= result[0].clock:
        raise ValueError('expected one advancing measurement-clock prefix')
    return result


def run_localizers(args, events, info):
    import rclpy
    import yaml
    from culvert_livo_adapter.msg import DirectionalFix, LocalizationStatus
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.signals import SignalHandlerOptions
    from rosgraph_msgs.msg import Clock

    sys.path.insert(0, str(CHECKOUT / 'scripts/continuous'))
    from replay_audit import Observe, nanos, put_pose, stamp_into

    domain = int(os.environ.get('ROS_DOMAIN_ID', '0'))
    if not 1 <= domain <= 232 or os.environ.get('ROS_LOCALHOST_ONLY') != '1':
        raise ValueError('set the assigned empty ROS_DOMAIN_ID (1–232) and ROS_LOCALHOST_ONLY=1')
    localizer = args.localizer.resolve(strict=True)
    params = yaml.safe_load(args.params.read_bytes())['culvert_continuous_localization']['ros__parameters']
    gravity = yaml.safe_load(args.gravity.read_bytes())
    if 'transform' in gravity:
        gravity = gravity['transform']['gravity_camera_init_m_s2']
    else:
        gravity = gravity['culvert_continuous_localization']['ros__parameters']['p1_world_gravity']
    if (params.get('profile') != 'replay' or params.get('enable_live_motion') is not False
            or params.get('extrinsics_verified') is not False
            or len(gravity) != 3 or not all(map(math.isfinite, gravity)) or not 8 < math.hypot(*gravity) < 11):
        raise ValueError('expected the untrusted replay profile and one recorded P1 gravity vector')
    if info['rows'].get('local', 0) <= 20 or not info['rows'].get('full', 0):
        raise ValueError('replay prefix needs over 20 P1 samples and an initial full anchor')
    out = args.output.resolve()
    out.mkdir()
    info.update(ros_domain_id=domain, ros_localhost_only=True, profile='replay',
                allow_delayed_replay_p1=True,
                sha256={k: hashlib.sha256(p.read_bytes()).hexdigest()
                        for k, p in [('localizer', localizer), ('events', args.events),
                                     ('params', args.params), ('gravity', args.gravity)]})
    os.environ['ROS_LOG_DIR'] = str(out / 'roslog')
    rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node('culvert_directional_dds_replay')
    rcl_executor = SingleThreadedExecutor()
    rcl_executor.add_node(node)
    participants = {(node.get_name(), '/')}
    processes = []
    diagnostics_seen = {}

    def graph():
        names = node.get_node_names_and_namespaces()
        if len(names) != len(set(names)) or set(names) - participants:
            raise RuntimeError(f'unexpected ROS nodes in domain {domain}: {names}')
        if node.count_publishers('/cmd_vel') or any(p.poll() is not None for p in processes):
            raise RuntimeError('physical velocity publisher or stopped replay process')
        return names

    def stop(process):
        if process.poll() is None:
            process.send_signal(signal.SIGINT)
            try:
                process.wait(timeout=3.)
            except subprocess.TimeoutExpired:
                process.kill()
                process.wait()

    def heartbeat(msg, output):
        if msg.motion_allowed or msg.recommended_speed_mps != 0.:
            raise RuntimeError('physical motion permission during replay')
        output.writerow((time.monotonic_ns(), nanos(msg.header.stamp), nanos(msg.local_stamp),
                         nanos(msg.correction_stamp), msg.state, msg.reason, msg.fix_decision,
                         msg.localization_eligible, msg.motion_allowed, msg.lease_ms,
                         msg.localization_speed_ceiling_mps, msg.correction_age_s, msg.propagated_distance_m,
                         msg.correction_input_age_s, msg.local_published, msg.local_rejected,
                         msg.global_applied, msg.global_rejected))

    def diagnostics(msg, output, name):
        for status in msg.status:
            values = {item.key: item.value for item in status.values}
            if 'profile' in values:
                if values['profile'] != 'replay' or values.get('motion_allowed') != 'false':
                    raise RuntimeError(f'invalid replay profile reported by {name}')
                diagnostics_seen[name] = {key: values[key] for key in DIAGNOSTIC_KEYS if key in values}
                output.writerow((time.monotonic_ns(), nanos(msg.header.stamp),
                                 *(values.get(key, '') for key in DIAGNOSTIC_KEYS)))

    try:
        with ExitStack() as files:
            def writer(path, columns):
                result = csv.writer(files.enter_context(path.open('x', newline='')), lineterminator='\n')
                result.writerow(columns)
                return result

            deadline = time.monotonic() + 1.2
            while time.monotonic() < deadline:
                rcl_executor.spin_once(timeout_sec=.10)
                graph()
                if any(node.count_publishers(topic) for topic in TOPICS.values()):
                    raise RuntimeError('replay input writer already present')
            inputs = {'clock': node.create_publisher(Clock, TOPICS['clock'], qos_profile_sensor_data),
                      'local': node.create_publisher(Odometry, TOPICS['local'], qos_profile_sensor_data),
                      'full': node.create_publisher(PoseStamped, TOPICS['full'], 16),
                      'directional': node.create_publisher(DirectionalFix, TOPICS['directional'], 16)}
            observers = {}
            for name, enabled in MANAGERS.items():
                target, prefix = out / name, '/comparison/' + name
                target.mkdir()
                observers[name] = Observe(node, target, False, topic_root=prefix)
                stream = writer(target / 'heartbeat.csv', HEARTBEAT_COLUMNS)
                node.create_subscription(LocalizationStatus, prefix + '/culvert/localization/status',
                                         lambda msg, stream=stream: heartbeat(msg, stream), 100)
                diag = writer(target / 'diagnostics.csv', ('arrival_mono_ns', 'clock_ns', *DIAGNOSTIC_KEYS))
                node.create_subscription(DiagnosticArray, prefix + '/diagnostics',
                                         lambda msg, diag=diag, name=name: diagnostics(msg, diag, name), 20)
                named = 'continuous_' + name
                participants.add((named, '/'))
                parameters = target / 'effective.yaml'
                parameters.write_text(yaml.safe_dump({'/**': {'ros__parameters': dict(
                    params, p1_world_gravity=gravity, use_sim_time=True,
                    allow_delayed_replay_p1=True, allow_directional_replay=enabled)}}))
                cmd = [str(localizer), '--ros-args', '--params-file', str(parameters), '-r', '__node:=' + named]
                for topic in ('/tf', '/tf_static', '/culvert/odom', '/culvert/localization/status',
                              '/diagnostics', '/culvert/localization/reset_global'):
                    cmd += ['-r', topic + ':=' + prefix + topic]
                console = files.enter_context((target / 'console.log').open('x'))
                process = subprocess.Popen(cmd, stdout=console, stderr=subprocess.STDOUT)
                files.callback(stop, process)
                processes.append(process)
            required = {'clock': 2, 'local': 2, 'full': 2, 'directional': 1}
            deadline = time.monotonic() + 12.
            while (set(graph()) != participants or any(inputs[k].get_subscription_count() < n
                                                       for k, n in required.items())):
                if time.monotonic() >= deadline:
                    raise RuntimeError('both replay input graphs did not become ready')
                rcl_executor.spin_once(timeout_sec=.05)
            counts = {k: p.get_subscription_count() for k, p in inputs.items()}
            if any(counts[k] != required[k] for k in ('local', 'full', 'directional')):
                raise RuntimeError(f'unexpected subscriptions: {counts}')
            direction_consumers = node.get_subscriptions_info_by_topic(TOPICS['directional'])
            if [subscriber.node_name for subscriber in direction_consumers] != ['continuous_c11_directional']:
                raise RuntimeError('directional input is not exclusive to the enabled manager')
            info['input_subscriptions'] = counts
            clock_output = writer(out / 'clock_samples.csv', ('observer_monotonic_ns', 'measurement_clock_ns'))
            legacy_inputs = []
            dispatch_records = []
            delays = []
            start = check_at = time.monotonic_ns()
            for event in events:
                due = start + event.mono - events[0].mono
                while time.monotonic_ns() < due:
                    rcl_executor.spin_once(timeout_sec=max(0., min(.02, (due - time.monotonic_ns()) / NS)))
                if time.monotonic_ns() >= check_at:
                    graph()
                    if any(node.count_publishers(topic) != 1 for topic in TOPICS.values()):
                        raise RuntimeError('replay inputs lost unique writer ownership')
                    check_at = time.monotonic_ns() + NS // 4
                if event.kind == 'clock':
                    msg = Clock()
                    stamp_into(msg.clock, event.stamp)
                elif event.kind == 'local':
                    msg = Odometry()
                    msg.header.frame_id, msg.child_frame_id = 'camera_init', 'imu'
                    stamp_into(msg.header.stamp, event.stamp)
                    put_pose(msg.pose.pose, event.pose)
                else:
                    msg = DirectionalFix() if event.direction else PoseStamped()
                    msg.header.frame_id = 'map_gravity'
                    stamp_into(msg.header.stamp, event.stamp)
                    put_pose(msg.lidar_pose if event.direction else msg.pose, event.pose)
                    if event.direction:
                        axis, full, until, msg.longitudinal_uncertainty_m = event.direction
                        msg.weak_axis_map.x, msg.weak_axis_map.y, msg.weak_axis_map.z = axis
                        stamp_into(msg.full_anchor_stamp, full)
                        stamp_into(msg.valid_until, until)
                sent = time.monotonic_ns()
                inputs[event.kind].publish(msg)
                delays.append((sent - due) / 1e6)
                if event.kind == 'clock':
                    clock_output.writerow((sent, event.stamp))
                else:
                    kind = 'fix' if event.kind == 'full' else event.kind
                    dispatch_records.append((kind, event.stamp, event.mono, sent, event.clock))
                    legacy_inputs.append((event.mono, kind, event.stamp, event.pose))
                rcl_executor.spin_once(timeout_sec=0.)
            deadline = time.monotonic() + .45
            while time.monotonic() < deadline:
                rcl_executor.spin_once(timeout_sec=.02)
            graph()
            info['dispatch_lateness_ms'] = {'max': max(delays), 'p95': sorted(delays)[math.ceil(.95 * len(delays)) - 1]}
            info['manager_metrics'] = {}
            info['last_manager_diagnostics'] = diagnostics_seen
            for name, observer in observers.items():
                target = out / name
                dispatch = writer(target / 'dispatch.csv', ('kind', 'stamp_ns', 'historical_mono_ns',
                                  'sent_mono_ns', 'historical_dispatch_clock_ns'))
                dispatch.writerows(dispatch_records)
                (target / 'clock_origin.json').write_text(json.dumps(dict(
                    replay_mono_ns=start, historical_mono_ns=events[0].mono, first_imu_ns=events[0].clock,
                    last_imu_ns=events[-1].clock, historical_end_mono_ns=events[-1].mono,
                    clock_sample_path='../clock_samples.csv', source='archived_clock_republished_at_1x')))
                metrics = observer.save(legacy_inputs, events[0].clock, events[-1].clock)
                info['manager_metrics'][name] = {key: metrics[key] for key in (
                    'local_output', 'exact_odom_tf_pairs', 'final_global_rejected', 'physical_cmd_publishers')}
            (out / 'replay_summary.json').write_text(json.dumps(info, indent=2, allow_nan=False) + '\n')
    finally:
        rcl_executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('events', type=Path)
    parser.add_argument('--output', type=Path, help='new output directory for the paired replay')
    parser.add_argument('--localizer', type=Path, help='one installed C1.1 executable, launched twice')
    parser.add_argument('--params', type=Path,
                        default=CHECKOUT / 'src/culvert_livo_adapter/config/continuous_replay.yaml')
    parser.add_argument('--gravity', type=Path, help='recorded P1 gravity JSON or the equivalent session YAML')
    parser.add_argument('--seconds', type=float, help='measurement-clock prefix from the first recorded clock')
    parser.add_argument('--check-only', action='store_true', help='validate the input schedule without starting ROS')
    args = parser.parse_args()
    if args.seconds is not None and (not math.isfinite(args.seconds) or args.seconds <= 0.):
        parser.error('--seconds must be finite and positive')
    if not args.check_only and (not args.output or not args.localizer or not args.gravity):
        parser.error('DDS replay requires --output, --localizer, and --gravity')

    def interrupt(_sig, _frame):
        raise KeyboardInterrupt()

    signal.signal(signal.SIGTERM, interrupt)
    if hasattr(signal, 'SIGHUP'):
        signal.signal(signal.SIGHUP, interrupt)
    try:
        events = read_events(args.events, args.seconds)
        info = dict(rows=dict(Counter(e.kind for e in events)), first_clock_ns=events[0].clock,
                    last_clock_ns=events[-1].clock, first_historical_mono_ns=events[0].mono,
                    wall_duration_s=(events[-1].mono - events[0].mono) / NS)
        if not args.check_only:
            run_localizers(args, events, info)
        print(json.dumps(info, sort_keys=True, allow_nan=False))
    except (KeyError, OSError, ValueError, RuntimeError) as exc:
        parser.exit(1, f'{exc}\n')
    except KeyboardInterrupt:
        parser.exit(130, 'replay interrupted\n')


if __name__ == '__main__':
    main()
