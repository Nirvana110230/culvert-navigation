#!/usr/bin/env python3
"""Replay saved P1 and signed R3.4 output on one measurement clock, or inject bounded faults."""
import argparse
import csv
import json
import math
import os
import statistics
import sys
import time
from collections import Counter
from pathlib import Path

import rclpy
import numpy as np
from geometry_msgs.msg import Pose, PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from tf2_msgs.msg import TFMessage

from culvert_livo_adapter.msg import LocalizationStatus
from std_srvs.srv import Trigger

checkout = Path(__file__).resolve().parents[2]
io_path = checkout / 'src/culvert_localization/scripts'
if not io_path.is_dir():
    field = Path(os.environ.get('CULVERT_FIELD_ROOT', checkout.parent / 'p1_r34_field_20261201'))
    io_path = field / 'src/culvert_localization/scripts'
sys.path.insert(0, str(io_path))
from localization_io import assign_transform, pose_matrix, se3

NS = 1_000_000_000
LOCAL, FIX = '/culvert_source/state', '/culvert_test/localization/map_pose'


def nanos(stamp):
    return stamp.sec * NS + stamp.nanosec


def stamp_into(stamp, value):
    stamp.sec, stamp.nanosec = divmod(value, NS)


def put_pose(pose, values):
    (pose.position.x, pose.position.y, pose.position.z,
     pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w) = values


def matrix(values):
    pose = Pose()
    put_pose(pose, values)
    return pose_matrix(pose)


def stats(values):
    values = sorted(values)
    if not values:
        return {}
    return {'p50': statistics.median(values),
            'p95': values[math.ceil(.95 * len(values)) - 1], 'max': values[-1]}


def csv_rows(path):
    with path.open(newline='') as stream:
        yield from csv.DictReader(stream)


def history(poses, fixes, selector, seconds, offset):
    local = []
    for row in csv_rows(poses):
        if row.get('stage', 'LIO') != 'LIO':
            continue
        t = int(row['stamp_ns'])
        position = ('x', 'y', 'z') if 'x' in row else ('tx', 'ty', 'tz')
        local.append((t, [float(row[key]) for key in (*position, 'qx', 'qy', 'qz', 'qw')]))
    if any(b[0] <= a[0] for a, b in zip(local, local[1:])):
        raise ValueError('P1 stamps must advance')
    accepted = []
    with fixes.open() as stream:
        for line in stream:
            row = json.loads(line)
            if row.get('kind') != 'match' or not row.get('accepted'):
                continue
            if row['map_frame'] != 'map_gravity' or row['source_frame'] != 'livo_lidar':
                raise ValueError('Unexpected frozen R3.4 frames')
            t = int(row['stamp_ns'])
            arrival = int(row['measurement_clock_ns'])
            pose = Pose()
            assign_transform(se3(row['T_map_source']), pose.position, pose.orientation)
            accepted.append((arrival, t, [getattr(pose.position, k) for k in 'xyz'] +
                             [getattr(pose.orientation, k) for k in 'xyzw']))
    accepted.sort()
    first = local[0][0]
    if selector == 'gap':
        a, b = max(zip(accepted, accepted[1:]), key=lambda p: p[1][0] - p[0][0])
        first = max(local[0][0], a[0] - 5 * NS)
        seconds = max(seconds, (b[0] - first) / NS + 5)
    first += int(offset * NS)
    last = min(local[-1][0], first + int(seconds * NS))
    if last <= first:
        raise ValueError('Historical replay window outside recorded P1 input')
    # The R5 P1 state export has measurement timestamps only. Dispatch local pose at
    # its measurement time. R3.4 uses its recorded measurement clock at acceptance.
    events = [(t, 'local', t, pose) for t, pose in local if first <= t <= last]
    events += [(a, 'fix', t, pose) for a, t, pose in accepted if first <= a <= last]
    return sorted(events), first, last


def fixture(rollback):
    start = 1_700_000_000 * NS
    pose = lambda x: [x, 0., 0., 0., 0., 0., 1.]
    events = []
    for n in range(125):
        t = start + n * 100_000_000
        x = .20 * min(2., max(0., n / 10 - 1.))
        if not 9.0 <= n / 10 < 9.4:
            events.append((t, 'local', t, pose(x)))
    for n in (5, 9, 13, 17, 21, 25, 29, 33, 67, 70, 73, 81, 86, 95, 99, 103, 107, 111, 115):
        t = start + n * 100_000_000 + (50_000_000 if n == 13 else 0)
        local_x = .20 * min(2., max(0., (t - start) / NS - 1.))
        correction = .25 if n >= 67 else 0.
        events.append((t + 180_000_000, 'fix', t, pose(local_x - .011 + correction)))
    # Forced outlier and duplicate are independent of the recorded acceptance feed.
    events.append((start + 8_750_000_000, 'fix', start + 8_650_000_000, pose(2.5)))
    events.append((start + 10_500_000_000, 'fix', start + 9_500_000_000, pose(.65)))
    events.append((start + 10_550_000_000, 'fix', start + 7_000_000_000, pose(.65)))
    if rollback:
        events.append((start + 11_800_000_000, 'rollback', start + 4 * NS, []))
    return sorted(events), start, start + 12_500_000_000


class Observe:
    def __init__(self, node, out, nav2, topic_root=''):
        self.node = node
        self.out = out
        self.odom = {}
        self.tf = {}
        self.states = []
        self.maps = {}
        self.cmd = []
        self.last_state = None
        self.nav2 = nav2
        self.odom_topic = topic_root + '/culvert/odom'
        self.action_result = {}
        self.nav_future = self.goal = None

        def odom(msg):
            t = nanos(msg.header.stamp)
            if t in self.odom:
                raise AssertionError('duplicate odometry timestamp')
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            v, w = msg.twist.twist.linear, msg.twist.twist.angular
            self.odom[t] = (time.monotonic_ns(), msg.header.frame_id, msg.child_frame_id,
                            p.x, p.y, p.z, q.x, q.y, q.z, q.w,
                            v.x, v.y, v.z, w.x, w.y, w.z)
            self.last_pose = msg.pose.pose

        def transforms(msg):
            for transform in msg.transforms:
                t = nanos(transform.header.stamp)
                p, q = transform.transform.translation, transform.transform.rotation
                key = (t, transform.header.frame_id, transform.child_frame_id)
                if key in self.tf:
                    raise AssertionError(f'duplicate TF edge {key[1:]}')
                self.tf[key] = (p.x, p.y, p.z, q.x, q.y, q.z, q.w)

        def status(msg):
            if msg.motion_allowed or msg.recommended_speed_mps != 0.:
                raise AssertionError('offline profile issued a physical motion permit')
            self.states.append((nanos(msg.header.stamp), nanos(msg.local_stamp),
                                nanos(msg.correction_stamp), msg.state, msg.reason, msg.fix_decision,
                                msg.localization_eligible, msg.motion_allowed, msg.localization_speed_ceiling_mps,
                                msg.local_age_s, msg.correction_age_s, msg.propagated_distance_m,
                                msg.correction_input_age_s, msg.local_callback_ms, msg.local_published,
                                msg.local_rejected, msg.global_applied, msg.global_rejected))
            self.last_state = msg

        node.create_subscription(Odometry, self.odom_topic, odom, 100)
        node.create_subscription(TFMessage, topic_root + '/tf', transforms, 100)
        retained = QoSProfile(depth=4, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(TFMessage, topic_root + '/tf_static', transforms, retained)
        node.create_subscription(LocalizationStatus, topic_root + '/culvert/localization/status', status, 100)
        if nav2:
            from nav2_msgs.action import FollowPath
            from rclpy.action import ActionClient
            self.follow_type = FollowPath
            self.follow = ActionClient(node, FollowPath, '/follow_path')
            for topic in ('/culvert_test/nav2/map', '/local_costmap/costmap'):
                def map_received(msg, topic=topic):
                    self.maps[topic] = (msg.header.frame_id, msg.info.width, msg.info.height)
                node.create_subscription(OccupancyGrid, topic, map_received, retained)
            node.create_subscription(Twist, '/culvert_test/nav2/cmd_vel',
                                     lambda msg: self.cmd.append(msg.linear.x), 20)

    def maybe_action(self):
        # A bounded plugin smoke test. A cancellation follows the first sandbox command.
        if not self.nav2 or self.nav_future or not self.follow.server_is_ready() or not self.odom:
            return
        if not self.maps or not self.last_state or self.last_state.state != LocalizationStatus.TRACKING:
            return
        local_stamp = next(reversed(self.odom))
        anchor = self.tf.get((local_stamp, 'map', 'odom'))
        if anchor is None:
            return
        goal = self.follow_type.Goal()
        goal.controller_id = 'FollowPath'
        goal.goal_checker_id = 'goal_checker'
        goal.path.header.frame_id = 'map'
        stamp_into(goal.path.header.stamp, local_stamp)
        base_in_map = matrix(anchor) @ pose_matrix(self.last_pose)
        for distance in (0., .25, .50, .75):
            point = PoseStamped()
            point.header = goal.path.header
            target = base_in_map.copy()
            target[:3, 3] += base_in_map[:3, 0] * distance
            assign_transform(target, point.pose.position, point.pose.orientation)
            goal.path.poses.append(point)
        self.action_result['path_frame'] = goal.path.header.frame_id
        self.nav_future = self.follow.send_goal_async(goal)
        self.nav_future.add_done_callback(self.goal_response)

    def goal_response(self, future):
        self.goal = future.result()
        self.action_result['accepted'] = self.goal.accepted
        if self.goal.accepted:
            self.goal.get_result_async().add_done_callback(
                lambda result: self.action_result.update(result_status=result.result().status))

    def maybe_cancel(self):
        if self.goal and self.goal.accepted and self.cmd and 'cancel_requested' not in self.action_result:
            self.action_result['cancel_requested'] = True
            self.goal.cancel_goal_async()

    def save(self, events, first, last):
        unique = sorted(self.odom)
        periods = [(b - a) / 1e6 for a, b in zip(unique, unique[1:])]
        expected = {t: pose for _, k, t, pose in events if k == 'local'}
        raw_fixes = {t: pose for _, k, t, pose in events if k == 'fix'}
        selected_fixes = [a for a, k, _, _ in events if k == 'fix']
        arrivals = [self.odom[t][0] for t in unique]
        manager_fixes = {}
        for row in self.states:
            if row[2] and row[16] not in manager_fixes:
                manager_fixes[row[16]] = (row[2], row[12])
        transitions = []
        for row in self.states:
            state = (row[3], row[4])
            if not transitions or state != transitions[-1][1]:
                transitions.append(((row[0] - first) / NS if row[0] else None, state))
        local_error = []
        map_steps = []
        previous_anchor = None
        first_anchor = None
        for t in unique:
            odom = self.odom[t]
            edge = self.tf.get((t, 'odom', 'base_link'))
            if edge:
                local_error.append(max(abs(a - b) for a, b in zip(edge, odom[3:10])))
            anchor = self.tf.get((t, 'map', 'odom'))
            if anchor and previous_anchor:
                # Evaluate anchor innovation at this same current base pose.
                local_pose = np.array([*odom[3:6], 1.])
                now = (matrix(anchor) @ local_pose)[:3]
                then = (matrix(previous_anchor) @ local_pose)[:3]
                map_steps.append(math.dist(now, then))
            if anchor:
                if first_anchor is None:
                    first_anchor = (t, anchor)
                previous_anchor = anchor
        static_frames = {(parent, child): matrix(pose) for (t, parent, child), pose in self.tf.items() if t == 0}
        imu_base = np.linalg.inv(static_frames['base_link', 'imu'])
        lidar_imu = np.linalg.inv(static_frames['imu', 'livo_lidar'])
        if first_anchor and manager_fixes:
            t, first_edge = first_anchor
            t_fix = next(iter(manager_fixes.values()))[0]
            if t_fix in expected:
                odom_world = matrix(self.odom[t][3:10]) @ np.linalg.inv(matrix(expected[t]) @ imu_base)
                matched_base = matrix(raw_fixes[t_fix]) @ lidar_imu @ imu_base
                local_base_at_fix = odom_world @ matrix(expected[t_fix]) @ imu_base
                initial_composition_error = float(np.max(np.abs(
                    matrix(first_edge) @ local_base_at_fix - matched_base)))
                assert initial_composition_error < 1e-8
            else:
                initial_composition_error = None
        else:
            initial_composition_error = None
        formats = {
            'odom.csv': (['stamp_ns', 'arrival_mono_ns', 'parent', 'child', 'x', 'y', 'z',
                          'qx', 'qy', 'qz', 'qw', 'vx', 'vy', 'vz', 'wx', 'wy', 'wz'],
                         [(t, *self.odom[t]) for t in unique]),
            'state.csv': (['clock_ns', 'local_ns', 'correction_ns', 'state', 'reason', 'fix_decision',
                           'eligible', 'motion_allowed', 'speed_mps', 'local_age_s', 'correction_age_s',
                           'distance_m', 'input_age_s', 'callback_ms', 'published', 'local_rejected',
                           'global_applied', 'global_rejected'], self.states),
            'tf.csv': (['stamp_ns', 'parent', 'child', 'x', 'y', 'z', 'qx', 'qy', 'qz', 'qw'],
                       [(t, parent, child, *pose) for (t, parent, child), pose in sorted(self.tf.items())]),
        }
        for name, (columns, rows) in formats.items():
            with (self.out / name).open('w', newline='') as stream:
                writer = csv.writer(stream)
                writer.writerow(columns)
                writer.writerows(rows)
        end = self.states[-1] if self.states else [None] * 18
        nav2_odom_subscribers = sorted({
            info.node_name for info in self.node.get_subscriptions_info_by_topic(self.odom_topic)
            if info.node_name != self.node.get_name()})
        results = dict(
            first_measurement_ns=first, end_measurement_ns=last,
            upstream_local=len(expected), upstream_fixes=len(selected_fixes),
            upstream_fix_rate_hz=len(selected_fixes) * NS / (last - first),
            upstream_fix_max_dispatch_gap_s=max((b - a for a, b in zip(selected_fixes, selected_fixes[1:])), default=0) / NS,
            local_output=len(unique), manager_fixes=len(manager_fixes),
            manager_fix_rate_hz=len(manager_fixes) * NS / (last - first),
            local_measurement_hz=(len(unique) - 1) * NS / (unique[-1] - unique[0]) if len(unique) > 1 else 0,
            local_observed_wall_hz=(len(unique) - 1) * NS / (arrivals[-1] - arrivals[0]) if len(unique) > 1 else 0,
            local_period_ms=stats(periods), map_anchor_step_m=stats(map_steps),
            local_callback_ms=stats(list({row[14]: row[13] for row in self.states if row[14]}.values())),
            global_input_age_s=stats([x[1] for x in manager_fixes.values()]),
            exact_odom_tf_pairs=len(local_error), max_odom_tf_delta=max(local_error, default=None),
            initial_global_matrix_max_abs_error=initial_composition_error,
            static_tf_edges=sorted([' -> '.join(edge) for edge in static_frames]),
            map_dynamic_samples=sum(parent == 'map' and child == 'odom' for _, parent, child in self.tf),
            states=dict(Counter(row[3] for row in self.states)), transitions=transitions,
            correction_decisions=dict(Counter(row[5] for row in self.states)),
            final_local_published=end[14], final_local_rejected=end[15], final_global_rejected=end[17],
            nav2_maps=self.maps, nav2_action=self.action_result,
            odom_external_subscribers=nav2_odom_subscribers,
            nav2_sandbox_cmd_samples=len(self.cmd), nav2_sandbox_max_mps=max(self.cmd, default=None),
            physical_cmd_publishers=self.node.count_publishers('/cmd_vel'),
        )
        (self.out / 'metrics.json').write_text(json.dumps(results, indent=2) + '\n')
        assert len(unique) > 20 and len(local_error) == len(unique)
        assert set(unique) <= expected.keys()
        assert all(self.odom[t][1:3] == ('odom', 'base_link') for t in unique)
        assert all(math.isfinite(v) for t in unique for v in self.odom[t][3:])
        assert results['map_dynamic_samples'] > 10 and results['max_odom_tf_delta'] < 1e-12
        assert results['physical_cmd_publishers'] == 0
        return results


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--poses', type=Path)
    parser.add_argument('--fixes', type=Path)
    parser.add_argument('--select', choices=['opening', 'gap'], default='opening')
    parser.add_argument('--offset', type=float, default=0.)
    parser.add_argument('--seconds', type=float, default=22.)
    parser.add_argument('--rate', type=float, default=1.)
    parser.add_argument('--faults', action='store_true')
    parser.add_argument('--nav2', action='store_true')
    args = parser.parse_args()
    args.out.mkdir()
    if args.faults:
        events, first, last = fixture(True)
    else:
        events, first, last = history(args.poses, args.fixes, args.select, args.seconds, args.offset)
    rclpy.init()
    node = rclpy.create_node('culvert_continuous_replay_audit')
    odom_pub = node.create_publisher(Odometry, LOCAL, qos_profile_sensor_data)
    fix_pub = node.create_publisher(PoseStamped, FIX, 16)
    clock_pub = node.create_publisher(Clock, '/clock', 10)
    observed = Observe(node, args.out, args.nav2)

    def clock(value):
        msg = Clock()
        stamp_into(msg.clock, value)
        clock_pub.publish(msg)

    def spin(seconds):
        until = time.monotonic() + seconds
        while time.monotonic() < until:
            rclpy.spin_once(node, timeout_sec=.005)

    try:
        deadline = time.monotonic() + 12.
        while min(odom_pub.get_subscription_count(), fix_pub.get_subscription_count()) < 1:
            if time.monotonic() > deadline:
                raise RuntimeError('Continuous localization subscriptions unavailable')
            spin(.05)
        clock(first - 50_000_000)
        spin(.2)
        start_wall = time.monotonic_ns()
        cursor, last_clock = 0, -NS
        stop = last + 400_000_000
        while True:
            now = first + int((time.monotonic_ns() - start_wall) * args.rate)
            if now > stop:
                break
            if now - last_clock >= 15_000_000:
                clock(now)
                last_clock = now
            while cursor < len(events) and events[cursor][0] <= now:
                _, kind, t, pose = events[cursor]
                cursor += 1
                if kind == 'rollback':
                    clock(t)
                    spin(.10)
                    continue
                msg = Odometry() if kind == 'local' else PoseStamped()
                stamp_into(msg.header.stamp, t)
                if kind == 'local':
                    msg.header.frame_id, msg.child_frame_id = 'camera_init', 'imu'
                    put_pose(msg.pose.pose, pose)
                    odom_pub.publish(msg)
                else:
                    msg.header.frame_id = 'map_gravity'
                    put_pose(msg.pose, pose)
                    fix_pub.publish(msg)
            observed.maybe_action()
            observed.maybe_cancel()
            rclpy.spin_once(node, timeout_sec=.002)
        spin(.4)
        results = observed.save(events, first, last)
        if args.faults:
            assert set(map(int, results['states'])) == set(range(7)), results['states']
            for decision in ('reanchored', 'global_outlier', 'old_global_stamp',
                             'global_frame_pose_or_stamp_invalid'):
                assert decision in results['correction_decisions'], decision
            assert observed.last_state.reason == 'measurement_clock_epoch_changed'
            service = node.create_client(Trigger, '/culvert/localization/reset_global')
            assert service.wait_for_service(timeout_sec=1.)
            reset = service.call_async(Trigger.Request())
            rclpy.spin_until_future_complete(node, reset, timeout_sec=2.)
            assert reset.done() and not reset.result().success
        if args.nav2:
            assert results['nav2_maps']['/culvert_test/nav2/map'][0] == 'map'
            assert results['nav2_maps']['/local_costmap/costmap'][0] == 'odom'
            assert results['nav2_action']['accepted']
            assert 'controller_server' in results['odom_external_subscribers']
            assert results['nav2_action']['result_status'] == 5  # CANCELED
            assert results['nav2_sandbox_max_mps'] > 0
        print(json.dumps({k: v for k, v in results.items() if k != 'transitions'}, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
