#!/usr/bin/env python3
"""Drive the virtual chassis from the arbitration output and audit a route experiment."""
import argparse
import json
import math
import signal
import time
from collections import deque
from pathlib import Path

import rclpy
import yaml
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.msg import Costmap
from nav_msgs.msg import Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Header, String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from culvert_livo_adapter.msg import LocalizationStatus
from simulation_experiment import Experiment, initial_pose, load_route, save_rows, summarize
from simulation_math import Pose, advance, compose, inverse
from simulation_world import ObstacleWorld, planar

SAFE = '/culvert_test/navigation/safe_cmd_vel'
RAW = '/culvert_test/nav2/cmd_vel'
TEST = '/culvert_test/navigation'
NAV = '/culvert/navigation'
NS = 1_000_000_000
EPOCH_NS = 1_700_000_000 * NS


def fill_pose(message, pose):
    message.position.x, message.position.y, message.position.z = pose.x, pose.y, pose.z
    message.orientation.z = math.sin(pose.yaw / 2.)
    message.orientation.w = math.cos(pose.yaw / 2.)


def yaw(q):
    return math.atan2(2. * (q.w * q.z + q.x * q.y), 1. - 2. * (q.y * q.y + q.z * q.z))


def assign_stamp(t, stamp):
    stamp.sec, stamp.nanosec = divmod(EPOCH_NS + round(t * NS), NS)


class Simulator(Node):
    def __init__(self, args):
        super().__init__('culvert_virtual_chassis')
        self.args = args
        self.route = load_route(args.route)
        self.pose = self.start_pose = initial_pose(self.route, args.scenario, args.initial_lateral, args.initial_heading)
        self.world = ObstacleWorld(args.map)
        params = yaml.safe_load(args.extrinsics.read_text(encoding='utf-8'))
        params = params['culvert_continuous_localization']['ros__parameters']
        self.base_from_imu = inverse(planar(params, 'imu_from_base'))
        self.base_from_lidar = compose(self.base_from_imu, planar(params, 'imu_from_lidar'))
        self.t0 = time.monotonic()
        self.sim_t = 0.
        self.command = (0., 0.)
        self.command_received = -math.inf
        self.current_twist = (0., 0.)
        self.travel = 0.
        self.disk = self.probe = None
        self.route_state, self.gate_state = {}, {}
        self.latest_state = -1
        self.latest_fix_s = None
        self.map_from_odom = None
        self.send_fixes, self.send_cloud = True, True
        self.fix_buffer = deque()
        self.next_pub = {'p1': 0., 'fix': 0., 'cloud': 0., 'truth': 0.}
        self.samples = []
        self.nav_rows = []
        self.safe_rows = []
        self.loc_rows = []
        self.route_rows = []
        self.gate_rows = []
        self.cost_rows = []
        self.service_rows = []
        self.sensor_rows = []
        self.physical_permission_count = 0
        self.active_service = None

        # Only the gate output can change virtual motion. Truth never publishes a navigation TF edge.
        self.create_subscription(Twist, SAFE, self.on_safe, 10)
        self.create_subscription(Twist, RAW, self.on_raw, 20)
        self.create_subscription(LocalizationStatus, '/culvert/localization/status', self.on_status, 40)
        self.create_subscription(String, f'{NAV}/route_state', self.on_route, 20)
        self.create_subscription(String, f'{NAV}/gate_state', self.on_gate, 20)
        self.create_subscription(TFMessage, '/tf', self.on_tf, qos_profile_sensor_data)
        retained = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(Costmap, '/local_costmap/costmap_raw', self.on_costmap, retained)

        self.clock = self.create_publisher(Clock, '/clock', qos_profile_sensor_data)
        self.p1 = self.create_publisher(Odometry, '/culvert_source/state', qos_profile_sensor_data)
        self.fix = self.create_publisher(PoseStamped, '/culvert_test/localization/map_pose', 16)
        self.obstacles = self.create_publisher(PointCloud2, f'{NAV}/obstacles', qos_profile_sensor_data)
        self.truth = self.create_publisher(Odometry, f'{TEST}/truth', qos_profile_sensor_data)
        self.estop = self.create_publisher(Bool, f'{NAV}/estop', 10)
        self.route_clients = {name: self.create_client(Trigger, f'{NAV}/{name}')
                              for name in ('start', 'resume', 'pause', 'cancel')}
        self.experiment = Experiment(self, args)
        self.timer = self.create_timer(.02, self.tick)

    def elapsed(self):
        return time.monotonic() - self.t0

    def on_raw(self, message):
        self.nav_rows.append((self.elapsed(), message.linear.x, message.angular.z))

    def on_safe(self, message):
        v, w = message.linear.x, message.angular.z
        now = self.elapsed()
        self.integrate_until(now)
        self.safe_rows.append((now, v, w))
        if all(map(math.isfinite, (v, w))) and abs(v) <= .26 and abs(w) <= 2.:
            self.command = v, w
            self.command_received = now
        else:
            self.command = 0., 0.
            self.command_received = -math.inf

    def on_status(self, message):
        self.latest_state = message.state
        if message.motion_allowed or message.recommended_speed_mps != 0.:
            self.physical_permission_count += 1
        self.loc_rows.append((self.elapsed(), message.state, message.reason, message.localization_eligible,
                              message.motion_allowed, message.localization_speed_ceiling_mps,
                              message.recommended_speed_mps, message.lease_ms, message.correction_age_s,
                              message.local_age_s, message.global_applied))

    def on_route(self, message):
        self.route_state = json.loads(message.data)
        self.route_rows.append((self.elapsed(), message.data))

    def on_gate(self, message):
        self.gate_state = json.loads(message.data)
        self.gate_rows.append((self.elapsed(), message.data))

    def on_tf(self, message):
        for transform in message.transforms:
            if transform.header.frame_id == 'map' and transform.child_frame_id == 'odom':
                p, q = transform.transform.translation, transform.transform.rotation
                self.map_from_odom = Pose(p.x, p.y, yaw(q), p.z)

    def on_costmap(self, message):
        if self.probe is None or self.map_from_odom is None:
            return
        x, y, radius = self.probe
        probe = compose(inverse(self.map_from_odom), Pose(x, y, 0.))
        metadata = message.metadata
        origin = metadata.origin.position
        scale = 1. / metadata.resolution
        gx, gy = math.floor((probe.x - origin.x) * scale), math.floor((probe.y - origin.y) * scale)
        walk = math.ceil((radius + .07) * scale)
        values = [message.data[row * metadata.size_x + column]
                  for row in range(max(0, gy - walk), min(metadata.size_y, gy + walk + 1))
                  for column in range(max(0, gx - walk), min(metadata.size_x, gx + walk + 1))]
        self.cost_rows.append((self.elapsed(), x, y, self.disk is not None, len(values),
                               values.count(254), values.count(255), max(values, default=-1)))

    def set_estop(self, value):
        self.estop.publish(Bool(data=value))

    def call(self, name):
        client = self.route_clients[name]
        if self.active_service is not None or not client.service_is_ready():
            return False
        start = self.elapsed()
        future = client.call_async(Trigger.Request())
        self.active_service = (name, start, future)

        def done(response):
            if self.active_service is None or self.active_service[2] is not response:
                return
            self.active_service = None
            reply = response.result()
            self.service_rows.append((start, self.elapsed(), name, reply.success, reply.message))

        future.add_done_callback(done)
        return True

    def expire_service(self, now):
        if self.active_service is None:
            return
        name, start, future = self.active_service
        if now - start >= 1.:
            self.active_service = None
            self.route_clients[name].remove_pending_request(future)
            self.service_rows.append((start, now, name, False, 'client response timeout after 1 s'))

    def due(self, kind, now, period):
        target = self.next_pub[kind]
        if target > now + .004:
            return False
        self.next_pub[kind] = max(target + period, now + .25 * period)
        return True

    def publish_p1(self, now):
        base = Pose(self.pose.x + .0015 * math.sin(1.7 * now) + .001 * self.travel,
                    self.pose.y + .0013 * math.sin(1.3 * now) - .0005 * self.travel,
                    self.pose.yaw + .002 * math.sin(.9 * now) + .001 * self.travel)
        msg = Odometry()
        msg.header.frame_id, msg.child_frame_id = 'camera_init', 'imu'
        assign_stamp(now, msg.header.stamp)
        fill_pose(msg.pose.pose, compose(base, self.base_from_imu))
        self.p1.publish(msg)

    def queue_fix(self, now):
        base = Pose(self.pose.x + .003 * math.sin(.8 * now),
                    self.pose.y + .002 * math.cos(.6 * now),
                    self.pose.yaw + .004 * math.sin(.7 * now))
        msg = PoseStamped()
        msg.header.frame_id = 'map_gravity'
        assign_stamp(now, msg.header.stamp)
        fill_pose(msg.pose, compose(base, self.base_from_lidar))
        self.fix_buffer.append((now + .18, now, msg))

    def publish_cloud(self, now):
        # Position is from the virtual sensor model. Stamping slightly before dispatch
        # keeps the point cloud in the P1 interpolation interval at Costmap transform time.
        header = Header(frame_id='base_link')
        age = min(.04, now)
        base = advance(self.pose, *self.current_twist, -age)
        assign_stamp(now - age, header.stamp)
        returns = list(self.world.returns(base, self.disk))
        self.obstacles.publish(create_cloud_xyz32(header, returns))
        self.sensor_rows.append((now, 'cloud', len(returns)))

    def publish_truth(self, now):
        msg = Odometry()
        msg.header.frame_id, msg.child_frame_id = 'map', 'culvert_virtual_base_truth'
        assign_stamp(now, msg.header.stamp)
        fill_pose(msg.pose.pose, self.pose)
        msg.twist.twist.linear.x, msg.twist.twist.angular.z = self.current_twist
        self.truth.publish(msg)

    def integrate_until(self, now):
        dt = now - self.sim_t
        fresh_duration = max(0., min(now, self.command_received + .20) - self.sim_t)
        self.sim_t = now
        if self.count_publishers(SAFE) > 1 or self.physical_permission_count:
            fresh_duration = 0.
        v, w = self.command
        self.pose = advance(self.pose, v, w, fresh_duration)
        self.travel += abs(v) * fresh_duration
        self.current_twist = (v, w) if fresh_duration >= dt else (0., 0.)

    def tick(self):
        now = self.elapsed()
        self.expire_service(now)
        self.integrate_until(now)
        clock = Clock()
        assign_stamp(now, clock.clock)
        self.clock.publish(clock)
        if self.due('p1', now, .05):
            self.publish_p1(now)
        if self.due('fix', now, .30) and self.send_fixes:
            self.queue_fix(now)
        while self.fix_buffer and self.fix_buffer[0][0] <= now:
            _, measurement, message = self.fix_buffer.popleft()
            self.fix.publish(message)
            self.latest_fix_s = now
            self.sensor_rows.append((now, 'fix', measurement))
        if self.due('cloud', now, .10) and self.send_cloud:
            self.publish_cloud(now)
        if self.due('truth', now, .04):
            self.publish_truth(now)
        self.samples.append((now, self.pose, *self.current_twist, self.route_state.get('segment_index'),
                             self.route_state.get('state', 'IDLE'), self.travel))
        self.experiment.tick(now)

    def save(self):
        result, evaluation = summarize(self)
        directory = self.args.output
        save_rows(directory / 'route_reference.csv', ['segment', 'direction', 'point_index', 'x_m', 'y_m', 'yaw_rad'],
                  [(index, segment['direction'], order, point.x, point.y, point.yaw)
                   for index, segment in enumerate(self.route['segments'])
                   for order, point in enumerate(segment['poses'])])
        save_rows(directory / 'path_error.csv', ['time_s', 'segment', 'direction', 'route_state',
                  'x_m', 'y_m', 'yaw_rad', 'progress_m', 'lateral_m', 'heading_error_rad',
                  'remaining_euclidean_m', 'v_mps', 'w_radps'], evaluation)
        save_rows(directory / 'truth.csv', ['time_s', 'x_m', 'y_m', 'yaw_rad', 'v_mps', 'w_radps',
                  'segment', 'route_state', 'travel_m'],
                  [(t, p.x, p.y, p.yaw, *data) for t, p, *data in self.samples])
        for name, rows in [('raw_velocity', self.nav_rows), ('safe_velocity', self.safe_rows)]:
            save_rows(directory / (name + '.csv'), ['time_s', 'v_mps', 'w_radps'], rows)
        save_rows(directory / 'localization.csv', ['time_s', 'state', 'reason', 'eligible', 'motion_allowed',
                  'offline_ceiling_mps', 'real_ceiling_mps', 'lease_ms', 'correction_age_s', 'local_age_s',
                  'global_applied'], self.loc_rows)
        for name, rows in [('route_state', self.route_rows), ('gate_state', self.gate_rows)]:
            save_rows(directory / (name + '.csv'), ['time_s', 'state_json'], rows)
        save_rows(directory / 'costmap_probe.csv', ['time_s', 'map_x_m', 'map_y_m', 'obstacle_present',
                  'cells', 'lethal_cells', 'unknown_cells', 'max_value'], self.cost_rows)
        save_rows(directory / 'observation.csv', ['time_s', 'kind', 'points_or_measurement_time_s'], self.sensor_rows)
        save_rows(directory / 'services.csv', ['request_s', 'reply_s', 'service', 'success', 'message'], self.service_rows)
        with (directory / 'metrics.json').open('x', encoding='utf-8') as stream:
            json.dump(result, stream, indent=2, allow_nan=False)
        return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--route', required=True, type=Path, help='map-frame directed route JSON')
    parser.add_argument('--map', required=True, type=Path, help='the same trinary Nav2 YAML map')
    parser.add_argument('--output', required=True, type=Path, help='fresh experiment evidence directory')
    parser.add_argument('--extrinsics', type=Path, default=Path(__file__).resolve().parents[2] /
                        'src/culvert_livo_adapter/config/continuous_replay.yaml')
    parser.add_argument('--scenario', default='straight', choices=[
        'straight', 'curve', 'branch', 'obstacle', 'obstacle-rear', 'gap', 'real', 'faults'])
    parser.add_argument('--initial-lateral', type=float, help='optional initial cross-track error in m')
    parser.add_argument('--initial-heading', type=float, help='optional initial heading error in rad')
    parser.add_argument('--controller-pid', type=int)
    parser.add_argument('--localization-pid', type=int)
    parser.add_argument('--timeout', type=float, default=90.)
    parser.add_argument('--manual', action='store_true', help='wait for external route services')
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    if (args.output / 'metrics.json').exists():
        parser.error('experiment output directory already contains metrics.json')
    rclpy.init(args=[])
    node = Simulator(args)
    exiting = False

    def finish(_signum, _frame):
        nonlocal exiting
        exiting = True

    signal.signal(signal.SIGINT, finish)
    signal.signal(signal.SIGTERM, finish)
    try:
        while not exiting and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
            end = node.experiment.finished_s
            if end is not None and node.elapsed() - end >= .35:
                break
    finally:
        node.experiment.stop_frozen()
        node.set_estop(False)
        result = node.save()
        node.destroy_node()
        rclpy.try_shutdown()
    return 0 if args.manual or result['completed'] and not result['error'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
