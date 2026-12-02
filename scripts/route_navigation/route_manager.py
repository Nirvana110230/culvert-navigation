#!/usr/bin/env python3
"""Follow directed, statically checked route segments and own their action lifecycle."""

import argparse
import json
import math
import time

from action_msgs.msg import GoalStatus
from culvert_livo_adapter.msg import LocalizationStatus
from culvert_route_control.srv import SetMotion
from geometry_msgs.msg import PoseStamped
from nav2_msgs.action import FollowPath
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid, Odometry, Path
import rclpy
from rclpy.action import ActionClient
from rclpy.clock import Clock, ClockType
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener

from route_geometry import StaticGrid, load_route, wrap, yaw_from_quaternion


class RouteManager(Node):
    def __init__(self, route_file, mode):
        super().__init__("culvert_route_manager")
        self.route_id, self.segments = load_route(route_file)
        self.mode = mode
        self.index = 0
        self.progress = 0.0
        self.state = "IDLE"
        self.reason = "await_start"
        self.gate, self.gate_time = {}, -math.inf
        self.loc, self.loc_time = None, -math.inf
        self.odom_time, self.still_since = -math.inf, None
        self.grid, self.validation = None, "await_map"
        self.goal_future = self.goal_handle = self.result_future = None
        self.arm_future = self.disable_future = self.cancel_future = None
        self.target_state = ""
        self.armed_once = False
        self.dwell_until = 0.0
        self.start_deadline = 0.0
        self.armed_after = 0.0
        self.stop_started = 0.0
        self.stop_timeout_reported = False
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.preview = self.create_publisher(Path, "/culvert/navigation/route_preview", durable)
        self.active_path = self.create_publisher(Path, "/culvert/navigation/path", durable)
        self.status = self.create_publisher(String, "/culvert/navigation/route_state", 10)
        self.limit = self.create_publisher(SpeedLimit, "/culvert/navigation/speed_limit", 10)
        self.create_subscription(OccupancyGrid, "/map", self.on_map, durable)
        self.create_subscription(Odometry, "/culvert/odom", self.on_odom, qos_profile_sensor_data)
        self.create_subscription(String, "/culvert/navigation/gate_state", self.on_gate, 10)
        self.create_subscription(LocalizationStatus, "/culvert/localization/status", self.on_loc, 1)
        self.motion = self.create_client(SetMotion, "/culvert/navigation/set_motion")
        self.follow = ActionClient(self, FollowPath, "/follow_path")
        for action, callback in (("start", self.start), ("pause", self.pause),
                                 ("resume", self.resume), ("cancel", self.cancel)):
            self.create_service(Trigger, f"/culvert/navigation/{action}", callback)
        self.wall_clock = Clock(clock_type=ClockType.STEADY_TIME)
        self.create_timer(0.05, self.tick, clock=self.wall_clock)
        self.create_timer(0.10, self.publish_status, clock=self.wall_clock)

    @property
    def segment(self):
        return self.segments[self.index]

    def on_map(self, msg):
        origin = msg.info.origin
        self.grid = StaticGrid(msg.info.width, msg.info.height, msg.info.resolution,
                               (origin.position.x, origin.position.y,
                                yaw_from_quaternion(origin.orientation)), msg.data)
        if msg.header.frame_id != "map":
            self.validation = "map frame mismatch"
        elif abs(self.grid.yaw) > 1e-6:
            self.validation = "Nav2 Humble static layer requires axis-aligned map"
        else:
            self.validation = self.grid.validate(self.segments)
        if self.validation:
            self.get_logger().error(self.validation)
        self.preview.publish(self.path(point for segment in self.segments for point in segment.points))
        if self.state in ("STARTING", "RUNNING") and self.validation:
            self.stop("BLOCKED", self.validation)

    def on_odom(self, msg):
        self.odom_time = time.monotonic()
        twist = msg.twist.twist
        if abs(twist.linear.x) < 0.015 and abs(twist.angular.z) < 0.035:
            if self.still_since is None:
                self.still_since = self.odom_time
        else:
            self.still_since = None

    def on_gate(self, msg):
        self.gate, self.gate_time = json.loads(msg.data), time.monotonic()

    def on_loc(self, msg):
        self.loc, self.loc_time = msg, time.monotonic()

    def pose(self):
        if time.monotonic() - self.odom_time > 0.35:
            return None
        try:
            transform = self.tf.lookup_transform("map", "base_link", Time())
        except TransformException:
            return None
        age = self.get_clock().now().nanoseconds - Time.from_msg(transform.header.stamp).nanoseconds
        if not -100_000_000 <= age <= 450_000_000:
            return None
        t = transform.transform
        return t.translation.x, t.translation.y, yaw_from_quaternion(t.rotation)

    def path(self, points):
        path = Path()
        path.header.frame_id = "map"
        path.header.stamp = self.get_clock().now().to_msg()
        for x, y, yaw in points:
            pose = PoseStamped()
            pose.header = path.header
            pose.pose.position.x, pose.pose.position.y = x, y
            pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            path.poses.append(pose)
        return path

    def ready(self, now):
        if self.mode == "history":
            return "historical replay is observation only"
        if self.validation:
            return self.validation
        if self.loc is None or now - self.loc_time >= min(0.25, self.loc.lease_ms / 1000):
            return "stale localization state"
        if self.loc.state != LocalizationStatus.TRACKING or not self.loc.localization_eligible:
            return "await tracking and explicit permission"
        if self.mode == "simulation" and (now - self.gate_time > 0.35 or not self.gate.get("ready")):
            return self.gate.get("inhibit") or "motion gate unavailable"
        if not self.motion.service_is_ready() or not self.follow.server_is_ready():
            return "await control services"
        if self.still_since is None or now - self.still_since < 0.20:
            return "await confirmed standstill"
        return ""

    def send_motion(self, enable):
        request = SetMotion.Request()
        request.enable = enable
        request.direction = self.segment.direction
        request.speed_mps = self.segment.speed
        return self.motion.call_async(request)

    def begin(self, resume):
        now = time.monotonic()
        reason = self.ready(now)
        if reason:
            return False, reason
        pose = self.pose()
        if pose is None or not self.grid.footprint_free(pose):
            return False, "missing fresh TF or current footprint outside known free area"
        if resume:
            distance, projected = self.segment.project(
                *pose[:2], max(0.0, self.progress - 0.20), self.progress + 0.70)
        else:
            first = self.segment.points[0]
            distance, projected = math.hypot(pose[0] - first[0], pose[1] - first[1]), 0.0
        if distance > 0.36 or abs(wrap(pose[2] - self.segment.pose_at(projected)[2])) > 0.65:
            return False, "current pose is too far from directed segment"
        self.progress = projected
        goal = FollowPath.Goal()
        goal.path = self.path(self.segment.remaining(projected))
        goal.controller_id = "FollowPath"
        goal.goal_checker_id = "goal_checker"
        self.active_path.publish(goal.path)
        self.publish_limit()
        self.goal_future = self.follow.send_goal_async(goal)
        self.start_deadline = now + 4.0
        self.armed_once = False
        self.set_state("STARTING", "dispatching_follow_path")
        return True, "FollowPath dispatched"

    def publish_limit(self):
        limit = SpeedLimit()
        limit.header.stamp = self.get_clock().now().to_msg()
        limit.percentage = False
        limit.speed_limit = self.segment.speed
        if self.loc is not None and self.loc.state == LocalizationStatus.PROPAGATING:
            limit.speed_limit = min(limit.speed_limit, 0.15)
        self.limit.publish(limit)

    def set_state(self, state, reason):
        if (state, reason) != (self.state, self.reason):
            self.get_logger().info(f"{self.state} -> {state}: {reason}")
        self.state, self.reason = state, reason
        self.publish_status()

    def start(self, _request, response):
        if self.state not in ("IDLE", "CANCELED", "COMPLETED"):
            response.message = f"start unavailable in {self.state}"
            return response
        self.index, self.progress = 0, 0.0
        response.success, response.message = self.begin(False)
        return response

    def resume(self, _request, response):
        if self.state not in ("PAUSED", "BLOCKED"):
            response.message = f"resume unavailable in {self.state}"
            return response
        response.success, response.message = self.begin(True)
        return response

    def pause(self, _request, response):
        if self.state in ("STARTING", "RUNNING", "DWELL"):
            self.stop("PAUSED", "operator_pause")
            response.success, response.message = True, "stopping and canceling FollowPath"
        else:
            response.message = f"pause unavailable in {self.state}"
        return response

    def cancel(self, _request, response):
        if self.state not in ("IDLE", "CANCELED"):
            self.stop("CANCELED", "operator_cancel")
        response.success, response.message = True, "cancel requested"
        return response

    def stop(self, state, reason):
        if self.state != "STOPPING":
            self.stop_started = time.monotonic()
            self.stop_timeout_reported = False
        self.target_state = state
        self.set_state("STOPPING", reason)
        if self.disable_future is None:
            self.disable_future = self.send_motion(False)
        self.cancel_action()

    def cancel_action(self):
        if self.goal_handle is not None and self.cancel_future is None and not self.result_future.done():
            self.cancel_future = self.goal_handle.cancel_goal_async()

    def check_action(self):
        if self.goal_future is not None and self.goal_future.done():
            self.goal_handle = self.goal_future.result()
            self.goal_future = None
            if self.goal_handle.accepted:
                self.result_future = self.goal_handle.get_result_async()
                if self.state == "STARTING":
                    if self.mode == "simulation":
                        self.armed_after = time.monotonic()
                        self.arm_future = self.send_motion(True)
                    else:
                        self.set_state("RUNNING", "controller_dry_run")
                else:
                    self.cancel_action()
            else:
                self.goal_handle = None
                if self.state != "STOPPING":
                    self.stop("BLOCKED", "action_rejected")
        if self.arm_future is not None and self.arm_future.done():
            reply = self.arm_future.result()
            self.arm_future = None
            if self.state == "STARTING":
                if reply.success:
                    self.set_state("RUNNING", "follow_path_active")
                else:
                    self.stop("BLOCKED", f"arm_refused:{reply.message}")
            elif reply.success and self.state == "STOPPING":
                # An in-flight arm may arrive after an earlier disable.
                self.disable_future = self.send_motion(False)
        if self.result_future is not None and self.result_future.done():
            status = self.result_future.result().status
            self.goal_handle = self.result_future = self.cancel_future = None
            if self.state in ("STARTING", "RUNNING"):
                if status == GoalStatus.STATUS_SUCCEEDED:
                    self.stop("DWELL", "segment_goal_reached")
                else:
                    self.stop("BLOCKED", f"follow_path_result:{status}")

    def running(self, now):
        if self.loc is None or now - self.loc_time >= min(0.25, self.loc.lease_ms / 1000):
            # In simulation the independent C++ lease gate owns fault timing.
            if self.mode == "dry-run":
                self.stop("BLOCKED", "localization_lease_expired")
                return
        elif self.mode == "dry-run" and not self.loc.localization_eligible:
            self.stop("BLOCKED", "localization_denied")
            return

        if self.mode == "simulation":
            self.armed_once = self.armed_once or self.gate.get("armed", False)
            if now - self.gate_time > 0.35:
                self.stop("BLOCKED", "gate_state_timeout")
                return
            if self.gate_time >= self.armed_after and not self.gate.get("armed", False) and (self.armed_once or
                    self.gate.get("reason") not in ("startup_disabled", "task_disabled", "armed")):
                self.stop("BLOCKED", self.gate.get("reason", "gate_revoked"))
                return

        pose = self.pose()
        if pose is None:
            self.stop("BLOCKED", "stale_route_tf")
            return
        if not self.grid.footprint_free(pose):
            self.stop("BLOCKED", "current_static_footprint")
            return

        distance, projected = self.segment.project(
            *pose[:2], max(0.0, self.progress - 0.15), self.progress + 0.45)
        if distance > 0.40:
            self.stop("BLOCKED", "route_deviation")
            return
        self.progress = max(self.progress, projected)
        self.publish_limit()

    def tick(self):
        now = time.monotonic()
        self.check_action()
        if self.state == "STARTING" and now >= self.start_deadline:
            self.stop("BLOCKED", "action_start_timeout")
        elif self.state == "RUNNING":
            self.running(now)
        elif self.state == "STOPPING":
            terminal = all(f is None for f in (self.goal_future, self.result_future, self.arm_future))
            disabled = self.disable_future is not None and self.disable_future.done() and (
                self.disable_future.exception() is None and self.disable_future.result().success)
            if not (terminal and disabled):
                if now - self.stop_started >= 3.0 and not self.stop_timeout_reported:
                    self.stop_timeout_reported = True
                    self.set_state("STOPPING", self.reason + ":awaiting_disable_or_action_terminal")
                return
            self.disable_future = None
            if self.target_state == "DWELL":
                self.progress = self.segment.length
                self.dwell_until = now + self.segment.dwell_s
            self.set_state(self.target_state, self.reason)
        elif (self.state == "DWELL" and now >= self.dwell_until and self.still_since is not None
                and now - self.still_since >= 0.25 and now - self.odom_time <= 0.35):
            if self.index + 1 == len(self.segments):
                self.set_state("COMPLETED", "all_segments_finished")
            elif self.mode == "dry-run":
                self.set_state("COMPLETED", "dry_run_segment_finished")
            else:
                # Retain the next directed leg if conditions require an explicit recovery.
                self.index += 1
                self.progress = 0.0
                success, reason = self.begin(False)
                if not success:
                    self.set_state("BLOCKED", reason)

    def publish_status(self):
        before = sum(segment.length for segment in self.segments[:self.index])
        total = sum(segment.length for segment in self.segments)
        payload = dict(route_id=self.route_id, state=self.state, reason=self.reason,
                       segment_index=self.index, segment_name=self.segment.name,
                       total_segments=len(self.segments), direction=self.segment.direction,
                       progress_m=self.progress, segment_length_m=self.segment.length,
                       progress_ratio=(before + self.progress) / total,
                       validation=self.validation, mode=self.mode)
        self.status.publish(String(data=json.dumps(payload, ensure_ascii=False)))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--route", required=True)
    parser.add_argument("--mode", choices=("simulation", "history", "dry-run"), required=True)
    args, ros_args = parser.parse_known_args()
    rclpy.init(args=ros_args)
    node = RouteManager(args.route, args.mode)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
