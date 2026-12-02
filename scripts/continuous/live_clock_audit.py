"""Verify the live measurement-clock bridge and fail-closed status using synthetic topic data."""
import json
import time

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu
from std_msgs.msg import String

from culvert_livo_adapter.msg import LocalizationStatus

NS = 1_000_000_000


def header(stamp, n):
    stamp.sec, stamp.nanosec = divmod(n, NS)


def main():
    rclpy.init()
    node = rclpy.create_node('culvert_live_clock_audit')
    imu = node.create_publisher(Imu, '/livox/imu', qos_profile_sensor_data)
    local = node.create_publisher(Odometry, '/culvert_source/state', 10)
    fix = node.create_publisher(PoseStamped, '/culvert_test/localization/map_pose', 10)
    states, clocks, health = [], [], []
    node.create_subscription(LocalizationStatus, '/culvert/localization/status', states.append, 30)
    node.create_subscription(Clock, '/clock', lambda m: clocks.append(m.clock.sec * NS + m.clock.nanosec), 30)
    node.create_subscription(String, '/culvert/localization/measurement_clock_health',
                             lambda m: health.append(m.data),
                             QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))

    def wait(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.005)

    def publish_imu(n):
        msg = Imu()
        header(msg.header.stamp, n)
        msg.header.frame_id = 'livox_frame'
        imu.publish(msg)

    origin = 1_700_000_000 * NS
    wall = time.monotonic_ns()
    try:
        wait(1.5)
        assert imu.get_subscription_count() == 1
        end = time.monotonic() + 2.
        i = 0
        while time.monotonic() < end:
            stamp = origin + time.monotonic_ns() - wall
            publish_imu(stamp)
            if i % 16 == 0:
                msg = Odometry()
                header(msg.header.stamp, stamp)
                msg.header.frame_id, msg.child_frame_id = 'camera_init', 'imu'
                msg.pose.pose.orientation.w = 1.
                local.publish(msg)
            if i % 47 == 0:
                msg = PoseStamped()
                header(msg.header.stamp, stamp - 50_000_000)
                msg.header.frame_id = 'map_gravity'
                msg.pose.position.x = -.011
                msg.pose.orientation.w = 1.
                fix.publish(msg)
            i += 1
            wait(.006)
        first_states = {s.state for s in states}
        assert LocalizationStatus.TRACKING in first_states, first_states
        assert len(clocks) > 40 and all(b > a for a, b in zip(clocks, clocks[1:]))
        wait(.65)
        assert health[-1] == 'live_imu_clock_stopped', health
        assert states[-1].state == LocalizationStatus.DEGRADED, states[-1].reason
        publish_imu(origin)
        wait(.55)
        assert health[-1] == 'clock_rollback_restart_required', health
        assert states[-1].reason == 'live_imu_clock_epoch_changed'
        assert all(not m.motion_allowed and m.recommended_speed_mps == 0. for m in states)
        print(json.dumps({'clock_publications': len(clocks), 'clock_monotonic': True,
                          'health_transitions': health, 'tracking_seen': True,
                          'degraded_on_pause': True, 'fault_latched_on_rollback': True,
                          'motion_permits': 0}, indent=2))
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
