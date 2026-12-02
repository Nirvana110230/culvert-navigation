"""Bridge the qualified MID-360 IMU measurement timeline into the dedicated navigation graph."""
import argparse
import sys
import time
from pathlib import Path

import rclpy
from rclpy.clock import Clock, ClockType
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rosgraph_msgs.msg import Clock as ClockMsg
from sensor_msgs.msg import Imu
from std_msgs.msg import String


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('field_checkout', type=Path)
    args = parser.parse_args()
    sys.path.insert(0, str(args.field_checkout / 'scripts/field'))
    from localize_clock import MeasurementClock

    rclpy.init()
    node = rclpy.create_node('culvert_live_measurement_clock')
    reference = MeasurementClock(250_000_000, 100_000_000)
    output = node.create_publisher(ClockMsg, '/clock', 10)
    health = node.create_publisher(String, '/culvert/localization/measurement_clock_health',
                                   QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    previous = None

    def observe(msg):
        stamp = msg.header.stamp
        reference.observe(stamp.sec * 1_000_000_000 + stamp.nanosec, time.monotonic_ns())

    def tick():
        nonlocal previous
        now = time.monotonic_ns()
        state = reference.status(now)
        if state != previous:
            node.get_logger().info(state)
            health.publish(String(data=state))
            previous = state
        if state == 'running':
            msg = ClockMsg()
            msg.clock.sec, msg.clock.nanosec = divmod(reference.now(now), 1_000_000_000)
            output.publish(msg)

    node.create_subscription(Imu, '/livox/imu', observe, qos_profile_sensor_data)
    node.create_timer(.02, tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
