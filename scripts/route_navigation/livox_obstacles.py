#!/usr/bin/env python3
"""Convert the frozen field driver's current scan to the navigation cloud contract."""

import math

import rclpy
from livox_ros_driver2.msg import CustomMsg
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header


class LivoxObstacles(Node):
    def __init__(self):
        super().__init__("culvert_livox_obstacle_cloud")
        self.output = self.create_publisher(PointCloud2, "/culvert/navigation/obstacles",
                                            qos_profile_sensor_data)
        self.source = self.create_subscription(CustomMsg, "/livox/lidar", self.convert,
                                               qos_profile_sensor_data)
        self.previous_stamp = 0
        self.warned = False

    def convert(self, scan):
        stamp = scan.header.stamp.sec * 1_000_000_000 + scan.header.stamp.nanosec
        if (scan.header.frame_id != "livox_frame" or stamp <= self.previous_stamp
                or scan.point_num != len(scan.points) or not scan.points):
            if not self.warned:
                self.get_logger().warning("Rejected invalid or non-monotonic Livox scan")
                self.warned = True
            return
        self.previous_stamp = stamp
        # Only ranges used by obstacle marking/clearing. Keep the nearest and farthest
        # returns naturally distributed across the native scan; do not invent ray ends.
        valid = []
        for point in scan.points:
            x, y, z = point.x, point.y, point.z
            distance_squared = x * x + y * y + z * z
            if math.isfinite(distance_squared) and 0.10 ** 2 <= distance_squared <= 8.0 ** 2:
                valid.append((x, y, z))
        if not valid:
            return
        self.warned = False
        header = Header(stamp=scan.header.stamp, frame_id="livo_lidar")
        self.output.publish(create_cloud_xyz32(header, valid))


def main():
    rclpy.init()
    node = LivoxObstacles()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
