#!/usr/bin/env python3
"""Probe the current-scan adapter with the field driver's native ROS message type."""

import argparse
import json
import time
from pathlib import Path

from livox_ros_driver2.msg import CustomMsg, CustomPoint
import rclpy
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import read_points


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("culvert_livox_bridge_probe")
    messages = []
    cloud = node.create_subscription(PointCloud2, "/culvert/navigation/obstacles",
                                     messages.append, qos_profile_sensor_data)
    native = node.create_publisher(CustomMsg, "/livox/lidar", qos_profile_sensor_data)

    def wait(seconds):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=.05)

    try:
        wait(1.5)
        scan = CustomMsg()
        scan.header.frame_id = "livox_frame"
        scan.header.stamp.sec = 1700000001
        scan.header.stamp.nanosec = 123456789
        scan.points = [CustomPoint(x=.6, z=.2), CustomPoint(x=2.2, y=-.3, z=.1),
                       CustomPoint(x=.01), CustomPoint(x=float("nan"))]
        scan.point_num = len(scan.points)
        native.publish(scan)
        wait(.4)
        native.publish(scan)  # A repeated measurement stamp does not renew the observation.
        scan.header.frame_id = "unknown_frame"
        scan.header.stamp.sec += 1
        native.publish(scan)
        wait(.4)
        assert len(messages) == 1, len(messages)
        converted = messages[0]
        assert converted.header.frame_id == "livo_lidar"
        assert converted.header.stamp.sec == 1700000001
        assert converted.header.stamp.nanosec == 123456789
        points = [[float(value) for value in point] for point in read_points(converted)]
        assert len(points) == 2 and abs(points[0][0] - .6) < 1e-6
        result = dict(input_type="livox_ros_driver2/msg/CustomMsg",
                      output_type="sensor_msgs/msg/PointCloud2",
                      frame=converted.header.frame_id, preserved_original_stamp=True,
                      finite_in_range_points=points, repeated_and_wrong_frame_rejected=True)
        args.output.write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result))
    finally:
        node.destroy_subscription(cloud)
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
