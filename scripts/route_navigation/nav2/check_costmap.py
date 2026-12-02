#!/usr/bin/env python3
"""Verify Map Server, Nav2 lifecycle, and marking/clearing on an isolated bench."""
import json
import os
import time

import rclpy
from geometry_msgs.msg import TransformStamped
from nav2_msgs.action import FollowPath
from nav2_msgs.msg import Costmap
from nav_msgs.msg import OccupancyGrid
from rclpy.action import ActionClient
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from sensor_msgs_py.point_cloud2 import create_cloud_xyz32
from std_msgs.msg import Header
from tf2_ros import StaticTransformBroadcaster


class Probe:
    def __init__(self, cloud_topic):
        self.node = rclpy.create_node("culvert_costmap_probe")
        self.map = None
        self.costmap = None
        durable = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.node.create_subscription(OccupancyGrid, "/map", self.on_map, durable)
        self.node.create_subscription(
            Costmap, "/local_costmap/costmap_raw", self.on_costmap, durable
        )
        self.cloud = self.node.create_publisher(PointCloud2, cloud_topic, qos_profile_sensor_data)
        self.action = ActionClient(self.node, FollowPath, "/follow_path")
        self.tf = StaticTransformBroadcaster(self.node)
        transforms = []
        for parent, child in [("map", "odom"), ("odom", "base_link")]:
            transform = TransformStamped()
            transform.header.frame_id = parent
            transform.header.stamp = self.node.get_clock().now().to_msg()
            transform.child_frame_id = child
            transform.transform.rotation.w = 1.0
            transforms.append(transform)
        self.tf.sendTransform(transforms)

    def on_map(self, msg):
        self.map = msg

    def on_costmap(self, msg):
        self.costmap = msg

    def publish_cloud(self, x):
        header = Header()
        header.frame_id = "base_link"
        header.stamp = self.node.get_clock().now().to_msg()
        self.cloud.publish(create_cloud_xyz32(header, [(x, 0.02, 0.18)]))

    def phase(self, duration, cloud_x):
        started = time.monotonic()
        while time.monotonic() - started < duration:
            interval_start = time.monotonic()
            self.publish_cloud(cloud_x)
            while time.monotonic() - interval_start < 0.10:
                rclpy.spin_once(self.node, timeout_sec=0.01)

    def cost(self, x, y):
        info = self.costmap.metadata
        i = int((x - info.origin.position.x) / info.resolution)
        j = int((y - info.origin.position.y) / info.resolution)
        assert 0 <= i < info.size_x and 0 <= j < info.size_y
        return self.costmap.data[i + j * info.size_x]

    def run(self):
        self.phase(5.0, 2.70)
        assert self.map is not None, "no transient /map"
        assert self.costmap is not None, "no /local_costmap/costmap_raw"
        assert self.action.server_is_ready(), "FollowPath server did not start"
        baseline = self.cost(0.63, 0.02)
        self.phase(1.0, 0.63)
        marking = self.cost(0.63, 0.02)
        self.phase(1.0, 0.63)
        persistent = self.cost(0.63, 0.02)
        self.phase(1.0, 2.70)
        clearing = self.cost(0.63, 0.02)
        result = {
            "map_frame": self.map.header.frame_id,
            "map_size": [self.map.info.width, self.map.info.height],
            "map_classes": sorted(set(self.map.data)),
            "costmap_frame": self.costmap.header.frame_id,
            "costmap_size": [self.costmap.metadata.size_x, self.costmap.metadata.size_y],
            "wall_cost": self.cost(1.0, 0.425),
            "unknown_cost": self.cost(1.0, 0.725),
            "dynamic_cell_cost": {
                "baseline": baseline, "mark": marking, "persistent": persistent, "clear": clearing
            },
            "follow_path_ready": True,
            "nav_twist_publishers": self.node.count_publishers("/culvert_test/nav2/cmd_vel"),
            "system_twist_publishers": self.node.count_publishers("/cmd_vel"),
            "cloud_subscriptions": self.cloud.get_subscription_count(),
        }
        print(json.dumps(result, indent=2))
        assert result["map_classes"] == [-1, 0, 100], result
        assert result["wall_cost"] == 254 and result["unknown_cost"] == 255, result
        assert baseline < 254 and marking == persistent == 254 and clearing == baseline, result
        assert result["nav_twist_publishers"] == 1, result
        assert result["system_twist_publishers"] == 0, result
        assert result["cloud_subscriptions"] == 1, result


def main():
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--cloud-topic", default="/culvert/navigation/obstacles")
    args = parser.parse_args()
    if os.environ.get("ROS_DOMAIN_ID") != "229" or os.environ.get("ROS_LOCALHOST_ONLY") != "1":
        parser.error("run the probe only in ROS_DOMAIN_ID=229 with ROS_LOCALHOST_ONLY=1")
    rclpy.init()
    probe = Probe(args.cloud_topic)
    try:
        probe.run()
    finally:
        probe.node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
