#!/usr/bin/env python3
"""Validate the loaded Nav2 map against its generated grid evidence."""
import argparse
from collections import Counter
import json
import math
from pathlib import Path

from lifecycle_msgs.msg import Transition
from lifecycle_msgs.srv import ChangeState
from nav_msgs.msg import OccupancyGrid
import rclpy
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy


def verify(evidence):
    rclpy.init()
    node = rclpy.create_node("route_map_audit")
    try:
        activate = node.create_client(ChangeState, "map_server/change_state")
        if not activate.wait_for_service(timeout_sec=7.0):
            raise RuntimeError("Nav2 Map Server lifecycle service unavailable")
        for transition in (Transition.TRANSITION_CONFIGURE, Transition.TRANSITION_ACTIVATE):
            future = activate.call_async(ChangeState.Request(transition=Transition(id=transition)))
            rclpy.spin_until_future_complete(node, future, timeout_sec=7.0)
            if not future.done() or not future.result().success:
                raise RuntimeError(f"Map Server rejected transition {transition}")

        receipt = rclpy.task.Future()
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(OccupancyGrid, "map", receipt.set_result, qos)
        rclpy.spin_until_future_complete(node, receipt, timeout_sec=7.0)
        if not receipt.done():
            raise RuntimeError("Map Server did not publish the occupancy grid")
        grid = receipt.result()
        info = grid.info
        origin = info.origin.position
        orientation = info.origin.orientation
        actual = Counter(grid.data)
        expected = {0: evidence["cell_counts"]["free"], 100: evidence["cell_counts"]["occupied"],
                    -1: evidence["cell_counts"]["unknown"]}
        if (grid.header.frame_id != "map" or (info.width, info.height) !=
                (evidence["width"], evidence["height"]) or
                abs(info.resolution - evidence["resolution_m"]) > 1e-6 or
                math.dist((origin.x, origin.y), evidence["origin_xy_m"]) > 1e-6 or
                abs(origin.z) > 1e-6 or
                math.dist((orientation.x, orientation.y, orientation.z, orientation.w),
                          (0, 0, 0, 1)) > 1e-6 or actual != expected):
            raise RuntimeError(f"Nav2 returned unexpected map metadata or cell counts: {actual}")
        return dict(frame=grid.header.frame_id, width=info.width, height=info.height,
                    resolution_m=info.resolution, origin_xy_m=(origin.x, origin.y),
                    unknown=actual[-1], free=actual[0], occupied=actual[100])
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("evidence", type=Path)
    args = parser.parse_args()
    print(json.dumps(verify(json.loads(args.evidence.read_text(encoding="utf8"))), indent=2))
