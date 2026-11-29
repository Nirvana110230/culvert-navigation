#!/usr/bin/env python3
"""联合回放的取证钩子。仅保留 R3_INSPECT_STAMPS 指定的原始 LiDAR 测量。"""
import os
import signal
from pathlib import Path

import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2

from freeze_scans import stamp_ns, write_pcd, xyzi


def main():
    requested = {int(s) for s in os.environ["R3_INSPECT_STAMPS"].split(",")}
    if min(requested) <= 0:
        raise ValueError("expected positive measurement timestamps")
    output = Path(os.environ["R3_RUN"]) / "selected_scans"
    output.mkdir()
    pending = requested.copy()
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    def scan(msg):
        stamp = stamp_ns(msg.header.stamp)
        if stamp in pending:
            if msg.header.frame_id != "livo_lidar":
                raise ValueError("unexpected frame for undistorted scan")
            write_pcd(output / f"{stamp}.pcd", xyzi(msg))
            pending.remove(stamp)

    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    node = rclpy.create_node("r3_selected_scans")
    try:
        node.create_subscription(PointCloud2, "/culvert_source/scan", scan, qos_profile_sensor_data)
        (output.parent / "selected_scans.ready").touch()
        while rclpy.ok() and not stopping:
            rclpy.spin_once(node, timeout_sec=.15)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if pending:
        raise ValueError(f"missing requested scans: {sorted(pending)}")
    print("saved", *sorted(requested), flush=True)


if __name__ == "__main__":
    main()
