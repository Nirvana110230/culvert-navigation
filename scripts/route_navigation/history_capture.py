#!/usr/bin/env python3
"""Record navigation-facing replay state while leaving the action and motor topics idle."""

import argparse
import csv
import json
import signal
import time
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = Node("culvert_route_history_capture")
    begin = time.monotonic()
    state = {"route": {}, "gate": {}, "tf": set()}
    publishers = {topic: 0 for topic in (
        "/cmd_vel", "/culvert_test/navigation/safe_cmd_vel", "/culvert_test/nav2/cmd_vel")}
    active = True

    def terminate(_signum, _frame):
        nonlocal active
        active = False

    def on_tf(msg):
        for transform in msg.transforms:
            a, b = transform.header.frame_id, transform.child_frame_id
            if (a, b) in (("map", "odom"), ("odom", "base_link")):
                state["tf"].add((a, b))

    signal.signal(signal.SIGTERM, terminate)
    signal.signal(signal.SIGINT, terminate)
    with (args.output / "navigation_history.csv").open("x", newline="") as file:
        writer = csv.writer(file)
        writer.writerow(["wall_s", "stream", "state_json"])

        def message(stream, msg):
            state[stream] = json.loads(msg.data)
            writer.writerow([time.monotonic() - begin, stream, msg.data])

        for stream in ("route", "gate"):
            node.create_subscription(String, f"/culvert/navigation/{stream}_state",
                                     lambda msg, name=stream: message(name, msg), 10)
        node.create_subscription(TFMessage, "/tf", on_tf, 20)
        while active:
            rclpy.spin_once(node, timeout_sec=0.10)
            for topic in publishers:
                publishers[topic] = max(publishers[topic], node.count_publishers(topic))
        file.flush()
    result = dict(tf=sorted(map(list, state.pop("tf"))), publishers=publishers, **state)
    (args.output / "navigation_history.json").write_text(json.dumps(result, indent=2) + "\n")
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == "__main__":
    main()
