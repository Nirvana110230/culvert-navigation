#!/usr/bin/env python3
"""Verify a stationary dry-run uses Nav2 but exposes no virtual or motor output."""

import argparse
import json
import time
from pathlib import Path

from geometry_msgs.msg import Twist
import rclpy
from std_msgs.msg import String
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("culvert_dry_run_probe")
    state = {}
    outputs = []
    subscriptions = []

    def route(msg):
        state.update(json.loads(msg.data))

    subscriptions.append(node.create_subscription(String, "/culvert/navigation/route_state", route, 10))
    subscriptions.append(node.create_subscription(
        Twist, "/culvert_test/nav2/cmd_vel", lambda msg: outputs.append(msg.linear.x), 10))

    def until(predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            if predicate():
                return
            rclpy.spin_once(node, timeout_sec=.05)
        raise TimeoutError(state)

    def call(name):
        client = node.create_client(Trigger, f"/culvert/navigation/{name}")
        until(client.service_is_ready, 5.)
        future = client.call_async(Trigger.Request())
        until(future.done, 3.)
        response = future.result()
        node.destroy_client(client)
        assert response.success, response.message

    try:
        until(lambda: state.get("mode") == "dry-run" and state.get("validation") == "", 8.)
        call("start")
        until(lambda: any(abs(speed) > .01 for speed in outputs), 3.)
        call("pause")
        until(lambda: state["state"] == "PAUSED", 5.)
        call("resume")
        until(lambda: state["state"] == "RUNNING", 4.)
        call("cancel")
        until(lambda: state["state"] == "CANCELED", 5.)
        expected = {"/clock": 1, "/culvert_test/nav2/cmd_vel": 1,
                    "/culvert_test/navigation/safe_cmd_vel": 0, "/cmd_vel": 0}
        counts = {topic: node.count_publishers(topic) for topic in expected}
        assert counts == expected, counts
        result = dict(mode=state["mode"], ending_state=state["state"], raw_samples=len(outputs),
                      max_abs_raw_mps=max(abs(speed) for speed in outputs),
                      task_services=["start", "pause", "resume", "cancel"], publishers=counts)
        args.output.write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result))
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
