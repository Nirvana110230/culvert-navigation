"""Reject duplicate owners before the optional field localization clock starts."""

import argparse
import time

import rclpy


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--new-localizer", action="store_true")
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("culvert_route_graph_preflight")
    end = time.monotonic() + 1.3
    while time.monotonic() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    names = set(node.get_node_names())
    conflicts = names & {"map_server", "controller_server", "culvert_route_manager", "culvert_route_motion_gate"}
    clock = node.count_publishers("/clock")
    if args.new_localizer and (clock or node.count_publishers("/culvert/odom")):
        conflicts.add("existing measurement clock or localization owner")
    print(f"preflight /clock={clock}; conflicts={sorted(conflicts)}", flush=True)
    node.destroy_node()
    rclpy.shutdown()
    return bool(conflicts)


if __name__ == "__main__":
    raise SystemExit(main())
