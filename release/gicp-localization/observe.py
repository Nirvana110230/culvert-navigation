"""Passive ROS capture of timing, localization and optional navigation decisions."""
import argparse
import csv
import json
from pathlib import Path
import signal
import time

from culvert_livo_adapter.msg import LocalizationStatus
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import Odometry
import rclpy
from rclpy.qos import qos_profile_sensor_data
from rclpy.serialization import serialize_message
from rosgraph_msgs.msg import Clock
from rosidl_runtime_py.convert import message_to_ordereddict
from std_msgs.msg import String
from tf2_msgs.msg import TFMessage

P1 = "/culvert_source/state"
FIX = "/culvert_test/localization/map_pose"
STATUS = "/culvert/localization/status"
ODOM = "/culvert/odom"
COMMANDS = ("/cmd_vel", "/cmd_vel_nav", "/culvert_test/navigation/safe_cmd_vel")
RAW_CMD = "/culvert_test/nav2/cmd_vel"


def nanos(stamp):
    return stamp.sec * 1_000_000_000 + stamp.nanosec


def preflight(node):
    watched = ("/clock", P1, FIX, STATUS, ODOM, "/livox/lidar", "/livox/imu",
               "/hik_camera/image_timeshare", "/tf", "/tf_static", RAW_CMD, *COMMANDS)
    until = time.monotonic() + 1.5
    while time.monotonic() < until:
        rclpy.spin_once(node, timeout_sec=.1)
    conflicts = {t: node.count_publishers(t) for t in watched if node.count_publishers(t)}
    if node.count_subscribers(RAW_CMD):
        conflicts["isolated_speed_topic_subscribers"] = node.count_subscribers(RAW_CMD)
    print(json.dumps({"domain_preflight_conflicts": conflicts}), flush=True)
    return int(bool(conflicts))


def record(node, output):
    clock = (0, 0)
    last_arrival = {}
    last_local_stamp = 0
    last_status_write = 0
    now = time.monotonic_ns

    with (output / "receive-timing.csv").open("x", newline="", buffering=1) as ts, (
            output / "localization-status.jsonl").open("x", buffering=1) as sm, (
            output / "correction-and-nav.jsonl").open("x", buffering=1) as diag:
        writer = csv.writer(ts)
        writer.writerow(["stream", "measurement_ns", "received_monotonic_ns", "receipt_interval_ns",
                         "last_clock_sample_ns", "last_clock_receipt_ns", "clock_age_at_receipt_ns",
                         "previous_p1_age_at_receipt_ns", "cdr_hex"])

        def update_clock(msg):
            nonlocal clock
            clock = (nanos(msg.clock), now())
            writer.writerow(("clock", clock[0], clock[1], "", "", "", "", "", ""))

        def timing(kind, msg):
            nonlocal last_local_stamp
            seen = now()
            stamp = nanos(msg.header.stamp)
            valid_clock = clock[0] > 0 and 0 <= seen - clock[1] < 100_000_000
            # The C1.1 default gate uses its latest delivered clock sample, without extrapolation.
            delta = clock[0] - stamp if valid_clock else ""
            previous = clock[0] - last_local_stamp if kind == "p1" and last_local_stamp and valid_clock else ""
            writer.writerow((kind, stamp, seen, seen - last_arrival[kind] if kind in last_arrival else "",
                             clock[0], clock[1], delta, previous, serialize_message(msg).hex()))
            last_arrival[kind] = seen
            if kind == "p1":
                last_local_stamp = stamp

        def status(msg):
            nonlocal last_status_write
            seen = now()
            state = dict(received_monotonic_ns=seen, **message_to_ordereddict(msg))
            sm.write(json.dumps(state, ensure_ascii=False) + "\n")
            if seen - last_status_write > 500_000_000:
                temp = output / "latest-localization.tmp"
                temp.write_text(json.dumps(state, ensure_ascii=False) + "\n")
                temp.replace(output / "latest-localization.json")
                last_status_write = seen
            if msg.motion_allowed:
                raise RuntimeError("现场观察配置出现真实运动许可")

        def evidence(kind, data):
            diag.write(json.dumps({"kind": kind, "received_monotonic_ns": now(),
                                   "data": data}, ensure_ascii=False) + "\n")

        def diagnostics(msg):
            for detail in msg.status:
                if detail.name == "culvert/continuous_localization":
                    evidence("c11_diagnostics", dict(stamp=nanos(msg.header.stamp),
                             values={item.key: item.value for item in detail.values}))

        def transform(msg):
            for edge in msg.transforms:
                if edge.child_frame_id in {"odom", "base_link"}:
                    evidence("tf", message_to_ordereddict(edge))

        sub = node.create_subscription
        sub(Clock, "/clock", update_clock, qos_profile_sensor_data)
        sub(Odometry, P1, lambda m: timing("p1", m), qos_profile_sensor_data)
        sub(PoseStamped, FIX, lambda m: timing("r34", m), qos_profile_sensor_data)
        sub(Odometry, ODOM, lambda m: timing("odom", m), qos_profile_sensor_data)
        sub(LocalizationStatus, STATUS, status, 64)
        sub(TFMessage, "/tf", transform, qos_profile_sensor_data)
        sub(DiagnosticArray, "/diagnostics", diagnostics, 10)
        for topic in ("gate_state", "route_state"):
            sub(String, "/culvert/navigation/" + topic, lambda m, t=topic: evidence(t, m.data), 10)
        sub(Twist, RAW_CMD, lambda m: evidence("rpp", message_to_ordereddict(m)), 10)
        (output / "observer.ready").touch()
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.2)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("action", choices=["preflight", "record"])
    parser.add_argument("output", nargs="?", type=Path)
    args = parser.parse_args()
    rclpy.init()
    node = rclpy.create_node("culvert_v1_timing_observer")
    signal.signal(signal.SIGTERM, lambda *_: rclpy.try_shutdown())
    try:
        return preflight(node) if args.action == "preflight" else record(node, args.output)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        return 0
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    raise SystemExit(main())
