"""Observe exact ROS stamp sets and freeze one source-frame XYZI cloud per occupied 0.5 s bin."""
import argparse
import collections
import csv
import json
import os
import signal
import time
from pathlib import Path

import numpy as np
import rclpy
import yaml
from diagnostic_msgs.msg import DiagnosticArray
from nav_msgs.msg import Odometry
from rclpy.qos import QoSProfile, DurabilityPolicy
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import PointCloud2
from tf2_msgs.msg import TFMessage


def stamp_ns(stamp):
    return stamp.sec * 10**9 + stamp.nanosec


def vec(p):
    return np.array([p.x, p.y, p.z], dtype=np.float64)


def quat(q):
    return np.array([q.x, q.y, q.z, q.w], dtype=np.float64)


def rotation(q):
    v, w = q[:3], q[3]
    return ((w*w - v@v) * np.eye(3) + 2*np.outer(v, v)
            + 2*w*np.array([[0., -v[2], v[1]], [v[2], 0., -v[0]], [-v[1], v[0], 0.]]))


def compose(qa, qb):
    v, u = qa[:3], qb[:3]
    out = np.r_[qa[3]*u + qb[3]*v + np.cross(v, u), qa[3]*qb[3] - v@u]
    return out / np.linalg.norm(out)


def xyzi(msg):
    fields = {f.name: f for f in msg.fields}
    names = ["x", "y", "z", "intensity"]
    if not all(k in fields and fields[k].count == 1 and fields[k].datatype == 7 for k in names):
        raise ValueError(f"expected four FLOAT32 fields: {fields}")
    dtype = np.dtype(dict(names=names, formats=[">f4" if msg.is_bigendian else "<f4"]*4,
                          offsets=[fields[n].offset for n in names], itemsize=msg.point_step))
    record = np.ndarray((msg.height, msg.width), dtype=dtype, buffer=msg.data,
                        strides=(msg.row_step, msg.point_step))
    points = np.column_stack([record[n].ravel() for n in names]).astype("<f4", copy=False)
    if not len(points) or not np.isfinite(points).all():
        raise ValueError("empty or non-finite source/adapter cloud")
    return points


def write_pcd(path, p):
    header = (f"VERSION .7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n"
              f"COUNT 1 1 1 1\nWIDTH {len(p)}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
              f"POINTS {len(p)}\nDATA binary\n")
    with path.open("xb") as stream:
        stream.write(header.encode("ascii"))
        stream.write(p.tobytes())


def distribution(values):
    if not len(values):
        return {}
    return dict(zip(["min", "p50", "p95", "p99", "max"],
                    map(float, np.percentile(values, [0, 50, 95, 99, 100]))))


class Capture:
    def __init__(self, run, adapter_yaml):
        self.run = run
        self.directory = run / "freeze"
        (self.directory / "scans").mkdir(parents=True)
        self.stream = (self.directory / "frames.csv").open("x", newline="")
        self.writer = csv.writer(self.stream)
        self.writer.writerow(["stamp_ns", "pcd", "points", "tx", "ty", "tz", "qx", "qy", "qz", "qw"])
        self.state_stream = (run / "source_states.csv").open("x", newline="")
        self.state_writer = csv.writer(self.state_stream)
        self.state_writer.writerow(["stamp_ns", "wall_monotonic_s", "tx", "ty", "tz", "qx", "qy", "qz", "qw"])
        p = yaml.safe_load((run / "resolved.yaml").read_bytes())["/**"]["ros__parameters"]
        a = yaml.safe_load(adapter_yaml.read_bytes())["culvert_livo_adapter"]["ros__parameters"]
        self.til = np.array(p["extrin_calib.extrinsic_T"])
        self.ril = np.array(p["extrin_calib.extrinsic_R"]).reshape(3, 3)
        self.qil = np.array(a["imu_from_lidar_xyzw"])
        if not (np.allclose(self.til, a["imu_from_lidar_xyz_m"], atol=1e-12, rtol=0)
                and np.allclose(self.ril, rotation(self.qil), atol=1e-12, rtol=0)):
            raise ValueError("adapter lidar extrinsics differ from the front-end parameter snapshot")
        self.tib = np.array(a["imu_from_base_xyz_m"])
        self.rib = rotation(np.array(a["imu_from_base_xyzw"]))
        self.tbl = self.rib.T @ (self.til - self.tib)
        self.rbl = self.rib.T @ self.ril
        self.start_after = float(os.environ.get("R3_FREEZE_FROM_S", 0.))
        if not np.isfinite(self.start_after) or self.start_after < 0:
            raise ValueError("R3_FREEZE_FROM_S must be finite and >= 0")
        self.stamps = collections.defaultdict(list)
        self.wall = collections.defaultdict(list)
        self.frames = collections.defaultdict(set)
        self.cache = collections.OrderedDict()
        self.errors = collections.defaultdict(list)
        self.comparisons = collections.Counter()
        self.paired, self.frozen = [], []
        self.first_source, self.last_bin = None, None
        self.diag = []
        self.tf_edges = collections.Counter()

    def add(self, kind, stamp, value, frame):
        self.stamps[kind].append(stamp)
        self.wall[kind].append(time.monotonic())
        self.frames[kind].add(frame)
        if kind == "state":
            pos, q = value
            self.state_writer.writerow([stamp, self.wall[kind][-1], *pos, *q])
        row = self.cache.setdefault(stamp, {})
        if kind in row:
            raise ValueError(f"duplicate {kind}: {stamp}")
        row[kind] = value
        if {"state", "scan"} <= row.keys() and "source_check" not in row:
            row["source_check"] = True
            self.paired.append(stamp)
            if self.first_source is None:
                self.first_source = stamp
            bucket = stamp // 500_000_000
            if ((stamp - self.first_source) * 1e-9 >= self.start_after
                    and (self.last_bin is None or bucket > self.last_bin)):
                pos, q = row["state"]
                tr = pos + rotation(q) @ self.til
                qr = compose(q, self.qil)
                scan = row["scan"]
                rel = f"scans/{stamp}.pcd"
                write_pcd(self.directory / rel, scan)
                self.writer.writerow([stamp, rel, len(scan), *tr, *qr])
                self.stream.flush()
                self.frozen.append(stamp)
                self.last_bin = bucket
        if {"state", "odom"} <= row.keys() and "pose_check" not in row:
            row["pose_check"] = True
            pos, q = row["state"]
            bp, bq = row["odom"]
            self.error("base_position_m", pos + rotation(q) @ self.tib, bp)
            self.error("base_rotation_matrix", rotation(q) @ self.rib, rotation(bq))
        if {"scan", "base_scan"} <= row.keys() and "cloud_check" not in row:
            row["cloud_check"] = True
            raw, base = row["scan"], row["base_scan"]
            if raw.shape != base.shape:
                raise ValueError("adapter cloud shape changed")
            self.error("base_all_xyz_m", raw[:, :3].astype(float) @ self.rbl.T + self.tbl, base[:, :3])
            self.error("intensity", raw[:, 3], base[:, 3])
        if {"odom", "base_tf"} <= row.keys() and "tf_check" not in row:
            row["tf_check"] = True
            pos, q = row["odom"]
            tp, tq = row["base_tf"]
            self.error("tf_position_m", pos, tp)
            self.error("tf_rotation_matrix", rotation(q), rotation(tq))
        if all(k in row for k in ("source_check", "pose_check", "cloud_check", "tf_check")):
            del self.cache[stamp]
        while len(self.cache) > 48:
            self.cache.popitem(last=False)

    def error(self, key, a, b):
        self.errors[key].append(float(np.max(np.abs(a-b))))
        self.comparisons[key] += 1

    def odom(self, kind, m):
        pose = m.pose.pose
        p, q = vec(pose.position), quat(pose.orientation)
        if not np.isfinite(p).all() or not np.isclose(np.linalg.norm(q), 1., atol=1e-7):
            raise ValueError("invalid pose")
        self.add(kind, stamp_ns(m.header.stamp), (p, q), f"{m.header.frame_id}/{m.child_frame_id}")

    def cloud(self, kind, m):
        self.add(kind, stamp_ns(m.header.stamp), xyzi(m), m.header.frame_id)

    def tf(self, m):
        for t in m.transforms:
            edge = f"{t.header.frame_id}/{t.child_frame_id}"
            self.tf_edges[edge] += 1
            if edge == "test_odom/test_base_link":
                self.add("base_tf", stamp_ns(t.header.stamp),
                         (vec(t.transform.translation), quat(t.transform.rotation)), edge)

    def diagnostics(self, m):
        for s in m.status:
            self.diag.append(dict(stamp_ns=stamp_ns(m.header.stamp), message=s.message,
                                  values={v.key: v.value for v in s.values}))

    def finish(self, node):
        self.stream.close()
        self.state_stream.close()
        s = {k: set(v) for k, v in self.stamps.items()}
        sets = {k: s.get(k, set()) for k in ("state", "scan", "odom", "base_scan", "base_tf")}
        source_ok = sets["state"] == sets["scan"] == set(self.paired)
        adapter_ok = sets["odom"] == sets["base_scan"] == sets["base_tf"]
        n = len(sets["odom"])
        errors = {k: distribution(v) for k, v in self.errors.items()}
        limits = {"base_position_m": 1e-8, "base_rotation_matrix": 1e-8, "base_all_xyz_m": 1e-5,
                  "intensity": 1e-12, "tf_position_m": 1e-9, "tf_rotation_matrix": 1e-9}
        graph = {t: [p.node_name for p in node.get_publishers_info_by_topic(t)]
                 for t, _ in node.get_topic_names_and_types()}
        statistics = {}
        for kind, rows in self.stamps.items():
            arr = np.array(rows, dtype=np.int64)
            duration = (arr[-1]-arr[0])*1e-9 if len(arr)>1 else 0.
            w = self.wall[kind]
            statistics[kind] = dict(count=len(rows), first_ns=int(arr[0]), last_ns=int(arr[-1]),
                sensor_hz=(len(arr)-1)/duration if duration>0 else None,
                arrival_hz=(len(w)-1)/(w[-1]-w[0]) if len(w)>1 and w[-1]>w[0] else None,
                measurement_period_ms=distribution(np.diff(arr)*1e-6),
                delivery_period_ms=distribution(np.diff(w)*1000.))
        assertions = dict(source_exact_nonempty=source_ok and len(self.paired)>0,
            output_odom_cloud_tf_exact=adapter_ok and n>0, output_subset=sets["odom"] <= sets["state"],
            unique_ordered=all(all(b>a for a,b in zip(v, v[1:])) for v in self.stamps.values()),
            transform_errors=all(self.comparisons[k]==n and n>0 and errors[k]["max"]<tol
                                 for k,tol in limits.items()),
            expected_frames=(self.frames["state"]=={"camera_init/imu"} and self.frames["scan"]=={"livo_lidar"}
                             and self.frames["odom"]=={"test_odom/test_base_link"}
                             and self.frames["base_scan"]=={"test_base_link"}),
            no_formal_map_odom_tf="map/odom" not in self.tf_edges,
            no_cmd_vel_publishers=not graph.get("/cmd_vel", []))
        summary = dict(assertions=assertions, streams=statistics, source_exact_pairs=len(self.paired),
            adapter_exact_output_triples=n, source_only_pairs=len(sets["state"]-sets["odom"]),
            source_only_stamps_ns=sorted(sets["state"]-sets["odom"]),
            frozen_frames=len(self.frozen), freeze_from_first_source_s=self.start_after,
            freeze_period_s=0.5, freeze_rule="first exact pair in each occupied absolute sensor-time bin",
            frozen_start_ns=self.frozen[0] if self.frozen else None, frozen_end_ns=self.frozen[-1] if self.frozen else None,
            frames={k:sorted(v) for k,v in self.frames.items()}, geometry_max_error_per_frame=errors,
            comparison_counts=self.comparisons, transcribed_imu_from_lidar={"t":self.til.tolist(),"R":self.ril.tolist()},
            tf_edges=self.tf_edges, publishers=graph)
        (self.run / "frontend_capture.json").write_text(json.dumps(summary, indent=2)+"\n")
        (self.run / "adapter_diagnostics.jsonl").write_text("".join(json.dumps(r)+"\n" for r in self.diag))
        return all(assertions.values())


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("run", type=Path)
    p.add_argument("adapter_yaml", type=Path)
    args = p.parse_args()
    cap = Capture(args.run, args.adapter_yaml)
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("r3_exact_scan_capture")
    node.create_subscription(Odometry, "/culvert_source/state", lambda m:cap.odom("state",m), 80)
    node.create_subscription(PointCloud2, "/culvert_source/scan", lambda m:cap.cloud("scan",m), 40)
    node.create_subscription(Odometry, "/culvert_test/odom", lambda m:cap.odom("odom",m), 80)
    node.create_subscription(PointCloud2, "/culvert_test/localization_cloud", lambda m:cap.cloud("base_scan",m), 40)
    node.create_subscription(TFMessage, "/tf", cap.tf, 80)
    node.create_subscription(TFMessage, "/tf_static", cap.tf,
                             QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL))
    node.create_subscription(DiagnosticArray, "/culvert_test/diagnostics", cap.diagnostics, 20)
    running = True
    def stop(*_):
        nonlocal running
        running = False
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    (args.run / "capture.ready").touch()
    try:
        while running:
            rclpy.spin_once(node, timeout_sec=.15)
        ok = cap.finish(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()
    if not ok:
        raise RuntimeError("see frontend_capture.json assertions")


if __name__ == "__main__":
    main()
