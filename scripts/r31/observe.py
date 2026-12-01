"""旁听 R3 公布的状态；低频采样本次工作器和播放器资源，随定位器退出。"""
import csv
import os
from pathlib import Path
import sys
import time
import json

import rclpy
from std_msgs.msg import String


def procstat(pid):
    return (Path("/proc")/str(pid)/"stat").read_text().rsplit(")", 1)[1].split()


def descendants(root):
    pending, seen = [root], set()
    while pending:
        pid = pending.pop()
        if pid in seen:
            continue
        seen.add(pid)
        yield pid
        try:
            for task in (Path("/proc")/str(pid)/"task").glob("*/children"):
                try:
                    pending.extend(map(int, task.read_text().split()))
                except FileNotFoundError:
                    pass
        except (FileNotFoundError, ProcessLookupError):
            # A child may exit before glob starts traversing its task directory.
            continue


def sample(root, stream, start):
    pagesize = os.sysconf("SC_PAGE_SIZE")
    ticks = os.sysconf("SC_CLK_TCK")
    now = time.monotonic()
    for pid in descendants(root):
        try:
            base = Path("/proc") / str(pid)
            cmd = (base/"cmdline").read_bytes().split(b"\0")
            name = next((n for n in ("registration_server","play_measurement_clock.py")
                         if any(Path(os.fsdecode(a)).name == n for a in cmd)), None)
            if not name:
                continue
            s = procstat(pid)
            stream.writerow([now-start,pid,name,(int(s[11])+int(s[12]))/ticks,
                             int(s[21])*pagesize/2**20])
        except (FileNotFoundError,ProcessLookupError):
            continue


def main():
    run, parent = Path(sys.argv[1]), int(sys.argv[2])
    root = int((run.parents[1]/"active.tsv").read_text().split("\t")[0])
    original = procstat(parent)[19]
    fields = ["measurement_clock_ns","monotonic_ns","state","reason","localization_valid",
              "last_valid_stamp_ns","valid_until_ns","remaining_validity_s","navigation_permit"]
    rclpy.init()
    node = rclpy.create_node("r31_run_observer")
    try:
        with (run/"published_states.csv").open("x", buffering=1) as sf, (
                run/"worker_player.csv").open("x", buffering=1) as rf:
            states = csv.DictWriter(sf, fields, extrasaction="ignore")
            states.writeheader()
            resources = csv.writer(rf)
            resources.writerow(["elapsed_s","pid","role","cpu_s","rss_mib"])
            node.create_subscription(String, "/culvert_test/localization/state",
                                     lambda msg: states.writerow(json.loads(msg.data)), 100)
            start = next_sample = time.monotonic()
            while True:
                if time.monotonic() >= next_sample:
                    try:
                        current = procstat(parent)
                    except FileNotFoundError:
                        break
                    if current[0] == "Z" or current[19] != original:
                        break
                    sample(root, resources, start)
                    next_sample = time.monotonic() + 2.
                rclpy.spin_once(node, timeout_sec=.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
