"""Sample only the processes belonging to the current board integration test."""
import argparse
import csv
import os
import time
from pathlib import Path


def read(pid):
    root = Path('/proc') / str(pid)
    fields = (root / 'stat').read_text().rsplit(')', 1)[1].split()
    values = {}
    for line in (root / 'smaps_rollup').read_text().splitlines():
        key, _, value = line.partition(':')
        if key in {'Pss', 'Rss'}:
            values[key] = int(value.split()[0])
    return int(fields[11]) + int(fields[12]), values['Rss'], values['Pss']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('out', type=Path)
    parser.add_argument('--seconds', type=float, required=True)
    parser.add_argument('processes', nargs='+', help='label=PID for the current service cgroup')
    args = parser.parse_args()
    processes = [(part.split('=')[0], int(part.split('=')[1])) for part in args.processes]
    ticks = os.sysconf('SC_CLK_TCK')
    start = time.monotonic()
    previous = {}
    with args.out.open('x', newline='') as stream:
        writer = csv.writer(stream)
        writer.writerow(['wall_s', 'process', 'pid', 'cpu_percent_one_core', 'rss_kib', 'pss_kib'])
        while time.monotonic() - start < args.seconds:
            now = time.monotonic()
            for name, pid in processes:
                try:
                    cpu, rss, pss = read(pid)
                except (FileNotFoundError, ProcessLookupError):
                    continue
                elapsed, old_ticks = previous.get(pid, (now, cpu))
                if now > elapsed:
                    writer.writerow([now - start, name, pid, 100. * (cpu - old_ticks) / (ticks * (now - elapsed)), rss, pss])
                previous[pid] = (now, cpu)
            stream.flush()
            time.sleep(1.)


if __name__ == '__main__':
    main()
