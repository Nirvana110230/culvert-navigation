"""Transfer original round-two SQLite shards to the private NVMe pool with checksum verification."""
import argparse
import concurrent.futures
import hashlib
import json
import re
import shlex
import subprocess
import time
from pathlib import Path

import zstandard


POOL = "/data/robot/navigation_dev/r3_20261129/bags/round2_pool"
LOGIN = ["ssh", "-o", "BatchMode=yes", "-o", "StrictHostKeyChecking=yes",
         "-o", "HostKeyAlgorithms=ssh-ed25519", "opiss-usb"]


def upload(item):
    source, expected = item
    name = source.name
    if not (re.fullmatch(r"raw_bag_\d+\.db3|metadata\.yaml", name)
            and re.fullmatch(r"[0-9a-f]{64}", expected)):
        raise ValueError(name)
    target = f"{POOL}/{name}"
    # Reuse only a byte-identical transfer. A failed stream leaves no named destination.
    guard = f"test -f {target} && test \"$(sha256sum {target} | cut -d' ' -f1)\" = {expected}"
    start = time.monotonic()
    if subprocess.run([*LOGIN, guard], check=False).returncode == 0:
        return dict(name=name, sha256=expected, bytes=source.stat().st_size, reused=True)
    remote = f"""set -e
tmp=$(mktemp {shlex.quote(POOL)}/incoming.XXXXXXXX)
trap 'rm -f -- "$tmp"' EXIT
taskset -c 0-3 nice -n 8 zstd -dcq >"$tmp"
test "$(sha256sum "$tmp" | cut -d' ' -f1)" = {expected}
chmod 444 "$tmp"
ln "$tmp" {shlex.quote(target)}
"""
    with subprocess.Popen([*LOGIN, remote], stdin=subprocess.PIPE) as proc:
        with source.open("rb") as stream:
            size, sent = zstandard.ZstdCompressor(level=1).copy_stream(stream, proc.stdin)
        proc.stdin.close()
        if proc.wait():
            raise RuntimeError(f"failed transfer/hash validation: {name}")
    elapsed = time.monotonic() - start
    return dict(name=name, sha256=expected, bytes=size, compressed_bytes=sent,
                elapsed_s=round(elapsed, 3), wire_MiB_s=round(sent / 2**20 / elapsed, 2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("bag", type=Path)
    parser.add_argument("archive_manifest", type=Path)
    parser.add_argument("receipts", type=Path)
    parser.add_argument("--first", type=int, required=True)
    parser.add_argument("--last", type=int, required=True)
    parser.add_argument("--jobs", type=int, default=2)
    args = parser.parse_args()
    if not 0 <= args.first <= args.last or not 1 <= args.jobs <= 4:
        parser.error("invalid shard range or worker count")
    selected = [args.bag / "metadata.yaml",
                *(args.bag / f"raw_bag_{i}.db3" for i in range(args.first, args.last + 1))]
    hashes = {}
    suffix = f"/{args.bag.parent.name}/{args.bag.name}/"
    with args.archive_manifest.open(encoding="utf-8-sig") as manifest:
        for line in manifest:
            if suffix in line:
                row = json.loads(line)
                if row.get("kind") == "file":
                    hashes[row["path"].rsplit("/", 1)[1]] = row["sha256"]
    items = [(path, hashes[path.name]) for path in selected]
    subprocess.run([*LOGIN, f"test \"$(findmnt -no TARGET --target /data)\" = /data && mkdir -p {POOL}"],
                   check=True)
    args.receipts.parent.mkdir(parents=True, exist_ok=True)
    with args.receipts.open("a", encoding="utf-8") as log:
        with concurrent.futures.ThreadPoolExecutor(max_workers=args.jobs) as executor:
            for item in executor.map(upload, items):
                record = json.dumps(item)
                print(record, flush=True)
                log.write(record + "\n")
                log.flush()


if __name__ == "__main__":
    main()
