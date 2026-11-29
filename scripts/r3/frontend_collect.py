"""Collect a completed isolated run on the workstation and revalidate each frozen scan after transfer."""
import argparse
import hashlib
import json
import os
import re
import shlex
import shutil
import subprocess
import tarfile
import tempfile
from pathlib import Path

from freeze_verify import verify


SSH = ["ssh","-o","BatchMode=yes","-o","StrictHostKeyChecking=yes","-o","HostKeyAlgorithms=ssh-ed25519","opiss-usb"]
BASE = "/data/robot/navigation_dev/r3_20261129"
FILES = ("completed", "active_parameters.json", "adapter.yaml", "adapter_diagnostics.jsonl",
         "adapter_ldd.txt", "adapter.log", "algorithm.log", "capture.log", "frontend_capture.json",
         "frontend_identity.txt", "frontend_ldd.txt", "frontend_summary.json", "freeze_verification.json",
         "Log/input_counters.json", "Log/processing.csv", "original_live_parameters.yaml",
         "parameters.log", "playback.log", "playback_start_wall.txt", "playback_end_wall.txt",
         "replay.json", "resolved.yaml", "runtime_identity.json", "sha256.txt", "source_states.csv",
         "system.jsonl", "freeze/frames.csv", "freeze/SHA256SUMS")
SMALL = ("frontend_summary.json", "frontend_capture.json", "freeze_verification.json", "slice.json",
         "sha256.txt", "replay.json", "active_parameters.json", "resolved.yaml", "adapter.yaml",
         "runtime_identity.json", "transfer_verification.json")
COMPARISON = ("completed","frontend_summary.json","frontend_capture.json","replay.json","source_states.csv",
              "Log/processing.csv","system.jsonl","sha256.txt","active_parameters.json","freeze/SHA256SUMS",
              "runtime_identity.json","freeze_verification.json","localizer.yaml","localization.jsonl")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run_name")
    p.add_argument("artifact",type=Path)
    p.add_argument("evidence",type=Path)
    mode=p.add_mutually_exclusive_group()
    mode.add_argument("--comparison-only",action="store_true",
                   help="collect the joint run's raw counters and frozen checksum index for frontend_compare.py")
    mode.add_argument("--joint", action="store_true", help="include the live localization decisions and exact replay configuration")
    args=p.parse_args()
    if not re.fullmatch("[a-zA-Z0-9_-]+",args.run_name):
        p.error("invalid isolated run name")
    if args.artifact.exists() or args.evidence.exists():
        p.error("output already exists")
    args.artifact.parent.mkdir(parents=True,exist_ok=True)
    run=f"{BASE}/runs/{args.run_name}"
    stage=Path(tempfile.mkdtemp(prefix=args.run_name+"_collect_",dir=args.artifact.parent))
    files=COMPARISON if args.comparison_only else FILES
    if args.joint:
        files=(*files,"entry_used.json","localizer.yaml","localization.jsonl","joint_node.log")
    with tempfile.TemporaryFile() as spool:
        entries=files if args.comparison_only else (*files,"freeze/scans")
        selection=" ".join(shlex.quote(s) for s in entries)
        subprocess.run([*SSH,f"set -e; cd {shlex.quote(run)}; test -f completed; "
                             f"taskset -c 0-3 nice -n 10 tar -cf - -- {selection}"],stdout=spool,check=True)
        spool.seek(0)
        with tarfile.open(fileobj=spool,mode="r:") as archive:
            for entry in archive:
                if entry.isdir():
                    continue
                if not entry.isfile() or not (entry.name in files or (
                        not args.comparison_only and re.fullmatch(r"freeze/scans/\d+\.pcd",entry.name))):
                    raise ValueError(f"unexpected archive member {entry.name}")
                target=stage/entry.name
                target.parent.mkdir(parents=True,exist_ok=True)
                with target.open("xb") as stream:
                    shutil.copyfileobj(archive.extractfile(entry),stream)
    checks=subprocess.check_output([*SSH,f"cd {shlex.quote(run)} && sha256sum -- "
                                         +" ".join(shlex.quote(s) for s in files)],text=True)
    for line in checks.splitlines():
        digest,name=line.split("  ",1)
        if hashlib.sha256((stage/name).read_bytes()).hexdigest()!=digest:
            raise ValueError(f"changed during transfer: {name}")
    bag=json.loads((stage/"replay.json").read_text())["path"]
    if not re.fullmatch(re.escape(BASE)+r"/bags/[a-zA-Z0-9_-]+",bag):
        raise ValueError("invalid bag reference")
    (stage/"slice.json").write_bytes(subprocess.check_output([*SSH,f"cat {shlex.quote(bag)}/slice.json"]))
    board=json.loads((stage/"freeze_verification.json").read_text())
    evidence=dict(board_run=run,local_artifact=str(args.artifact.resolve()),sha256_verified_small_files=len(files),
                  comparison_only=args.comparison_only,frozen_manifest_sha256=board["SHA256SUMS_sha256"])
    if hashlib.sha256((stage/"freeze/SHA256SUMS").read_bytes()).hexdigest()!=board["SHA256SUMS_sha256"]:
        raise ValueError("frozen index SHA256 differs")
    if not args.comparison_only:
        frozen=verify(stage)
        integer_and_hash=("frozen_frames","whole_scan_point_count","minimum_points","maximum_points",
                          "individually_verified_sha256","SHA256SUMS_sha256")
        if any(frozen[k]!=board[k] for k in integer_and_hash) or any(
                board[k]>1e-10 for k in ("max_T_W_L_translation_component_error_m","max_T_W_L_rotation_matrix_error")):
            raise ValueError("workstation frozen replay check disagrees with board")
        evidence.update(individually_verified_frozen_checksums=frozen["individually_verified_sha256"],
                        independent_pose_check=frozen)
    (stage/"transfer_verification.json").write_text(json.dumps(evidence,indent=2)+"\n")
    os.rename(stage,args.artifact)
    args.evidence.mkdir(parents=True)
    for name in SMALL:
        if (args.artifact/name).is_file():
            shutil.copyfile(args.artifact/name,args.evidence/name)
    print(json.dumps(evidence,ensure_ascii=False))


if __name__=="__main__":
    main()
