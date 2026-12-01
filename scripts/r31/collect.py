"""从本次板端运行取回判决、资源和所选扫描，完整冻结扫描继续保存在 NVMe。"""
import argparse
import json
from pathlib import Path
import re
import shutil
import subprocess
import tarfile

from route_data import read, write_json

BASE="/data/robot/navigation_dev/r3_20261129"
SSH=["ssh","-o","BatchMode=yes","-o","StrictHostKeyChecking=yes","-o","HostKeyAlgorithms=ssh-ed25519","opiss-usb"]


def collect(name, out, files):
    if not re.fullmatch(r"(round2_full_gicp|r32_round2_full)_[A-Za-z0-9]+",name):
        raise ValueError("unexpected run name")
    requested=[s for s in files if not (out/s).is_file()]
    if not requested:
        return
    observed=set()
    with subprocess.Popen([*SSH,f"cd {BASE}/runs/{name} && tar -czf - -- "+" ".join(requested)],
                          stdout=subprocess.PIPE) as proc:
        with tarfile.open(fileobj=proc.stdout,mode="r|gz") as tar:
            for member in tar:
                if not member.isfile() or member.name not in requested:
                    raise ValueError(member.name)
                target=out/member.name
                target.parent.mkdir(exist_ok=True,parents=True)
                tmp=target.with_suffix(target.suffix+".partial")
                with tmp.open("wb") as f:
                    shutil.copyfileobj(tar.extractfile(member),f)
                if tmp.stat().st_size!=member.size:
                    raise ValueError("short transfer")
                tmp.replace(target)
                observed.add(member.name)
        if proc.wait() or observed!=set(requested):
            raise RuntimeError("incomplete run collection")


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument("run",type=Path)
    p.add_argument("--scans",type=int,nargs="+")
    args=p.parse_args()
    run=args.run
    if args.scans:
        collect(run.name,run,[f"freeze/scans/{stamp}.pcd" for stamp in args.scans])
        return
    files=("completed frontend_identity.txt frontend_summary.json frontend_capture.json replay.json resolved.yaml "
           "runtime_identity.json localizer.yaml entry_used.json sha256.txt Log/processing.csv Log/input_counters.json "
           "localization.jsonl source_states.csv published_states.csv worker_player.csv system.jsonl "
           "freeze/frames.csv freeze_verification.json playback_start_wall.txt playback_end_wall.txt observer.log").split()
    if run.name.startswith("r32_"):
        files.append("r32_identity.txt")
    collect(run.name,run,files)
    view=read(run/"replay.json")["path"]
    if view!=BASE+"/bags/round2_full":
        raise ValueError("unexpected bag view")
    write_json(run/"slice.json",json.loads(subprocess.check_output([*SSH,f"cat {view}/slice.json"])))


if __name__=="__main__":
    main()
