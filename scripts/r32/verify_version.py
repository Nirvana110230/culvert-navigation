"""核对本轮运行的状态机源码、先验方向索引和 CloudCompare 实际读取点数。"""
import argparse
import hashlib
import json
from pathlib import Path
import re
import subprocess
import sys
import tempfile

ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'scripts/r31'))
from route_data import read,write_json
from verify_outputs import packed


def verify(run,out,viewer,cc):
    files={'localizer_r3':ROOT/'src/culvert_localization/scripts/localizer_r3.py',
           'localization_state.py':ROOT/'src/culvert_localization/scripts/localization_state.py',
           'corridor_geometry.py':ROOT/'src/culvert_localization/scripts/corridor_geometry.py',
           'corridor03_wall_axes.npz':ROOT/'configs/corridor03_wall_axes.npz'}
    recorded={}
    for line in (run/'r32_identity.txt').read_text().splitlines():
        sha,path=line.split()
        name=Path(path).name
        assert hashlib.sha256(files[name].read_bytes()).hexdigest()==sha
        recorded[name]=sha
    assert set(recorded)==set(files)
    inventory={path.resolve():len(packed(path)) for path in viewer.rglob('*.pcd')}
    log=out/'cloudcompare.log'
    with tempfile.TemporaryDirectory() as tmp:
        # A fresh log also works for a second verification of the same results.
        fresh=Path(tmp)/'import.log'
        call=[str(cc),'-SILENT','-LOG_FILE',str(fresh),'-AUTO_SAVE','OFF']
        for path in sorted(inventory):
            call.extend(['-O',str(path),'-CLEAR'])
        subprocess.run(call,check=True,stdout=subprocess.DEVNULL)
        log.write_bytes(fresh.read_bytes())
    actual={}
    for line in log.read_text(encoding='utf-8-sig').splitlines():
        if "Opening file: '" in line:
            current=Path(line.split("Opening file: '",1)[1].rsplit("'",1)[0]).resolve()
        match=re.search(r'Found one cloud with (\d+) points',line)
        if match:
            actual[current]=int(match[1])
    if actual!=inventory:
        raise ValueError('CloudCompare layer count differs from PCD')
    verify=read(out/'verification.json')
    write_json(out/'version_and_viewer.json',dict(board_run=run.name,experiment_label='R3.2',
               r3_parent='ba1eccbf9cc09fd70260e8e62495a5a87e1b0c5f',runtime_sha256=recorded,
               pcd_layers=len(actual),total_layer_points=sum(actual.values()),overlay_points=verify['overlay_points']))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    for name in ('run','out','viewer','cloudcompare'):
        p.add_argument(name,type=Path)
    a=p.parse_args()
    verify(a.run,a.out,a.viewer,a.cloudcompare)
