#!/usr/bin/env bash
# 香橙派 R3 统一入口。回放命令在前台运行，可从另一个 SSH 会话查看或停止。
set -eo pipefail
tools_dir=$(cd "$(dirname "$0")" && pwd -P)
base=/data/robot/navigation_dev/r3_20261129
case ${1:-help} in
  build) exec bash "$tools_dir/build.sh" ;;
  replay)
    bag=${2:-round2_150}; backend=${3:-gicp}
    case "$bag" in round2_150|round2_362|round3_74) ;; *) echo "未知的回放数据段 $bag" >&2; exit 2;; esac
    export R3_BACKEND=$backend
    case "$backend" in
      gicp|icp) hook=("$tools_dir/joint_node.sh");;
      none) hook=();;
      *) echo "后端应为 gicp、icp 或 none" >&2; exit 2;;
    esac
    exec bash "$tools_dir/frontend_replay.sh" "$base/bags/$bag" "${bag}_${backend}" "${hook[@]}"
    ;;
  status|stop)
    python3 - "$base" "$1" <<'PY'
import json, os, signal, sys, time
from pathlib import Path
base, command = Path(sys.argv[1]), sys.argv[2]
try:
    pid, start, run = (base/'active.tsv').read_text().strip().split('\t')
    pid = int(pid)
    proc = Path('/proc') / str(pid)
    same = ((proc/'stat').read_text().rsplit(')',1)[1].split()[19] == start and
            b'/frontend_replay.sh' in (proc/'cmdline').read_bytes() and proc.stat().st_uid==os.getuid())
    run = Path(run).resolve()
    if not same or run.parent != (base/'runs').resolve():
        raise ValueError("活动指针过期")
except (ValueError, OSError):
    print("当前没有此入口启动的 R3 回放")
    sys.exit(0)
if command == 'stop':
    try: os.kill(pid, signal.SIGTERM)
    except ProcessLookupError: pass
    for _ in range(200):
        try: same = (proc/'stat').read_text().rsplit(')',1)[1].split()[19] == start
        except FileNotFoundError: same = False
        if not same:
            print("本次回放已退出", run)
            break
        time.sleep(.1)
    else:
        sys.exit("本次回放仍在退出，请检查该运行目录")
else:
    print("回放目录", run)
    log = run/'localization.jsonl'
    if log.is_file():
        last_state = last_event = None
        with log.open('rb') as stream:
            for line in stream:
                try: row = json.loads(line)
                except (ValueError, UnicodeError): continue
                last_event = row
                if row.get('kind') in ('match','transition'):
                    last_state = row
        row = last_state or last_event or {}
        print(json.dumps({k:row.get(k) for k in ('stamp_ns','state','reason','last_valid_stamp_ns','navigation_permit')},ensure_ascii=False))
PY
    ;;
  *) echo "用法  bash scripts/r3/r3.sh build | replay [round2_150|round2_362|round3_74] [gicp|icp|none] | status | stop";;
esac
