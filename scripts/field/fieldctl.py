"""Terminal entry points and the detached system service for the fifth revisit."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import re
import shutil
import signal
import subprocess
import sys
import tempfile
import time
from status_metrics import public_status

HERE = Path(__file__).resolve().parent
REPO = HERE.parents[1]
ROOT = Path("/data/robot/maps/fast_livo2/field_r34")
UNIT = "culvert-p1-r34-field.service"
PRIOR = Path("/data/robot/navigation_dev/r3_20261129/map")
ROUND3 = Path("/data/robot/maps/fast_livo2/runs/corridor03_20261128T072245Z_tzunG9")
GIB = 1 << 30
# Fourth run: measured allocated raw bag + live frontend/KF/maps over the recorded duration.
BYTES_PER_SECOND = (57018843136 + 1138925568) / 1313.522446695
STOP_RESERVE = 3 * GIB

def save(path, obj):
    tmp = path.with_suffix(path.suffix + ".tmp")
    tmp.write_text(json.dumps(obj, ensure_ascii=False, indent=2) + "\n")
    tmp.replace(path)

def read(path):
    return json.loads(path.read_text()) if path.is_file() else {}

def call(*args, **kw):
    return subprocess.run([str(x) for x in args], **kw)

def storage(minutes):
    if not os.path.ismount("/data"):
        raise RuntimeError("/data 没有挂载")
    free = shutil.disk_usage("/data").free
    # Include 0.5 GiB for startup/flush, beyond the planned recording window.
    need = int(minutes * 60 * BYTES_PER_SECOND + STOP_RESERVE + GIB / 2)
    print(f"NVMe 可用 {free/GIB:.2f} GiB，预计 {minutes:g} 分钟需 {need/GIB:.2f} GiB（含收尾余量）", flush=True)
    return free >= need

def active():
    result = call("systemctl", "show", UNIT, "-p", "ActiveState", "--value",
                  capture_output=True, text=True)
    return result.stdout.strip() in ("activating", "active", "deactivating", "reloading")

def start(name, minutes):
    if not re.fullmatch(r"[a-zA-Z0-9][a-zA-Z0-9_-]{0,47}", name):
        raise ValueError("实验名称限 1～48 个英文字母、数字、下划线或连字符")
    if not 0 < minutes <= 120:
        raise ValueError("预计时长须在 0～120 分钟内")
    if not os.path.ismount("/data"):
        raise RuntimeError("/data 没有挂载")
    ROOT.mkdir(exist_ok=True, parents=True)
    with (ROOT / ".start.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if active():
            raise RuntimeError("已有实验运行或正在收尾，请执行 ./status.sh")
        if not storage(minutes):
            raise RuntimeError("空间无法覆盖所选时长")
        probe = call("bash", HERE/"frontend.sh", "preflight", ROOT, capture_output=True,text=True)
        if probe.returncode:
            try:
                diagnostic = json.loads(probe.stdout or probe.stderr)
                message = "；".join(diagnostic.get("errors", [])) or diagnostic.get("error")
            except ValueError:
                message = None
            raise RuntimeError(message or probe.stderr or "前端预检失败")
        print("已发现海康 USB 相机及雷达网口载波，数据频率将在启动后显示。",flush=True)
        run = Path(tempfile.mkdtemp(prefix=name+"_"+time.strftime("%Y%m%dT%H%M%SZ_",time.gmtime()), dir=ROOT))
        git_sha = subprocess.check_output(["git","-C",REPO,"rev-parse","HEAD"],text=True).strip()
        save(run/"run.json",dict(name=name, planned_minutes=minutes, created_unix=time.time(),
                                 field_revision=git_sha, domain=215, use_sim_time=False, navigation_allowed=False,
                                 p1_source="076411d4aae7a640e225b3b59b3da32dc0255d14",
                                 r34_algorithm="1b6af267f66082b55410dfa90fae1bed8e3c3093",
                                 fixed_prior="corridor03_structure_C"))
        # A system service stays in system.slice when the last SSH login logs out.
        call("sudo", "-n", "systemd-run", "--unit="+UNIT, "--collect",
             "--uid=orangepi","--gid=orangepi", "--working-directory="+str(run),
             "--property=KillMode=mixed", "--property=SendSIGKILL=no",
             "--property=TimeoutStopSec=infinity","--property=UMask=0022",
             "--property=ReadOnlyPaths="+str(PRIOR)+" "+str(ROUND3),
             "--setenv=HOME=/home/orangepi", "--setenv=PYTHONDONTWRITEBYTECODE=1",
             sys.executable, "-u", HERE/"fieldctl.py","service",run, check=True)
        link = ROOT/".latest.next"
        link.unlink(missing_ok=True)
        link.symlink_to(run, target_is_directory=True)
        link.replace(ROOT/"latest")
    print(f"实验 {name} 版本 {git_sha[:12]}\n目录 {run}\n固定第三轮 C 先验，6 cm，2,021,150 点。\n"
          "正在启动，请在实验室起点保持静止。SSH 可断开。\n./status.sh   ./view.sh   ./stop.sh", flush=True)
    for _ in range(100):
        state = read(run/"lifecycle.json")
        if state.get("phase") in ("running","stopping","failed","stopped"):
            break
        time.sleep(1)
    return status(run)

def service(run):
    started = time.monotonic()
    children = {}
    reason = ""
    errors = []
    requested = False
    def request(sig, frame):
        nonlocal requested
        requested = True
    for sig in (signal.SIGTERM, signal.SIGINT):
        signal.signal(sig, request)
    def phase(name, **extra):
        save(run/"lifecycle.json",dict(phase=name,started_unix=wall,
             elapsed_s=round(time.monotonic()-started,2),pids={k:v.pid for k,v in children.items()},**extra))
    def stopping():
        return requested or (run/"stop.request").exists()
    def launch(key, script, *args):
        with (run/(key+".log")).open("ab",buffering=0) as log:
            children[key] = subprocess.Popen(["bash",str(HERE/script),*map(str,args)],cwd=run,
                                             stdout=log,stderr=subprocess.STDOUT)
        return children[key]
    def watch():
        for key, proc in children.items():
            if proc.poll() is not None:
                raise RuntimeError(f"{key} 意外退出，返回码 {proc.returncode}，见 {key}.log")
    def ready(file, seconds):
        deadline = time.monotonic()+seconds
        while not (run/file).exists():
            if stopping():
                raise InterruptedError
            watch()
            if time.monotonic()>deadline:
                raise RuntimeError(f"等待 {file} 超时")
            time.sleep(.25)
    wall = time.time()
    phase("starting")
    try:
        launch("observer","localize.sh","observe",run)
        ready("observer.ready",45)
        launch("localizer","localize.sh",run)
        ready("localizer.ready",90)
        front = launch("frontend","frontend.sh","run",run)
        launch("resources","localize.sh","resources",run,front.pid,children["localizer"].pid)
        ready("frontend.ready",330)
        phase("running")
        while not stopping():
            watch()
            if shutil.disk_usage(run).free <= STOP_RESERVE:
                reason = "NVMe 达到收尾预留空间"
                break
            time.sleep(1)
    except InterruptedError:
        pass
    except Exception as exc:
        errors.append(str(exc))
    finally:
        phase("stopping",errors=errors,reason=reason or "现场停止或启动收尾")
        front = children.get("frontend")
        if front is not None:
            (run/"frontend.stop").touch()
            if front.wait() != 0:
                errors.append("前端保存或硬件收尾失败，见 frontend/result.json 和 frontend.log")
            if not (run/"frontend/result.json").is_file():
                errors.append("缺少前端保存结果")
        for key in ("localizer","observer","resources"):
            p = children.get(key)
            if p is not None and p.poll() is None:
                p.send_signal(signal.SIGINT)
                code = p.wait()
                if key != "resources" and code not in (0,-signal.SIGINT):
                    errors.append(f"{key} 收尾返回 {code}")
        if front is not None and (run/"frontend.ready").exists():
            loc = read(run/"localization_status.json")
            if not loc.get("closed") or not loc.get("counts",{}).get("heartbeats"):
                errors.append("缺少已收尾的定位状态记录")
            for file in ("published_states.csv","global_trajectory.csv","localization.jsonl","system.jsonl"):
                if not (run/file).is_file() or (run/file).stat().st_size == 0:
                    errors.append("缺少诊断记录 "+file)
        phase("failed" if errors else "stopped", reason=reason or ("启动或运行失败" if errors else "已收到停止请求"),errors=errors)
    return int(bool(errors))

def latest():
    path=ROOT/"latest"
    if not path.is_dir():
        raise RuntimeError("暂无本候选的现场记录。设备连接后可执行 ./start.sh corridor05")
    run=path.resolve(strict=True)
    if run.parent!=ROOT:
        raise RuntimeError("latest 路径异常")
    return run

def fmt(value,digits=1):
    return "等待数据" if value is None else f"{value:.{digits}f}"

def resource_status(run):
    path = run/"system.jsonl"
    if not path.is_file():
        return
    with path.open("rb") as stream:
        stream.seek(max(0,path.stat().st_size-24000))
        lines=stream.read().splitlines()
    samples=[]
    for line in lines[-4:]:
        try:
            samples.append(json.loads(line))
        except ValueError:
            continue
    if len(samples)<2:
        return
    a,b=samples[-2:]
    ticks=b["cpu_ticks"]-a["cpu_ticks"]
    cpu=100*(1-(b["idle_ticks"]-a["idle_ticks"])/ticks) if ticks>0 else None
    print(f"资源（最近采样） CPU {fmt(cpu)}%  可用内存 {b['available_kib']/1048576:.2f} GiB  温度 {b['temp_c']:.1f}℃")

def status(run):
    meta = read(run/"run.json")
    state = read(run/"lifecycle.json")
    phase=state.get("phase","starting")
    elapsed=state.get("elapsed_s",0) if phase in ("stopped","failed") else max(0,time.time()-state.get("started_unix",time.time()))
    print(f"{meta.get('name')}  P1 + R3.4  {phase}  {elapsed/60:.1f} min\n{run}\n"
          f"先验 corridor03_structure_C   NVMe 剩余 {shutil.disk_usage(run).free/GIB:.2f} GiB",flush=True)
    bag=run/"raw_bag"
    if bag.is_dir():
        sizes=[p.stat().st_size for p in bag.glob("*.db3")]
        print(f"原始 Bag {len(sizes)} 片 / {sum(sizes)/GIB:.3f} GiB",flush=True)
    front=run/"frontend"
    live=read(front/"live.json")
    hz=live.get("p1_received_hz",{})
    maps=read(front/"map/status.json")
    print(f"P1 {read(front/'phase.json').get('phase','等待启动')}  最近窗口接收 Hz  雷达 {fmt(hz.get('lidar_rx'))} / IMU {fmt(hz.get('imu_rx'))} / 相机 {fmt(hz.get('image_rx'))}")
    print(f"已记录  轨迹 {maps.get('poses',0)} 条 / 几何 {maps.get('geometry_points',0)} 点 / 彩色 {maps.get('rgb_points',0)} 点")
    loc=public_status(run)
    validity="有效" if loc.get("localization_valid") else "无效"
    print(f"R3.4 {loc['state']}（{validity}） {loc.get('reason','')}  {loc.get('clock_status','')}")
    print(f"最近有效测量戳 {loc.get('last_valid_stamp_ns') or '无'}  测量年龄 {fmt(loc.get('measurement_age_s'),2)} s  通道 {loc.get('latest_channel') or '等待配准'}")
    print(f"累计有效 {fmt(loc.get('valid_percent'),2)}%  最长中断 {fmt(loc.get('longest_invalid_s'),2)} s  重获 {loc.get('recoveries',0)} 次  端到端P95 {fmt(loc.get('recent_end_to_end_p95_ms'))} ms")
    resource_status(run)
    if phase in ("stopped","failed"):
        saved=read(front/"result.json")
        print(f"结束原因 {state.get('reason','')}  前端保存 {saved.get('ok','未确认')}  导航许可 false")
    for msg in state.get("errors",[]):
        print(msg,file=sys.stderr)
    print("查询 ./status.sh    可视化 ./view.sh    停止 ./stop.sh")
    return int(phase=="failed")

def stop():
    with (ROOT/".start.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        run=latest()
        running=active()
        if running:
            (run/"stop.request").touch()
    if running:
        print("已请求收尾，当前 SSH 可断开。正在等待 Bag、地图和轨迹写完。",flush=True)
        while read(run/"lifecycle.json").get("phase") not in ("failed","stopped") and active():
            time.sleep(1)
    result=status(run)
    if read(run/"lifecycle.json").get("phase")!="stopped":
        print("未记录完整的正常停止，检查 lifecycle.json 和 frontend/result.json。",file=sys.stderr)
        return 1
    print("保存清单",run/"frontend/result.json")
    return result

def main():
    parser=argparse.ArgumentParser()
    sub=parser.add_subparsers(dest="action",required=True)
    s=sub.add_parser("start")
    s.add_argument("name",nargs="?",default="corridor05")
    s.add_argument("--minutes",type=float,default=30,help="用于空间评估，达到预留空间自动收尾")
    sub.add_parser("status")
    sub.add_parser("stop")
    r=sub.add_parser("service")
    r.add_argument("run",type=Path)
    args=parser.parse_args()
    if args.action=="start":
        return start(args.name,args.minutes)
    if args.action=="service":
        return service(args.run)
    return status(latest()) if args.action=="status" else stop()

if __name__=="__main__":
    try:
        sys.exit(main())
    except (RuntimeError,ValueError,OSError,subprocess.CalledProcessError) as exc:
        sys.exit(str(exc))
