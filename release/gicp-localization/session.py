"""Supervise the frozen field service and attach one release-local C1.1 stack."""
import argparse
import fcntl
import json
import os
from pathlib import Path
import re
import signal
import subprocess
import time

FIELD_RUNS = Path("/data/robot/maps/fast_livo2/field_r34")
SESSIONS = Path("/data/robot/navigation_dev/gicp_localization_v1/sessions")
FIELD_UNIT = "culvert-p1-r34-field.service"
UNIT = "culvert-gicp-localization-v1.service"
RUNNING = {"active", "activating", "deactivating", "reloading"}
HERE = Path(__file__).resolve().parent


def service_value(unit, prop):
    return subprocess.run(["systemctl", "show", unit, "-p", prop, "--value"],
                          text=True, capture_output=True).stdout.strip()


def active(unit):
    return service_value(unit, "ActiveState") in RUNNING


def read(path):
    if path.is_file():
        return json.loads(path.read_text())
    return {}


def save(path, record):
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(record, ensure_ascii=False, indent=2) + "\n")
    tmp.replace(path)


def find_field(label):
    matches = [p for p in FIELD_RUNS.glob(f"{label}_*") if p.is_dir() and not p.is_symlink()
               and read(p / "run.json").get("name") == label]
    if len(matches) > 1:
        raise RuntimeError("现场 RUN 标识重复")
    return next(iter(matches), None)


def stop_field(session):
    label = read(session / "request.json").get("field_label", "")
    if not re.fullmatch(r"[A-Za-z0-9][A-Za-z0-9_-]{0,31}-[A-Za-z0-9]{8}", label):
        return None
    with (FIELD_RUNS / ".start.lock").open("a") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        run = find_field(label)
        if run and service_value(FIELD_UNIT, "WorkingDirectory") == str(run):
            (run / "stop.request").touch()
    if run:
        while service_value(FIELD_UNIT, "WorkingDirectory") == str(run) and active(FIELD_UNIT):
            time.sleep(.5)
        return read(run / "lifecycle.json").get("phase")
    return None


def live(session, name, minutes, enable_nav):
    field = Path(os.environ["field"])
    continuous = Path(os.environ["continuous"])
    route_scripts = Path(os.environ["route_scripts"])
    label = f"{name}-{session.name.rsplit('-', 1)[1]}"
    minutes = float(minutes)
    if not 0 < minutes <= 120:
        raise ValueError("现场时长须在 0～120 分钟内")
    children = {}
    state = {"phase": "preflight", "field_run": None, "nav": "off",
             "planned_minutes": minutes, "motion_allowed": False}
    requested = False

    def stop_signal(_signo, _frame):
        nonlocal requested
        requested = True

    def publish(**values):
        state.update(values)
        save(session / "status.json", state)

    def launch(key, *command):
        with (session / (key + ".log")).open("ab", buffering=0) as log:
            child = subprocess.Popen([str(item) for item in command], stdout=log, stderr=subprocess.STDOUT)
        children[key] = child
        return child

    def running(*names):
        for key in names:
            if children[key].poll() is not None:
                raise RuntimeError(f"{key} 已退出，请查 {key}.log")

    def stop_children(names):
        selected = [children[name] for name in names if name in children]
        for child in selected:
            if child.poll() is None:
                child.send_signal(signal.SIGINT)
        for child in selected:
            try:
                child.wait(timeout=12)
            except subprocess.TimeoutExpired:
                child.terminate()
                child.wait(timeout=5)

    signal.signal(signal.SIGINT, stop_signal)
    signal.signal(signal.SIGTERM, stop_signal)
    os.environ["ROS_LOG_DIR"] = str(session / "roslog")
    save(session / "request.json", {
        "field_label": label, "name": name, "domain": 215, "mode": "live_test",
        "boot_id": Path("/proc/sys/kernel/random/boot_id").read_text().strip(),
        "start_monotonic_ns": time.monotonic_ns(), "start_wall_ns": time.time_ns()
    })
    publish()
    failed = False
    try:
        if active(FIELD_UNIT):
            raise RuntimeError("建图或历史现场服务正在运行，请由原入口停止")
        subprocess.run(["python3", HERE / "observe.py", "preflight"], check=True)
        if requested:
            return 0
        observer = launch("timing", "nice", "-n", "5", "python3", HERE / "observe.py", "record", session)
        for _ in range(100):
            if (session / "observer.ready").is_file():
                break
            if observer.poll() is not None or requested:
                raise RuntimeError("无法启动现场时序观察")
            time.sleep(.1)
        if not (session / "observer.ready").is_file():
            raise RuntimeError("现场时序观察启动超时")
        starter = launch("field-start", "bash", field / "start.sh", label, "--minutes", str(minutes))
        deadline = time.monotonic() + 35
        while not (run := find_field(label)):
            if starter.poll() is not None:
                raise RuntimeError("现场前端预检或启动失败，请查 field-start.log")
            if time.monotonic() > deadline:
                starter.terminate()
                starter.wait(timeout=5)
                raise TimeoutError("现场启动未分配 RUN")
            time.sleep(.2)
        started = time.monotonic()
        (session / "field-run").symlink_to(run)
        (run / "gicp_localization_v1").symlink_to(session)
        publish(phase="waiting_for_p1_gravity", field_run=str(run))
        shutdown_at = started + 60 * minutes
        gravity = run / "frontend/gravity_events.jsonl"
        deadline = min(shutdown_at, started + 330)
        while not (gravity.is_file() and gravity.stat().st_size):
            if requested:
                return 0
            if read(run / "lifecycle.json").get("phase") in {"failed", "stopped"}:
                raise RuntimeError("现场前端在 P1 重力初始化前已停止")
            if time.monotonic() >= deadline:
                raise TimeoutError("等待本次 P1 重力初始化超时")
            running("timing")
            time.sleep(.25)

        subprocess.run(["python3", continuous / "session_params.py", "live",
                        run / "frontend", session / "gravity.yaml"], check=True)
        launch("clock", "python3", continuous / "measurement_clock.py", field.parents[1])
        exe = Path(os.environ["c11"]) / "install/culvert_livo_adapter/lib/culvert_livo_adapter/culvert_continuous_localization_node"
        localizer = launch("c11", exe, "--ros-args", "--params-file", HERE / "live.yaml",
                           "--params-file", session / "gravity.yaml", "-p", "use_sim_time:=true")
        launch("resources", "python3", continuous / "resources.py", session / "c11-resources.csv",
               "--seconds", str(60 * minutes + 60), f"c11={localizer.pid}",
               f"measurement_clock={children['clock'].pid}", f"observer={observer.pid}")
        if enable_nav:
            publish(nav="starting")
            launch("obstacles", "python3", "-u", route_scripts / "livox_obstacles.py")
            launch("nav", "bash", HERE / "culvert-locate", "_nav", session)
        publish(phase="observing", nav="dry-run" if enable_nav else "off")

        while not requested and time.monotonic() < shutdown_at:
            phase = read(run / "lifecycle.json").get("phase")
            if phase == "failed":
                raise RuntimeError("现场原服务异常，详见 RUN 的 lifecycle.json")
            if phase in {"stopping", "stopped"}:
                break
            running("clock", "c11", "timing", "resources")
            if enable_nav and any(children[key].poll() is not None for key in ("nav", "obstacles")):
                stop_children(("nav", "obstacles"))
                enable_nav = False
                publish(nav="failed")
            time.sleep(.3)
    except (OSError, ValueError, RuntimeError, subprocess.CalledProcessError) as error:
        failed = True
        publish(error=str(error))
        print(error, flush=True)
    finally:
        publish(phase="stopping")
        try:
            stop_children(("nav", "obstacles"))
            # A startup process may still hold the field lock. Resolve its final RUN before stopping.
            phase = stop_field(session)
            stop_children(("field-start", "c11", "clock", "timing", "resources"))
            failed = failed or phase == "failed" or (state["field_run"] is not None and phase != "stopped")
            publish(field_exit=phase)
        finally:
            publish(phase="failed" if failed or "field_exit" not in state else "stopped")
    return int(failed)


def latest():
    link = SESSIONS / "latest"
    if not link.is_symlink():
        return None
    session = link.resolve(strict=True)
    if session.parent != SESSIONS:
        raise RuntimeError("会话路径异常")
    return session


def inspect(action, text):
    session = latest()
    unit_state = service_value(UNIT, "ActiveState") or "inactive"
    if action == "mark":
        if not session or unit_state != "active" or not text or len(text) > 240:
            raise ValueError("仅运行时可标记，标签限 1～240 字")
        with (session / "operator-marks.jsonl").open("a", encoding="utf-8") as stream:
            stream.write(json.dumps({"monotonic_ns": time.monotonic_ns(),
                                     "wall_ns": time.time_ns(), "text": text}, ensure_ascii=False) + "\n")
        return 0
    if action == "logs":
        if not session:
            raise RuntimeError("暂无本发行现场 RUN")
        return subprocess.call(["tail", "-n", "28", session / "console.log", session / "field-start.log"])
    state = read(session / "status.json") if session else {}
    print(json.dumps(dict(unit=unit_state, session=str(session) if session else None,
                          **state), ensure_ascii=False, indent=2))
    if state.get("field_run"):
        field_run = Path(state["field_run"])
        print(json.dumps(read(field_run / "lifecycle.json"), ensure_ascii=False))
        sample = read(session / "latest-localization.json")
        same_boot = read(session / "request.json").get("boot_id") == Path("/proc/sys/kernel/random/boot_id").read_text().strip()
        current = (unit_state == "active" and state.get("phase") == "observing" and same_boot
                   and 0 <= time.monotonic_ns() - sample.get("received_monotonic_ns", 0) < 1_000_000_000)
        if sample:
            print(json.dumps({"current": current, "last_c11_status": sample}, ensure_ascii=False))
        if action == "stop":
            print("原始 Bag", field_run / "raw_bag")
            print("前端保存结果", field_run / "frontend/result.json")
    if action == "stop":
        return int(unit_state in RUNNING or state.get("field_exit") == "failed")
    return int(state.get("phase") == "failed")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    for name in ("available", "status", "stop", "logs"):
        commands.add_parser(name)
    commands.add_parser("mark").add_argument("text")
    commands.add_parser("finalize").add_argument("session", type=Path)
    start = commands.add_parser("live")
    start.add_argument("session", type=Path)
    start.add_argument("name")
    start.add_argument("minutes")
    start.add_argument("nav", nargs="?", default="")
    args = parser.parse_args()
    if args.command == "available":
        if active(UNIT) or active(FIELD_UNIT):
            raise RuntimeError("已有定位或建图现场会话")
        return 0
    if args.command == "finalize":
        stop_field(args.session)
        return 0
    if args.command == "live":
        return live(args.session, args.name, args.minutes, args.nav == "nav")
    return inspect(args.command, getattr(args, "text", ""))


if __name__ == "__main__":
    raise SystemExit(main())
