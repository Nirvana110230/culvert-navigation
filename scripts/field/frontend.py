"""第五轮实机前端。所有可写路径都位于调用方分配的独立 RUN 下。"""
import argparse
import csv
from contextlib import ExitStack
import fcntl
import json
import os
from pathlib import Path
import platform
import resource
import shutil
import signal
import sqlite3
import subprocess
import sys
import time
import yaml

from frontend_topics import RAW, RECORDER

BASE = Path('/data/robot/livo_pgo_dev/candidate_z_20261128')
P1 = BASE.parent / 'visual_fusion_repair_20261130'
ELF = P1 / 'affine/fastlivo_mapping'
CONFIG = P1 / 'affine/runs/R4_P1/resolved.yaml'
CAMERA = P1 / 'camera/ordered/build/camera_sync'
RUNTIME = BASE / 'runtime'
HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(RUNTIME))
import hardware
from run_files import Children, digest, latest_csv_row, proc_identity, read_json, write_json
from session import Monitor, heartbeat

PINS = {
    ELF: 'bfa5d83f765c2319e85bdc69b905654a0e9f9fdd964ad6b363b593f1498a5ce5',
    CONFIG: '803f4b6445a6386c0af0fc9c1ee75792bdda0470bae34ecf05e710f22b0e1581',
    CAMERA: 'c83b006557c83dfae79566a2932ce2cf8b36595f5a71fcd747ab4dd2794cb6fe',
    hardware.DRIVER: '2789befd457f2b4de2cd1c6ecb75bdb69985acc40230d91f916f23a203645f55',
    BASE/'configs/sensors/MID360s.json': 'b640178f02cf8c62a3312617d84bed6c699a6ad38f52f336e7e03e5a36c635dc',
    BASE/'configs/sensors/driver.yaml': 'b120ba34003e3960bfe9d091eb23566a947857db3013c1bb80b7452bc42de4de',
    BASE/'configs/sensors/fastdds_camera.xml': '9481cea26b420b4ab57d5b15e19ae9b2df8fc1dc681ad5c3de269b8d072c78d5',
    BASE/'env.sh': '7ee3acfa5e9adea959f3808a09a4c57d98b63657bd0043a4ae5f2dbf1d7d6748',
    RUNTIME/'archive.py': 'f630e2616e578dd5ad8ad831d1b2a0d649b11588b42202eabbef0a61e759cb0f',
    RUNTIME/'hardware.py': '78d6c9e63b4cecae9622471a9c5f1d71a625bffbb01c942b472ec1b6418b2ef5',
    RUNTIME/'run_files.py': '133696a9e8cfc4cf249ed97a3a96d5aea68f4e49d5c13d55105d4d88fbf49df5',
    RUNTIME/'ros_input.py': 'ac9560882a1aec94785f797802933665c2279f03acd4aeb52d1d7c02b5f67578',
    RUNTIME/'session.py': '4c995edb5e129ad560fc34ebb426bcb30e9557579c7d9a5336ae601d751b3d18',
    RUNTIME/'map_store.py': '9302ef6a31f7913b867d21e5315aa1d97cc44d67d4261356c124c77acd38fc4f',
    RUNTIME/'gravity.py': '6ac64be20f5189788833fd589b25b6b4ffed85c50b194871b2b21f13c0094b79',
    RUNTIME/'gravity_export.py': 'b56c76bf8d451f42492b09135288e1518433c11d6ae20dd3a70727aac1c47853',
    RUNTIME/'sensors/cadence_gate.py': 'fe40b545a4a5bab59be789433810cc5e9ed05a05f54c071c4bf243040a877bd2',
    RUNTIME/'sensors/radar_device.py': 'e3e1e87c313ee1fe0537a6f1ec3d401e526c92048ef4c822cc0aa0807c79ecc6',
    RUNTIME/'sensors/radar_packets.py': '3d49b6b3038ac4764b5732fcdd282fae9faca210f83e1ea85253093033a388d6',
    RUNTIME/'sensors/observe_sync.py': '5f943de3fad15ac155925e1c673bb9906dd0d2ccd8080b1aeb8f55def1d4cfb8',
}
CORE = {
    'use_sim_time': False, 'imu.interval_deskew': True, 'imu.static_rate_update': True,
    'common.img_en': 1, 'common.lidar_en': 1, 'imu.imu_en': True,
    'common.img_topic': '/hik_camera/image_timeshare', 'common.lid_topic': '/livox/lidar',
    'common.imu_topic': '/livox/imu', 'time_offset.img_time_offset': .1,
    'time_offset.imu_time_offset': 0., 'time_offset.lidar_time_offset': 0.,
    'vio.exposure_estimate_en': False, 'uav.gravity_align_en': False,
}


def software():
    if (platform.machine(), platform.node()) != ('aarch64', 'orangepi5ultra'):
        raise ValueError('平台或主机不匹配')
    import pwd
    if pwd.getpwuid(os.getuid()).pw_name != 'orangepi' or os.getenv('ROS_DOMAIN_ID') != '215':
        raise ValueError('登录用户或 ROS 域不匹配')
    for path, expected in PINS.items():
        if digest(path) != expected:
            raise ValueError(f'文件指纹不匹配 {path}')
    params = yaml.safe_load(CONFIG.read_bytes())['/**']['ros__parameters']
    differences = [key for key, value in CORE.items() if params.get(key) != value]
    if differences:
        raise ValueError(f'现场参数不匹配 {differences}')
    for exe in (ELF, hardware.DRIVER, CAMERA):
        env = dict(os.environ)
        if exe == CAMERA:
            env['LD_LIBRARY_PATH'] = env['MVS_ROOT'] + '/lib/aarch64:' + env['LD_LIBRARY_PATH']
        output = subprocess.check_output(['ldd', exe], env=env, text=True)
        if 'not found' in output or not os.access(exe, os.X_OK):
            raise RuntimeError(f'不能加载 {exe}')
    if not shutil.which('ros2') or not Path('/data').is_mount():
        raise RuntimeError('缺少 ros2 或 /data 存储卷')
    return {'software_ready': True, 'domain': 215, 'pins': {str(k):v for k,v in PINS.items()},
            'core_parameters': CORE}


def device_checks():
    usb = []
    for device in Path('/sys/bus/usb/devices').iterdir():
        try:
            if [(device/p).read_text().strip() for p in ('idVendor', 'idProduct')] == ['2bdf','0001']:
                usb.append(device.name)
        except FileNotFoundError:
            pass
    reasons = []
    if len(usb) != 1:
        reasons.append(f'海康相机 USB 2bdf:0001 枚举数量为 {len(usb)}')
    for check in (hardware.preflight, lambda: hardware.require_free_pipeline(True)):
        try:
            check()
        except (OSError, RuntimeError, ValueError) as exc:
            reasons.append(str(exc))
    return {'hardware_ready': not reasons, 'camera_usb_ports': usb, 'errors': reasons}


def verify_data(root):
    bag = root/'raw_bag'
    out = root/'frontend'
    meta = yaml.safe_load((bag/'metadata.yaml').read_bytes())['rosbag2_bagfile_information']
    counts = {t['topic_metadata']['name']: t['message_count'] for t in meta['topics_with_message_count']}
    types = {t['topic_metadata']['name']: t['topic_metadata']['type'] for t in meta['topics_with_message_count']}
    if types != RAW or min(counts.values()) <= 0 or meta['storage_identifier'] != 'sqlite3':
        raise ValueError('原始七路类型、消息数或存储格式不符')
    shards = meta['relative_file_paths']
    if not shards or set(shards) != {p.name for p in bag.glob('*.db3')} or len(shards) != len(set(shards)):
        raise ValueError('Bag 分片与元数据不符')
    indexed = []
    for name in shards:
        path = bag/name
        if path.parent.resolve() != bag or path.is_symlink():
            raise ValueError(f'分片越界 {name}')
        with sqlite3.connect(path.as_uri()+'?mode=ro&immutable=1', uri=True) as db:
            indexed.append(db.execute('SELECT count(*) FROM messages').fetchone()[0])
    if sum(indexed) != sum(counts.values()) or sum(indexed) != meta['message_count']:
        raise ValueError('分片 SQLite 条数与 rosbag2 元数据不符')
    archive = read_json(out/'map/result.json')
    if archive.get('status') != 'complete' or not all(archive.get(k,0)>0 for k in ('poses','rgb_points','geometry_points')):
        raise ValueError('地图或轨迹未完整保存')
    if not all((out/'map'/f).is_file() for f in ('manifest.json','map_rgb.pcd','map_geometry.pcd','trajectory.tum')):
        raise ValueError('归档缺少地图、轨迹或清单')
    from gravity_export import validate_map
    checked_map = validate_map(out/'map')
    if checked_map['identity']['algorithm_sha256'] != PINS[ELF] or checked_map['identity']['resolved_sha256'] != PINS[CONFIG]:
        raise ValueError('重力地图清单中的 P1 或参数指纹不符')
    complete = read_json(out/'keyframes/complete.json')
    if complete.get('frames',0) < 1 or complete.get('state_samples',0) < 1:
        raise ValueError('关键帧未完整保存')
    with (out/'keyframes/index.csv').open() as stream:
        rows = 0
        for row in csv.DictReader(stream):
            for column in ('cloud','color_cloud'):
                if row[column] and not (out/'keyframes'/row[column]).is_file():
                    raise ValueError(f'缺少关键帧 {row[column]}')
            rows += 1
    if rows != complete['frames']:
        raise ValueError('关键帧数量与提交记录不符')
    with (out/'keyframes/states.csv').open('rb') as stream:
        if sum(1 for _ in stream)-1 != complete['state_samples']:
            raise ValueError('关键帧状态索引数量不符')
    return {'raw_topics':counts, 'shards':len(shards), 'indexed_messages':sum(indexed),
            'map':archive, 'map_sha_and_codec_verified':True, 'keyframes':complete}


def verify(root):
    data = verify_data(root)
    stopped = read_json(root/'frontend/sensors/session.json')
    if not stopped.get('radar_idle',{}).get('state_and_wire_check') or not stopped.get('camera',{}).get('settings_restored'):
        raise ValueError('雷达待机或相机参数恢复未证实')
    return data


def status(root):
    out = root/'frontend'
    map_state = read_json(out/'map/status.json')
    live = read_json(out/'live.json')
    phase = read_json(out/'phase.json').get('phase','not_started')
    if live:
        live['sample_age_s'] = round((time.time_ns()-live['host_ns'])*1e-9, 2)
        live['current'] = phase == 'running' and 0 <= live['sample_age_s'] <= 5
    return {'run':str(root),'ready':phase == 'running' and (root/'frontend.ready').is_file(),
            'phase':phase,
            'live':live, 'map_counts':{key:map_state.get(key) for key in ('rgb_points','geometry_points','poses')},
            'counts_source':'map/status.json: native records written by the P1 archive',
            'final':read_json(out/'result.json')}


class StopRequested(Exception):
    pass


def live(root, inputs, source_factory=hardware.Hardware, source_processes=('driver','camera')):
    if not root.is_dir() or not root.is_relative_to('/data/robot') or root.stat().st_dev != Path('/data').stat().st_dev:
        raise ValueError('现场 RUN 必须是 /data/robot 数据卷内新建的独立目录')
    out, bag = root/'frontend', root/'raw_bag'
    if any(p.exists() or p.is_symlink() for p in (out, bag, root/'frontend.ready', root/'frontend.stop')):
        raise FileExistsError('RUN 已含前端输出或停止标志')
    out.mkdir()
    for d in ('roslog','Log/result','map'):
        (out/d).mkdir(parents=True)
    children = Children(out)
    monitor = Monitor(out)
    requested, errors = [], []
    ready = False
    hardware_session = None
    stopped = {}
    service = {'run':str(root),'started_host_ns':time.time_ns()}
    def phase(name):
        write_json(out/'phase.json', {'phase':name,'host_ns':time.time_ns()})
    def check():
        if requested or (root/'frontend.stop').exists():
            raise StopRequested()
        monitor.sample(children.items)
    def wait(predicate, timeout, owned, label):
        deadline = time.monotonic() + timeout
        while True:
            check()
            children.require_alive(owned)
            if predicate():
                return
            if time.monotonic() >= deadline:
                raise TimeoutError(label)
            time.sleep(.12)
    def stop(name, timeout, interrupt=False):
        if name in children.items and 'returncode' not in children.records[name]:
            try:
                children.stop(name, timeout, interrupt_ok=interrupt)
            except Exception as exc:
                errors.append(f'{name}: {exc}')
    def probe(name, args, limit, owned):
        proc = children.start(name, [sys.executable, *args], env)
        wait(lambda:proc.poll() is not None, limit, owned, name)
        children.stop(name, 2)
    for sig in (signal.SIGINT, signal.SIGTERM):
        signal.signal(sig, lambda number,_: requested.append(signal.Signals(number).name))
    resource.setrlimit(resource.RLIMIT_CORE,(0,0))
    env = dict(os.environ, ROS_LOG_DIR=str(out/'roslog'), ROS_HOME=str(out/'roshome'),
               FAST_LIVO2_SESSION_ID=out.name, FAST_LIVO2_CONFIG_SHA256=PINS[CONFIG],
               FAST_LIVO2_ALGORITHM_SHA256=PINS[ELF], FAST_LIVO2_GRAVITY_DIR=str(out),
               FAST_LIVO_KEYFRAMES=str(out/'keyframes'), FAST_LIVO_DIAGNOSTICS_DIR=str(out/'diagnostics'),
               FAST_LIVO_STRICT_WINDOWS='1')
    evidence = {}
    try:
        phase('preparing')
        check()
        shutil.copyfile(CONFIG, out/'resolved.yaml')
        write_json(out/'parameters_manifest.json', {'run':str(out),'resolved_sha256':digest(out/'resolved.yaml'),
                   'sources':[{'path':str(CONFIG),'sha256':PINS[CONFIG]}]})
        write_json(out/'algorithm_identity.json', {'session_id':out.name,'executable':str(ELF),'sha256':PINS[ELF]})
        write_json(out/'preflight.json', inputs)
        # The archive checks its own gravity transform in TF. Its frame names
        # overlap the prior map's localization frames. Isolate its TF bus.
        archive_env = dict(env, PYTHONPATH=str(RUNTIME)+':'+env.get('PYTHONPATH',''))
        archive_code = ('import archive,sys; run=sys.argv.pop(1); '
                        'sys.exit(archive.main(run))')
        children.start('archive',[sys.executable,'-u','-c',archive_code,out,'--ros-args',
                       '-r','/tf:=/r34_frontend_archive/tf','-r','/tf_static:=/r34_frontend_archive/tf_static'],archive_env)
        wait((out/'map/ready').exists, 35, ['archive'], '地图归档订阅')
        # Match the existing IMU observer: startup can flush several hundred
        # 200 Hz messages while the recorder is handling an image callback.
        qos = {t:{'history':'keep_last','depth':2000 if t == '/livox/imu' else 12,
                  'reliability':'best_effort' if t.endswith('camera_info_timeshare') else 'reliable',
                  'durability':'volatile'} for t in RAW}
        (out/'recorder_qos.yaml').write_text(yaml.safe_dump(qos))
        children.start('bag',['ros2','bag','record','--node-name',RECORDER,'--storage','sqlite3',
                       '--output',bag,'--max-bag-size','536870912','--max-cache-size','104857600',
                       '--polling-interval','50','--include-unpublished-topics',
                       '--qos-profile-overrides-path',out/'recorder_qos.yaml',*RAW],env)
        owned = ['archive','bag']
        probe('subscriptions',[HERE/'frontend_topics.py','subscriptions',out/'bag_subscriptions.json'],27,owned)
        phase('starting_mapper')
        mapper = children.start('algorithm',['taskset','-c','4-7','nice','-n','5',ELF,'--ros-args',
                                '--disable-external-lib-logs','--params-file',out/'resolved.yaml'],env)
        owned += ['algorithm']
        probe('parameters',[RUNTIME/'ros_input.py','parameters',out],60,owned)
        actual = read_json(out/'active_parameters.json')['parameters']
        if any(actual.get(k) != v for k,v in CORE.items()):
            raise ValueError('实际 laserMapping 参数与现场合同不符')
        proc = Path('/proc',str(mapper.pid))
        cmdline = (proc/'cmdline').read_bytes().split(b'\0')
        if ((proc/'exe').resolve() != ELF or digest(proc/'exe') != PINS[ELF] or
                (proc/'cwd').resolve() != out or os.fsencode(out/'resolved.yaml') not in cmdline):
            raise ValueError('P1 进程身份、工作目录或参数快照不符')
        write_json(out/'algorithm_process.json',dict(proc_identity(mapper.pid), executable=str(ELF),
                   sha256=PINS[ELF], params_sha256=PINS[CONFIG], cwd=str(out)))
        phase('starting_sensors')
        hardware.CAMERA = CAMERA  # Select P1's verified ordered-frame guard in this process only.
        hardware_session = source_factory(out,children,env,out/'hardware_active.json')
        hardware_session.start(lambda p,t,n,l:wait(p,t,[*owned,*n],l))
        owned.extend(source_processes)
        probe('native',[HERE/'frontend_topics.py','native',out/'native_pairs.json'],82,owned)
        def fused():
            status = read_json(out/'map/status.json')
            row = latest_csv_row(out/'Log/processing.csv')
            return (status.get('gravity_ready') and status.get('tf_verified') and
                    all(status.get(k,0)>0 for k in ('poses','geometry_points','rgb_points')) and
                    int(row.get('visual_update_frames') or 0) >= 5 and
                    any(p.stat().st_size > 1048576 for p in bag.glob('*.db3')))
        wait(fused, 75, owned, '等待重力、有效 P1 视觉更新、地图轨迹与原始录包')
        ready = True
        write_json(root/'frontend.ready', {'host_ns':time.time_ns(),'native_pairs':'frontend/native_pairs.json'})
        phase('running')
        beat, changed = heartbeat(out), time.monotonic()
        previous = None
        while True:
            check()
            children.require_alive(owned)
            now = time.monotonic()
            current = heartbeat(out)
            if current != beat:
                beat, changed = current, now
            if now-changed > 25.:
                raise RuntimeError('连续 25 秒无 P1 处理进展')
            if previous is None or now-previous[0] >= 2.:
                row = latest_csv_row(out/'Log/processing.csv')
                totals = {k:int(row[k]) for k in ('lidar_rx','imu_rx','image_rx','frames') if k in row}
                source_wall = float(row.get('wall_s') or 0)
                if totals and previous and previous[1].keys() == totals.keys() and source_wall > previous[2]:
                    span = source_wall-previous[2]
                    hz = {k:(v-previous[1][k])/span for k,v in totals.items()}
                    write_json(out/'live.json', {'host_ns':time.time_ns(),'window_s':span,
                               'p1_received_hz':hz,'p1_counters':totals,'source':'Log/processing.csv'})
                previous = now, totals, source_wall
            time.sleep(.2)
    except StopRequested:
        if not ready:
            errors.append('就绪前停止')
    except Exception as exc:
        errors.append(str(exc))
    finally:
        # Allow hardware shutdown even when writing the data volume fails.
        try:
            phase('saving')
        except OSError as exc:
            errors.append(str(exc))
        for name in ('native','parameters','subscriptions'):
            stop(name,4,True)
        if hardware_session is not None:
            try:
                errors.extend(hardware_session.stop())
                stopped = hardware_session.result
            except Exception as exc:
                errors.append(str(exc))
        stop('bag',None,True)
        if 'algorithm' in children.items and children.items['algorithm'].poll() is None:
            start = quiet = time.monotonic()
            beat = heartbeat(out)
            while time.monotonic()-quiet < 3 and time.monotonic()-start < 25:
                time.sleep(.15)
                current = heartbeat(out)
                if current != beat:
                    beat, quiet = current, time.monotonic()
            if time.monotonic()-quiet < 3:
                errors.append('停止输入后 P1 未在 25 秒内排空')
        stop('algorithm',50)
        stop('archive',None)
        try:
            evidence = verify(root)
        except Exception as exc:
            errors.append(f'收尾核验 {exc}')
        errors.extend(str(e) for e in children.log_errors.values())
        service.update(ok=not errors, ready_reached=ready, signals=requested, errors=errors,
                       end_host_ns=time.time_ns(), sensors=stopped, evidence=evidence,
                       process_exit={k:v.poll() for k,v in children.items.items()})
        write_json(out/'result.json',service)
        phase('complete' if not errors else 'failed')
    return 0 if not errors else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('action',choices=['software','preflight','run','status','verify'])
    parser.add_argument('run',type=Path)
    args = parser.parse_args()
    root = args.run.resolve()
    if args.action == 'status':
        result = status(root)
    elif args.action == 'verify':
        result = verify(root)
    else:
        result = software()
        if args.action != 'software':
            result.update(device_checks())
            if not result['hardware_ready']:
                print(json.dumps(result,ensure_ascii=False))
                return 2
            if args.action == 'run':
                # Take the same advisory locks as the deployed real-device
                # launchers without writing their state or touching their runs.
                with ExitStack() as locks:
                    for lock_path in (BASE/'state/session.lock', Path('/home/orangepi/fast_livo2/state/session.lock')):
                        lock = locks.enter_context(lock_path.open('rb'))
                        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
                    hardware.require_free_pipeline(True)
                    return live(root,result)
    print(json.dumps(result,ensure_ascii=False))
    return 0


if __name__ == '__main__':
    try:
        sys.exit(main())
    except Exception as error:
        print(json.dumps({'ok':False,'error':str(error)},ensure_ascii=False),file=sys.stderr)
        sys.exit(1)
