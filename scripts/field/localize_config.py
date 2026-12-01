"""以第三轮 C 的首个 IMU 位姿、外参和固定先验生成 R3.4 实机参数。"""
import hashlib
import json
import sys
from pathlib import Path

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'scripts/r3'))
from frozen_match import matrix
from localization_io import se3

THIRD = Path('/data/robot/maps/fast_livo2/runs/corridor03_20261128T072245Z_tzunG9')
PRIOR = THIRD / 'full_z_5R7iGB/structure/trajectory_after.tum'
META = THIRD / '20261128T072648Z_c05694da93/keyframes/metadata.txt'
MAP = Path('/data/robot/navigation_dev/r3_20261129/map/manifest.json')
WORKSPACES = Path('/home/orangepi/culvert_navigation_ws')
ATLAS = WORKSPACES / 'r32_20261129/configs/corridor03_wall_axes.npz'
SERVER = WORKSPACES / 'r3_20261129/install/culvert_registration/lib/culvert_registration/registration_server'
PCD = MAP.parent / 'prior_xyz_006m.pcd'
SHA = {
    META: 'eaa9777143d7b540b50deb9be1ebdeb05f7b4dd5e50017aa9a54bfa5b6019180',
    PRIOR: '51e37f2e04c92d4fdeef92fc719ee52a653dd716445272f36d6bff16a6124dac',
    MAP: 'dda5cb173826f5fbaf560beedeb7ee0317436177d3e23a08fda55a19d0fd9fe9',
    PCD: 'fd40af24e478a4897cca398bb824c555cff79df2557f63dc39dae36634a25fc4',
    SERVER: '912f30512f2d6ebea6febd13583a5d37982b85e1b91cb5a9b28d9b60a9da8cad',
    ATLAS: 'f018182b8612428a29839f2fa139241486c8f71d8e6de3d5f1d8beb1913c0b2d',
}


def check(path):
    digest = hashlib.sha256()
    with path.open('rb') as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b''):
            digest.update(block)
    if digest.hexdigest() != SHA[path]:
        raise ValueError(f'资产摘要不符 {path}')


def build_entry():
    for path in (MAP, PRIOR, META):
        check(path)
    manifest = json.loads(MAP.read_text())
    meta = dict(line.split('=', 1) for line in META.read_text().splitlines())
    extrinsic = np.eye(4)
    extrinsic[:3, :3] = np.fromstring(meta['R_imu_lidar_row_major'], sep=',').reshape(3, 3)
    extrinsic[:3, 3] = np.fromstring(meta['t_imu_lidar_m'], sep=',')
    se3(extrinsic)
    row = np.loadtxt(PRIOR, max_rows=1)
    start = matrix(row[1:4], row[4:8])
    offset = start.copy()
    angle = np.deg2rad(8.)
    cos, sin = np.cos(angle), np.sin(angle)
    offset[:3, :3] = np.array([[cos, -sin, 0.], [sin, cos, 0.], [0., 0., 1.]]) @ start[:3, :3]
    offset[:3, 3] += [.5, -.2, 0.]
    entries = [dict(id=name, place_id='third_run_start_room', matrix=se3(pose @ extrinsic).tolist())
               for name, pose in [('c03_room_center', start), ('c03_room_offset', offset)]]
    return dict(map_id=manifest['id'], map_version=manifest['version'], map_sha256=manifest['sha256'],
                T_I_L=extrinsic.tolist(), entries=entries)


def save_or_verify(path, data):
    if path.exists():
        if path.read_text() != data:
            raise ValueError(f'本轮已有不同配置 {path}')
    else:
        with path.open('x') as file:
            file.write(data)


def prepare(directory):
    run = Path(directory).resolve(strict=True)
    spec = build_entry()
    for path in (ATLAS, SERVER, PCD):
        check(path)
    ros_entry = dict(map_id=spec['map_id'], version=spec['map_version'], sha256=spec['map_sha256'],
                     entries=spec['entries'], cue_id='c03-field-entrance')
    params = dict(use_sim_time=False, mode='A', backend='gicp', map_manifest=str(MAP),
                  prior_trajectory=str(PRIOR), prior_trajectory_sha=SHA[PRIOR], server_path=str(SERVER),
                  entry_priors_json=json.dumps(ros_entry), imu_from_lidar_json=json.dumps(spec['T_I_L']),
                  corridor_atlas=str(ATLAS), r33_enabled=True, r34_enabled=True, r34_parallel_search=True,
                  r34_window_s=1.65, threads=2, match_hz=3., radius=8., budget_ms=520., group_budget_ms=1150.,
                  max_stamp_age_s=.65, group_max_stamp_age_s=1.02, validity_s=1.05, publish_test_tf=False,
                  record_path=str(run / 'localization.jsonl'), ready_file=str(run / 'localizer.ready'),
                  save_inputs=False)
    save_or_verify(run / 'entry_used.json', json.dumps(spec, indent=2, allow_nan=False) + '\n')
    save_or_verify(run / 'localizer.yaml', yaml.safe_dump({'culvert_localization_r3': {'ros__parameters': params}}))
    save_or_verify(run / 'localization_assets.sha256', ''.join(f'{digest}  {path}\n' for path, digest in SHA.items()))


if __name__ == '__main__':
    prepare(sys.argv[1])
