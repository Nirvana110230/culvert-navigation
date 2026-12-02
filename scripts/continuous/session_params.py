"""Create a YAML overlay from a specific P1 initialization event or measured gravity record."""
import argparse
import json
import math
from pathlib import Path

import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('kind', choices=['live', 'replay'])
    parser.add_argument('source', type=Path)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if args.kind == 'live':
        root = args.source.resolve(strict=True)
        identity = json.loads((root / 'algorithm_identity.json').read_text())
        params = json.loads((root / 'parameters_manifest.json').read_text())
        with (root / 'gravity_events.jsonl').open() as stream:
            event = json.loads(stream.readline(8193))
            closed = stream.readline(8193)
        if (closed or event['event'] != 'initialized' or event['segment'] != 1 or
                event['source'] != 'ImuProcess::Process2/stat.gravity' or
                event['session_id'] != root.name or event['session_id'] != identity['session_id'] or
                event['executable'] != identity['executable'] or
                event['algorithm_sha256'] != identity['sha256'] or
                event['resolved_sha256'] != params['resolved_sha256'] or
                params['run'] != str(root)):
            raise ValueError('P1 gravity event must belong to an open, matching session')
        gravity = event['gravity_camera_init_m_s2']
    else:
        with args.source.open() as stream:
            gravity = json.load(stream)['transform']['gravity_camera_init_m_s2']
    if len(gravity) != 3 or not all(map(math.isfinite, gravity)) or not 8 < math.hypot(*gravity) < 11:
        raise ValueError('invalid P1 gravity vector')
    config = {'p1_world_gravity': gravity}
    if args.kind == 'replay':
        config.update(profile='replay', extrinsics_verified=False, enable_live_motion=False)
    with args.output.open('x') as stream:
        yaml.safe_dump({'culvert_continuous_localization': {'ros__parameters': config}}, stream)


if __name__ == '__main__':
    main()
