"""Pack evaluation inputs and a few original P1 scans from a completed board run."""
from argparse import ArgumentParser
import csv
import json
from pathlib import Path
import tarfile

REQUIRED = (
    'completed', 'r34_revision.txt', 'r33_identity.txt', 'sha256.txt',
    'runtime_identity.json', 'slice.json', 'entry_used.json', 'replay.json',
    'playback.log', 'playback_start_wall.txt', 'playback_end_wall.txt',
    'frontend_identity.txt', 'frontend_ldd.txt', 'original_live_parameters.yaml', 'resolved.yaml',
    'active_parameters.json', 'localizer.yaml', 'localization.jsonl',
    'published_states.csv', 'source_states.csv', 'worker_player.csv', 'system.jsonl',
    'observer.log', 'joint_node.log',
    'frontend_capture.json', 'frontend_summary.json', 'freeze_verification.json',
    'freeze/frames.csv', 'freeze/SHA256SUMS', 'Log/input_counters.json',
)


def collect(run, out, audits):
    missing = [name for name in REQUIRED if not (run/name).is_file()]
    if missing:
        raise ValueError(f'incomplete run: {missing}')
    with (run/'freeze/frames.csv').open() as stream:
        frames = list(csv.DictReader(stream))
    chosen = {}
    for stamp in audits:
        near = min(frames, key=lambda row: abs(stamp-int(row['stamp_ns'])))
        lag = int(near['stamp_ns'])-stamp
        if abs(lag) > 350_000_000:
            raise ValueError(f'no frozen source scan within 350 ms of {stamp}')
        path = Path(near['pcd'])
        if path.parts[0] != 'scans' or len(path.parts) != 2 or path.suffix != '.pcd':
            raise ValueError('unexpected frozen source path')
        chosen[stamp] = dict(path=(Path('freeze')/path).as_posix(), delay_ns=lag)
    with tarfile.open(out, 'x:gz', compresslevel=3) as archive:
        for name in dict.fromkeys([*REQUIRED, *(q['path'] for q in chosen.values())]):
            archive.add(run/name, arcname=name, recursive=False)
    print(json.dumps(dict(run=str(run), archive=str(out), bytes=out.stat().st_size, scans=chosen), indent=2))


if __name__ == '__main__':
    parser = ArgumentParser(description=__doc__)
    parser.add_argument('run', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--scan', type=int, action='append', default=[])
    args = parser.parse_args()
    collect(args.run, args.output, args.scan)
