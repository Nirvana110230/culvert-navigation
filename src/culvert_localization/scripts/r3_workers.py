"""Bounded matching groups. One background thread owns all child process I/O."""
import hashlib
import json
from pathlib import Path
from tempfile import TemporaryDirectory
import time

import numpy as np

from localization_io import Server, map_request
from localization_state import MAP_KEYS, entries_for, identity


def write_scan(path, points):
    """一次请求组共享一份 float32 点阵，避免重复将每个坐标编码为 JSON。"""
    xyz = np.ascontiguousarray(points, dtype="<f4")
    n = len(xyz)
    header = (f"VERSION .7\nFIELDS x y z\nSIZE 4 4 4\nTYPE F F F\nCOUNT 1 1 1\n"
              f"WIDTH {n}\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\nPOINTS {n}\nDATA binary\n")
    with path.open("wb") as stream:
        stream.write(header.encode("ascii"))
        stream.write(memoryview(xyz).cast("B"))


def target_key(meta):
    return tuple(meta[k] for k in MAP_KEYS)


def matching_inputs(ctx, geometry, selected):
    predicted = {k: np.asarray(v) for k, v in ctx['predictions'].items()}
    history = ctx.get('submap_history')
    quality, historical = None, None
    if history:
        from r34_submap import build_submap
        built, held, quality = build_submap(history, ctx['stamp'], ctx['local'], selected)
        backup = ctx.get('submap_backup_history')
        if built is None and backup:
            built, held, quality = build_submap(backup, ctx['stamp'], ctx['local'], selected)
        if built is not None:
            train, historical = built
            quality['odometry_chain'] = ctx['submap_chain']
            if ctx['search']:
                tracked = ctx['submap_predictions']
                checked = geometry.seeds({**tracked, **predicted}, train, ctx['submap_global'])
                if not ctx['submap_global'] and len(tracked) > 1:
                    from place_evidence import pose_separated
                    retained = list(tracked.values())
                    checked = retained + [pose for pose in checked if all(
                        pose_separated(pose, peer) for peer in retained)]
            else:
                checked = list(predicted.values())
            return train, held, historical, quality, checked
    train, held = geometry.split(selected)
    checked = (geometry.seeds(predicted, train, ctx['global_search']) if ctx['search'] else
               list(predicted.values()))
    return train, held, historical, quality, checked


def entry_configuration(primary_file, text):
    primary = map_request(primary_file)
    if not text:
        raise ValueError('no_entry_prior')
    obj = json.loads(text)
    if (not isinstance(obj, dict) or (obj.get('map_id'), obj.get('version'), obj.get('sha256')) !=
            (primary['id'], primary['version'], primary['sha256'])):
        raise ValueError('entry_map_mismatch')
    cue = obj.get('cue_id')
    if not isinstance(cue, str) or not 0 < len(cue.strip()) <= 100:
        raise ValueError('need_cue_id')
    rows = obj.get('entries')
    if not isinstance(rows, list) or not 1 <= len(rows) <= 8:
        raise ValueError('need_1_to_8_entry_priors')
    maps = {target_key(primary): primary}
    configured = []
    for item in rows:
        if not isinstance(item, dict):
            raise ValueError('invalid_entry')
        row = {k: item[k] for k in ('id', 'place_id', 'matrix', 'T_map_target', 'axis_yaw_deg') if k in item}
        target = primary
        if 'map_manifest' in item:
            target = map_request(Path(primary_file).parent / item['map_manifest'])
            if item.get('target') != {k: target[k] for k in MAP_KEYS}:
                raise ValueError('external_entry_map_mismatch')
            maps[target_key(target)] = target
        row['target_key'] = target_key(target)
        row['binding'] = identity(target, 1)
        configured.append(row)
    if len(maps) > 3:
        raise ValueError('at_most_three_target_maps')
    entries_for(identity(primary, 1), configured)
    return dict(primary=primary, maps=maps, entries=configured, cue_id=cue)


class Deadline:
    def __init__(self, abort, limit):
        self.abort, self.limit = abort, limit

    def is_set(self):
        return self.abort.is_set() or time.monotonic() >= self.limit


class MapWorkers:
    def __init__(self, binary, restartable=False):
        self.binary = binary
        self.restartable = restartable
        self.sessions = {}
        self.generations = {}
        self.native_generations = {}

    def close(self):
        for worker in self.sessions.values():
            worker.close()
        self.sessions.clear()
        self.native_generations.clear()

    def load(self, plan, abort, limit, rebuild=False):
        if rebuild:
            self.close()
        # Reuse a live worker for the same target so its generation advances on reload.
        for key in list(self.sessions):
            if key not in plan['maps']:
                self.sessions.pop(key).close()
        loaded = {}
        for key, meta in plan['maps'].items():
            if key not in self.sessions:
                self.sessions[key] = Server(self.binary)
            worker = self.sessions[key]
            worker.kill_on_failure = self.restartable
            worker.cancelled = Deadline(abort, limit)
            reply = worker.transact(meta)
            if not (reply.get('ok') is True and type(reply.get('generation')) is int and reply['generation'] > 0 and
                    all(reply.get('map', {}).get(k) == meta[k] for k in (*MAP_KEYS, 'units', 'gravity', 'origin'))):
                raise ValueError('map_load_failed_' + str(reply.get('reason', 'invalid_load_reply')))
            native = reply['generation']
            exposed = self.generations.get(key, 0) + 1 if self.restartable else native
            self.generations[key] = exposed
            self.native_generations[key] = native
            loaded[key] = identity(meta, exposed)
        return loaded

    def match(self, ctx, abort):
        selected = ctx['points']
        fingerprint = hashlib.sha256(np.ascontiguousarray(selected).view(np.uint8)).hexdigest()
        if ctx['path']:
            with ctx['path'].open('xb') as fp:
                np.savez(fp, points=selected, local=ctx['local'], initial=next(iter(ctx['predictions'].values())),
                         predictions_json=json.dumps(ctx['predictions']), source_frame=ctx['source_frame'],
                         stamp_ns=ctx['stamp'], generation=ctx['primary']['generation'],
                         scan_fingerprint=fingerprint, **{'map_'+k: ctx['primary'][k] for k in MAP_KEYS})
        geometry = ctx.get('geometry')
        evidence = None
        started = time.monotonic()
        if geometry:
            train, held, historical, quality, checked = matching_inputs(ctx, geometry, selected)
            evidence = dict(solved={f'pose_{i}': pose.tolist() for i, pose in enumerate(checked[:2])},
                            competitors=checked, verified={}, submap=quality,
                            channel='submap' if historical is not None else 'single')
            if historical is not None:
                evidence['competitors'] = [*checked, *ctx['submap_predictions'].values()]
            ctx = dict(ctx, predictions=evidence['solved'], points=train,
                       bindings={name: ctx['primary'] for name in evidence['solved']})
        prepared = time.monotonic()
        # The worker finishes reading before replying. Each live group owns its file.
        with TemporaryDirectory(prefix="culvert_r3_scan_", dir="/dev/shm") as directory:
            scan = Path(directory)/"source.pcd"
            write_scan(scan, ctx['points'])
            replies = self._match_candidates(ctx, abort, scan)
        if geometry:
            solved = time.monotonic()
            from corridor_geometry import local_axis
            accepted = {name: np.asarray(r['T_target_source']) for name, r in replies.items() if r.get('accepted')}
            for name, pose in accepted.items():
                info = np.asarray(replies[name]['quality']['H_xy_scaled_yaw'])
                seed = np.asarray(evidence['solved'][name])
                direction = local_axis(info, seed, ctx['atlas'])['target_axis_deg']
                peers = [p for k, p in accepted.items() if k != name] + evidence['competitors']
                # Nearby coarse starts belong to the same basin as a solved
                # pose. Compare them only if they remain spatially distinct.
                evidence['verified'][name] = geometry.verify(held, pose, peers, direction,
                    tracking_seed=seed if not ctx['search'] else None)
                if historical is not None:
                    earlier = geometry.verify(historical, pose, peers, direction)
                    evidence['verified'][name].update({k.replace('held_', 'history_', 1): v
                                                       for k, v in earlier.items()})
            del evidence['competitors']
            evidence['timing_ms'] = dict(search_and_split=1000*(prepared-started),
                                        worker_rpc=1000*(solved-prepared),
                                        heldout=1000*(time.monotonic()-solved))
            return replies, fingerprint, evidence
        return replies, fingerprint

    def _match_candidates(self, ctx, abort, scan):
        replies = {}
        for name, prediction in ctx['predictions'].items():
            remaining = (ctx['deadline']-time.monotonic())*1000.
            if remaining < 1. or abort.is_set():
                break
            binding = ctx['bindings'][name]
            key = target_key(binding)
            worker = self.sessions[key]
            native = self.native_generations[key]
            # Let normal marginal overruns finish and discard the group at its actual deadline.
            # A wedged child also has a hard I/O deadline. Reload is then required.
            worker.cancelled = Deadline(abort, ctx['watchdog'])
            req = dict(op='match', backend=ctx['backend'], threads=ctx['threads'], radius=ctx['radius'],
                       budget_ms=min(ctx['budget_ms'], remaining), stamp_ns=ctx['stamp'], scan_id=str(ctx['stamp']),
                       local=ctx['local'].tolist(), initial=prediction, scan_path=str(scan), source_frame=ctx['source_frame'],
                       generation=native, map_id=binding['id'], version=binding['version'],
                       sha256=binding['sha256'], target_frame=binding['frame'])
            reply = worker.transact(req)
            if self.restartable:
                if reply.get('generation') != native:
                    raise RuntimeError('worker_generation_mismatch')
                reply['native_generation'] = native
                reply['generation'] = binding['generation']
            replies[name] = reply
        return replies
