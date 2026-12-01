"""R3 scan-to-map decisions shared by the ROS node and fixed-input replay."""
import math
from collections import deque
from dataclasses import dataclass

import numpy as np

from localization_io import se3
from corridor_geometry import local_axis


NS = 10**9
MAP_KEYS = ('id', 'version', 'sha256', 'frame')
INCOMPLETE = {'time_budget', 'stale_result', 'worker_failure', 'match_timeout',
              'group_budget', 'worker_unavailable', 'stale_generation'}


@dataclass(frozen=True)
class Gates:
    confirm_frames: int = 3
    recovery_frames: int = 4
    failure_limit: int = 3
    confirmation_window_s: float = 3.0
    validity_s: float = 1.25
    lost_s: float = 2.5
    max_age_s: float = .75
    group_max_age_s: float = 1.10
    max_future_s: float = .10
    distinct_m: float = .75
    distinct_deg: float = 12.
    ambiguity_rmse_m: float = .025
    ambiguity_overlap: float = .08
    seed_shift_m: float = .45
    seed_angle_deg: float = 12.
    step_floor_m: float = .05
    step_rate_mps: float = .30
    step_cap_m: float = .22
    angle_floor_deg: float = 2.
    angle_rate_dps: float = 8.
    angle_cap_deg: float = 7.
    local_speed_mps: float = 3.
    local_rotation_dps: float = 120.
    min_direction_ratio: float = .015
    identity_limit_m: float = 1.20
    recovery_inlier_ratio: float = .80
    recovery_rmse_m: float = .10
    sequence_step_m: float = .14
    sequence_span_m: float = .18
    recovery_pair_gap_s: float = .85
    entry_wait_radius_m: float = .60
    entry_wait_angle_deg: float = 25.

    def __post_init__(self):
        for key, value in vars(self).items():
            if not math.isfinite(value) or value < 0:
                raise ValueError('invalid_gate_' + key)
        if (not all(type(v) is int and 2 <= v <= 32 for v in
                    (self.confirm_frames, self.recovery_frames, self.failure_limit)) or
                not 0 < self.validity_s < self.lost_s or self.max_age_s <= 0 or self.group_max_age_s <= 0 or
                self.confirmation_window_s <= 0 or not 0 < self.min_direction_ratio < 1 or
                not 0 < self.step_floor_m <= self.step_cap_m or
                not 0 < self.angle_floor_deg <= self.angle_cap_deg or
                not 0 < self.recovery_pair_gap_s < self.confirmation_window_s or
                not self.step_cap_m < self.seed_shift_m <= self.identity_limit_m or
                not 0 < self.recovery_inlier_ratio <= 1 or self.recovery_rmse_m <= 0 or
                not 0 < self.sequence_step_m <= self.sequence_span_m or
                self.seed_shift_m <= 0 or self.seed_angle_deg <= 0):
            raise ValueError('invalid_gate_bounds')


def identity(meta, generation):
    if not isinstance(meta, dict) or type(generation) is not int or generation < 1:
        raise ValueError('invalid_map_binding')
    binding = {key: meta.get(key) for key in MAP_KEYS}
    if not all(isinstance(v, str) and v.strip() for v in binding.values()):
        raise ValueError('invalid_map_binding')
    binding['generation'] = generation
    return binding


def delta(a, b):
    angle = np.clip((np.trace(a[:3, :3].T @ b[:3, :3])-1.)/2., -1., 1.)
    return float(np.linalg.norm(a[:3, 3]-b[:3, 3])), math.degrees(math.acos(angle))


def entries_for(binding, rows):
    if not isinstance(rows, list) or not 1 <= len(rows) <= 8:
        raise ValueError('need_1_to_8_entry_priors')
    entries = {}
    for row in rows:
        if not isinstance(row, dict):
            raise ValueError('invalid_entry')
        name, place = row.get('id'), row.get('place_id')
        if not all(isinstance(k, str) and 0 < len(k.strip()) <= 100 for k in (name, place)) or name in entries:
            raise ValueError('invalid_or_duplicate_entry_id')
        target = row.get('binding', binding)
        target = identity(target, target.get('generation') if isinstance(target, dict) else None)
        if target != binding and 'T_map_target' not in row:
            raise ValueError('missing_survey_transform')
        reference = se3(row.get('T_map_target', np.eye(4)))
        if target == binding and not np.allclose(reference, np.eye(4), rtol=0, atol=1e-6):
            raise ValueError('primary_frame_must_be_identity')
        # The worker's planar information is in target XY and scaled yaw.
        if not np.allclose(reference[:3, 2], [0., 0., 1.], atol=1e-5, rtol=0):
            raise ValueError('incompatible_planar_axes')
        heading = float(row.get('axis_yaw_deg', 0.))
        if not math.isfinite(heading):
            raise ValueError('invalid_corridor_axis')
        entries[name] = dict(place=place, seed=se3(row['matrix']).copy(), target=target,
                             reference=reference.copy(), heading=heading)
    return entries


def directional_quality(reply, entry, gates, predicted=None, atlas=None):
    """Marginal precision in corridor axes, normalized by the largest eigenvalue."""
    q = reply['quality']
    info = np.asarray(q['H_xy_scaled_yaw'], dtype=float)
    if (info.shape != (3, 3) or not np.isfinite(info).all() or
            not np.allclose(info, info.T, rtol=0, atol=1e-7)):
        raise ValueError('invalid_planar_information')
    values, vectors = np.linalg.eigh(info)
    if values[0] < -1e-8:
        raise ValueError('invalid_planar_information')
    transform = entry['reference']
    geometry = local_axis(info, predicted if predicted is not None else entry['seed'], atlas)
    theta = math.radians(geometry['target_axis_deg'])
    c, s = math.cos(theta), math.sin(theta)
    axes = {'longitudinal': [c, s, 0.], 'lateral': [-s, c, 0.], 'yaw': [0., 0., 1.]}
    ratios = {}
    for axis, unit in axes.items():
        coordinates = vectors.T @ unit
        if values[-1] <= 1e-12 or np.any((values <= 1e-12) & (abs(coordinates) > 1e-6)):
            ratios[axis] = 0.
        else:
            variance = float(np.sum(coordinates**2 / np.maximum(values, 1e-12)))
            ratios[axis] = 1. / (values[-1] * variance)
    return dict(marginal_ratio=ratios, weak_axes=[k for k, v in ratios.items() if v < gates.min_direction_ratio],
                weak_direction_target_xy_scaled_yaw=vectors[:, 0].tolist(),
                axis_yaw_in_map_deg=math.degrees(theta+math.atan2(transform[1,0],transform[0,0])),
                scale_m=q.get('scale_m'), **geometry)


def select_place(rows, gates):
    """One representative per mutually close set with the same physical place ID."""
    rows = sorted(rows, key=lambda c: (c['rmse'], -c['inlier_ratio'], c['id']))
    groups = []
    for row in rows:
        for group in groups:
            if row['place_id'] == group[0]['place_id'] and all(
                    all(v < limit for v, limit in zip(delta(row['pose'], other['pose']),
                                                       (gates.distinct_m, gates.distinct_deg))) for other in group):
                group.append(row)
                break
        else:
            groups.append([row])
    first = groups[0][0]
    # A competitor is excluded only when some member of the leading group clearly
    # dominates it in at least one metric without losing the other beyond tolerance.
    def better(a, b):
        dr, do = b['rmse']-a['rmse'], a['inlier_ratio']-b['inlier_ratio']
        return (dr >= -gates.ambiguity_rmse_m and do >= -gates.ambiguity_overlap and
                (dr > gates.ambiguity_rmse_m or do > gates.ambiguity_overlap))
    winners = [group for group in groups if all(
        all(any(better(a, b) for a in group) for b in other) for other in groups if other is not group)]
    labels = [[r['id'] for r in g] for g in groups]
    return (winners[0][0], labels, '') if len(winners) == 1 else (first, labels, 'ambiguous_places')


class LocalizationState:
    def __init__(self, gates=None):
        self.g = gates or Gates()
        self.atlas = None
        self.reset('waiting_for_map')

    def reset(self, reason):
        self.state, self.reason = 'UNINITIALIZED', reason
        self.binding, self.entries = None, {}
        self.source, self.backend, self.cue = '', '', ''
        self.anchor = self.trusted = self.trial = None
        self.last_trusted = self.cue_origin = None
        self.entry_intact = True
        self.auto_eligible = self.auto_recovery = False
        self.sequence_origin = None
        self.confirm_start_wall = self.confirm_last_wall = None
        self.motion = deque(maxlen=256)
        self.candidate = None
        self.groups, self.quality = [], []
        self.last_seen = self.last_valid = self.sequence_start = self.last_clock = self.quality_stamp = 0
        self.last_wall = None
        self.begin_stamp = self.begin_wall = self.valid_wall = None
        self.recent_ids = deque(maxlen=256)
        self.recent_fingerprints = deque(maxlen=256)
        self.failures = self.votes = 0
        self.rollback = False

    def bind(self, meta, generation, entries, source_frame, backend, cue_id='initial'):
        self.reset('waiting_for_entry')
        self.binding = identity(meta, generation)
        if not source_frame or backend not in ('icp', 'gicp'):
            raise ValueError('invalid_source_or_backend')
        self.source, self.backend = source_frame, backend
        self.entries = entries_for(self.binding, entries)
        self.cue = cue_id
        self.reason = 'waiting_for_measurement'

    def recover(self, entries, cue_id, now_ns=None, wall_s=None):
        if self.state != 'LOST' or not self.binding or self.rollback:
            raise ValueError('recovery_requires_lost_state')
        if not isinstance(cue_id, str) or not cue_id.strip() or cue_id == self.cue:
            raise ValueError('fresh_cue_id_required')
        self.entries = entries_for(self.binding, entries)
        self.cue, self.state, self.reason = cue_id, 'RECOVERING', 'new_entry_cue'
        self.anchor = self.trusted = None
        self.cue_origin = None
        self.entry_intact, self.auto_eligible, self.auto_recovery = True, False, False
        self._clear_trial()
        self.candidate, self.quality, self.groups = None, [], []
        self.begin_stamp, self.begin_wall = now_ns, wall_s
        self.failures = 0

    def required_ids(self):
        if self.state == 'TRACKING' and self.trusted:
            return [self.trusted['id']]
        if (self.state == 'LOST' and not self.auto_eligible) or self.rollback:
            return []
        return list(self.entries)

    def result_max_age(self, search_group):
        limit = self.g.group_max_age_s if search_group else self.g.max_age_s
        return min(limit,self.g.validity_s)

    def note_pair(self, stamp_ns, local, wall_s):
        """Every valid, exact local pose/scan pair, also between scheduled matches."""
        if (not self.entries or self.rollback or type(stamp_ns) is not int or stamp_ns <= 0 or
                (self.motion and stamp_ns <= self.motion[-1]['stamp'])):
            return
        local = se3(local)
        sample = dict(stamp=stamp_ns, wall=wall_s, local=local.copy(), path=0., turn=0., chain=0)
        if self.motion:
            prev = self.motion[-1]
            dt = (stamp_ns-prev['stamp'])/NS
            meters, angle = delta(prev['local'], local)
            gap = max(dt, wall_s-prev['wall']) > self.g.recovery_pair_gap_s
            jump = meters > .10+self.g.local_speed_mps*dt or angle > 5.+self.g.local_rotation_dps*dt
            sample.update(path=prev['path']+meters, turn=prev['turn']+angle, chain=prev['chain']+int(gap or jump))
            if gap or jump:
                self.entry_intact = self.auto_eligible = False
                if self.last_trusted and (self.trusted or self.auto_recovery or self.state == 'LOST'):
                    self._lose('implausible_local_motion' if jump else 'odometry_gap')
        self.motion.append(sample)
        if self.cue_origin is None and self.state != 'LOST':
            self.cue_origin = local.copy()
            # An explicit cue belongs to this pair even if it followed a previous session gap.
            self.entry_intact = True
        if self.cue_origin is not None:
            d, a = delta(self.cue_origin, local)
            if d > self.g.entry_wait_radius_m or a > self.g.entry_wait_angle_deg:
                self.entry_intact = False

    def _at_stamp(self, stamp):
        if stamp is None:
            return None
        return next((s for s in reversed(self.motion) if s['stamp']==stamp),None)

    def predictions(self, local):
        local = se3(local)
        if not self.required_ids():
            return {}
        if self.anchor is None:
            self.anchor = np.linalg.inv(local)
        predictions = {}
        support = self.trusted or (self.last_trusted if self.auto_eligible else None)
        for name in self.required_ids():
            e = self.entries[name]
            prediction = e['seed'] @ self.anchor @ local
            if support and e['place'] == support['place_id']:
                common = support['correction'] @ local
                if name != support['id']:
                    # Retain each same-place search seed's original relative offset.
                    # Identical aliases on surveyed maps reduce to an identity offset.
                    rep = self.entries[support['id']]
                    offset = np.linalg.inv(rep['reference'] @ rep['seed']) @ e['reference'] @ e['seed']
                    common = common @ offset
                prediction = np.linalg.inv(e['reference']) @ common
            predictions[name] = prediction
        return predictions

    def _clear_trial(self):
        self.trial = None
        self.votes = self.sequence_start = 0
        self.sequence_origin = None
        self.confirm_start_wall = self.confirm_last_wall = None

    def _lose(self, reason):
        unsafe = {'implausible_local_motion','odometry_gap','input_stopped','clock_rollback_restart_required',
                  'worker_requires_reload','result_identity_mismatch'}
        self.auto_eligible = bool((self.trusted or self.auto_eligible) and self.last_trusted and reason not in unsafe)
        self.auto_recovery = False
        self.state, self.reason = 'LOST', reason
        self.trusted, self.candidate = None, None
        self._clear_trial()

    def invalidate(self, reason):
        self._lose(reason)
        self.auto_eligible = False

    def invalidate_clock(self, reason='clock_rollback_restart_required'):
        self.rollback = True
        self.invalidate(reason)

    def reject(self, reason):
        """A whole frame group failed, after transport/age validation."""
        self._clear_trial()
        self.candidate = None
        if self.state == 'UNINITIALIZED' or (self.state == 'LOST' and not self.auto_eligible):
            return
        self.reason = reason
        self.failures += 1
        retryable = (reason.startswith('weak_') or 'not_converged' in reason or reason in
                     ('high_rmse','low_overlap','low_coverage','insufficient_submap','insufficient_points',
                      'insufficient_source','entry_or_prediction_innovation','excessive_correction',
                      'match_timeout','queue_time_budget','incomplete_candidate_group','local_motion_disagreement'))
        waiting_at_entry = (self.state == 'INITIALIZING' and self.entry_intact and
                            self.cue_origin is not None and retryable)
        if reason == 'ambiguous_places' and self.last_trusted:
            self._lose(reason)
        elif self.failures >= self.g.failure_limit and not waiting_at_entry:
            self._lose(reason)
        elif self.state == 'TRACKING':
            self.state = 'DEGRADED'

    def no_result(self, reason, stamp=0):
        self.groups, self.quality, self.quality_stamp = [], [], stamp
        self.reject(reason)

    def tick(self, now_ns, wall_s, stream_ok=True, pending_stamp=None):
        if self.last_clock and now_ns < self.last_clock:
            self.invalidate_clock()
        self.last_clock, self.last_wall = now_ns, wall_s
        if self.rollback or self.state == 'LOST' or not self.entries:
            return self.snapshot()
        if self.trial and (not stream_ok or
                max((now_ns-self.sequence_start)/NS,wall_s-self.confirm_start_wall) > self.g.confirmation_window_s or
                wall_s-self.confirm_last_wall > self.g.validity_s):
            self._clear_trial()
        if self.state == 'UNINITIALIZED' and now_ns > 0 and stream_ok:
            self.state, self.reason = 'INITIALIZING', 'waiting_for_scan'
        if self.begin_stamp is None or self.begin_wall is None:
            return self.snapshot()
        ref_ns, ref_wall = self.begin_stamp, self.begin_wall
        if self.trusted:
            ref_ns, ref_wall = self.last_valid, self.valid_wall
        age = max((now_ns-ref_ns)/NS, wall_s-ref_wall)
        waiting_at_entry = self.state == 'INITIALIZING' and self.entry_intact and self.cue_origin is not None and stream_ok
        confirming = self.trial is not None and stream_ok
        if age > self.g.lost_s and not waiting_at_entry and not confirming:
            self._lose('observation_expired' if stream_ok else 'input_stopped')
        elif not stream_ok or (age > self.g.validity_s and self.state == 'TRACKING'):
            if self.state == 'TRACKING':
                self.state = 'DEGRADED'
            if not stream_ok or self.reason != 'confirming':
                self.reason = 'input_stopped' if not stream_ok else 'observation_aging'
                self._clear_trial()
                self.candidate = None
        return self.snapshot()

    def snapshot(self, accepted=False, observation_reason=None):
        valid = self.state == 'TRACKING' and self.trusted is not None and not self.rollback
        record = self.candidate
        measured_age = (self.last_clock-self.last_valid)/NS if self.last_valid else None
        wall_age = self.last_wall-self.valid_wall if self.valid_wall is not None and self.last_wall is not None else None
        return dict(state=self.state, reason=observation_reason or self.reason, state_reason=self.reason,
                    accepted=bool(accepted and valid), localization_valid=valid, navigation_permit=False,
                    map=self.binding, cue_id=self.cue, candidate_id=record['id'] if record else None,
                    place_id=record['place_id'] if record else None, groups=self.groups, candidates=self.quality,
                    confirmations=self.votes, consecutive_failures=self.failures, last_seen_stamp_ns=self.last_seen,
                    confirmation_window_start_ns=self.sequence_start or None,
                    last_support_stamp_ns=self.trial['stamp'] if self.trial else None,
                    pending_since_ns=self.sequence_start if self.trial else None,
                    last_valid_stamp_ns=self.last_valid or None,
                    quality_stamp_ns=self.quality_stamp or None, last_valid_measurement_age_s=measured_age,
                    last_valid_wall_age_s=wall_age,
                    remaining_validity_s=max(0., self.g.validity_s-max(measured_age,wall_age)) if valid else 0.,
                    recovery_mode='odometry_sequence' if self.auto_eligible else 'entry_cue' if self.state=='RECOVERING' else None,
                    bounded_recovery_eligible=self.auto_eligible, required_candidate_ids=self.required_ids(),
                    last_trusted_place_id=self.last_trusted['place_id'] if self.last_trusted else None,
                    last_trusted_T_map_W=self.last_trusted['correction'].tolist() if self.last_trusted else None,
                    valid_until_ns=self.last_valid+round(self.g.validity_s*NS) if valid else None,
                    T_candidate=record['pose'].tolist() if record else None,
                    T_map_W=self.trusted['correction'].tolist() if valid else None,
                    T_map_source=self.trusted['pose'].tolist() if valid else None)

    def _inspect(self, name, response, local, predicted, submitted, stamp, scan_id, entry=None):
        e = self.entries[name] if entry is None else entry
        b = e['target']
        expected = dict(generation=b['generation'], stamp_ns=stamp, scan_id=scan_id, map_id=b['id'],
                        map_version=b['version'], map_sha256=b['sha256'], target_frame=b['frame'],
                        source_frame=self.source, backend=self.backend)
        if not isinstance(response, dict) or any(response.get(k) != v for k, v in expected.items()):
            raise ValueError('result_identity_mismatch')
        if 'initial' in response and not np.allclose(se3(response['initial']), submitted, atol=1e-5, rtol=0):
            raise ValueError('result_initial_mismatch')
        failed = response.get('failed_gates') or []
        reason = str(response.get('reason', 'backend_rejected'))
        brief = dict(id=name, place_id=e['place'], target=b, reason=reason, failed_gates=failed,
                     backend_accepted=response.get('accepted'), converged=response.get('converged'),
                     elapsed_ms=response.get('elapsed_ms'), rmse=response.get('rmse'), inlier_ratio=response.get('inlier_ratio'),
                     weak_ratio=response.get('weak_ratio'), weak_ratio_se3=response.get('weak_ratio_se3'))
        if reason in INCOMPLETE or set(failed).intersection(INCOMPLETE):
            return None, brief, 'incomplete_candidate_group'
        metrics = response.get('quality')
        if isinstance(metrics, dict):
            brief.update({key:metrics[key] for key in ('inliers','cell_coverage','plane_support','inlier_p95_m',
                                                       'weak_direction_se3','condition_se3') if key in metrics})
            if 'H_xy_scaled_yaw' in metrics:
                atlas = self.atlas if self.atlas and self.atlas.map_sha == b['sha256'] else None
                brief.update(directional_quality(response, e, self.g, submitted, atlas))
        if response.get('ok') is not True or response.get('accepted') is not True:
            # Unknown early errors cannot eliminate a physical competitor.
            known = {'insufficient_submap', 'insufficient_points', 'insufficient_source', 'low_overlap',
                     'high_rmse', 'low_coverage', 'weak_geometry', 'weak_se3', 'excessive_correction'}
            completed = response.get('converged') is not None and isinstance(response.get('quality'), dict)
            return None, brief, '' if completed or reason in known else 'incomplete_candidate_group'
        if (response.get('converged') is not True or failed or response.get('ambiguous') or
                response.get('degenerate') or response.get('valid_se3') is False or
                response.get('computation_completed') is False):
            raise ValueError('inconsistent_backend_accept')
        rmse, overlap, weak, weak6, elapsed = (float(response[k]) for k in
                                               ('rmse', 'inlier_ratio', 'weak_ratio', 'weak_ratio_se3', 'elapsed_ms'))
        if (not all(math.isfinite(x) for x in (rmse, overlap, weak, weak6, elapsed)) or
                rmse < 0 or elapsed < 0 or not all(0 <= x <= 1.000001 for x in (overlap, weak, weak6))):
            raise ValueError('invalid_quality')
        if 'weak_axes' not in brief:
            raise ValueError('missing_directional_quality')
        pose, correction = se3(response['T_target_source']), se3(response['T_map_W'])
        if not np.allclose(correction @ local, pose, atol=1e-4, rtol=0):
            raise ValueError('inconsistent_correction')
        if 'local' in response and not np.allclose(se3(response['local']), local, atol=1e-4, rtol=0):
            raise ValueError('inconsistent_local')
        pose, correction = e['reference'] @ pose, e['reference'] @ correction
        pos, ang = delta(e['reference'] @ predicted, pose)
        brief.update(innovation_m=pos, innovation_deg=ang)
        return dict(id=name, place_id=e['place'], pose=pose, correction=correction,
                    seed_common=e['reference'] @ submitted, rmse=rmse,
                    inlier_ratio=overlap, brief=brief), brief, ''

    def _motion_gate(self, row, reference, local, stamp):
        b = row['brief']
        if b['weak_axes']:
            return 'weak_' + '_'.join(b['weak_axes'])
        if b['innovation_m'] > self.g.seed_shift_m or b['innovation_deg'] > self.g.seed_angle_deg:
            return 'entry_or_prediction_innovation'
        if reference:
            elapsed = (stamp-reference['stamp'])/NS
            dm, da = delta(reference['local'], local)
            dp, dr = delta(reference['correction'] @ local, row['pose'])
            b.update(local_translation_m=dm, local_rotation_deg=da, motion_residual_m=dp, motion_residual_deg=dr)
            if dm > .10 + self.g.local_speed_mps*elapsed or da > 5. + self.g.local_rotation_dps*elapsed:
                return 'implausible_local_motion'
            if (row['place_id'] != reference['place_id'] or
                    dp > min(self.g.step_cap_m, self.g.step_floor_m+self.g.step_rate_mps*elapsed) or
                    dr > min(self.g.angle_cap_deg, self.g.angle_floor_deg+self.g.angle_rate_dps*elapsed)):
                return 'local_motion_disagreement'
        return ''

    def _recovery_gate(self, row, local, sample, peers):
        """Can this solution start a new sequence in the reachable part of the map?"""
        old = self.last_trusted
        b = row['brief']
        if old['place_id'] != row['place_id'] or old['odometry']['chain'] != sample['chain']:
            return 'place_or_odometry_chain_changed'
        if b['weak_axes']:
            return 'weak_' + '_'.join(b['weak_axes'])
        if (row['inlier_ratio'] < self.g.recovery_inlier_ratio or row['rmse'] > self.g.recovery_rmse_m or
                b.get('cell_coverage',0.) < .40):
            return 'insufficient_recovery_geometry'
        # Bound identity by uninterrupted motion from the verified observation.
        # A stationary, healthy sensor does not lose its place cue on a timer.
        arc = sample['path']-old['odometry']['path']
        turn = sample['turn']-old['odometry']['turn']
        envelope = self.g.seed_shift_m + .025*arc + .001*turn
        expected = old['correction'] @ local
        d, angle = delta(expected, row['pose'])
        residual = row['pose'][:3,3]-expected[:3,3]
        theta = math.radians(b['axis_yaw_in_map_deg'])
        axis = np.array([math.cos(theta),math.sin(theta)])
        along = float(residual[:2] @ axis)
        lateral = float(residual[:2] @ [-axis[1],axis[0]])
        b.update(anchor_path_m=arc,identity_envelope_m=envelope,anchor_residual_m=d,
                 anchor_along_m=along,anchor_lateral_m=lateral,anchor_angle_deg=angle)
        if envelope > self.g.identity_limit_m:
            return 'insufficient_place_identity'
        if d > envelope or angle > self.g.angle_cap_deg or abs(residual[2]) > .25:
            return 'outside_recovery_envelope'
        if b['corridor_resolved'] and abs(lateral) > self.g.step_cap_m:
            return 'cross_corridor_innovation'
        if d > self.g.step_cap_m:
            # Different starts must support a displaced solution. Opposing seeds
            # returning different phases of a repetitive wall are not a vote.
            agrees = any(peer['id'] != row['id'] and peer['place_id'] == row['place_id'] and
                         peer['inlier_ratio'] >= self.g.recovery_inlier_ratio and
                         peer['rmse'] <= self.g.recovery_rmse_m and
                         not peer['brief']['weak_axes'] and
                         any(v >= cap for v,cap in zip(delta(row['seed_common'],peer['seed_common']),(.15,3.))) and
                         all(v <= cap for v,cap in zip(delta(row['pose'],peer['pose']),(.18,3.)))
                         for peer in peers)
            if not agrees or min(b['marginal_ratio'].values()) < .035:
                return 'unresolved_displaced_candidate'
        return ''

    def _sequence_consistent(self, row, local, stamp):
        if not self.trial:
            return True
        last, start = self.trial, self.sequence_origin
        step, angle = delta(last['correction'] @ local,row['pose'])
        span, rotation = delta(start['correction'] @ local,row['pose'])
        row['brief'].update(sequence_step_m=step,sequence_span_m=span,sequence_angle_deg=angle)
        dt = (stamp-last['stamp'])/NS
        return (row['place_id'] == last['place_id'] and 0 < dt <= self.g.validity_s and
                step <= min(self.g.sequence_step_m,self.g.step_floor_m + .18*dt) and
                span <= self.g.sequence_span_m and angle <= 3. and rotation <= 5.)

    def observe(self, stamp_ns, scan_id, local, replies, now_ns, wall_s, scan_fingerprint=None,
                submitted_predictions=None, submitted_state=None):
        """Consume a complete set of raw replies for one exact-paired measurement."""
        search_group = (submitted_state or self.state) != 'TRACKING'
        if (submitted_state is None and self.last_trusted and submitted_predictions is not None and
                set(submitted_predictions)=={self.last_trusted['id']} and
                set(submitted_predictions)<set(self.required_ids())):
            search_group = False
        max_age = self.result_max_age(search_group)
        if not isinstance(replies, dict):
            self.tick(now_ns, wall_s)
            self.no_result('invalid_candidate_group')
            return self.snapshot()
        # A stale worker reply must not seed the new map's odometry or evidence.
        for name, response in replies.items():
            if name in self.entries and isinstance(response, dict):
                b = self.entries[name]['target']
                if any(response.get(k) != b[v] for k, v in (
                        ('map_id', 'id'), ('map_version', 'version'), ('map_sha256', 'sha256'),
                        ('target_frame', 'frame'), ('generation', 'generation'))):
                    self.tick(now_ns, wall_s)
                    return self.snapshot(observation_reason='result_map_binding_mismatch')
        if (type(stamp_ns) is int and stamp_ns > 0 and
                -self.g.max_future_s <= (now_ns-stamp_ns)/NS <= max_age):
            try:
                self.note_pair(stamp_ns, local, wall_s)
            except (ValueError, TypeError):
                self.reject('invalid_local_pose')
                return self.snapshot()
        self.tick(now_ns, wall_s, pending_stamp=stamp_ns)
        if self.state == 'UNINITIALIZED' or not self.required_ids():
            return self.snapshot()
        if type(stamp_ns) is not int or stamp_ns <= 0 or not isinstance(scan_id, str) or not scan_id:
            return self.snapshot(observation_reason='invalid_scan_identity')
        age = (now_ns-stamp_ns)/NS
        if age > max_age or age < -self.g.max_future_s:
            return self.snapshot(observation_reason='stale_or_future_scan')
        if stamp_ns <= self.last_seen or scan_id in self.recent_ids or (
                scan_fingerprint and scan_fingerprint in self.recent_fingerprints):
            return self.snapshot(observation_reason='duplicate_or_out_of_order_scan')
        self.last_seen = stamp_ns
        self.recent_ids.append(scan_id)
        if scan_fingerprint:
            self.recent_fingerprints.append(scan_fingerprint)
        self.groups, self.quality, self.candidate = [], [], None
        self.quality_stamp = stamp_ns
        if self.begin_stamp is None:
            self.begin_stamp, self.begin_wall = stamp_ns, wall_s
        required = set(self.required_ids())
        submitted = set(submitted_predictions) if submitted_predictions is not None else required
        if set(replies) != submitted:
            self.reject('incomplete_candidate_group')
            return self.snapshot()
        awaiting_full_group = (self.state in ('DEGRADED','RECOVERING','LOST') and self.last_trusted is not None and
                               submitted == {self.last_trusted['id']} and submitted < required)
        if submitted != required and not awaiting_full_group:
            self.reject('incomplete_candidate_group')
            return self.snapshot()
        rows, issues = [], []
        try:
            local = se3(local)
            predictions = self.predictions(local)
            for name, response in replies.items():
                actual = predictions[name] if submitted_predictions is None else se3(submitted_predictions[name])
                row, brief, issue = self._inspect(name, response, local, predictions[name], actual, stamp_ns, scan_id)
                self.quality.append(brief)
                if row:
                    rows.append(row)
                if issue:
                    issues.append(issue)
        except (KeyError, ValueError, TypeError, np.linalg.LinAlgError) as exc:
            self.reject(str(exc)[:100])
            return self.snapshot()
        if awaiting_full_group:
            # This dispatch satisfied its original tracking contract. Age/stream
            # changed while it ran. Re-open all starts on the next scan, with no
            # vote, penalty, transform or extension of the last verified time.
            self.reason = 'awaiting_full_group'
            return self.snapshot()
        if issues or not rows:
            direction = any(x.get('weak_axes') for x in self.quality)
            self.reject(issues[0] if issues else 'weak_geometry' if direction else self.quality[0]['reason'])
            return self.snapshot()
        best, self.groups, issue = select_place(rows, self.g)
        if issue:
            self.reject(issue)
            return self.snapshot()
        aliases = next(group for group in self.groups if best['id'] in group)
        sample = self._at_stamp(stamp_ns)
        if not sample or sample['chain'] != self.motion[-1]['chain']:
            self.reject('odometry_gap')
            return self.snapshot()
        automatic = self.state != 'TRACKING' and self.last_trusted is not None and bool(self.trusted or self.auto_eligible)
        reference = self.trusted if self.state == 'TRACKING' else self.trial
        admissible = []
        for row in rows:
            if row['id'] in aliases:
                reason = (self._recovery_gate(row,local,sample,rows) if automatic else
                          self._motion_gate(row, reference, local, stamp_ns))
                row['brief']['state_gate_reason'] = reason or 'passed'
                if not reason:
                    admissible.append(row)
        if not admissible:
            self.reject(best['brief']['state_gate_reason'])
            return self.snapshot()
        if automatic and self.trial:
            continuing = [r for r in admissible if self._sequence_consistent(r,local,stamp_ns)]
            if continuing:
                admissible = continuing
            else:
                # The observation can start a different hypothesis; no votes or
                # official corrections carry across the change of hypothesis.
                self._clear_trial()
                for row in admissible:
                    row['brief']['sequence_restarted'] = True
        # Different starts converging on the same place each retain their own prior.
        # Among near-equivalent fits prefer the start supported by its own motion.
        good_rmse = min(r['rmse'] for r in admissible) + self.g.ambiguity_rmse_m
        comparable = [r for r in admissible if r['rmse'] <= good_rmse]
        good_overlap = max(r['inlier_ratio'] for r in comparable) - self.g.ambiguity_overlap
        best = min((r for r in comparable if r['inlier_ratio'] >= good_overlap),
                   key=lambda r: (max(r['brief']['innovation_m']/self.g.seed_shift_m,
                                      r['brief']['innovation_deg']/self.g.seed_angle_deg),
                                  r['rmse'], -r['inlier_ratio'], r['id']))
        if self.state == 'TRACKING' and self.trusted:
            aliases = self.trusted['aliases']
        best.update(aliases=aliases, stamp=stamp_ns, local=local.copy(), odometry=sample)
        was_tracking = self.state == 'TRACKING'
        if automatic:
            self.state,self.auto_eligible,self.auto_recovery = 'RECOVERING',True,True
        minimum = self.g.recovery_frames if self.state in ('DEGRADED', 'RECOVERING') else self.g.confirm_frames
        self.candidate = best
        if not was_tracking:
            if not self.trial:
                self.sequence_start,self.confirm_start_wall,self.sequence_origin=stamp_ns,wall_s,best
                self.votes = 0
            self.trial,self.confirm_last_wall = best,wall_s
            self.votes += 1
        self.failures = 0
        if not was_tracking and self.votes < minimum:
            self.reason = 'confirming'
            return self.snapshot()
        self.state, self.reason, self.trusted = 'TRACKING', 'confirmed', best
        self.last_trusted = best
        self.auto_eligible = self.auto_recovery = False
        self.trial = self.sequence_origin = None
        self.last_valid, self.valid_wall = stamp_ns, wall_s
        return self.snapshot(accepted=True)
