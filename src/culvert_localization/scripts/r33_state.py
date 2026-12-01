"""R3.3 trust decisions for exact sensor-time scan/odometry pairs."""
import math

import numpy as np

from localization_io import se3
from localization_state import LocalizationState, NS, delta


class R33State(LocalizationState):
    def reset(self, reason):
        super().reset(reason)
        self.longitudinal_uncertainty = 0.
        self.trial_strong = 0

    def _clear_trial(self):
        super()._clear_trial()
        self.trial_strong = 0

    def required_ids(self):
        if not self.entries or self.rollback:
            return []
        if self.trusted:
            return ['track']
        if self.last_trusted is None and self.state in ('UNINITIALIZED', 'INITIALIZING', 'RECOVERING'):
            return list(self.entries)
        return ['search']

    def predictions(self, local):
        if not self.required_ids():
            return {}
        local = se3(local)
        if self.anchor is None:
            self.anchor = np.linalg.inv(local)
        if self.trusted or self.trial or self.last_trusted:
            support = self.trusted or self.trial or self.last_trusted
            return {self.required_ids()[0]: support['correction'] @ local}
        return {name: row['reference'] @ row['seed'] @ self.anchor @ local for name, row in self.entries.items()}

    def worker_stopped(self, reason):
        self.trusted = self.candidate = None
        self._clear_trial()
        self.state, self.reason = 'LOST', reason

    def rebind(self, meta, generation, entries, source, backend, cue):
        from localization_state import entries_for, identity
        self.binding = identity(meta, generation)
        self.entries = entries_for(self.binding, entries)
        self.source, self.backend, self.cue = source, backend, cue
        self.reason = 'worker_reloaded_waiting_for_new_scan'

    def recover(self, entries, cue_id, now_ns=None, wall_s=None):
        super().recover(entries, cue_id, now_ns, wall_s)
        self.last_trusted = None
        self.last_valid, self.valid_wall = 0, None
        self.longitudinal_uncertainty = 0.

    def reject(self, reason):
        if self.trusted and reason in ('match_timeout', 'incomplete_candidate_group', 'queue_time_budget',
                                       'stale_stamp', 'gicp_not_converged'):
            # A missed computation cannot renew the lease. A contradictory
            # fresh scan invalidates it through the independent guard.
            self.reason = reason
            self.failures += 1
            return
        if self.trusted:
            self.worker_stopped(reason)
        else:
            self._clear_trial()
            self.candidate = None
            self.reason = reason
            if self.state != 'INITIALIZING':
                self.state = 'LOST'
        self.failures += 1

    def tick(self, now_ns, wall_s, stream_ok=True, pending_stamp=None):
        snapshot = super().tick(now_ns, wall_s, stream_ok, pending_stamp)
        if self.trusted and not stream_ok:
            self.worker_stopped('input_stopped')
            return self.snapshot()
        if self.lease_expired(now_ns, wall_s):
            self.worker_stopped('observation_expired')
            return self.snapshot()
        return snapshot

    def lease_expired(self, now_ns, wall_s):
        return bool(self.trusted and
                    (now_ns-self.last_valid >= round(self.g.validity_s*NS) or
                     wall_s-self.valid_wall >= self.g.validity_s))

    def check_propagation(self, evidence):
        samples, cost, hit, alternative = evidence
        if samples < 50 or hit < .70 or cost > .14:
            return 'propagation_geometry_insufficient'
        if cost - alternative > max(.022, .24*cost):
            return 'propagation_geometry_disagreement'
        return ''

    def observe_checked(self, ctx, replies, fingerprint, evidence, now, wall):
        stamp = ctx['stamp']
        self.tick(now, wall)
        if self.rollback or not self.binding:
            return self.snapshot()
        if stamp <= self.last_seen or fingerprint in self.recent_fingerprints:
            return self.snapshot(observation_reason='duplicate_or_out_of_order_scan')
        self.last_seen, self.quality_stamp = stamp, stamp
        self.recent_fingerprints.append(fingerprint)
        self.groups, self.quality, self.candidate = [], [], None
        if not replies or set(replies) != set(evidence['solved']):
            self.reject('incomplete_candidate_group')
            return self.snapshot()
        sample = self._at_stamp(stamp)
        if not sample or sample['chain'] != self.motion[-1]['chain']:
            self.reject('odometry_gap')
            return self.snapshot()
        local = ctx['local']
        tracking = ctx['submitted_state'] == 'TRACKING'
        # A valid tracking dispatch can renew the same anchor after its lease
        # expires, only if no observed contradiction invalidated that anchor.
        if (tracking or evidence.get('channel') == 'submap') and ctx.get('guard_revision') != evidence.get('guard_revision'):
            return self.snapshot(observation_reason='superseded_tracking_dispatch')
        rows = []
        try:
            for name, reply in replies.items():
                seed = se3(evidence['solved'][name])
                entry = dict(place='fixed_prior', target=self.binding, reference=np.eye(4), seed=seed)
                row, brief, issue = self._inspect(name, reply, local, seed, seed, stamp, str(stamp), entry=entry)
                brief.update(evidence['verified'].get(name, {}))
                self.quality.append(brief)
                if issue:
                    self.reject(issue)
                    return self.snapshot()
                if row:
                    rows.append(row)
        except (ValueError, KeyError, TypeError, np.linalg.LinAlgError) as exc:
            self.reject(str(exc)[:100])
            return self.snapshot()
        if not rows:
            self.reject(self.quality[0]['reason'])
            return self.snapshot()
        rows = [r for r in rows if not (set(r['brief']['weak_axes']) - {'longitudinal'}) and
                r['brief']['innovation_m'] <= (.45 if tracking else .65) and r['brief']['innovation_deg'] <= 12.]
        if not rows:
            self.reject('unobservable_or_excessive_correction')
            return self.snapshot()
        rows = [r for r in rows if self._held_geometry(r)]
        if not rows:
            self.reject('insufficient_heldout_geometry')
            return self.snapshot()
        return self.select_checked(rows, local, sample, stamp, wall, tracking, evidence)

    def select_checked(self, rows, local, sample, stamp, wall, tracking, evidence):
        rows.sort(key=lambda row: row['brief']['held_cost_m'])
        best = rows[0]
        if not tracking and self.trial:
            near = best['brief']['held_cost_m'] + .012
            continuing = next((r for r in rows if r['brief']['held_cost_m'] <= near and
                               self._sequence_consistent(r, local, stamp)), None)
            if continuing:
                best = continuing
            else:
                self._clear_trial()
        b = best['brief']
        peer_margin = b['held_peer_margin_m']
        ambiguous = peer_margin is not None and peer_margin < .012
        if (b['held_along_margin_m'] < -.012 or (ambiguous and
                (tracking or not self.trial or peer_margin < -.012))):
            self.reject('ambiguous_places')
            return self.snapshot()
        strong = (not ambiguous and not b['weak_axes'] and b['held_along_margin_m'] >= .012 and
                  b['held_near_along_margin_m'] >= .012)
        best.update(stamp=stamp, local=local.copy(), odometry=sample, aliases=[best['id']])
        old = self.last_trusted
        if tracking and old and old['odometry']['chain'] == sample['chain']:
            return self._follow(best, old, strong, wall)
        if self.trial is None:
            if not strong:
                self.reject('new_place_longitudinal_ambiguity')
                return self.snapshot()
            self.sequence_start, self.confirm_start_wall, self.sequence_origin = stamp, wall, best
        self.state = 'RECOVERING' if self.last_trusted else 'INITIALIZING'
        self.trial, self.confirm_last_wall, self.candidate = best, wall, best
        self.votes += 1
        self.trial_strong += int(strong)
        if self.votes < 3 or self.trial_strong < 2 or not strong:
            self.reason = 'confirming_ambiguous_pair' if ambiguous else 'confirming_new_place'
            return self.snapshot()
        self.longitudinal_uncertainty = 0.
        return self._accept(best, wall, 'confirmed_new_place')

    @staticmethod
    def _held_geometry(row):
        b = row['brief']
        return (b['held_count'] >= 50 and b['held_hit20'] >= .80 and b['held_cost_m'] <= .11 and
                row['inlier_ratio'] >= .80 and row['rmse'] <= .10 and b.get('cell_coverage', 0.) >= .40)

    def _follow(self, row, old, strong, wall):
        b = row['brief']
        dt = (row['stamp'] - old['stamp']) / NS
        if not 0 < dt <= self.g.validity_s:
            self.reject('tracking_reference_expired')
            return self.snapshot()
        predicted = old['correction'] @ row['local']
        residual = row['pose'][:3, 3] - predicted[:3, 3]
        distance, angle = delta(predicted, row['pose'])
        theta = math.radians(b['axis_yaw_in_map_deg'])
        axis = np.array([math.cos(theta), math.sin(theta), 0.])
        along = float(residual @ axis)
        transverse = float(np.linalg.norm(residual - along*axis))
        b.update(motion_residual_m=distance, motion_residual_deg=angle,
                 along_innovation_m=along, transverse_innovation_m=transverse, longitudinal_observed=strong)
        observable_innovation = distance if strong else transverse
        if (observable_innovation > min(self.g.step_cap_m, self.g.step_floor_m + self.g.step_rate_mps*dt) or
                angle > min(self.g.angle_cap_deg, self.g.angle_floor_deg + self.g.angle_rate_dps*dt)):
            self.reject('local_motion_disagreement')
            return self.snapshot()
        if not strong:
            if not b['corridor_resolved']:
                self.reject('uncertain_corridor_axis')
                return self.snapshot()
            self.longitudinal_uncertainty += .035*(row['odometry']['path'] - old['odometry']['path']) + .004*dt
            b['longitudinal_uncertainty_m'] = self.longitudinal_uncertainty
            if (self.longitudinal_uncertainty > .22 or abs(along) > .35 or
                    b['projected_hit20'] < .80 or b['projected_cost_m'] > .11 or
                    b['projected_cost_m'] - b['held_cost_m'] > .010):
                self.reject('longitudinal_budget_exhausted')
                return self.snapshot()
            row['pose'][:3, 3] -= along*axis
            row['correction'] = row['pose'] @ np.linalg.inv(row['local'])
        else:
            self.longitudinal_uncertainty = 0.
        return self._accept(row, wall, 'confirmed' if strong else 'confirmed_with_bounded_longitudinal_odometry')

    def _accept(self, row, wall, reason):
        self.state, self.reason = 'TRACKING', reason
        self.trusted = self.last_trusted = self.candidate = row
        self._clear_trial()
        self.failures = 0
        self.last_valid, self.valid_wall = row['stamp'], wall
        return self.snapshot(accepted=True)
