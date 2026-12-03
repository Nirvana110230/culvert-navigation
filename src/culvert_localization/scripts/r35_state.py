"""Separate bounded corridor tracking from a fresh, fully observed map fix."""
import math

import numpy as np

from localization_state import NS, delta
from r34_state import R34State


TIMING_MISS = frozenset(('stale_stamp', 'match_timeout', 'queue_time_budget',
                         'incomplete_candidate_group', 'gicp_not_converged'))
SOFT_LOSS = TIMING_MISS | {'observation_expired', 'uncertain_corridor_axis',
                           'unobservable_or_excessive_correction'}
DIRECTIONAL = 'confirmed_with_bounded_longitudinal_odometry'


class R35State(R34State):
    directional_seconds = 6.
    directional_metres = 5.
    same_place_seconds = 2.65
    same_place_metres = 1.6

    def reset(self, reason):
        super().reset(reason)
        self.last_full = None
        self.same_place_blocked = True
        self.same_place_vote = None

    def recover(self, entries, cue_id, now_ns=None, wall_s=None):
        super().recover(entries, cue_id, now_ns, wall_s)
        self.last_full = None
        self.same_place_blocked = True

    def _clear_trial(self):
        super()._clear_trial()
        self.same_place_vote = None

    def worker_stopped(self, reason):
        if reason not in SOFT_LOSS:
            self.same_place_blocked = True
        super().worker_stopped(reason)

    def reject(self, reason):
        # A missed deadline supplies no negative evidence about a place. The
        # next vote still has to pass the original time, chain and geometry gates.
        if not self.trusted and reason in TIMING_MISS and (self.places.rows or self.same_place_vote):
            self.reason, self.failures = reason, self.failures + 1
            return
        super().reject(reason)

    def _within_directional_budget(self, sample, stamp, wall):
        full = self.last_full
        if full is None or sample is None or sample['chain'] != full['odometry']['chain']:
            return False
        age = (stamp-full['stamp'])/NS
        distance = sample['path']-full['odometry']['path']
        return (0 <= age < self.directional_seconds and 0 <= wall-full['wall'] < self.directional_seconds and
                0 <= distance < self.directional_metres and .035*distance + .004*age <= .22)

    def lease_expired(self, now_ns, wall_s):
        if super().lease_expired(now_ns, wall_s):
            return True
        return bool(self.trusted and self.trusted.get('observation_kind') == 'directional' and
                    not self._within_directional_budget(self.motion[-1] if self.motion else None, now_ns, wall_s))

    def same_place_request(self, stamp, wall):
        old, sample = self.last_trusted, self._at_stamp(stamp)
        if self.same_place_blocked or not old or not sample or self.rollback or self.trusted:
            return False
        full = self.last_full
        return (full is not None and full['odometry']['chain'] == sample['chain'] and
                0 < stamp-full['stamp'] <= self.same_place_seconds*NS and
                0 <= wall-full['wall'] <= self.same_place_seconds and
                0 <= sample['path']-full['odometry']['path'] <= self.same_place_metres)

    def observe_checked(self, ctx, replies, fingerprint, evidence, now, wall):
        if ctx.get('same_place'):
            if ctx['guard_revision'] != evidence['guard_revision'] or not self.same_place_request(ctx['stamp'], wall):
                return self.snapshot(observation_reason='superseded_same_place_dispatch')
            evidence['same_place'] = True
        state = super().observe_checked(ctx, replies, fingerprint, evidence, now, wall)
        if (ctx.get('same_place') and not state['accepted'] and
                state['reason'] not in TIMING_MISS | {'confirming_same_place'}):
            self.same_place_blocked = True
        return state

    def select_checked(self, rows, local, sample, stamp, wall, tracking, evidence):
        if not evidence.get('same_place'):
            return super().select_checked(rows, local, sample, stamp, wall, tracking, evidence)
        predicted = self.last_trusted['correction'] @ local
        best = min(rows, key=lambda r: r['brief']['held_cost_m'])
        b = best['brief']
        peer = b['held_peer_margin_m']
        distance, angle = delta(predicted, best['pose'])
        b.update(same_place_innovation_m=distance, same_place_innovation_deg=angle)
        if (distance > .12 or angle > 3. or b['weak_axes'] or
                min(b['held_along_margin_m'], b['held_near_along_margin_m']) < .012 or
                (peer is not None and peer < .012)):
            self.reject('same_place_not_independently_supported')
            return self.snapshot()
        best.update(stamp=stamp, local=local.copy(), odometry=sample, aliases=[best['id']], wall=wall)
        prev = self.same_place_vote
        self.same_place_vote = best
        if prev:
            step, turn = delta(prev['correction'] @ local, best['pose'])
            if (prev['odometry']['chain'] == sample['chain'] and 0 < stamp-prev['stamp'] <= .85*NS and
                    0 < wall-prev['wall'] <= .85 and
                    step <= .08 and turn <= 2.):
                self.longitudinal_uncertainty = 0.
                return self._accept(best, wall, 'confirmed_same_place')
        self.candidate = best
        self.state, self.reason = 'RECOVERING', 'confirming_same_place'
        return self.snapshot()

    def _follow(self, row, old, strong, wall):
        b = row['brief']
        dt = (row['stamp']-old['stamp'])/NS
        if strong and b.get('fresh_margin_m', .012) < .012:
            # An informative history fit still needs fresh axial support to
            # qualify as a full observation.
            strong = False
        if (strong and 0 < dt <= self.g.validity_s and b['corridor_resolved'] and
                b['projected_hit20'] >= .80 and b['projected_cost_m'] <= b['held_cost_m']+.003):
            predicted = old['correction'] @ row['local']
            residual = row['pose'][:3, 3] - predicted[:3, 3]
            theta = math.radians(b['axis_yaw_in_map_deg'])
            axis = np.array([math.cos(theta), math.sin(theta), 0.])
            along = float(residual @ axis)
            cap = min(self.g.step_cap_m, self.g.step_floor_m+self.g.step_rate_mps*dt)
            if (abs(along) <= .35 and np.linalg.norm(residual) > cap and
                    np.linalg.norm(residual-along*axis) <= min(.035, cap)):
                strong = False
                b['axial_innovation_projected'] = True
        if not strong and not self._within_directional_budget(row['odometry'], row['stamp'], wall):
            self.reject('directional_budget_exhausted')
            return self.snapshot()
        return super()._follow(row, old, strong, wall)

    def _accept(self, row, wall, reason):
        directional = reason == DIRECTIONAL
        row['observation_kind'] = 'directional' if directional else 'full'
        row['wall'] = wall
        if not directional:
            self.last_full = row
        self.same_place_blocked = False
        return super()._accept(row, wall, reason)

    def reporting(self, state):
        row, full = self.trusted, self.last_full
        active = bool(state['localization_valid'] and row)
        kind = row['observation_kind'] if active else 'none'
        directional = kind == 'directional'
        until, remaining = None, 0.
        if directional:
            until = min(state['valid_until_ns'], full['stamp']+round(self.directional_seconds*NS))
            remaining = max(0., min(state['remaining_validity_s'], (until-self.last_clock)/NS,
                                    self.directional_seconds-(self.last_wall-full['wall'])))
        state.update(observation_kind=kind, localization_valid=kind == 'full',
                     full_observation_stamp_ns=full['stamp'] if full else None,
                     directional_valid=directional, directional_valid_until_ns=until,
                     directional_remaining_validity_s=remaining,
                     longitudinal_uncertainty_m=self.longitudinal_uncertainty if directional else None,
                     directional_axis_yaw_deg=row['brief']['axis_yaw_in_map_deg'] if directional else None)
        if directional:
            state.update(valid_until_ns=None, remaining_validity_s=0.)
        return state
