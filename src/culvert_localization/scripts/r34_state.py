"""Temporal place hypotheses supported by new, fully held-out observations."""
import numpy as np

from localization_state import NS, delta
from place_evidence import pose_separated
from r33_state import R33State


class PlaceTracks:
    def __init__(self, gates):
        self.g = gates
        self.clear()

    def clear(self):
        self.rows = []
        self.stamp = 0

    def predictions(self, local, stamp, wall, chain):
        return {f'history_{i}': t['row']['correction'] @ local for i, t in enumerate(self.rows)
                if 0 < stamp-t['row']['stamp'] <= self.g.validity_s*NS
                and 0 <= wall-t['wall'] <= self.g.validity_s
                and t['row']['odometry']['chain'] == chain}

    def support_stamps(self):
        return {stamp for t in self.rows for stamp, _, _, _ in t['support']}

    def update(self, rows, stamp, wall):
        if stamp <= self.stamp:
            return None, False
        self.stamp = stamp
        updated = []
        available = list(self.rows)
        contradicted = [row for row in rows if row['brief']['fresh_margin_m'] < -.012]
        for row in sorted(rows, key=lambda r: r['brief']['held_cost_m']):
            if any(not pose_separated(row['pose'], t['row']['pose']) for t in updated):
                continue
            if len(updated) == 3:
                break
            margin = row['brief']['fresh_margin_m']
            if margin < -.012:
                continue
            compatible = []
            for prev in available:
                last = prev['row']
                dt = (stamp-last['stamp']) / NS
                if not (0 < dt <= self.g.validity_s and 0 <= wall-prev['wall'] <= self.g.validity_s and
                        last['odometry']['chain'] == row['odometry']['chain']):
                    continue
                step, angle = delta(last['correction'] @ row['local'], row['pose'])
                span, rotation = delta(prev['origin']['correction'] @ row['local'], row['pose'])
                if (step <= min(self.g.sequence_step_m, self.g.step_floor_m+.18*dt) and angle <= 3. and
                        span <= self.g.sequence_span_m and rotation <= 5.):
                    compatible.append((step, angle, prev))
            old = min(compatible, key=lambda t: t[:2])[2] if compatible else None
            voting = row['brief'].get('temporal_voting', True)
            if not voting and (old is None or margin < -.006):
                continue
            if old:
                available = [t for t in available if t is not old]
            support = [vote for vote in old['support']
                       if max(wall-vote[1], (stamp-vote[0])/NS) <= self.g.confirmation_window_s] if old else []
            if voting:
                support = (support + [(stamp, wall, margin, row)])[-3:]
            if not support:
                continue
            track = dict(row=row, origin=support[0][3], wall=wall, support=support,
                         score=sum(float(np.clip(vote[2], -.025, .025)) for vote in support))
            updated.append(track)
        ranked = sorted(updated, key=lambda t: (-t['score'], t['row']['brief']['held_cost_m']))
        if not ranked:
            self.rows = []
            return None, False
        best = ranked[0]
        row, votes = best['row'], best['support']
        resolved = [*(t['row'] for t in ranked), *contradicted]
        unresolved = []
        for prev in available:
            last = prev['row']
            if (stamp-last['stamp'] <= self.g.validity_s*NS and wall-prev['wall'] <= self.g.validity_s and
                    last['odometry']['chain'] == row['odometry']['chain']):
                expected = last['correction'] @ row['local']
                if all(pose_separated(expected, r['pose']) for r in resolved):
                    unresolved.append(prev)
        self.rows = (ranked + unresolved)[:3]
        baseline, angle = delta(best['origin']['local'], row['local'])
        peer = ranked[1]['score'] if len(ranked) > 1 else None
        strong = sum(vote[2] >= .012 for vote in votes)
        row['brief'].update(temporal_score_m=best['score'], temporal_peer_score_m=peer,
                            unresolved_temporal_peers=len(unresolved),
                            independent_stamps_ns=[vote[0] for vote in votes], strong_fresh_views=strong,
                            independent_view_baseline_m=baseline, independent_view_turn_deg=angle)
        confirmed = (len(votes) == 3 and strong >= 2 and votes[-1][0] == stamp and votes[-1][2] >= .012 and
                     not unresolved and best['score'] >= .024 and (peer is None or best['score']-peer >= .024) and
                     (baseline >= .14 or angle >= 4.))
        return row, confirmed


class R34State(R33State):
    def reset(self, reason):
        super().reset(reason)
        self.places = PlaceTracks(self.g)
        self.submap_track_stamp = 0
        self.submap_global_stamp = 0

    def _clear_trial(self):
        super()._clear_trial()
        self.places.clear()

    def tick(self, now_ns, wall_s, stream_ok=True, pending_stamp=None):
        if not stream_ok:
            self.places.clear()
        return super().tick(now_ns, wall_s, stream_ok, pending_stamp)

    def submap_request(self, window, ctx, wall):
        stamp = ctx['stamp']
        sample = self._at_stamp(stamp)
        if not sample or self.rollback:
            return
        reserved = self.places.support_stamps() if ctx['search'] else set()
        history = tuple(frame for frame in window.history(stamp, sample['chain']) if frame[0] not in reserved)
        backup = ()
        if reserved:
            extended = tuple(frame for frame in window.history(stamp, sample['chain'], extended=True)
                             if frame[0] not in reserved)
            if len(extended) > len(history):
                backup = extended
        if len(history) < 2:
            if len(backup) < 2:
                return
            history, backup = backup, ()
        if ctx['search']:
            # Keep the well constrained entry and static recovery available.
            if self.last_trusted is None or self.trial:
                return
        elif (stamp-self.submap_track_stamp < .72*NS or
              self.reason not in ('confirmed_with_bounded_longitudinal_odometry', 'uncertain_corridor_axis')):
            return
        ctx['submap_history'] = history
        ctx['submap_chain'] = sample['chain']
        ctx['submap_backup_history'] = backup
        ctx['submap_predictions'] = self.places.predictions(ctx['local'], stamp, wall, sample['chain'])
        ctx['submap_global'] = bool(ctx['search'] and (not ctx['submap_predictions'] or
                                                    stamp-self.submap_global_stamp >= 1.8*NS))
        if ctx['search']:
            if ctx['submap_global']:
                self.submap_global_stamp = stamp
        else:
            self.submap_track_stamp = stamp

    def observe_checked(self, ctx, replies, fingerprint, evidence, now, wall):
        previous = self.trusted if (evidence.get('channel') == 'submap' and
                                    ctx['submitted_state'] == 'TRACKING') else None
        budget = self.longitudinal_uncertainty
        state = super().observe_checked(ctx, replies, fingerprint, evidence, now, wall)
        # An optional history fit cannot close an existing lease by itself.
        # Fresh independent propagation contradictions still close the lease.
        if (previous and not self.rollback and not state['accepted'] and
                state['reason'] in ('unobservable_or_excessive_correction', 'insufficient_heldout_geometry',
                                    'uncertain_corridor_axis', 'local_motion_disagreement') and
                ctx['guard_revision'] == evidence['guard_revision'] and
                now-self.last_valid < self.g.validity_s*NS and wall-self.valid_wall < self.g.validity_s):
            self.trusted = self.candidate = previous
            self.longitudinal_uncertainty = budget
            self.state = 'TRACKING'
            return self.snapshot()
        return state

    def select_checked(self, rows, local, sample, stamp, wall, tracking, evidence):
        if evidence.get('channel') != 'submap':
            self.places.clear()
            return super().select_checked(rows, local, sample, stamp, wall, tracking, evidence)
        for row in rows:
            row.update(stamp=stamp, local=local.copy(), odometry=sample, aliases=[row['id']])
            b = row['brief']
            peer = b['held_peer_margin_m']
            hpeer = b['history_peer_margin_m']
            historical = (b['history_hit20'] >= .80 and b['history_cost_m'] <= .11 and
                          b['history_along_margin_m'] >= .012 and (hpeer is None or hpeer >= .012))
            # Repeated fitting windows never increment the temporal score.
            margin = min(b['held_along_margin_m'], b['held_near_along_margin_m'],
                         peer if peer is not None else .42)
            b.update(history_distinct=historical, fresh_margin_m=margin,
                     submap_longitudinal_observed=historical and not b['weak_axes'] and margin >= -.006)
        if tracking:
            old = self.last_trusted
            if old and old['odometry']['chain'] == sample['chain']:
                best = min(rows, key=lambda r: r['brief']['held_cost_m'])
                b = best['brief']
                peer = b['held_peer_margin_m']
                if b['held_along_margin_m'] < -.012 or (peer is not None and peer < .012):
                    self.reject('ambiguous_places')
                    return self.snapshot()
                return self._follow(best, old, b['submap_longitudinal_observed'], wall)
            self.reject('tracking_reference_expired')
            return self.snapshot()
        for row in rows:
            b = row['brief']
            b['temporal_voting'] = (b['submap_longitudinal_observed'] or
                                    (b['fresh_margin_m'] >= .012 and not b['weak_axes']))
        best, confirmed = self.places.update(rows, stamp, wall)
        if best is None:
            self.reject('new_place_longitudinal_ambiguity')
            return self.snapshot()
        if confirmed:
            self.longitudinal_uncertainty = 0.
            return self._accept(best, wall, 'confirmed_submap_place')
        self.candidate = best
        self.state, self.reason = 'RECOVERING', 'confirming_submap_places'
        return self.snapshot()
