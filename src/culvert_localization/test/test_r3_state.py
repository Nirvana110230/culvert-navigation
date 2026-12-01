#!/usr/bin/env python3
import copy
import json
from pathlib import Path
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from localization_state import Gates, LocalizationState
from r3_workers import entry_configuration


MAP = dict(id='culvert', version='survey-1', sha256='a'*64, frame='test_map')
BASE = 1_000_000_000


def pose(x=0., y=0., yaw=0.):
    m = np.eye(4)
    c, s = np.cos(np.deg2rad(yaw)), np.sin(np.deg2rad(yaw))
    m[:2, :2] = [[c, -s], [s, c]]
    m[:2, 3] = [x, y]
    return m


def entry(name='main', place='entrance', matrix=None, **extras):
    return dict(id=name, place_id=place, matrix=(pose() if matrix is None else matrix).tolist(), **extras)


def fixture(rows=None):
    core = LocalizationState()
    core.bind(MAP, 1, rows or [entry()], 'lidar', 'gicp')
    return core


def reply(core, name, stamp, scan_id, local, result):
    binding = core.entries[name]['target']
    return dict(ok=True, accepted=True, converged=True, reason='accepted', failed_gates=[],
                generation=binding['generation'], map_id=binding['id'], map_version=binding['version'],
                map_sha256=binding['sha256'], target_frame=binding['frame'], source_frame='lidar',
                backend='gicp', stamp_ns=stamp, scan_id=scan_id, local=local.tolist(),
                elapsed_ms=5., rmse=.09, inlier_ratio=.99, weak_ratio=.25, weak_ratio_se3=.10,
                quality=dict(H_xy_scaled_yaw=np.diag([.15, .3, .4]).tolist(), scale_m=2.,cell_coverage=.80),
                T_target_source=result.tolist(), T_map_W=(result @ np.linalg.inv(local)).tolist())


def frame(core, index, *, local=None, transform=None, change=None, scan_id=None, digest=None):
    local = pose(.025*index) if local is None else local
    t = BASE+150_000_000*index
    scan_id = scan_id or str(t)
    core.note_pair(t, local, t/1e9)
    predictions = core.predictions(local)
    matches = {name:reply(core, name, t, scan_id, local, transform(name,pred) if transform else pred)
               for name,pred in predictions.items()}
    if change:
        change(matches)
    return core.observe(t, scan_id, local, matches, t, t/1e9, digest)


class Decisions(unittest.TestCase):
    def test_confirm_then_track_measurement_pose_and_small_correction(self):
        c = fixture()
        self.assertEqual(c.snapshot()['state'], 'UNINITIALIZED')
        first, second, third = [frame(c,i) for i in range(3)]
        self.assertEqual([first['confirmations'], second['confirmations'], third['confirmations']], [1,2,3])
        self.assertIsNone(first['T_map_W'])
        self.assertTrue(third['accepted'])
        shifted = frame(c, 3, transform=lambda name, pred: pose(.02) @ pred)
        self.assertAlmostEqual(shifted['T_map_W'][0][3], .02)
        self.assertTrue(shifted['localization_valid'])
        self.assertEqual(shifted['valid_until_ns'], BASE+450_000_000+round(c.g.validity_s*1e9))
        self.assertFalse(shifted['navigation_permit'])

    def test_first_local_pose_is_anchored_once(self):
        c=fixture([entry(matrix=pose(10.,2.,90.))])
        first=c.predictions(pose(5.))['main']
        second=c.predictions(pose(6.))['main']
        np.testing.assert_allclose(first, pose(10.,2.,90.), atol=1e-9)
        np.testing.assert_allclose(second, pose(10.,3.,90.), atol=1e-9)

    def test_duplicate_stamp_id_and_identical_scan_bytes_cannot_vote(self):
        c=fixture()
        frame(c,0,scan_id='A',digest='bytesA')
        for i, name, digest in [(0,'different','bytesB'),(1,'A','bytesC'),(2,'C','bytesA')]:
            s=frame(c,i,scan_id=name,digest=digest)
            self.assertEqual(s['reason'],'duplicate_or_out_of_order_scan')
            self.assertEqual(s['confirmations'],1)
        self.assertFalse(frame(c,3,scan_id='D',digest='bytesD')['accepted'])
        self.assertTrue(frame(c,4,scan_id='E',digest='bytesE')['accepted'])

    def test_missing_or_timed_out_loser_cannot_make_winner_unique(self):
        c=fixture([entry(),entry('other','branch',pose(32.))])
        def timeout(rs):
            rs['other'].update(accepted=False,reason='time_budget',failed_gates=['time_budget'])
        for i, corrupt in enumerate([lambda rs: rs.pop('other'), timeout]):
            s=frame(c,i,change=corrupt)
            self.assertEqual(s['reason'],'incomplete_candidate_group')
            self.assertEqual(s['confirmations'],0)

    def test_aliases_cluster_by_registered_place_and_pose(self):
        other=dict(MAP,id='alias',generation=2)
        c=fixture([entry(),entry('alias','entrance',pose(-6.),binding=other,T_map_target=pose(6.).tolist())])
        s=frame(c,0)
        self.assertEqual(s['confirmations'],1)
        self.assertEqual(sorted(s['groups'][0]),['alias','main'])
        self.assertTrue(frame(c,2)['state']=='INITIALIZING')
        self.assertTrue(frame(c,3)['accepted'])
        for place, x in [('branch',0.), ('entrance',2.), ('branch',32.)]:
            c=fixture([entry(),entry('other',place,pose(x))])
            s=frame(c,0)
            self.assertEqual(s['reason'],'ambiguous_places')
            self.assertFalse(s['accepted'])

    def test_separated_scores_can_select_lower_rmse_or_stronger_overlap(self):
        for other_scores, expect in [((.15,.90),'main'), ((.10,1.),'other')]:
            c=fixture([entry(),entry('other','branch',pose(5.))])
            def change(rs):
                rs['main']['inlier_ratio'] = .85 if expect=='other' else .99
                rs['other']['rmse'],rs['other']['inlier_ratio']=other_scores
            s=frame(c,0,change=change)
            self.assertEqual(s['candidate_id'],expect)
            self.assertEqual(s['confirmations'],1)

    def test_innovation_motion_and_branch_hopping_close_outputs(self):
        c=fixture()
        s=frame(c,0,transform=lambda name,p: pose(.76) @ p)
        self.assertEqual(s['reason'],'entry_or_prediction_innovation')
        for i in range(1,4):
            s=frame(c,i)
        self.assertTrue(s['accepted'])
        s=frame(c,4,transform=lambda name,p: pose(.17) @ p)
        self.assertEqual(s['reason'],'local_motion_disagreement')
        self.assertEqual(s['state'],'DEGRADED')
        self.assertIsNone(s['T_map_W'])
        c=fixture()
        frame(c,0)
        s=frame(c,1,local=pose(8.))
        self.assertEqual(s['reason'],'implausible_local_motion')
        c=fixture([entry(),entry('other','branch',pose(2.))])
        def loser(name):
            return lambda rs: rs[name].update(rmse=.16,inlier_ratio=.70)
        for i in range(6):
            s=frame(c,i,change=loser('main' if i%2 else 'other'))
            self.assertFalse(s['localization_valid'])
            self.assertLessEqual(s['confirmations'],1)

    def test_each_weak_direction_and_coupled_geometry(self):
        # In the absence of a prior atlas the scan's map-plane principal axis
        # rotates with the weak horizontal eigenvector, including a 90-degree turn.
        for j, axis in enumerate(('longitudinal','longitudinal','yaw')):
            H=np.eye(3)*.4
            H[j,j]=.0001
            c=fixture()
            change=lambda rs: rs['main']['quality'].update(H_xy_scaled_yaw=H.tolist())
            s=frame(c,0,change=change)
            self.assertIn(axis,s['candidates'][0]['weak_axes'])
            self.assertIsNone(s['T_map_W'])
            if j<2:
                self.assertAlmostEqual(s['candidates'][0]['target_axis_deg']%180.,90.*j)
        c=fixture()
        class NorthCorridor:
            map_sha = MAP['sha256']
            def lookup(self, position): return 90.,.9,100
        c.atlas=NorthCorridor()
        s=frame(c,0,change=lambda rs: rs['main']['quality'].update(H_xy_scaled_yaw=np.diag([0.,.4,.4]).tolist()))
        self.assertIn('lateral',s['candidates'][0]['weak_axes'])
        H=[[.5,.4999,0.],[.4999,.5,0.],[0.,0.,.4]]
        c=fixture()
        s=frame(c,0,change=lambda rs: rs['main']['quality'].update(H_xy_scaled_yaw=H))
        self.assertEqual(s['candidates'][0]['weak_axes'],['longitudinal'])
        self.assertAlmostEqual(s['candidates'][0]['target_axis_deg']%180.,135.)

    def test_timeout_degrade_lost_fresh_cue_and_four_new_scans(self):
        c=fixture()
        for i in range(3): frame(c,i)
        last=BASE+300_000_000
        s=c.tick(last+100_000_000,last/1e9+.1,False)
        self.assertEqual(s['state'],'DEGRADED')
        self.assertFalse(s['localization_valid'])
        s=c.tick(last+3_000_000_000,last/1e9+3.,False)
        self.assertEqual(s['state'],'LOST')
        self.assertIsNone(s['candidate_id'])
        self.assertIsNone(s['T_map_source'])
        self.assertEqual(frame(c,24)['state'],'LOST')
        with self.assertRaisesRegex(ValueError,'fresh_cue'):
            c.recover([entry()],'initial')
        c.recover([entry(matrix=pose(.6))],'cue-2')
        sequence=[frame(c,i) for i in range(25,29)]
        self.assertEqual([s['state'] for s in sequence],['RECOVERING']*3+['TRACKING'])
        self.assertTrue(sequence[-1]['accepted'])

    def test_both_clocks_expire_and_rollback_latches(self):
        for ros,wall in [(0.,1.26),(1.26,0.)]:
            c=fixture()
            for i in range(3): frame(c,i)
            s=c.tick(BASE+300_000_000+int(ros*1e9),1.3+wall)
            self.assertEqual(s['state'],'DEGRADED')
        c=fixture()
        frame(c,1)
        self.assertEqual(c.tick(BASE,1.3)['reason'],'clock_rollback_restart_required')
        with self.assertRaisesRegex(ValueError,'recovery_requires'):
            c.recover([entry()],'cue-new')

    def test_short_degradation_requires_reconfirmation(self):
        c=fixture()
        for i in range(3): frame(c,i)
        c.reject('match_timeout')
        self.assertEqual(c.snapshot()['state'],'DEGRADED')
        s=[frame(c,i) for i in range(3,7)]
        self.assertEqual([r['accepted'] for r in s],[False,False,False,True])

    def test_two_hz_reconfirmation_with_delayed_measurement_clock(self):
        c=fixture()
        rows=[]
        for i in range(8):
            stamp=BASE+i*500_000_000
            wall=stamp/1e9+.35
            local=pose()
            c.note_pair(stamp,local,wall)
            rs={'main':reply(c,'main',stamp,str(stamp),local,local)}
            if i==3: rs['main'].update(accepted=False,reason='weak_geometry')
            rows.append(c.observe(stamp,str(stamp),local,rs,stamp+400_000_000,wall))
        self.assertEqual([s['state'] for s in rows[3:]],['DEGRADED']+['RECOVERING']*3+['TRACKING'])

    def test_tracking_request_finishes_after_state_ages_into_full_group_mode(self):
        c=LocalizationState(Gates(validity_s=1.0))
        c.bind(MAP,1,[entry('center'),entry('offset',matrix=pose(.05))],'lidar','gicp')
        for i in range(3): frame(c,i)
        last=c.snapshot()['last_valid_stamp_ns']
        # A single tracking request is dispatched 0.6 s after the last trusted stamp.
        stamp=last+600_000_000
        local=pose(.10)
        c.note_pair(stamp,local,stamp/1e9)
        predictions=c.predictions(local)
        self.assertEqual(len(predictions),1)
        matches={key:reply(c,key,stamp,str(stamp),local,p) for key,p in predictions.items()}
        # Received within this scan's 0.75 s freshness but previous fix is now 1.01 s old.
        after=last+1_010_000_000
        s=c.observe(stamp,str(stamp),local,matches,after,after/1e9,submitted_predictions=predictions)
        self.assertEqual((s['state'],s['reason']),('DEGRADED','awaiting_full_group'))
        self.assertEqual((s['confirmations'],s['consecutive_failures']),(0,0))
        self.assertEqual(s['last_valid_stamp_ns'],last)
        self.assertIsNone(s['T_map_W'])
        self.assertEqual(len(c.predictions(local)),2)

    def test_moving_full_group_reconfirmation_outlives_original_transform(self):
        def sequence():
            c=fixture([entry('center'),entry('offset',matrix=pose(.05))])
            def submit(sec,x,innovation,yaw=0.):
                t=round(sec*1e9)
                now=t+200_000_000
                local=pose(x)
                c.note_pair(t,local,sec+.2)
                predictions=c.predictions(local)
                matches={key:reply(c,key,t,str(t),local,pose(x+innovation,yaw=yaw)) for key in predictions}
                return c.observe(t,str(t),local,matches,now,sec+.2,submitted_predictions=predictions)
            for sec in [192.1,192.6,193.1]: last=submit(sec,0.,0.)
            self.assertTrue(last['accepted'])
            for sec,innovation,reason in [(193.7,.223,'local_motion_disagreement'),
                                          (194.1,.227,'unresolved_displaced_candidate')]:
                rejected=submit(sec,(sec-193.1)*.70,innovation)
                self.assertEqual(rejected['reason'],reason)
            for j,(sec,innovation,yaw) in enumerate([(194.7,.190,0.),(195.2,.156,.3),(195.7,.131,0.)],1):
                active=submit(sec,(sec-193.1)*.70,innovation,yaw)
                self.assertEqual((active['state'],active['confirmations']),('RECOVERING',j))
                self.assertEqual(active['pending_since_ns'],round(194.7e9))
                self.assertEqual(active['last_valid_stamp_ns'],round(193.1e9))
                self.assertFalse(active['localization_valid'])
                self.assertIsNone(active['T_map_W'])
            self.assertGreater(c.motion[-1]['path']-c.last_trusted['odometry']['path'],1.5)
            return c,submit
        c,submit=sequence()
        restored=submit(196.26,(196.26-193.1)*.70,.12,.2)
        self.assertEqual(restored['state'],'TRACKING')
        self.assertTrue(restored['accepted'])
        self.assertEqual(restored['last_valid_stamp_ns'],round(196.26e9))
        c,_=sequence()
        self.assertEqual(c.tick(round(196.1e9),196.1,False)['state'],'LOST')

    def test_turning_uses_measurement_time_motion_and_rejects_broken_current_chain(self):
        def prepared():
            c=fixture([entry('center'),entry('alias')])
            for sec,angle in [(175.1,0.),(175.6,0.),(176.1,0.),(176.6,18.)]:
                t=round(sec*1e9)
                local=pose(yaw=angle)
                c.note_pair(t,local,sec)
                pred=c.predictions(local)
                raw={key:reply(c,key,t,str(t),local,p) for key,p in pred.items()}
                if sec==176.6:
                    for r in raw.values(): r.update(accepted=False,reason='gicp_not_converged')
                s=c.observe(t,str(t),local,raw,t+100_000_000,sec+.1,submitted_predictions=pred)
            self.assertEqual(s['state'],'DEGRADED')
            t=177_000_000_000
            local=pose(yaw=35.2)
            c.note_pair(t,local,177.)
            pred=c.predictions(local)
            aligned=pose(x=.009,yaw=35.27)
            raw={key:reply(c,key,t,str(t),local,aligned) for key in pred}
            return c,t,local,pred,raw
        c,t,local,pred,raw=prepared()
        c.note_pair(t+200_000_000,pose(yaw=48.),177.2)
        c.note_pair(t+400_000_000,pose(yaw=62.),177.4)
        s=c.observe(t,str(t),local,raw,t+428_000_000,177.428,submitted_predictions=pred)
        self.assertEqual((s['state'],s['confirmations']),('RECOVERING',1))
        b=next(r for r in s['candidates'] if r['id']==s['candidate_id'])
        self.assertAlmostEqual(b['identity_envelope_m'],.45+.001*35.2)
        self.assertAlmostEqual(b['anchor_residual_m'],.009)
        self.assertAlmostEqual(b['anchor_angle_deg'],.07)
        self.assertEqual(s['last_valid_stamp_ns'],round(176.1e9))
        self.assertIsNone(s['T_map_W'])
        c,t,local,pred,raw=prepared()
        c.note_pair(t+200_000_000,pose(10.,yaw=50.),177.2)
        s=c.observe(t,str(t),local,raw,t+428_000_000,177.428,submitted_predictions=pred)
        self.assertEqual(s['state'],'LOST')
        self.assertEqual(s['confirmations'],0)

    def test_group_freshness_is_bound_to_dispatched_phase_and_transform_ttl(self):
        c=fixture([entry('center'),entry('alias')])
        for i in range(3): frame(c,i)
        trusted=c.last_valid
        # A 0.90 s old result dispatched while TRACKING cannot borrow the search-group allowance.
        stamp=trusted+500_000_000
        local=pose(.05)
        c.note_pair(stamp,local,stamp/1e9)
        pred=c.predictions(local)
        r={k:reply(c,k,stamp,str(stamp),local,p) for k,p in pred.items()}
        s=c.observe(stamp,str(stamp),local,r,stamp+900_000_000,stamp/1e9+.9,
                    submitted_predictions=pred,submitted_state='TRACKING')
        self.assertEqual(s['reason'],'stale_or_future_scan')
        self.assertEqual(s['last_valid_stamp_ns'],trusted)
        # Matching consumes time while later exact pairs keep arriving. Both
        # complete native candidate groups finish within their 1.2 s budget.
        for i,age in enumerate((.952,.852,.90,.90),1):
            stamp=trusted+500_000_000+i*500_000_000
            pnow=stamp+round(age*1e9)
            for ns in range(c.motion[-1]['stamp']+100_000_000,pnow,100_000_000):
                c.note_pair(ns,local,ns/1e9)
            pred=c.predictions(local)
            rs={k:reply(c,k,stamp,str(stamp),local,p) for k,p in pred.items()}
            s=c.observe(stamp,str(stamp),local,rs,pnow,pnow/1e9,submitted_predictions=pred,submitted_state='DEGRADED')
            self.assertEqual(s['confirmations'],i)
            if i<4:
                self.assertIsNone(s['T_map_W'])
                self.assertEqual(s['last_valid_stamp_ns'],trusted)
        self.assertTrue(s['accepted'])
        self.assertAlmostEqual(s['remaining_validity_s'],c.g.validity_s-.90)
        c=LocalizationState(Gates(validity_s=.80,group_max_age_s=1.10))
        self.assertEqual(c.result_max_age(True),.80)
        self.assertEqual(c.result_max_age(False),.75)

    def test_expired_correction_can_reopen_only_inside_continuous_odometry_bounds(self):
        c=fixture()
        for i in range(3): frame(c,i)
        last=c.last_valid
        local=pose(.05)
        for ds in range(1,27):
            stamp=last+ds*100_000_000
            c.note_pair(stamp,local,stamp/1e9)
            state=c.tick(stamp,stamp/1e9)
        self.assertEqual((state['state'],state['reason']),('LOST','observation_expired'))
        self.assertTrue(state['bounded_recovery_eligible'])
        self.assertIsNone(state['T_map_W'])
        for i in range(4):
            stamp=last+(27+i)*100_000_000
            c.note_pair(stamp,local,stamp/1e9)
            pred=c.predictions(local)
            rs={k:reply(c,k,stamp,str(stamp),local,p) for k,p in pred.items()}
            state=c.observe(stamp,str(stamp),local,rs,stamp,stamp/1e9,submitted_predictions=pred)
            if i<3:
                self.assertEqual(state['state'],'RECOVERING')
                self.assertEqual(state['last_valid_stamp_ns'],last)
        self.assertTrue(state['accepted'])
        c=fixture()
        for i in range(3): frame(c,i)
        stamp=c.last_valid+2_600_000_000
        state=c.tick(stamp,stamp/1e9,False)
        self.assertFalse(state['bounded_recovery_eligible'])

    def test_tracking_single_representative_recovery_reopens_all(self):
        c=fixture([entry(),entry('alias','entrance',pose(.02))])
        for i in range(3): frame(c,i)
        self.assertEqual(len(c.predictions(pose(.075))),1)
        self.assertTrue(frame(c,3)['accepted'])
        c.reject('match_timeout')
        self.assertEqual(set(c.required_ids()),{'main','alias'})
        missing=frame(c,4,change=lambda rs: rs.pop('main'))
        self.assertEqual(missing['reason'],'incomplete_candidate_group')
        self.assertFalse(missing['localization_valid'])

    def test_automatic_recovery_uses_last_pose_and_fresh_confirmations(self):
        c=fixture([entry(matrix=pose(10.)),entry('alias','entrance',pose(10.01))])
        for i in range(3): frame(c,i)
        for i in range(3,6):
            frame(c,i,change=lambda rs:[r.update(accepted=False,reason='weak_geometry',
                                                 failed_gates=['weak_geometry']) for r in rs.values()])
        lost=c.snapshot()
        self.assertEqual(lost['state'],'LOST')
        self.assertTrue(lost['bounded_recovery_eligible'])
        self.assertIsNone(lost['T_map_W'])
        self.assertIsNotNone(lost['last_trusted_T_map_W'])
        old=lost['last_valid_stamp_ns']
        snapshots=[frame(c,i) for i in range(6,10)]
        self.assertEqual([s['state'] for s in snapshots],['RECOVERING']*3+['TRACKING'])
        self.assertEqual(snapshots[0]['recovery_mode'],'odometry_sequence')
        predicted=np.array(lost['last_trusted_T_map_W']) @ pose(.025*6)
        np.testing.assert_allclose(snapshots[0]['T_candidate'],predicted,atol=1e-9)
        self.assertTrue(all(s['last_valid_stamp_ns']==old and s['T_map_W'] is None for s in snapshots[:3]))
        self.assertGreater(snapshots[-1]['last_valid_stamp_ns'],old)

    def test_lost_chain_break_closes_search_but_repeated_ambiguity_only_closes_output(self):
        def lost():
            c=fixture()
            for i in range(3): frame(c,i)
            for i in range(3): c.reject('weak_geometry')
            return c
        for index,local in [(4,pose(5.)),(12,pose(.1))]:
            c=lost()
            s=frame(c,index,local=local)
            self.assertEqual(s['state'],'LOST')
            self.assertFalse(s['bounded_recovery_eligible'])
        c=lost()
        for i in range(3,10):
            s=frame(c,i,local=pose(.05+.26*(i-2)),
                    change=lambda rs:[r.update(accepted=False,reason='weak_geometry') for r in rs.values()])
        self.assertEqual(s['state'],'LOST')
        self.assertTrue(s['bounded_recovery_eligible'])
        self.assertIsNone(s['T_map_W'])
        c=fixture([entry(),entry('other','branch',pose(32.))])
        for i in range(3):
            frame(c,i,change=lambda rs:rs['other'].update(rmse=.17,inlier_ratio=.70))
        c.reject('match_timeout')
        for i in range(3,45):
            s=frame(c,i)
            self.assertEqual(s['reason'],'ambiguous_places')
            self.assertEqual(s['confirmations'],0)
            self.assertIsNone(s['T_map_W'])
        self.assertEqual(set(c.required_ids()),{'main','other'})

    def test_odometry_can_reopen_search_after_four_seconds_and_multiple_empty_windows(self):
        c=fixture()
        for i in range(3): frame(c,i,local=pose())
        last=c.last_valid
        for i in range(3,83):
            s=frame(c,i,local=pose(),change=lambda rs:rs['main'].update(accepted=False,reason='weak_geometry'))
            self.assertFalse(s['localization_valid'])
            self.assertEqual(s['last_valid_stamp_ns'],last)
        for i in range(83,87):
            s=frame(c,i,local=pose(),digest='unique'+str(i))
            self.assertEqual(s['accepted'],i==86)

    def test_drift_exhausts_place_identity_even_if_local_geometry_is_good(self):
        c=fixture()
        for i in range(3): frame(c,i,local=pose())
        for i in range(3,205):
            s=frame(c,i,local=pose((i-2)*.16),change=lambda rs:rs['main'].update(accepted=False,reason='weak_geometry'))
        for i in range(205,210):
            s=frame(c,i,local=pose((i-2)*.16))
            self.assertEqual(s['reason'],'insufficient_place_identity')
            self.assertFalse(s['accepted'])
            self.assertEqual(s['confirmations'],0)

    def test_stationary_initial_cue_waits_for_geometry_then_locks(self):
        c=fixture()
        for i in range(40):
            s=frame(c,i,local=pose(),change=lambda rs:rs['main'].update(accepted=False,reason='weak_geometry'))
            self.assertEqual(s['state'],'INITIALIZING')
        for i in range(40,43): s=frame(c,i,local=pose())
        self.assertTrue(s['accepted'])

    def test_same_place_bad_seed_with_fractionally_better_rmse_does_not_hide_good_seed(self):
        c=fixture([entry('center'),entry('offset',matrix=pose(.55,yaw=8.12))])
        estimate=pose(.025,yaw=.65)
        for i in range(3):
            s=frame(c,i,local=pose(),transform=lambda name,p:estimate,
                    change=lambda rs:rs['offset'].update(rmse=.08999))
            quality={v['id']:v for v in s['candidates']}
            self.assertEqual(quality['offset']['state_gate_reason'],'entry_or_prediction_innovation')
            self.assertEqual(quality['center']['state_gate_reason'],'passed')
            self.assertEqual(s['candidate_id'],'center')
        self.assertTrue(s['accepted'])
        self.assertEqual(c.required_ids(),['center'])
        c.reject('match_timeout')
        positions=c.predictions(pose())
        self.assertGreater(abs(positions['center'][0,3]-positions['offset'][0,3]),.50)
        # A geometrically tied alternative with a different place ID still vetoes both.
        c=fixture([entry('center'),entry('offset','other_branch',pose(.55,yaw=8.12))])
        s=frame(c,0,transform=lambda name,p:estimate,change=lambda rs:rs['offset'].update(rmse=.08999))
        self.assertEqual(s['reason'],'ambiguous_places')

    def test_stationary_entry_can_retry_large_innovations_or_group_deadlines(self):
        c=fixture()
        for i in range(18):
            s=frame(c,i,local=pose(),transform=lambda name,p:pose(.6))
            c.reject('match_timeout')
            self.assertEqual(s['state'],'INITIALIZING')
            self.assertIsNone(s['T_map_W'])
        for i in range(18,21): s=frame(c,i,local=pose())
        self.assertTrue(s['accepted'])

    def test_map_reload_rejects_old_response_without_consuming_new_scan(self):
        c=fixture()
        for i in range(3): frame(c,i)
        c.bind(dict(MAP,version='survey-2'),2,[entry()],'lidar','gicp')
        old=lambda rs: rs['main'].update(map_version=MAP['version'],generation=1)
        s=frame(c,3,change=old)
        self.assertEqual(s['reason'],'result_map_binding_mismatch')
        self.assertEqual(s['confirmations'],0)
        self.assertIsNone(s['last_valid_stamp_ns'])
        self.assertEqual(frame(c,3)['confirmations'],1)

    def test_bad_stamp_or_source_and_wrong_matrix(self):
        c=fixture()
        s=c.observe(BASE+5_000_000_000,'future',pose(),{},BASE,1.)
        self.assertEqual(s['reason'],'stale_or_future_scan')
        self.assertEqual(frame(c,0)['confirmations'],1)
        for changes, reason in [(dict(source_frame='bad'),'result_identity_mismatch'),
                                (dict(T_map_W=pose(3.).tolist()),'inconsistent_correction')]:
            s=frame(c,1 if reason=='result_identity_mismatch' else 2,change=lambda rs:rs['main'].update(changes))
            self.assertEqual(s['reason'],reason)
            self.assertFalse(s['localization_valid'])

    def test_false_backend_accept_and_missing_geometry(self):
        for change in [lambda rs:rs['main'].pop('quality'),
                       lambda rs:rs['main'].update(converged=False),
                       lambda rs:rs['main'].update(weak_ratio=float('nan'))]:
            s=frame(fixture(),0,change=change)
            self.assertFalse(s['accepted'])
            self.assertEqual(s['confirmations'],0)

    def test_strict_map_bound_cue_and_external_manifest(self):
        with tempfile.TemporaryDirectory() as d:
            root=Path(d)
            m=dict(MAP,path='map.pcd',units='m',gravity='+Z up',origin='offline')
            (root/'m.json').write_text(json.dumps(m))
            ext=dict(m,id='external')
            (root/'e.json').write_text(json.dumps(ext))
            obj=dict(map_id=MAP['id'],version=MAP['version'],sha256=MAP['sha256'],cue_id='c',
                     entries=[entry(),entry('e','remote',map_manifest='e.json',
                                           target={k:ext[k] for k in MAP},T_map_target=pose(32.).tolist())])
            self.assertEqual(len(entry_configuration(root/'m.json',json.dumps(obj))['maps']),2)
            bad=copy.deepcopy(obj)
            bad['entries'][1].pop('T_map_target')
            with self.assertRaisesRegex(ValueError,'missing_survey_transform'):
                entry_configuration(root/'m.json',json.dumps(bad))
            with self.assertRaisesRegex(ValueError,'entry_map_mismatch'):
                entry_configuration(root/'m.json',json.dumps(dict(obj,version='old')))
            with self.assertRaises(ValueError):
                Gates(confirm_frames=1)


if __name__ == '__main__':
    unittest.main(verbosity=2)
