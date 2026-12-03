#!/usr/bin/env python3
"""R3 offline ROS adapter for localization_state.LocalizationState."""
import json
import math
import signal
import threading
import time
from collections import Counter
from concurrent.futures import ThreadPoolExecutor
from dataclasses import fields
from pathlib import Path

import rclpy
from ament_index_python.packages import get_package_prefix
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped, TransformStamped
from nav_msgs.msg import Odometry
from rcl_interfaces.msg import SetParametersResult
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rclpy.signals import SignalHandlerOptions
from rosgraph_msgs.msg import Clock as ClockMessage
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger
from tf2_msgs.msg import TFMessage

from localization_io import assign_transform, se3
from corridor_geometry import WallAtlas
from localization_state import Gates, LocalizationState
from localizer import Localizer, PREFIX, rostime
from r3_workers import MapWorkers, entry_configuration, target_key


class R3Localizer(Localizer):
    """Reuse R2 input validation, exact pairing, clocks, queue eviction and JSONL events."""
    simulation_clock = True
    diagnostic_hardware = 'offline'

    def __init__(self):
        Node.__init__(self, 'culvert_localization_r3')
        defaults = dict(mode='A', backend='gicp', map_manifest='', entry_priors_json='',
                        imu_from_lidar_json='', match_hz=2.0, threads=2, radius=10.0, budget_ms=500.0,
                        group_budget_ms=1200.0,
                        pair_timeout_s=.25, stream_timeout_s=.75, max_stamp_age_s=.75, group_max_stamp_age_s=1.10,
                        max_future_s=.10,
                        queue_limit=8, record_path='', save_inputs=False, server_path='',
                        map_load_timeout_s=30., publish_test_tf=False, corridor_atlas='',
                        r34_enabled=False, r34_window_s=1.65, r34_parallel_search=False, r35_enabled=False,
                        r35_publish_directional_fix=False,
                        r33_enabled=False, prior_trajectory='', prior_trajectory_sha='', ready_file='')
        self.cfg = {k: self.declare_parameter(k, v).value for k, v in defaults.items()}
        cfg = self.cfg
        limits = {'match_hz': (.1, 20), 'threads': (1, 8), 'radius': (.1, 200), 'budget_ms': (1, 10000),
                  'group_budget_ms': (1, 10000),
                  'pair_timeout_s': (.01, 2), 'stream_timeout_s': (.1, 10), 'max_stamp_age_s': (.01, 10),
                  'group_max_stamp_age_s': (.01, 10),
                  'max_future_s': (0, 1), 'queue_limit': (1, 32), 'map_load_timeout_s': (.1, 120)}
        if (self.get_parameter('use_sim_time').value != self.simulation_clock or cfg['group_budget_ms'] < cfg['budget_ms'] or
                any(not lo <= cfg[k] <= hi for k, (lo, hi) in limits.items())):
            raise ValueError('invalid_r3_timing_or_resource_limits')
        self.mode = cfg['mode']
        if self.mode not in ('A', 'B') or cfg['backend'] not in ('icp', 'gicp'):
            raise ValueError('invalid_mode_or_backend')
        if self.mode == 'A':
            self.world, self.child, self.source = 'camera_init', 'imu', 'livo_lidar'
            topics = ('/culvert_source/state', '/culvert_source/scan')
        else:
            self.world, self.child, self.source = 'test_odom', 'test_base_link', 'test_base_link'
            topics = ('/culvert_test/odom', '/culvert_test/localization_cloud')
        self.extrinsic = None
        if self.mode == 'A' and cfg['imu_from_lidar_json']:
            self.extrinsic = se3(json.loads(cfg['imu_from_lidar_json']))
        options = {f.name: self.declare_parameter(f.name, f.default).value for f in fields(Gates)
                   if f.name not in ('max_age_s', 'group_max_age_s', 'max_future_s')}
        core_type = LocalizationState
        self.submap_window = None
        self.r34_input_live = False
        if cfg['r34_enabled'] and (not cfg['r33_enabled'] or cfg['backend'] != 'gicp' or
                                   not .5 <= cfg['r34_window_s'] <= 2.):
            raise ValueError('r34_requires_r33_gicp_and_bounded_window')
        if cfg['r33_enabled']:
            from r33_state import R33State
            core_type = R33State
            if self.mode != 'A' or self.extrinsic is None or not cfg['prior_trajectory'] or not cfg['prior_trajectory_sha']:
                raise ValueError('r33_requires_fixed_primary_and_imu_lidar')
        if cfg['r34_enabled']:
            from r34_state import R34State
            from r34_submap import ScanWindow
            core_type = R34State
            self.submap_window = ScanWindow(cfg['r34_window_s'])
        if cfg['r35_enabled']:
            if not cfg['r34_enabled']:
                raise ValueError('r35_requires_r34')
            from r35_state import R35State
            core_type = R35State
        if cfg['r35_publish_directional_fix'] and not (cfg['r35_enabled'] and self.simulation_clock):
            raise ValueError('directional_fix_requires_r35_replay')
        self.core = core_type(Gates(**options,max_age_s=cfg['max_stamp_age_s'],
                                           group_max_age_s=cfg['group_max_stamp_age_s'],max_future_s=cfg['max_future_s']))
        if cfg['save_inputs'] and not cfg['record_path']:
            raise ValueError('save_inputs_requires_new_record_path')
        self.file = open(cfg['record_path'], 'x', encoding='utf-8', buffering=1) if cfg['record_path'] else None
        self.input_dir = Path(cfg['record_path']+'.inputs') if cfg['save_inputs'] else None
        if self.input_dir:
            self.input_dir.mkdir()
        binary = cfg['server_path'] or str(Path(get_package_prefix('culvert_registration')) /
                                           'lib/culvert_registration/registration_server')
        if cfg['r34_parallel_search'] and not cfg['r34_enabled']:
            raise ValueError('parallel_search_requires_r34')
        self.workers = MapWorkers(binary, restartable=cfg['r33_enabled'],
                                  parallel_search=cfg['r34_parallel_search'])
        self.geometry = self.last_pair_entry = self.verified_plan = None
        self.retry_at = self.retry_count = self.guard_revision = 0
        self.pool = ThreadPoolExecutor(max_workers=1, thread_name_prefix='r3_registration')
        self.abort = threading.Event()
        self.job = self.pending_load = self.latest = self.meta = self.generation = self.seed = self.prior = None
        self.bindings = {}
        self.epoch = self.token = self.ros_now = self.last_accept = 0
        self.accept_wall = self.last_clock_wall = self.last_diag = self.last_submit = 0.
        self.clock_latched = False
        self.clock_status, self.seed_issue, self.map_issue, self.last_frame_issue = 'waiting_for_clock', '', '', ''
        self.pairs, self.mark, self.arrival = {}, {'scan': 0, 'pose': 0}, {'scan': 0., 'pose': 0.}
        self.counts = Counter()
        self.pub_event = self.create_publisher(String, PREFIX+'decision', 64)
        self.pub_state = self.create_publisher(String, PREFIX+'state', 8)
        self.pub_diag = self.create_publisher(DiagnosticArray, PREFIX+'diagnostics', 5)
        self.pub_candidate = self.create_publisher(PoseStamped, PREFIX+'candidate', 5)
        self.pub_pose = self.create_publisher(PoseStamped, PREFIX+'map_pose', 5)
        self.pub_directional = (self.create_publisher(PoseStamped, PREFIX+'directional_pose', 5)
                                if cfg['r35_enabled'] else None)
        self.pub_directional_fix = None
        if cfg['r35_publish_directional_fix']:
            from culvert_livo_adapter.msg import DirectionalFix
            self.directional_fix_type = DirectionalFix
            self.pub_directional_fix = self.create_publisher(DirectionalFix, PREFIX+'directional_fix', 16)
        self.pub_corr = self.create_publisher(TransformStamped, PREFIX+'correction', 5)
        self.pub_permit = self.create_publisher(Bool, PREFIX+'navigation_permit', 5)
        self.pub_tf = self.create_publisher(TFMessage, PREFIX+'tf', 5) if cfg['publish_test_tf'] else None
        qos = QoSProfile(depth=cfg['queue_limit'], reliability=ReliabilityPolicy.BEST_EFFORT)
        self.create_subscription(Odometry, topics[0], lambda msg: self.input('pose', msg), qos)
        self.create_subscription(PointCloud2, topics[1], lambda msg: self.input('scan', msg), qos)
        self.subscribe_measurement_clock()
        self.create_service(Trigger, PREFIX+'reload_map', self.reload)
        self.create_service(Trigger, PREFIX+'recover', self.recover)
        self.timer = self.create_timer(.02, self.tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.add_on_set_parameters_callback(self.set_params)
        self.load()

    def subscribe_measurement_clock(self):
        self.create_subscription(ClockMessage, '/clock', self.clock_msg,
                                 QoSProfile(depth=64, reliability=ReliabilityPolicy.BEST_EFFORT))

    def set_params(self, params):
        return SetParametersResult(successful=all(p.name in ('map_manifest', 'entry_priors_json') and
                                                  isinstance(p.value, str) for p in params),
                                   reason='map and entry changes take effect on reload_map or recover')

    def configured(self):
        return entry_configuration(self.get_parameter('map_manifest').value,
                                   self.get_parameter('entry_priors_json').value)

    def load(self):
        self.abort.set()
        self.geometry = self.last_pair_entry = self.verified_plan = None
        self.retry_at = self.retry_count = 0
        self.guard_revision += 1
        self.discard('map_changed')
        self.epoch += 1
        self.core.reset('map_changed')
        self.bindings = {}
        self.meta = self.generation = self.seed = self.prior = self.pending_load = None
        self.last_accept = self.accept_wall = 0
        self.map_issue, self.seed_issue = 'map_loading', ''
        try:
            self.pending_load = self.configured()
            self.core.atlas = (WallAtlas(self.cfg['corridor_atlas'],self.pending_load['primary']['sha256'])
                               if self.cfg['corridor_atlas'] else None)
            if self.cfg['r33_enabled']:
                if len(self.pending_load['maps']) != 1:
                    raise ValueError('r33_requires_one_fixed_map')
                self.verified_plan = self.pending_load
        except (OSError, KeyError, TypeError, ValueError) as exc:
            self.pending_load = self.verified_plan = None
            self.map_issue = str(exc)[:160]
            self.core.reset(self.map_issue)
            self.event('map', self.map_issue)
        self.publish_state(self.core.snapshot())

    def discard(self, reason):
        super().discard(reason)
        if self.submap_window is not None:
            self.submap_window.clear()

    def input(self, stream, msg):
        if self.submap_window is not None:
            self.check_input_continuity(time.monotonic())
        super().input(stream, msg)
        if self.latest:
            entry = self.latest
            previous = self.core.state
            self.core.note_pair(entry['stamp'], entry['data']['pose'], time.monotonic())
            if self.core.anchor is None:
                self.core.predictions(entry['data']['pose'])
            if self.cfg['r33_enabled'] and (not self.last_pair_entry or entry['stamp'] > self.last_pair_entry['stamp']):
                self.last_pair_entry = entry
                if self.submap_window is not None and self.core.motion and not self.core.rollback:
                    self.submap_window.add(entry['stamp'], entry['data']['pose'], entry['data']['scan'],
                                           self.core.motion[-1]['chain'])
                self.review_propagation(entry)
            if self.core.state != previous:
                state = self.core.snapshot()
                self.event('transition', state['reason'], entry['stamp'], **self.record_fields(state))
                self.publish_state(state)

    def review_propagation(self, entry):
        if not self.core.trusted or not self.geometry or entry['stamp'] <= self.core.last_valid:
            return
        latest = entry['data']
        pose = self.core.trusted['correction'] @ latest['pose']
        scores = self.geometry.guard(latest['scan'], pose)
        reason = self.core.check_propagation(scores)
        if reason:
            self.guard_revision += 1
            self.core.worker_stopped(reason)
            self.event('propagation', reason, entry['stamp'], samples=scores[0], cost_m=scores[1],
                       hit20=scores[2], alternative_cost_m=scores[3], last_valid_stamp_ns=self.core.last_valid)

    def restart_worker(self, reason, stamp, detail):
        self.abort.set()
        self.discard(reason)
        self.epoch += 1
        self.guard_revision += 1
        self.meta = self.generation = self.bindings = None
        self.last_pair_entry = None
        self.map_issue = 'worker_reloading'
        self.core.worker_stopped(self.map_issue)
        self.retry_count += 1
        self.retry_at = time.monotonic() + min(4., .2 * 2 ** min(self.retry_count - 1, 5))
        self.pending_load = self.verified_plan
        self.event('worker_error', reason, stamp, detail=detail, retry=self.retry_count)
        self.publish_state(self.core.snapshot())

    def load_workers(self, plan, deadline, rebuild):
        geometry = self.geometry
        if self.cfg['r33_enabled'] and geometry is None:
            from place_evidence import PlaceEvidence
            meta = plan['primary']
            geometry = PlaceEvidence(meta['path'], meta['sha256'], self.cfg['prior_trajectory'],
                                     self.cfg['prior_trajectory_sha'], self.extrinsic)
        return self.workers.load(plan, self.abort, deadline, rebuild=rebuild), geometry

    def recover(self, request, response):
        try:
            plan = self.configured()
            if self.clock_status != 'running' or self.clock_latched or not self.meta:
                raise ValueError('recovery_requires_running_clock_and_map')
            if target_key(plan['primary']) != target_key(self.meta) or not set(plan['maps']) <= set(self.bindings):
                raise ValueError('map_change_requires_reload')
            rows = self.bound_entries(plan)
            self.core.recover(rows, plan['cue_id'], self.ros_now, time.monotonic())
            if self.cfg['r33_enabled']:
                self.verified_plan = plan
                self.guard_revision += 1
            self.discard('new_recovery_cue')
            self.prior, self.seed = None, se3(rows[0]['matrix'])
            self.event('recovery', 'new_entry_cue', cue_id=plan['cue_id'])
            response.success, response.message = True, 'recovering'
        except (OSError, KeyError, TypeError, ValueError) as exc:
            response.success, response.message = False, str(exc)[:160]
        self.publish_state(self.core.snapshot())
        return response

    def bound_entries(self, plan):
        return [dict(row, binding=self.bindings[row['target_key']]) for row in plan['entries']]

    def streams_ok(self, wall):
        fresh = self.clock_status == 'running' and all(
            arrival and wall-arrival <= self.cfg['stream_timeout_s'] for arrival in self.arrival.values())
        if self.submap_window is not None:
            return bool(fresh and self.last_pair_entry and
                        wall-self.last_pair_entry['wall'] <= self.cfg['stream_timeout_s'])
        return fresh

    def check_input_continuity(self, wall):
        live = self.streams_ok(wall)
        if self.submap_window is not None:
            if self.r34_input_live and not live:
                self.guard_revision += 1
                self.discard('source_pair_stream_gap')
                self.core.worker_stopped('input_stopped')
                self.last_pair_entry = None
                state = self.core.snapshot()
                self.event('transition', state['reason'], **self.record_fields(state))
                self.publish_state(state)
            self.r34_input_live = live
        return live

    def tick(self):
        wall = time.monotonic()
        self.check_clock()
        self.expire(wall)
        live = self.check_input_continuity(wall)
        previous = self.core.state
        pending = None
        if self.job and self.job[0]=='match' and self.job[1:3]==(self.epoch,self.token) and wall <= self.job[4]['deadline']:
            pending = self.job[4]['stamp']
        snapshot = self.core.tick(self.ros_now, wall, live, pending_stamp=pending)
        if self.clock_latched and not self.core.rollback:
            self.core.invalidate_clock()
            snapshot = self.core.snapshot()
        if previous != self.core.state:
            self.event('transition', snapshot['reason'], **self.record_fields(snapshot))
            self.publish_state(snapshot)
        if self.job and self.job[3].done():
            job, self.job = self.job, None
            self.finish(job)
        if self.job and self.job[0] == 'match':
            ctx = self.job[4]
            if not ctx['expired'] and wall > ctx['deadline']:
                ctx['expired'] = True
                if self.job[1:3] == (self.epoch, self.token):
                    self.core.no_result('match_timeout',ctx['stamp'])
                    self.publish_state(self.core.snapshot())
                self.event('deadline', 'match_timeout', ctx['stamp'], result_epoch=self.job[1])
        if not self.job and self.pending_load and wall >= self.retry_at:
            plan, self.pending_load = self.pending_load, None
            self.abort = threading.Event()
            deadline = wall+self.cfg['map_load_timeout_s']
            rebuild = self.retry_count > 0
            future = self.pool.submit(self.load_workers, plan, deadline, rebuild)
            self.job = ('load', self.epoch, self.token, future, dict(plan=plan, deadline=deadline, rebuild=rebuild))
        if not self.job and self.latest and wall-self.last_submit >= 1./self.cfg['match_hz']:
            entry, self.latest = self.latest, None
            self.submit(entry, wall)
        if wall-self.last_diag >= .2:
            self.publish_state(self.core.snapshot())
            self.last_diag = wall

    def submit(self, entry, wall):
        stamp, local = entry['stamp'], entry['data']['pose']
        search = self.core.state != 'TRACKING'
        group = len(self.core.required_ids()) > 1 or (self.cfg['r33_enabled'] and search)
        limit = self.cfg['group_budget_ms'] if group else self.cfg['budget_ms']
        deadline = entry['wall']+limit/1000.
        reason = self.map_issue or self.seed_issue or self.freshness(stamp)
        if not reason and wall >= deadline:
            reason = 'queue_time_budget'
        if not reason and not self.streams_ok(wall):
            reason = 'input_stopped'
        if not reason and self.core.state == 'LOST' and not self.core.required_ids():
            reason = self.core.reason
        if reason:
            if reason == 'queue_time_budget':
                self.core.no_result(reason,stamp)
                self.publish_state(self.core.snapshot())
            self.event('drop', reason, stamp)
            return
        predictions = {k: v.tolist() for k, v in self.core.predictions(local).items()}
        if not predictions:
            self.event('drop', 'no_entry_prior', stamp)
            return
        points = entry['data']['scan']
        selected = points[::max(1, math.ceil(len(points)/12000))]
        path = self.input_dir / f'{self.epoch}_{stamp}.npz' if self.input_dir else None
        bindings = ({k: self.core.binding for k in predictions} if self.cfg['r33_enabled'] else
                    {k: v['target'] for k, v in self.core.entries.items()})
        ctx = dict(stamp=stamp, submitted_state=self.core.state, started=wall, pair_wall=entry['wall'], pair_wait_ms=entry['pair_wait_ms'],
                   queue_wait_ms=(wall-entry['wall'])*1000.-entry['pair_wait_ms'], deadline=deadline,
                   watchdog=deadline+(.25 if self.cfg['r33_enabled'] else max(1., self.cfg['stream_timeout_s'])),
                   expired=False, local=local, geometry=self.geometry, search=search, atlas=self.core.atlas,
                   global_search=search and self.core.trial is None and self.core.state != 'INITIALIZING',
                   guard_revision=self.guard_revision,
                   predictions=predictions, points=selected, input_points=len(points), path=path,
                   primary=self.core.binding, bindings=bindings,
                   source_frame=self.source, **{k:self.cfg[k] for k in ('backend', 'threads', 'radius', 'budget_ms')})
        if self.cfg['r35_enabled'] and search and self.core.same_place_request(stamp, wall):
            ctx.update(same_place=True, global_search=False)
        elif self.submap_window is not None:
            self.core.submap_request(self.submap_window, ctx, wall)
        future = self.pool.submit(self.workers.match, ctx, self.abort)
        self.job = ('match', self.epoch, self.token, future, ctx)
        self.last_submit = wall
        self.event('submit', 'candidate_group', stamp, initial=next(iter(predictions.values())),
                   predictions=predictions, local=local.tolist(), entry_ids=list(predictions),
                   input_points=len(points),submitted_points=len(selected),group_budget_ms=limit,submitted_state=ctx['submitted_state'],
                   result_max_age_s=self.core.result_max_age(ctx['submitted_state']!='TRACKING'),
                   submap_requested=bool(ctx.get('submap_history')), same_place=bool(ctx.get('same_place')))

    def record_fields(self, snapshot):
        fields = {k:v for k,v in snapshot.items() if k not in ('reason', 'map')}
        return self.core.reporting(fields) if self.cfg['r35_enabled'] else fields

    def finish(self, job):
        op, epoch, token, future, ctx = job
        stamp, wall = ctx.get('stamp', 0), time.monotonic()
        if epoch != self.epoch or (op == 'match' and token != self.token):
            self.event('drop', 'late_result', stamp, result_epoch=epoch)
            return
        try:
            result = future.result()
        except Exception as exc:
            if self.cfg['r33_enabled']:
                self.restart_worker('worker_io_or_load_failure', stamp, str(exc)[:180])
                return
            self.meta = self.generation = None
            self.map_issue = 'worker_requires_reload'
            self.core.invalidate(self.map_issue)
            self.event('worker_error', self.map_issue, stamp, detail=str(exc)[:180])
            self.publish_state(self.core.snapshot())
            return
        if op == 'load':
            result, geometry = result
            plan = ctx['plan']
            if wall > ctx['deadline']:
                if self.cfg['r33_enabled']:
                    self.restart_worker('map_load_timeout', stamp, 'initialization or reload deadline')
                    return
                self.map_issue = 'map_load_timeout'
                self.core.reset(self.map_issue)
            else:
                self.bindings = result
                self.meta = plan['primary']
                self.generation = self.bindings[target_key(self.meta)]['generation']
                rows = self.bound_entries(plan)
                self.seed, self.map_issue = se3(rows[0]['matrix']), ''
                self.geometry = geometry
                bind = self.core.rebind if ctx['rebuild'] else self.core.bind
                bind(self.meta, self.generation, rows, self.source, self.cfg['backend'], plan['cue_id'])
                if self.cfg['ready_file']:
                    Path(self.cfg['ready_file']).touch()
                if ctx['rebuild']:
                    self.event('worker_reloaded', 'fixed_map_verified', previous_failures=self.retry_count)
                    self.retry_count = 0
            self.event('map', self.map_issue or 'loaded', bindings=list(result.values()), seed_issue=self.seed_issue,
                       cue_id=plan['cue_id'])
            self.publish_state(self.core.snapshot())
            return
        replies, fingerprint = result[:2]
        evidence = result[2] if self.cfg['r33_enabled'] else {}
        age_limit = self.core.result_max_age(ctx['submitted_state']!='TRACKING')
        reason = self.freshness(stamp)
        if reason in ('','stale_stamp'):
            reason = 'stale_stamp' if (self.ros_now-stamp)/1e9 > age_limit else ''
        if wall > ctx['deadline']:
            reason = 'match_timeout'
        if not reason and not self.streams_ok(wall):
            reason = 'input_stopped'
        if reason:
            if not ctx['expired']:
                self.core.no_result(reason,stamp)
            state = self.core.snapshot(observation_reason=reason)
        elif self.cfg['r33_enabled']:
            evidence['guard_revision'] = self.guard_revision
            old_lease = (self.core.last_trusted, self.core.last_valid, self.core.valid_wall,
                         self.core.longitudinal_uncertainty)
            old_full = self.core.last_full if self.cfg['r35_enabled'] else None
            state = self.core.observe_checked(ctx, replies, fingerprint, evidence, self.ros_now, wall)
            if state['reason'] == 'result_identity_mismatch':
                self.restart_worker('worker_result_identity_mismatch', stamp, state['reason'])
                return
            if state['accepted'] and self.last_pair_entry:
                self.review_propagation(self.last_pair_entry)
                if not self.core.trusted:
                    (self.core.last_trusted, self.core.last_valid, self.core.valid_wall,
                     self.core.longitudinal_uncertainty) = old_lease
                    if self.cfg['r35_enabled']:
                        self.core.last_full = old_full
                    state = self.core.snapshot()
        else:
            state = self.core.observe(stamp, str(stamp), ctx['local'], replies, self.ros_now, wall,
                                      fingerprint,ctx['predictions'],ctx['submitted_state'])
            if state['reason'] == 'result_map_binding_mismatch':
                # Old epochs are discarded above. A mismatched current worker needs a verified reload.
                self.map_issue = 'result_map_binding_mismatch_requires_reload'
                self.core.invalidate(self.map_issue)
                state = self.core.snapshot()
        if state['T_candidate'] is not None and state['last_seen_stamp_ns'] == stamp:
            self.pub_candidate.publish(self.pose_message(state['T_candidate'], stamp))
        directional = (self.pub_directional is not None and state['accepted'] and
                       self.core.trusted['observation_kind'] == 'directional')
        if directional:
            pose = self.pose_message(state['T_map_source'], stamp)
            self.pub_directional.publish(pose)
            if self.pub_directional_fix is not None:
                self.publish_directional_fix(state, pose, stamp)
        elif state['accepted']:
            self.last_accept, self.accept_wall = stamp, wall
            self.pub_pose.publish(self.pose_message(state['T_map_source'], stamp))
            tr = TransformStamped()
            tr.header.stamp, tr.header.frame_id, tr.child_frame_id = rostime(stamp), self.meta['frame'], self.world
            assign_transform(se3(state['T_map_W']), tr.transform.translation, tr.transform.rotation)
            self.pub_corr.publish(tr)
            if self.pub_tf is not None:
                tr.header.frame_id, tr.child_frame_id = 'test_map', 'test_odom'
                self.pub_tf.publish(TFMessage(transforms=[tr]))
        self.last_frame_issue = '' if state['accepted'] else state['reason']
        path = ctx['path']
        self.event('match', state['reason'], stamp, **self.record_fields(state),
                   result=replies.get(state['candidate_id']) if state['candidate_id'] else None,
                   replies=replies,predictions=ctx['predictions'],local=ctx['local'].tolist(),
                   submitted_state=ctx['submitted_state'],result_max_age_s=age_limit,result_age_s=(self.ros_now-stamp)/1e9,
                   scan_fingerprint=fingerprint, input_path=str(Path(path.parent.name)/path.name) if path else None,
                   input_points=ctx['input_points'], submitted_points=len(ctx['points']),
                   runtime_stage_ms=evidence.get('timing_ms'),
                   channel=evidence.get('channel', 'single'), submap=evidence.get('submap'),
                   parallel_fine=evidence.get('parallel_fine', False),
                   pair_wait_ms=ctx['pair_wait_ms'], queue_wait_ms=ctx['queue_wait_ms'],
                   end_to_end_ms=(wall-ctx['pair_wall'])*1000., wall_match_ms=(wall-ctx['started'])*1000.)
        self.publish_state(state)

    def pose_message(self, matrix, stamp):
        p = PoseStamped()
        p.header.frame_id, p.header.stamp = self.meta['frame'], rostime(stamp)
        assign_transform(se3(matrix), p.pose.position, p.pose.orientation)
        return p

    def publish_directional_fix(self, state, pose, stamp):
        observation = self.core.reporting(dict(state))
        anchor = observation['full_observation_stamp_ns']
        until = observation['directional_valid_until_ns']
        yaw = observation['directional_axis_yaw_deg']
        uncertainty = observation['longitudinal_uncertainty_m']
        if (pose.header.frame_id != 'map_gravity' or self.source != 'livo_lidar'
                or not observation['directional_valid']
                or observation['last_valid_stamp_ns'] != stamp
                or observation['quality_stamp_ns'] != stamp
                or anchor is None or anchor != self.last_accept or not 0 < anchor < stamp
                or until is None or yaw is None or not math.isfinite(yaw)
                or uncertainty is None or not 0. <= uncertainty <= .22
                or self.core.lease_expired(self.ros_now, time.monotonic())):
            self.counts['directional_fix_rejected'] += 1
            return
        until = min(until, stamp + 1_050_000_000, anchor + round(self.core.directional_seconds * 1e9))
        if until <= max(self.ros_now, stamp):
            self.counts['directional_fix_rejected'] += 1
            return
        msg = self.directional_fix_type()
        msg.header, msg.lidar_pose = pose.header, pose.pose
        angle = math.radians(yaw)
        msg.weak_axis_map.x, msg.weak_axis_map.y, msg.weak_axis_map.z = math.cos(angle), math.sin(angle), 0.
        msg.full_anchor_stamp, msg.valid_until = rostime(anchor), rostime(until)
        msg.longitudinal_uncertainty_m = uncertainty
        self.pub_directional_fix.publish(msg)
        self.counts['directional_fix_published'] += 1

    def publish_state(self, state):
        if self.cfg['r33_enabled'] and state['localization_valid'] and self.core.lease_expired(
                self.ros_now, time.monotonic()):
            self.core.worker_stopped('observation_expired')
            state = self.core.snapshot()
        if self.cfg['r35_enabled']:
            state = self.core.reporting(dict(state))
        fields = dict(state, measurement_clock_ns=self.ros_now, monotonic_ns=time.monotonic_ns(),
                      map_epoch=self.epoch, clock_status=self.clock_status, source_frame=self.source,
                      local_world_frame=self.world, map_issue=self.map_issue, entry_issue=self.seed_issue,
                      pending_pairs=len(self.pairs), ready_pairs=int(bool(self.latest)),
                      match_in_flight=bool(self.job and self.job[0]=='match'), counts=dict(self.counts))
        self.pub_state.publish(String(data=json.dumps(fields, allow_nan=False, separators=(',', ':'))))
        self.pub_permit.publish(Bool(data=False))
        diag = DiagnosticStatus()
        diag.name, diag.hardware_id, diag.message = 'culvert_localization_r3', self.diagnostic_hardware, state['state']
        diag.level = DiagnosticStatus.OK if state['localization_valid'] else DiagnosticStatus.WARN
        diag.values = [KeyValue(key=k, value=json.dumps(v, allow_nan=False, separators=(',', ':')))
                       for k, v in fields.items()]
        msg = DiagnosticArray()
        msg.header.stamp, msg.status = rostime(self.ros_now), [diag]
        self.pub_diag.publish(msg)

    def close(self):
        self.timer.cancel()
        self.abort.set()
        self.pool.shutdown(wait=True, cancel_futures=True)
        self.workers.close()
        if self.file:
            self.file.close()


def main(node_type=R3Localizer):
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = None
    stopping = False
    def stop(signum, frame):
        nonlocal stopping
        stopping = True
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    try:
        node = node_type()
        while not stopping and rclpy.ok():
            rclpy.spin_once(node, timeout_sec=.05)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        if node:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
