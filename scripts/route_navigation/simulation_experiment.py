"""Directed-route scoring and bounded fault scenarios for the virtual chassis."""
import csv
import json
import math
import os
import signal
import statistics
from pathlib import Path

from simulation_math import Pose, length, project, wrap


def load_route(path):
    route = json.loads(path.read_text(encoding='utf-8'))
    if route['frame'] != 'map' or not route['segments']:
        raise ValueError('virtual chassis needs a nonempty map-frame route')
    for entry in route['segments']:
        if entry['direction'] not in (1, -1):
            raise ValueError('route direction must be 1 or -1')
        entry['poses'] = [Pose(*p) for p in entry['points']]
        entry['length'] = length(entry['poses'])
        if entry['length'] <= 0.:
            raise ValueError('route segment must have positive length')
    return route


def initial_pose(route, scenario, lateral=None, heading=None):
    first = route['segments'][0]['poses'][0]
    default = {'straight': (-.14, .14), 'curve': (-.05, .10), 'real': (-.015, .025)}
    y, yaw = default.get(scenario, (0., 0.))
    y = y if lateral is None else lateral
    yaw = yaw if heading is None else heading
    return Pose(first.x - math.sin(first.yaw) * y, first.y + math.cos(first.yaw) * y,
                wrap(first.yaw + yaw))


def distribution(values):
    if not values:
        return None
    values = sorted(abs(v) for v in values)
    return {'rms': math.sqrt(statistics.fmean(v * v for v in values)),
            'p95': values[math.ceil(.95 * len(values)) - 1], 'max': values[-1],
            'count': len(values)}


class Experiment:
    FAILURES = {'gap': ['correction_gap'], 'obstacle': ['front_obstacle'],
                'obstacle-rear': ['rear_obstacle'],
                'faults': ['estop', 'observation_timeout', 'command_timeout', 'lease_expiry']}

    def __init__(self, simulator, args):
        self.sim, self.args = simulator, args
        self.plan = list(self.FAILURES.get(args.scenario, []))
        self.current = None
        self.events = []
        self.started_s = self.finished_s = None
        self.actual_start_s = self.running_since = None
        self.last_service = None
        self.error = ''
        self.frozen_pid = None

    def attempt(self, service, now):
        if self.last_service is not None and now - self.last_service < .65:
            return
        if self.sim.call(service):
            self.last_service = now

    def tick(self, now):
        simulator = self.sim
        route = simulator.route_state
        state = route.get('state', 'IDLE')
        ready = simulator.gate_state.get('ready', False)
        running = state == 'RUNNING'
        if self.args.manual or self.finished_s is not None:
            return
        if running:
            if self.running_since is None:
                self.running_since = now
            if self.actual_start_s is None:
                self.actual_start_s = now
        else:
            self.running_since = None

        validated = bool(route) and not route.get('validation', 'await_map')
        if self.actual_start_s is None and ready and validated and state in ('IDLE', 'CANCELED'):
            if self.started_s is None:
                self.started_s = now
            if now - self.started_s >= 1.:
                self.attempt('start', now)
        elif self.actual_start_s is None and not (ready and validated):
            self.started_s = None
        if state == 'COMPLETED':
            if self.plan or self.current is not None:
                self.error = 'route completed before all requested injections'
            self.finished_s = now
            return
        if now > self.args.timeout:
            self.error = f'timeout in {state}: {route.get("reason", "")} '
            self.finished_s = now
            self.stop_frozen()
            simulator.call('cancel')
            return

        if self.current is not None:
            self.drive_injection(now, state, ready)
        elif (self.plan and running and self.running_since is not None and
              now - self.running_since > .45 and abs(simulator.current_twist[0]) > .10):
            kind = self.plan[0]
            if kind == 'rear_obstacle' and route.get('direction') != -1:
                return
            if kind not in ('command_timeout', 'lease_expiry') or self.find_pid(kind) is not None:
                self.plan.pop(0)
                self.begin_injection(kind, now)

    def find_pid(self, kind):
        controller = kind == 'command_timeout'
        value = self.args.controller_pid if controller else self.args.localization_pid
        executable = 'controller_server' if controller else 'culvert_continuous_localization_node'
        if value is None:
            registry = self.args.output / 'pids'
            if not registry.is_file():
                return None
            for line in registry.read_text().splitlines():
                parts = line.split()
                if len(parts) >= 2 and parts[0].isdigit() and parts[1] == executable:
                    value = int(parts[0])
                    break
        if value is None or value <= 1:
            return None
        candidate = Path('/proc') / str(value)
        try:
            in_session = (candidate / 'cgroup').read_text() == Path('/proc/self/cgroup').read_text()
            if in_session and (candidate / 'exe').resolve(strict=True).name == executable:
                return value
        except (FileNotFoundError, PermissionError):
            pass
        return None

    def begin_injection(self, kind, now):
        simulator = self.sim
        event = dict(kind=kind, start_s=now, travel_at_start_m=simulator.travel,
                     pose_at_start=[simulator.pose.x, simulator.pose.y, simulator.pose.yaw],
                     speed_at_start_mps=simulator.current_twist[0],
                     phase='active', max_abs_speed_before_resume_mps=0.)
        self.events.append(event)
        self.current = event
        if kind in ('front_obstacle', 'rear_obstacle'):
            direction = 1 if kind == 'front_obstacle' else -1
            base = simulator.pose
            disk = (base.x + direction * .43 * math.cos(base.yaw),
                    base.y + direction * .43 * math.sin(base.yaw), .105)
            simulator.disk = simulator.probe = disk
            event['obstacle_map_x_m'], event['obstacle_map_y_m'], event['obstacle_radius_m'] = disk
        elif kind == 'correction_gap':
            simulator.send_fixes = False
            event['last_fix_before_gap_s'] = simulator.latest_fix_s
        elif kind == 'observation_timeout':
            simulator.send_cloud = False
        elif kind == 'estop':
            simulator.set_estop(True)
        elif kind in ('command_timeout', 'lease_expiry'):
            pid = self.find_pid(kind)
            os.kill(pid, signal.SIGSTOP)
            self.frozen_pid = event['frozen_pid'] = pid

    def stop_frozen(self):
        if self.frozen_pid is not None:
            try:
                os.kill(self.frozen_pid, signal.SIGCONT)
            except ProcessLookupError:
                pass
            self.frozen_pid = None

    def drive_injection(self, now, state, ready):
        simulator = self.sim
        event = self.current
        kind = event['kind']
        since = now - event['start_s']
        velocity = max(abs(v) for v in simulator.current_twist)
        if state in ('BLOCKED', 'PAUSED', 'STOPPING') and velocity < .005 and 'stop_s' not in event:
            event.update(stop_s=now, response_s=since,
                         distance_before_stop_m=simulator.travel - event['travel_at_start_m'],
                         gate_reason_at_stop=simulator.gate_state.get('reason', ''),
                         localization_state_at_stop=simulator.latest_state,
                         route_reason_at_stop=simulator.route_state.get('reason', ''))

        if event['phase'] == 'active':
            if kind in ('command_timeout', 'lease_expiry'):
                release = 'stop_s' in event or since > .60
            elif kind == 'correction_gap':
                release = since >= 9.974
            elif kind in ('front_obstacle', 'rear_obstacle'):
                release = ('stop_s' in event and now - event['stop_s'] >= .8) or since >= 9.
            else:
                release = since >= .95
            if not release:
                return
            event.update(release_s=now, phase='await_resume')
            if kind in ('front_obstacle', 'rear_obstacle'):
                simulator.disk = None
            elif kind == 'correction_gap':
                simulator.send_fixes = True
            elif kind == 'observation_timeout':
                simulator.send_cloud = True
            elif kind == 'estop':
                simulator.set_estop(False)
            else:
                self.stop_frozen()

        if event['phase'] == 'await_resume':
            event['max_abs_speed_before_resume_mps'] = max(
                abs(simulator.current_twist[0]), event['max_abs_speed_before_resume_mps'])
            if ready and state in ('BLOCKED', 'PAUSED'):
                event.setdefault('ready_after_recovery_s', now)
            else:
                event.pop('ready_after_recovery_s', None)
            ready_since = event.get('ready_after_recovery_s')
            if ready_since is not None and now - ready_since >= .9:
                event.update(resume_request_s=now, phase='resuming')
                self.attempt('resume', now)
            elif now - event['release_s'] > 8.:
                self.error = f'{kind} did not yield a recoverable blocked route ({state})'
                self.finished_s = now
                simulator.call('cancel')
        elif event['phase'] == 'resuming':
            if state == 'RUNNING':
                event.update(resumed_s=now, phase='done')
                simulator.probe = None
                self.current = None
            elif state in ('BLOCKED', 'PAUSED') and ready:
                self.attempt('resume', now)


def save_rows(path, names, rows):
    with path.open('w', newline='', encoding='utf-8') as stream:
        writer = csv.writer(stream)
        writer.writerow(names)
        writer.writerows(rows)


def summarize(simulator):
    experiment = simulator.experiment
    route = simulator.route
    evaluation = []
    route_length = sum(segment['length'] for segment in route['segments'])
    path_rows = []
    completed_length = 0.
    begin = experiment.actual_start_s
    end = experiment.finished_s
    for index, segment in enumerate(route['segments']):
        points = segment['poses']
        errors, heading, settled = [], [], []
        endpoint = None
        final_pose = None
        full_progress = 0.
        speeds = []
        for row in simulator.samples:
            now, pose, velocity, yaw_rate, current_segment, state = row[:6]
            if begin is None or now < begin or end is not None and now > end or current_segment != index:
                continue
            progress, lateral, yaw = project(pose, points)
            endpoint = math.hypot(pose.x - points[-1].x, pose.y - points[-1].y)
            errors.append(lateral)
            heading.append(yaw)
            speeds.append(velocity)
            final_pose = pose
            full_progress = max(progress, full_progress)
            if progress >= .50:
                settled.append(lateral)
            path_rows.append((now, index, segment['direction'], state, pose.x, pose.y, pose.yaw,
                              progress, lateral, yaw, endpoint, velocity, yaw_rate))
        completed_length += full_progress
        evaluation.append({'name': segment['name'], 'direction': segment['direction'],
                           'length_m': segment['length'], 'measured_progress_m': full_progress,
                           'lateral_all_m': distribution(errors), 'lateral_after_0p50m_m': distribution(settled),
                           'heading_rad': distribution(heading), 'endpoint_position_m': endpoint,
                           'endpoint_heading_rad': wrap(final_pose.yaw - points[-1].yaw) if final_pose else None,
                           'min_v_mps': min(speeds) if speeds else None,
                           'max_v_mps': max(speeds) if speeds else None})
    stamps = [row[0] for row in simulator.nav_rows if begin is not None and row[0] >= begin]
    periods = [b - a for a, b in zip(stamps, stamps[1:]) if b - a < .25]
    state = simulator.route_state.get('state')
    result = dict(route=route['id'], scenario=simulator.args.scenario, route_state=state,
                  completed=state == 'COMPLETED', actual_start_s=begin,
                  completed_s=end, error=experiment.error,
                  motion_allowed_samples=simulator.physical_permission_count,
                  initial_pose=[simulator.start_pose.x, simulator.start_pose.y, simulator.start_pose.yaw],
                  geometry_progress_ratio=completed_length / route_length,
                  raw_nav_frequency_hz=(1. / statistics.median(periods)) if periods else None,
                  raw_nav_samples=len(stamps), exact_motion_model='planar ideal differential drive with zero-order hold',
                  injections=experiment.events, segments=evaluation)
    return result, path_rows
