#!/usr/bin/env python3
"""Render Chinese plots and compact tables from board experiment evidence."""
import argparse
import csv
import json
import math
import statistics
from collections import defaultdict
from pathlib import Path

import matplotlib
import numpy as np
import yaml

matplotlib.use('Agg')
from matplotlib import font_manager, pyplot as plt

from simulation_experiment import save_rows
from simulation_world import pgm

LABELS = {'straight': '直线偏差收敛', 'curve': '弯道跟踪', 'branch': '狭窄支洞前进与倒车',
          'obstacle': '前方动态障碍', 'obstacle-rear': '后方动态障碍',
          'gap': '定位校正空窗', 'real': '第三轮真实地图', 'faults': '停车故障注入'}
FAULTS = {'front_obstacle': '前方障碍', 'rear_obstacle': '后方障碍',
          'correction_gap': '定位校正空窗', 'estop': '急停', 'observation_timeout': '点云断流',
          'command_timeout': '导航指令超时', 'lease_expiry': '定位租约过期'}
PROCESSES = {'culvert_continuous_localization_node': '连续定位', 'controller_server': 'Nav2 控制器',
             'map_server': '地图服务', 'lifecycle_manager': '生命周期管理', 'route_motion_gate': '运动仲裁',
             'route_manager': '路线管理', 'virtual_chassis': '虚拟底盘与实验记录', 'history_driver': '历史回放'}


def read(path):
    if not path.is_file():
        return []
    with path.open(newline='', encoding='utf-8') as stream:
        return list(csv.DictReader(stream))


def configure_fonts(user_font):
    candidates = [user_font] if user_font else [Path(p) for p in [
        'C:/Windows/Fonts/msyh.ttc', 'C:/Windows/Fonts/simhei.ttf',
        '/usr/share/fonts/opentype/noto/NotoSansCJK-Regular.ttc',
        '/usr/share/fonts/truetype/wqy/wqy-zenhei.ttc']]
    selected = next((path for path in candidates if path.is_file()), None)
    if selected is None:
        raise FileNotFoundError('use --font to supply a readable Chinese font')
    font_manager.fontManager.addfont(str(selected))
    plt.rcParams.update({'font.family': font_manager.FontProperties(fname=selected).get_name(),
                         'axes.unicode_minus': False, 'axes.titlesize': 12, 'axes.labelsize': 10,
                         'figure.dpi': 150, 'axes.grid': True, 'grid.alpha': .23})


def export(fig, folder, filename):
    fig.savefig(folder / filename, bbox_inches='tight', facecolor='white')
    plt.close(fig)


def values(rows, column):
    return [float(row[column]) for row in rows]


def draw_map(ax, path, planned, tracking):
    if path is None or not path.is_file() or not planned:
        return
    metadata = yaml.safe_load(path.read_text(encoding='utf-8'))
    x, y, yaw = metadata['origin']
    if abs(yaw) > 1e-9:
        raise ValueError('experiment plots expect an axis-aligned map')
    width, height, maximum, pixels = pgm(path.parent / metadata['image'])
    grid = np.frombuffer(pixels, dtype=np.uint8) if isinstance(pixels, bytes) else np.asarray(pixels)
    spacing = metadata['resolution']
    ax.imshow(grid.reshape(height, width), cmap='gray', interpolation='nearest', vmin=0, vmax=maximum,
              extent=(x, x + spacing * width, y, y + spacing * height), alpha=.36)
    for column, limits in [('x_m', ax.set_xlim), ('y_m', ax.set_ylim)]:
        coordinates = values(planned, column) + values(tracking, column)
        limits(min(coordinates) - .45, max(coordinates) + .45)


def plot_run(key, directory, output, result, fallback, map_path):
    title = LABELS.get(key, key)
    tracking = read(directory / 'path_error.csv')
    truth = read(directory / 'truth.csv')
    raw = read(directory / 'raw_velocity.csv')
    safe = read(directory / 'safe_velocity.csv')
    planned = read(directory / 'route_reference.csv')
    if not planned and fallback.is_file():
        route = json.loads(fallback.read_text(encoding='utf-8'))
        planned = [dict(segment=str(index), direction=segment['direction'], x_m=p[0], y_m=p[1])
                   for index, segment in enumerate(route['segments']) for p in segment['points']]
    if not truth:
        return
    start = result['actual_start_s'] or 0.
    fig, axes = plt.subplots(2, 2, figsize=(11, 7), layout='constrained')
    ax = axes[0, 0]
    draw_map(ax, map_path, planned, tracking)
    direction_label = {-1: '倒车', 1: '前进'}
    for i, leg in enumerate(result['segments']):
        current = [row for row in planned if row['segment'] == str(i)]
        tested = [row for row in tracking if row['segment'] == str(i)]
        label = direction_label[leg['direction']]
        if current:
            ax.plot(values(current, 'x_m'), values(current, 'y_m'), '--',
                    color=f'C{i}', alpha=.75, label=f'参考 {label}')
        if tested:
            ax.plot(values(tested, 'x_m'), values(tested, 'y_m'), color=f'C{i}', label=f'真值 {label}')
    pose = result['initial_pose']
    ax.scatter([pose[0]], [pose[1]], edgecolors='#252525', color='white', s=30, zorder=5, label='虚拟底盘起点')
    ax.set(xlabel='地图 X（m）', ylabel='地图 Y（m）', title='二维轨迹与参考路线')
    ax.set_aspect('equal', adjustable='box')
    ax.legend(fontsize=8)
    ax = axes[0, 1]
    if tracking:
        t = [value - start for value in values(tracking, 'time_s')]
        ax.plot(t, [value * 100. for value in values(tracking, 'lateral_m')], label='横向误差', color='#166375')
        heading = ax.twinx()
        heading.plot(t, [math.degrees(value) for value in values(tracking, 'heading_error_rad')],
                     color='#C26D2A', alpha=.65, label='航向误差')
        heading.set_ylabel('航向误差（°）', color='#C26D2A')
        heading.grid(False)
    ax.set(xlabel='路线启动后时间（s）', ylabel='横向误差（cm）', title='独立虚拟真值跟踪误差')
    for ax, field, ylabel, subtitle in zip(axes[1], ['v_mps', 'w_radps'],
                                           ['线速度（m/s）', '角速度（rad/s）'],
                                           ['线速度响应', '角速度响应']):
        for rows, label, style in ((raw, 'Nav2 原始指令', {'alpha': .55, 'color': '#5888BA'}),
                                    (safe, '仲裁速度', {'color': '#BF6029', 'alpha': .75}),
                                    (truth, '虚拟底盘真值', {'color': '#143837', 'ls': '--'})):
            if rows:
                ax.plot([v - start for v in values(rows, 'time_s')], values(rows, field), label=label, **style)
        ax.set(xlabel='路线启动后时间（s）', ylabel=ylabel, title=subtitle)
        ax.legend(fontsize=8)
    status = '完成' if result['completed'] else f'终态 {result["route_state"]}'
    fig.suptitle(f'{title}｜{status}', fontsize=15)
    export(fig, output, f'{title}.png')


def plot_summary(results, output, tables):
    rows = []
    for key, _, result in results:
        for leg in result['segments']:
            overall, steady = leg['lateral_all_m'] or {}, leg['lateral_after_0p50m_m'] or {}
            heading = leg['heading_rad'] or {}
            rows.append([key, LABELS.get(key, key), result['completed'], result['geometry_progress_ratio'],
                         result['raw_nav_frequency_hz'], leg['name'], leg['direction'], leg['length_m'],
                         leg['measured_progress_m'], overall.get('count'), overall.get('rms'),
                         overall.get('p95'), overall.get('max'), steady.get('rms'), steady.get('p95'), steady.get('max'),
                         heading.get('rms'), heading.get('p95'), heading.get('max'), leg['endpoint_position_m'],
                         leg['endpoint_heading_rad'], leg['min_v_mps'], leg['max_v_mps']])
    save_rows(tables / '实验统计.csv', ['scenario', 'label', 'completed', 'geometric_progress_ratio',
              'nav_median_frequency_hz', 'segment', 'direction', 'reference_length_m', 'max_arc_progress_m',
              'sample_count', 'cross_track_rms_m', 'cross_track_p95_m', 'cross_track_max_m',
              'cross_track_after_0p50m_rms_m', 'cross_track_after_0p50m_p95_m', 'cross_track_after_0p50m_max_m',
              'heading_rms_rad', 'heading_p95_rad', 'heading_max_rad', 'endpoint_position_m',
              'endpoint_heading_rad', 'min_v_mps', 'max_v_mps'], rows)
    present = [row for row in rows if row[10] is not None]
    if not present:
        return
    fig, ax = plt.subplots(figsize=(10.5, max(3.3, .55 * len(present) + 1.)), layout='constrained')
    visits = [f'{row[1]} · {"前进" if row[6] > 0 else "倒车"}' for row in present]
    for offset, col, title, color in ((-.21, 10, '全程 RMS', '#036A75'), (0., 11, '全程 P95', '#6B92AF'),
                                      (.21, 12, '全程最大值', '#B76334')):
        ax.barh([i + offset for i in range(len(present))], [100. * r[col] for r in present],
                .19, color=color, label=title)
    ax.set_yticks(range(len(present)), visits)
    ax.invert_yaxis()
    ax.set(xlabel='横向跟踪误差（cm）', title='各实验按有向路段统计的跟踪误差')
    ax.legend(loc='best')
    export(fig, output, '横向跟踪误差对比.png')


def plot_faults(results, output, tables):
    events = [(directory, event) for _, directory, result in results for event in result['injections']]
    columns = ['kind', 'start_s', 'stop_s', 'response_s', 'distance_before_stop_m', 'speed_at_start_mps',
               'release_s', 'ready_after_recovery_s', 'resume_request_s', 'resumed_s', 'max_abs_speed_before_resume_mps',
               'gate_reason_at_stop', 'route_reason_at_stop', 'localization_state_at_stop']
    save_rows(tables / '故障响应统计.csv', columns, [[event.get(key) for key in columns] for _, event in events])
    if not events:
        return
    rows = (len(events) + 1) // 2
    fig, axes = plt.subplots(rows, 2, squeeze=False, figsize=(12, 3.0 * rows), layout='constrained')
    for ax, (directory, event) in zip(axes.flat, events):
        begin = event['start_s']
        end = (event.get('resumed_s') or event.get('release_s') or begin + 4.) + 1.1
        truth = [row for row in read(directory / 'truth.csv') if begin - 1. <= float(row['time_s']) <= end]
        ax.plot([value - begin for value in values(truth, 'time_s')], values(truth, 'v_mps'),
                color='#185F69', label='底盘真值速度')
        ax.axvspan(0., (event.get('release_s') or end) - begin, color='#FFC25C', alpha=.2, label='故障注入')
        for key, style, label in [('stop_s', ':', '停车'), ('resume_request_s', '--', '显式恢复请求')]:
            if event.get(key) is not None:
                ax.axvline(event[key] - begin, color='#963F34', ls=style, linewidth=1.2, label=label)
        ax.set(xlabel='相对故障注入时间（s）', ylabel='线速度（m/s）', title=FAULTS.get(event['kind'], event['kind']))
        ax.legend(fontsize=8, loc='best')
    for ax in list(axes.flat)[len(events):]:
        ax.axis('off')
    fig.suptitle('故障停车及显式恢复', fontsize=14)
    export(fig, output, '故障停车及恢复.png')

    for directory, event in events:
        if event['kind'] != 'correction_gap':
            continue
        start = event['start_s']
        finish = (event.get('resumed_s') or event.get('release_s') or start + 10.) + 1.
        locations = [r for r in read(directory / 'localization.csv') if start - 1. <= float(r['time_s']) <= finish]
        truth = [r for r in read(directory / 'truth.csv') if start - 1. <= float(r['time_s']) <= finish]
        if not locations:
            continue
        fig, (state, speed) = plt.subplots(2, 1, figsize=(10, 5), sharex=True, layout='constrained')
        t = [v - start for v in values(locations, 'time_s')]
        state.step(t, values(locations, 'state'), where='post', color='#244E70', label='连续定位状态')
        labels = ['未初始化', '跟踪', '传播', '降级', '失锁', '重锁', '故障']
        used = sorted({int(x) for x in values(locations, 'state')})
        state.set_yticks(used, [labels[x] for x in used])
        state.set_ylabel('定位状态')
        speed.step(t, values(locations, 'offline_ceiling_mps'), where='post', color='#B76334', label='定位建议上限')
        speed.plot([v - start for v in values(truth, 'time_s')], values(truth, 'v_mps'),
                   color='#244E70', label='虚拟底盘实际线速度')
        speed.set(xlabel='相对校正空窗注入时间（s）', ylabel='线速度（m/s）')
        if event.get('resume_request_s') is not None:
            for ax in (state, speed):
                ax.axvline(event['resume_request_s'] - start, color='#6D709E', ls='--', label='显式恢复请求')
        state.legend(loc='best')
        speed.legend(loc='best')
        fig.suptitle('校正空窗期间的状态与速度', fontsize=14)
        export(fig, output, '校正空窗定位状态.png')
        break

    obstacles = [(path, event) for path, event in events if event['kind'] in ('front_obstacle', 'rear_obstacle')]
    if obstacles:
        fig, axes = plt.subplots(len(obstacles), 1, squeeze=False, figsize=(9, 2.8 * len(obstacles)), layout='constrained')
        for ax, (directory, event) in zip(axes.flat, obstacles):
            probe = read(directory / 'costmap_probe.csv')
            begin = event['start_s']
            if probe:
                ax.step([value - begin for value in values(probe, 'time_s')], values(probe, 'lethal_cells'),
                        where='post', color='#1D645B', label='邻域致命栅格数')
            if event.get('release_s'):
                ax.axvline(event['release_s'] - begin, color='#B2502B', ls='--', label='移除障碍物')
            ax.set(xlabel='相对障碍物出现时间（s）', ylabel='致命栅格（格）',
                   title=FAULTS.get(event['kind'], event['kind']))
            ax.legend(fontsize=8)
        fig.suptitle('Costmap 动态障碍标记及清除', fontsize=14)
        export(fig, output, '动态障碍Costmap证据.png')


def plot_resources(results, output, tables):
    groups = defaultdict(list)
    for key, directory, _ in results:
        for row in read(directory / 'resources.csv'):
            groups[key, row['process']].append(row)
    data = []
    aggregated = defaultdict(list)
    for (key, name), rows in sorted(groups.items()):
        cpu = values(rows, 'cpu_percent_one_core')
        rss, pss = values(rows, 'rss_kib'), values(rows, 'pss_kib')
        data.append([key, name, len(rows), statistics.median(cpu), max(cpu), max(rss) / 1024., max(pss) / 1024.])
        aggregated[name].extend(rows)
    save_rows(tables / '资源统计.csv', ['scenario', 'process', 'samples', 'cpu_median_one_core_pct',
              'cpu_peak_one_core_pct', 'rss_max_mib', 'pss_max_mib'], data)
    if not aggregated:
        return
    names = list(aggregated)
    labels = [PROCESSES.get(name, name) for name in names]
    fig, (cpu_plot, mem_plot) = plt.subplots(1, 2, figsize=(11, 5.3), layout='constrained')
    cpu_plot.barh(labels, [max(values(aggregated[key], 'cpu_percent_one_core')) for key in names], color='#6193B2', label='峰值')
    cpu_plot.barh(labels, [statistics.median(values(aggregated[key], 'cpu_percent_one_core')) for key in names],
                  color='#244E70', height=.5, label='中位值')
    mem_plot.barh(labels, [max(values(aggregated[key], 'rss_kib')) / 1024. for key in names], color='#A7C3A8', label='RSS 峰值')
    mem_plot.barh(labels, [max(values(aggregated[key], 'pss_kib')) / 1024. for key in names],
                  color='#376C53', height=.5, label='PSS 峰值')
    cpu_plot.set(xlabel='单核归一 CPU（%）', title='各进程 CPU 采样统计')
    mem_plot.set(xlabel='内存（MiB）', title='各进程驻留内存')
    cpu_plot.legend()
    mem_plot.legend()
    fig.suptitle('香橙派虚拟闭环资源占用', fontsize=14)
    export(fig, output, '香橙派虚拟闭环资源.png')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--run', action='append', required=True, help='SCENARIO=RUN_DIR from board')
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--tables', type=Path, help='table directory; defaults to --output')
    parser.add_argument('--real-route', type=Path, help='candidate route used by the real map case')
    parser.add_argument('--real-map', type=Path, help='Nav2 occupancy YAML used by the real map case')
    parser.add_argument('--font', type=Path, help='Chinese font if not installed at the default system path')
    args = parser.parse_args()
    configure_fonts(args.font)
    args.output.mkdir(parents=True, exist_ok=True)
    tables = args.tables or args.output
    tables.mkdir(parents=True, exist_ok=True)
    fixtures = Path(__file__).parent / 'nav2/fixtures'
    results = []
    for spec in args.run:
        key, value = spec.split('=', 1)
        directory = Path(value)
        result = json.loads((directory / 'metrics.json').read_text(encoding='utf-8'))
        results.append((key, directory, result))
        group = {'obstacle-rear': 'branch', 'obstacle': 'straight', 'gap': 'straight', 'faults': 'straight'}.get(key, key)
        fallback = args.real_route if key == 'real' and args.real_route else fixtures / group / 'route.json'
        occupancy = args.real_map if key == 'real' else fixtures / group / 'map.yaml'
        plot_run(key, directory, args.output, result, fallback, occupancy)
    plot_summary(results, args.output, tables)
    plot_faults(results, args.output, tables)
    plot_resources(results, args.output, tables)


if __name__ == '__main__':
    main()
