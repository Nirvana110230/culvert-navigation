"""Write the four-version comparison and coverage figures from existing run evidence."""
from argparse import ArgumentParser
from collections import Counter
import csv
import json
from pathlib import Path

import numpy as np

from evaluate import AUDIT_WINDOWS


def read(path):
    return json.loads(path.read_bytes())


def rows(path):
    with path.open(encoding='utf-8-sig', newline='') as stream:
        return list(csv.DictReader(stream))


def write(path, data):
    keys = list(dict.fromkeys(k for r in data for k in r))
    with path.open('w', encoding='utf-8-sig', newline='') as stream:
        writer = csv.DictWriter(stream, keys)
        writer.writeheader()
        writer.writerows(data)


def ratio(groups):
    return sum(r['valid_s'] for r in groups)/sum(r['total_s'] for r in groups)


def baseline4(folder):
    m = read(folder/'metrics.json')
    region = m['routes']
    south = [r for k, r in region.items() if k.startswith('lower_')]
    return dict(version='R4', full=m['coverage']['ratio'], moving=m['active']['ratio'],
                main=ratio([region['main']]), upper=ratio([region['upper']]),
                north=ratio([region['top']]), south=ratio(south),
                start_room=ratio([region['start_room_3m']]), longest_s=max(r['duration_s'] for r in m['terminal']),
                e2e_p95_ms=m['times']['e2e_ms']['p95'], groups=m['matches'], accepted=m['updates'])


def joint(version, folder):
    m = read(folder/'metrics.json')
    named = m['named_windows']
    return dict(version=version, full=m['bag']['ratio'], moving=m['moving']['ratio'],
                main=m['regional']['main']['ratio'], upper=m['regional']['upper']['ratio'],
                north=ratio([named['north_out'], named['north_return']]),
                south=ratio([r for k, r in m['regional'].items() if k.startswith('lower_')]),
                start_room=m['regional']['start_room_3m']['ratio'],
                longest_s=m['longest_interruption']['duration_s'], e2e_p95_ms=m['e2e_ms']['p95'],
                track_p95_ms=m['tracking_ms']['p95'], search_p95_ms=m['search_ms']['p95'],
                expired_heartbeats=len(m['expired_lease_valid_flags']), groups=m['groups'], accepted=m['accepted'])


def seconds(spans, lo, hi):
    return sum(max(0., min(float(s['end_s']), hi)-max(float(s['start_s']), lo))
               for s in spans if s['valid'] == 'True')


def summary_probe(file):
    data = [json.loads(line) for line in file.read_text(encoding='utf-8').splitlines()]
    for window, variant in dict.fromkeys((r['window'], r['variant']) for r in data):
        cases = [r for r in data if r['window'] == window and r['variant'] == variant and r['scored']]
        hits = [r for r in cases if r['accepted']]
        submaps = [r for r in cases if r['channel'] == 'submap']
        yield dict(input=file.stem, window=window, variant=variant, mode=cases[0]['mode'],
                   groups=len(cases), accepted=len(hits), submap_groups=len(submaps),
                   submap_accepted=sum(r['accepted'] for r in submaps),
                   first_accepted_s=hits[0]['field_s'] if hits else None,
                   p95_ms=float(np.quantile([r['elapsed_ms'] for r in cases], .95)),
                   reasons=json.dumps(dict(Counter(r['reason'] for r in cases if not r['accepted']))))


def figures(table, baseline, candidate, folder):
    import matplotlib
    matplotlib.use('Agg')
    from matplotlib import pyplot as plt, font_manager
    win_font = Path('C:/Windows/Fonts/msyh.ttc')
    chinese = win_font.is_file()
    if chinese:
        font_manager.fontManager.addfont(str(win_font))
        plt.rcParams['font.family'] = font_manager.FontProperties(fname=str(win_font)).get_name()
    plt.rcParams.update({'axes.spines.top': False, 'axes.spines.right': False, 'font.size': 11})
    keys = ('full', 'moving', 'main', 'upper', 'north')
    targets = [95, 95, 95, 90, 100]
    colors = ('#A0A7B0', '#A2BED3', '#3B75A1', '#08754E')
    labels = ('全程', '运动期间', '主干走廊', '上部斜廊', '北端转角') if chinese else (
        'Full route', 'Moving', 'Main corridor', 'Upper incline', 'North turn')
    x = np.arange(len(keys))
    fig, ax = plt.subplots(figsize=(11, 4.5), layout='constrained')
    for i, (row, color) in enumerate(zip(table, colors)):
        bar = ax.bar(x + (i-1.5)*.18, [100*row[k] for k in keys], width=.18, color=color, label=row['version'])
        if i == len(table)-1:
            for patch, goal in zip(bar, targets):
                value = patch.get_height()
                y = max(value+1.5, goal+1.5) if abs(value-goal) < 5. else value+1.5
                ax.text(patch.get_x()+patch.get_width()/2, y, f'{value:.1f}', ha='center',
                        va='bottom', color=color, fontsize=9)
    for j, goal in enumerate(targets):
        ax.hlines(goal, j-.37, j+.37, color='#855332', linestyles='dashed', linewidth=1.25,
                  label=('基础目标' if chinese else 'Target') if j == 0 else None)
    ax.set(xticks=x, xticklabels=labels, ylim=(0, 108), ylabel='有效时间占比（%）' if chinese else 'Valid time (%)')
    ax.grid(axis='y', alpha=.18)
    ax.set_axisbelow(True)
    ax.legend(ncols=5, frameon=False, loc='lower left', bbox_to_anchor=(0., 1.))
    fig.savefig(folder/'coverage.png', dpi=155)
    plt.close(fig)

    fig, axes = plt.subplots(3, 1, figsize=(10.8, 5.5), layout='constrained')
    spans = (baseline, candidate)
    for ax, (lo, hi) in zip(axes, ((300., 326.), (459., 501.), (678., 696.))):
        for j, series in enumerate(spans):
            for s in series:
                a, b = max(lo, float(s['start_s'])), min(hi, float(s['end_s']))
                if b > a:
                    color = ('#3B75A1', '#08754E')[j] if s['valid'] == 'True' else '#E1A296'
                    ax.broken_barh([(a, b-a)], (1-j-.25, .5), facecolors=color)
        ax.set(xlim=(lo, hi), ylim=(-.5, 1.5), yticks=[1,0], yticklabels=['R3.3 最终版', 'R3.4'] if chinese else
               ['R3.3 final','R3.4'])
        ax.grid(axis='x', alpha=.20)
    axes[-1].set_xlabel('第四轮现场测量时轴（s）' if chinese else 'Fourth-run measurement time (s)')
    fig.savefig(folder/'loss_windows.png', dpi=155)
    plt.close(fig)


def main():
    p = ArgumentParser(description=__doc__)
    for k in ('r4', 'r33_initial', 'r33_final', 'r34', 'output'):
        p.add_argument(k, type=Path)
    p.add_argument('--probe', action='append', type=Path, default=[])
    p.add_argument('--figures', type=Path)
    a = p.parse_args()
    a.output.mkdir(parents=True, exist_ok=True)
    table = [baseline4(a.r4), joint('R3.3 初版', a.r33_initial), joint('R3.3 最终版', a.r33_final),
             joint('R3.4', a.r34)]
    write(a.output/'comparison.csv', table)
    old, new = rows(a.r33_final/'states.csv'), rows(a.r34/'states.csv')
    write(a.output/'window_coverage.csv',
          [dict(window=k, start_s=lo, end_s=hi, r33_valid_s=seconds(old, lo, hi),
                r34_valid_s=seconds(new, lo, hi)) for k, (lo, hi) in AUDIT_WINDOWS.items()])
    if a.probe:
        write(a.output/'probe_comparison.csv', [r for file in a.probe for r in summary_probe(file)])
    if a.figures:
        a.figures.mkdir(parents=True, exist_ok=True)
        figures(table, old, new, a.figures)


if __name__ == '__main__':
    main()
