#!/usr/bin/env python3
"""Turn the blocked-aisle evaluation logs into a results table and charts.

    python3 tools/eval/analyse.py STOCK.csv MEMORY.csv OUT_DIR

Reads each CSV and its .tracks.csv (paths). Writes OUT_DIR/summary.md,
OUT_DIR/return_trip_time.png (one row per scenario, stock vs memory) and
OUT_DIR/paths_seed<N>.png (both robots' return trip drawn on the warehouse plan).
"""
import csv
import statistics as st
import sys
from collections import defaultdict
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))
from geometry import world_boxes  # noqa: E402

STOCK, MEMORY = '#257de0', '#f47230'          # categorical slots 1 and 2 (validated pair)
INK, INK2, GRID = '#191919', '#666666', '#e6e6e6'
LABEL = {'stock': 'Stock Nav2', 'memory': 'With memory layer'}
COLOUR = {'stock': STOCK, 'memory': MEMORY}


def load(path):
    rows = list(csv.DictReader(open(path)))
    tracks = defaultdict(list)
    tp = Path(path).with_suffix('.tracks.csv')
    if tp.exists():
        for arm, seed, leg, x, y in csv.reader(open(tp)):
            tracks[(int(seed), leg)].append((float(x), float(y)))
    return rows, tracks


def num(r, k):
    return float(r[k])


def extra(rows):
    """Per scenario: return distance minus outbound distance. Both trips go round the same
    crate between the same two places, so a robot that remembers it drives about the same
    distance both ways; one that has forgotten it drives further on the way back."""
    by = defaultdict(dict)
    for r in rows:
        by[r['seed']][r['leg']] = r
    return [num(v['back_west'], 'distance_m') - num(v['to_east'], 'distance_m')
            for v in by.values() if v.get('back_west', {}).get('result') == 'SUCCEEDED'
            and v.get('to_east', {}).get('result') == 'SUCCEEDED']


def summarise(rows):
    back = [r for r in rows if r['leg'] == 'back_west']
    ex = extra(rows)
    ok = [r for r in back if r['result'] == 'SUCCEEDED']
    every = rows
    return dict(
        scenarios=len(back),
        back_ok=len(ok),
        legs_ok=sum(r['result'] == 'SUCCEEDED' for r in every),
        legs=len(every),
        time_med=st.median(num(r, 'time_s') for r in ok),
        time_mean=st.mean(num(r, 'time_s') for r in ok),
        dist_med=st.median(num(r, 'distance_m') for r in ok),
        extra_med=st.median(ex),
        extra_big=sum(e > 2.0 for e in ex),
        toward=sum(num(r, 'toward_crate_m') > 0.3 for r in back),
        toward_m=st.mean(num(r, 'toward_crate_m') for r in back),
        recov=sum(int(r['recoveries']) for r in back),
        min_gap=min(num(r, 'min_gap_cm') for r in every),
        contacts=sum(num(r, 'min_gap_cm') <= 0.0 for r in every),
        contact_at=[(r['seed'], r['leg'], r['min_gap_at']) for r in every
                    if num(r, 'min_gap_cm') <= 0.0],
        stop_med=st.median(num(r, 'stop_error_cm') for r in every if r['result'] == 'SUCCEEDED'),
    )


def style(ax):
    for s in ('top', 'right'):
        ax.spines[s].set_visible(False)
    for s in ('left', 'bottom'):
        ax.spines[s].set_color(INK2)
    ax.tick_params(colors=INK2, labelsize=9)


def time_chart(stock, memory, out):
    s = {int(r['seed']): r for r in stock if r['leg'] == 'back_west'}
    m = {int(r['seed']): r for r in memory if r['leg'] == 'back_west'}
    seeds = sorted(set(s) & set(m), key=lambda k: num(s[k], 'time_s') - num(m[k], 'time_s'))
    fig, ax = plt.subplots(figsize=(8, 0.28 * len(seeds) + 1.4), dpi=150)
    for i, k in enumerate(seeds):
        a, b = num(s[k], 'time_s'), num(m[k], 'time_s')
        ax.plot([a, b], [i, i], color=GRID, lw=2, zorder=1)
        ax.scatter([a], [i], s=36, color=STOCK, zorder=2, edgecolor='white', linewidth=1.5)
        ax.scatter([b], [i], s=36, color=MEMORY, zorder=3, edgecolor='white', linewidth=1.5)
    ax.set_yticks(range(len(seeds)))
    ax.set_yticklabels([f"{s[k]['aisle']} blocked, #{k}" for k in seeds], fontsize=8, color=INK2)
    ax.set_xlabel('Return trip time after the costmap clear (s)', color=INK, fontsize=10)
    ax.grid(axis='x', color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    style(ax)
    ax.scatter([], [], s=36, color=STOCK, label=LABEL['stock'])
    ax.scatter([], [], s=36, color=MEMORY, label=LABEL['memory'])
    ax.legend(loc='lower center', bbox_to_anchor=(0.5, 1.0), ncol=2, frameon=False, fontsize=9)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def path_chart(seed, row, tracks_s, tracks_m, out):
    fig, ax = plt.subplots(figsize=(8, 5.6), dpi=150)
    for x0, x1, y0, y1 in world_boxes():
        ax.add_patch(plt.Rectangle((x0, y0), x1 - x0, y1 - y0, color='#cfcfcf', lw=0))
    cx, cy = float(row['crate_x']), {'A1': 2.8, 'A2': 0.0}[row['aisle']]
    ax.add_patch(plt.Rectangle((cx - 0.25, cy - 0.9), 0.5, 1.8, color='#8a5a2b', lw=0))
    ax.annotate('crate', (cx, cy + 0.95), ha='center', va='bottom', fontsize=9, color=INK)
    for arm, pts in (('stock', tracks_s), ('memory', tracks_m)):
        if pts:
            xs, ys = zip(*pts)
            ax.plot(xs, ys, color=COLOUR[arm], lw=2, label=LABEL[arm], solid_capstyle='round')
    ax.set_aspect('equal')
    ax.axis('off')
    ax.legend(loc='lower center', bbox_to_anchor=(0.5, 1.0), ncol=2, frameon=False, fontsize=9)
    ax.set_title(f"Return trip, scenario {seed}: outbound bay to {row['west']}, "
                 f"after the costmaps were cleared", fontsize=10, color=INK, pad=24)
    fig.tight_layout()
    fig.savefig(out)
    plt.close(fig)


def main():
    stock, ts = load(sys.argv[1])
    memory, tm = load(sys.argv[2])
    out = Path(sys.argv[3])
    out.mkdir(parents=True, exist_ok=True)
    a, b = summarise(stock), summarise(memory)
    lines = ['| | Stock Nav2 | With memory layer |', '|---|---|---|']
    for key, label, fmt in [
            ('scenarios', 'Scenarios', '{}'),
            ('legs_ok', 'Trips reached (all legs)', None),
            ('back_ok', 'Return trips reached', None),
            ('extra_med', 'Median extra distance, return vs outbound', '{:+.1f} m'),
            ('extra_big', 'Return trips more than 2 m longer than outbound', '{}'),
            ('time_med', 'Median return trip time', '{:.1f} s'),
            ('time_mean', 'Mean return trip time', '{:.1f} s'),
            ('dist_med', 'Median return trip distance', '{:.1f} m'),
            ('recov', 'Recoveries on return trips', '{}'),
            ('min_gap', 'Smallest gap to anything, all trips', '{:.1f} cm'),
            ('contacts', 'Trips with contact (gap 0)', '{}'),
            ('stop_med', 'Median true stop error', '{:.1f} cm')]:
        if fmt is None:
            total = 'legs' if key == 'legs_ok' else 'scenarios'
            lines.append(f'| {label} | {a[key]}/{a[total]} | {b[key]}/{b[total]} |')
        else:
            lines.append(f'| {label} | {fmt.format(a[key])} | {fmt.format(b[key])} |')
    lines += ['', f"Contacts, stock: {a['contact_at']}", f"Contacts, memory: {b['contact_at']}"]
    (out / 'summary.md').write_text('\n'.join(lines) + '\n')
    print('\n'.join(lines))
    time_chart(stock, memory, out / 'return_trip_time.png')
    s = {int(r['seed']): r for r in stock if r['leg'] == 'back_west'}
    m = {int(r['seed']): r for r in memory if r['leg'] == 'back_west'}
    gains = sorted(set(s) & set(m), key=lambda k: num(m[k], 'time_s') - num(s[k], 'time_s'))
    for k in gains[:2]:
        path_chart(k, s[k], ts[(k, 'back_west')], tm[(k, 'back_west')], out / f'paths_seed{k}.png')


if __name__ == '__main__':
    main()
