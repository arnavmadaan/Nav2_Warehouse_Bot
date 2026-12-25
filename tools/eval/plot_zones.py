"""Draws where the robot really drove in tools/tests/zones_test.py, without and with the zones.

    python3 tools/eval/plot_zones.py docs/results/zones
"""
import csv
import sys
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402
import yaml  # noqa: E402
from matplotlib.collections import LineCollection  # noqa: E402
from matplotlib.patches import Rectangle  # noqa: E402

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / 'tools'))
from geometry import world_boxes  # noqa: E402

out = Path(sys.argv[1])
zones = yaml.safe_load((ROOT / 'src/amr_navigation/config/zone_areas.yaml').read_text())
INK, MUTED = '#1f2328', '#59636e'
fig, axes = plt.subplots(2, 1, figsize=(10, 13.2), dpi=130, layout='constrained')
for ax, name, title in zip(axes, ('zones_off', 'zones_on'),
                           ('Without zones: through the crossing, full speed everywhere',
                            'With zones: round the crossing, slow where marked')):
    for x0, x1, y0, y1 in world_boxes():
        ax.add_patch(Rectangle((x0, y0), x1 - x0, y1 - y0, color='#d5d9de', lw=0))
    for z in zones['slow'].values():
        ax.add_patch(Rectangle((z['x'][0], z['y'][0]), z['x'][1] - z['x'][0], z['y'][1] - z['y'][0],
                               fc='#fff1cc', ec='#b07d00', lw=1, ls='--', zorder=0))
    for z in zones['keepout'].values():
        ax.add_patch(Rectangle((z['x'][0], z['y'][0]), z['x'][1] - z['x'][0], z['y'][1] - z['y'][0],
                               fc='#fbd5d5', ec='#c62828', lw=1.4, hatch='///', zorder=1))
    rows = [[float(v) for v in r] for r in list(csv.reader(open(out / f'{name}_path.csv')))[1:]]
    seg = [[a[1:3], b[1:3]] for a, b in zip(rows, rows[1:]) if b[0] - a[0] < 1]
    lines = LineCollection(seg, array=[b[3] for a, b in zip(rows, rows[1:]) if b[0] - a[0] < 1],
                           cmap='Blues', clim=(-0.15, 0.5), lw=2, zorder=3, capstyle='round')
    ax.add_collection(lines)
    for text, x, y, c in (('No-go:\ncrossing', 6.75, 1.4, '#8e1b1b'), ('No-go: door', 12.0, 2.9, '#8e1b1b'),
                          ('Slow: aisle A3', 3.3, -2.05, '#6b4c00'), ('Slow:\ninbound', -1.9, 3.25, '#6b4c00')):
        ax.text(x, y, text, color=c, ha='center', va='center', fontsize=8.5, zorder=5,
                bbox=dict(fc='white', ec='none', alpha=.8, pad=1.5))
    ax.set(xlim=(-2.5, 12.9), ylim=(-5.6, 4.8), aspect='equal')
    ax.set_title(title, loc='left', color=INK, fontsize=13, pad=8)
    ax.tick_params(colors=MUTED, labelsize=8)
    for s in ax.spines.values():
        s.set_visible(False)
    ax.set_xlabel('metres', color=MUTED, fontsize=9)
bar = fig.colorbar(lines, ax=axes, shrink=.35, pad=.01)
bar.ax.set_ylim(0, .5)
bar.set_label('true speed, m/s', color=MUTED)
fig.savefig(out / 'paths.png')
