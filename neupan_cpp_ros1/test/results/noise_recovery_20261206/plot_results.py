"""Regenerate the static regression figure from the saved CSV/JSON results."""
from pathlib import Path
import csv
import json
import math
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Polygon
import numpy as np

ROOT = Path(__file__).resolve().parent
CASES = [('two_unmapped', 'Two unmapped obstacles'),
         ('heading_43deg_new_obstacle', 'Initial heading 43 deg, lateral offset 0.43 m')]
fig, axes = plt.subplots(2, 2, figsize=(12, 7), constrained_layout=True)
for row, (name, title) in enumerate(CASES):
    for col, version in enumerate(('before', 'after')):
        directory = ROOT/version/name
        data = json.loads((directory/'summary.json').read_text())
        with (directory/'trajectory.csv').open() as stream:
            trace = list(csv.DictReader(stream))
        xy = np.array([[float(p['x']), float(p['y'])] for p in trace])
        yaw = np.array([float(p['yaw']) for p in trace])
        ax = axes[row, col]
        for x, y, radius in data['obstacle_circles']:
            ax.add_patch(Circle((x, y), radius, color='#34495e'))
            ax.add_patch(Circle((x, y), radius+.3, fill=False, ls=':', color='#c0392b', alpha=.5))
        for x1, y1, x2, y2 in data['walls']:
            ax.plot([x1, x2], [y1, y2], color='#34495e', lw=2)
        original = np.array(data['global_path'])
        ax.plot(*original.T, '--', lw=1.5, color='#2980b9', label='Original reference')
        ax.plot(*xy.T, color='#169c78', lw=2.2, label='Vehicle trajectory')
        for i in np.linspace(0, len(xy)-1, min(10, len(xy))).astype(int):
            c, s = math.cos(yaw[i]), math.sin(yaw[i])
            rotation = np.array([[c, -s], [s, c]])
            shape = np.array([[-.2475, -.18], [.2475, -.18], [.2475, .18], [-.2475, .18]])
            ax.add_patch(Polygon(shape@rotation.T+xy[i], fill=False, ec='#169c78', lw=.7, alpha=.55))
        ax.arrow(*xy[0], .45*math.cos(yaw[0]), .45*math.sin(yaw[0]), width=.015, color='#8e44ad')
        ax.scatter(*original[-1], marker='*', s=140, color='#f39c12', edgecolors='black', zorder=5)
        if not data['arrived']:
            ax.scatter(*xy[-1], marker='X', s=70, color='#c0392b', zorder=6)
        ax.set(title=f"{title}\n{version.upper()}: {'arrived' if data['arrived'] else 'waiting'}, "
                     f"local wait {data['local_wait_cycles']*.1:.1f} s",
               xlabel='x (m)', ylabel='y (m)', xlim=(-.5, 5.5 if row == 0 else 4.5), ylim=(-1.8, 1.8))
        ax.set_aspect('equal')
        ax.grid(alpha=.2)
        if row == 0 and col == 0:
            ax.legend(loc='lower left', fontsize=8)
fig.suptitle('Same configuration before / after local recovery fix (stop clearance 0.30 m)', fontsize=13)
fig.savefig(ROOT/'recovery_comparison.png', dpi=170)
