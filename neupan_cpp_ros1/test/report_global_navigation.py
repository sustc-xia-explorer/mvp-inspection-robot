#!/usr/bin/env python3
"""Plot preserved local/IPC end-to-end navigation traces (matplotlib only)."""
import argparse
import json
from pathlib import Path

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Rectangle
import numpy as np


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--results', type=Path, default=Path(__file__).parent/'results/global_navigation_20261203')
    args = p.parse_args()
    results = args.results.resolve()
    fig = plt.figure(figsize=(12, 8), constrained_layout=True)
    grid = fig.add_gridspec(2, 2, width_ratios=[1.35, 1.])
    ax = fig.add_subplot(grid[:, 0])
    speed, gap = fig.add_subplot(grid[0, 1]), fig.add_subplot(grid[1, 1])
    ax.add_patch(Rectangle((-.3, -.8), .6, 1.6, color='.25', label='Mapped obstacle'))
    ax.add_patch(Rectangle((-5., -4.), 10., 8., fill=False, color='.4', linewidth=3))
    path = np.asarray(json.loads((results/'ipc_global_path.json').read_text()))
    ax.plot(path[:, 0], path[:, 1], color='tab:cyan', linewidth=2.4, label='Shared 4WS A* path')
    for prefix, color in [('local', 'tab:orange'), ('ipc', 'tab:green')]:
        summary = json.loads((results/(prefix+'_summary.json')).read_text())
        rows = np.loadtxt(results/(prefix+'_trajectory.csv'), delimiter=',', skiprows=1)
        end = int(np.argmin(np.linalg.norm(rows[:, 1:3]-summary['final_pose'][:2], axis=1)))
        rows = rows[:end+1]
        t = rows[:, 0]-rows[0, 0]
        ax.plot(rows[:, 1], rows[:, 2], color=color, linewidth=1.5, label=prefix.upper()+' actual')
        speed.plot(t, rows[:, 4], color=color, label=prefix.upper())
        gap.plot(t, rows[:, 6], color=color)
        if prefix == 'ipc':
            for row in rows[np.linspace(0, len(rows)-1, 10).astype(int)]:
                ax.arrow(row[1], row[2], .22*np.cos(row[3]), .22*np.sin(row[3]),
                         head_width=.05, color=color, alpha=.7, length_includes_head=True)
    ax.scatter([-2.5], [0.], marker='o', color='tab:blue', s=65, label='Start')
    ax.scatter([2.5], [0.], marker='*', color='tab:red', s=110, label='Goal')
    ax.set(xlim=(-3.5, 3.5), ylim=(-2.5, 2.5), xlabel='Map X [m]', ylabel='Map Y [m]',
           title='Synthetic registered clouds → observed grid → A* → NeuPAN')
    ax.set_aspect('equal')
    ax.grid(alpha=.2)
    ax.legend(loc='upper left', fontsize=8)
    speed.set(xlabel='Wall time from goal setup [s]', ylabel='Forward speed [m/s]',
              title='Virtual 4WS: reference 0.15 m/s\nReal hardware startup remains capped at 0.05 m/s')
    speed.grid(alpha=.2)
    speed.legend()
    gap.axhline(.40, color='tab:red', linestyle='--', label='Local stop: 0.40 m')
    gap.axhline(.45, color='.4', linestyle=':', label='Global margin: 0.45 m')
    gap.set(xlabel='Wall time from goal setup [s]', ylabel='True footprint clearance [m]',
            title='Zero collisions; minimum clearance ≈ 0.684 m')
    gap.grid(alpha=.2)
    gap.legend(fontsize=8)
    target = results/'pipeline_validation.png'
    ax.title.set_fontsize(10)
    speed.title.set_fontsize(10)
    gap.title.set_fontsize(10)
    fig.savefig(target, dpi=160, bbox_inches='tight')
    plt.close(fig)
    print(target)


if __name__ == '__main__':
    main()
