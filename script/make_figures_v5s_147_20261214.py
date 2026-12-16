#!/usr/bin/env python3
"""Figures for the full 147-case V5S matrix plus V5/V5S meeting/speed checks."""
import argparse
import csv
import json
from pathlib import Path
import statistics

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt  # noqa: E402


def num(v):
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def load_cases(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    root = args.root.resolve()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    cases_path = root / 'v5s_full_147_analysis/v5s_147_cases.csv'
    if not cases_path.is_file():
        cases_path = root / 'v5s_147_cases.csv'
    rows = load_cases(cases_path)
    kinds = sorted({r['kind'] for r in rows})
    groups = sorted({r['group'] for r in rows})

    fig, ax = plt.subplots(figsize=(12, 4.8))
    rates = []
    for kind in kinds:
        sub = [r for r in rows if r['kind'] == kind]
        rates.append(100.0 * sum(r['success'] == 'True' for r in sub) / len(sub)
                     if sub else 0.0)
    ax.bar(range(len(kinds)), rates, color='#2e7d32')
    ax.set_xticks(range(len(kinds)))
    ax.set_xticklabels(kinds, rotation=35, ha='right', fontsize=8)
    ax.set_ylim(0, 105)
    ax.set_ylabel('user success rate (%)')
    ax.set_title('V5S mc012 full 147: success rate by kind')
    ax.grid(axis='y', alpha=.3)
    fig.tight_layout()
    fig.savefig(out / 'success_by_kind_147.png', dpi=150)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(12, 4.8))
    data = [[num(r['min_clearance_m']) for r in rows
             if r['kind'] == k and num(r['min_clearance_m']) is not None]
            for k in kinds]
    box = ax.boxplot(data, labels=kinds, patch_artist=True, showfliers=True)
    for patch in box['boxes']:
        patch.set_facecolor('#64b5f6')
        patch.set_alpha(.7)
    ax.axhline(0.03, color='orange', linestyle='--', linewidth=.8)
    ax.axhline(0.10, color='gray', linestyle=':', linewidth=.8)
    ax.axhline(0.0, color='red', linewidth=1)
    ax.tick_params(axis='x', labelrotation=35)
    for label in ax.get_xticklabels():
        label.set_fontsize(8)
        label.set_ha('right')
    ax.set_ylabel('true min clearance (m)')
    ax.set_title('V5S mc012 147: min clearance by kind')
    ax.grid(axis='y', alpha=.3)
    fig.tight_layout()
    fig.savefig(out / 'clearance_by_kind_147.png', dpi=150)
    plt.close(fig)

    fig, axes = plt.subplots(1, 2, figsize=(13, 4.6))
    p99 = [max([num(r['planner_p99_ms']) or 0 for r in rows if r['kind'] == k]
               or [0]) for k in kinds]
    pmax = [max([num(r['planner_max_ms']) or 0 for r in rows if r['kind'] == k]
                or [0]) for k in kinds]
    axes[0].bar(range(len(kinds)), p99, color='#7e57c2', label='worst P99')
    axes[0].bar(range(len(kinds)), pmax, color='#ef5350', alpha=.55,
                label='worst max')
    axes[0].set_xticks(range(len(kinds)))
    axes[0].set_xticklabels(kinds, rotation=35, ha='right', fontsize=8)
    axes[0].set_ylabel('planner ms')
    axes[0].set_title('V5S 147: worst planner P99 / max')
    axes[0].legend(fontsize=8)
    axes[0].grid(axis='y', alpha=.3)
    miss = [sum(int(num(r['deadline_misses_100ms']) or 0)
                for r in rows if r['kind'] == k) for k in kinds]
    axes[1].bar(range(len(kinds)), miss, color='#fb8c00')
    axes[1].set_xticks(range(len(kinds)))
    axes[1].set_xticklabels(kinds, rotation=35, ha='right', fontsize=8)
    axes[1].set_ylabel('frames > 100 ms')
    axes[1].set_title('V5S 147: deadline misses >100 ms')
    axes[1].grid(axis='y', alpha=.3)
    fig.tight_layout()
    fig.savefig(out / 'planner_by_kind_147.png', dpi=150)
    plt.close(fig)

    fig, ax = plt.subplots(figsize=(12, 5.0))
    recmax = [max([num(r['recovery_max_all_s']) or 0 for r in rows
                   if r['kind'] == k] or [0]) for k in kinds]
    rec90 = [max([num(r['recovery_p90_all_s']) or 0 for r in rows
                  if r['kind'] == k] or [0]) for k in kinds]
    ax.bar([i - .2 for i in range(len(kinds))], rec90, width=.4,
           label='worst per-run P90 (all clear events)', color='#26a69a')
    ax.bar([i + .2 for i in range(len(kinds))], recmax, width=.4,
           label='worst per-run max (all clear events)', color='#ef5350',
           alpha=.75)
    for i, value in enumerate(recmax):
        if value > 4.0:
            ax.text(i + .2, value + .08, '%.2f >4s' % value, ha='center',
                    fontsize=7, color='#b71c1c', rotation=90)
        elif value > 2.0:
            ax.text(i + .2, value + .08, '%.2f >2s' % value, ha='center',
                    fontsize=7, color='#e65100', rotation=90)
    ax.axhline(2.0, color='green', linestyle='--', linewidth=.9)
    ax.axhline(4.0, color='red', linestyle='--', linewidth=.9)
    ax.set_xticks(range(len(kinds)))
    ax.set_xticklabels(kinds, rotation=35, ha='right', fontsize=8)
    ax.set_ylabel('recovery after truth path clear (s)')
    ax.set_title('V5S 147: primary recovery (ALL recovered clear events, no pre-stop excluded)')
    ax.legend(fontsize=8)
    ax.grid(axis='y', alpha=.3)
    fig.tight_layout()
    fig.savefig(out / 'recovery_by_kind_147.png', dpi=150)
    plt.close(fig)

    fig, axes = plt.subplots(1, 2, figsize=(13, 4.6))
    smin = [[num(r['steady_min_applied']) for r in rows
             if r['kind'] == k and num(r['steady_min_applied']) is not None]
            for k in kinds]
    box = axes[0].boxplot(smin, labels=kinds, patch_artist=True)
    for patch in box['boxes']:
        patch.set_facecolor('#ffb300')
        patch.set_alpha(.7)
    axes[0].axhline(0.10, color='red', linestyle='--', linewidth=.9)
    axes[0].tick_params(axis='x', labelrotation=35)
    for label in axes[0].get_xticklabels():
        label.set_fontsize(8)
        label.set_ha('right')
    axes[0].set_ylabel('min steady applied_v (m/s)')
    low_cases = sum(1 for v in smin for x in v if x < 0.10 - 1e-9)
    axes[0].set_title('V5S 147: steady min applied_v (strict <0.10: %d cases)' % low_cases)
    axes[0].grid(axis='y', alpha=.3)
    below = [[num(r['steady_below_applied_s']) or 0.0 for r in rows
              if r['kind'] == k] for k in kinds]
    axes[1].boxplot(below, labels=kinds, patch_artist=True)
    axes[1].tick_params(axis='x', labelrotation=35)
    for label in axes[1].get_xticklabels():
        label.set_fontsize(8)
        label.set_ha('right')
    axes[1].set_ylabel('steady time below 0.10 m/s (s)')
    axes[1].set_title('V5S 147: steady driving time below 0.10')
    axes[1].grid(axis='y', alpha=.3)
    fig.tight_layout()
    fig.savefig(out / 'speed_by_kind_147.png', dpi=150)
    plt.close(fig)

    meeting_path = root / 'v5s_final_18/analysis_v5.json'
    if meeting_path.is_file():
        meet = json.loads(meeting_path.read_text())
        passes = [r for r in meet if r['kind'] == 'v5_pass_yield']
        labels = ['%s\nseed %s' % (r['gap_m'], r['seed']) for r in passes]
        fig, ax = plt.subplots(figsize=(12, 4.6))
        xs = range(len(passes))
        ax.bar([i - .2 for i in xs],
               [r['vehicle_opening_y_extreme'] for r in passes], .4,
               label='vehicle y at opening', color='#42a5f5')
        ax.bar([i + .2 for i in xs],
               [r['ped_y_at_opening'] for r in passes], .4,
               label='pedestrian y at opening', color='#ffa726')
        ax.axhline(0, color='black', linewidth=.6)
        ax.set_xticks(list(xs))
        ax.set_xticklabels(labels, fontsize=8)
        ax.set_ylabel('lateral y (m)')
        ax.set_title('V5S meeting 9: vehicle/pedestrian lateral y at opening')
        ax.legend(fontsize=8)
        ax.grid(axis='y', alpha=.3)
        fig.tight_layout()
        fig.savefig(out / 'meeting_offsets_9.png', dpi=150)
        plt.close(fig)
        fig, ax = plt.subplots(figsize=(10, 4.2))
        ax.bar(range(len(passes)),
               [r['simultaneous_plane_overlap_s'] for r in passes],
               color='#66bb6a')
        ax.set_xticks(range(len(passes)))
        ax.set_xticklabels([r['name'] for r in passes], rotation=35, ha='right',
                           fontsize=7)
        ax.set_ylabel('opening cross-section overlap (s)')
        ax.set_title('V5S meeting 9: simultaneous opening overlap')
        ax.grid(axis='y', alpha=.3)
        fig.tight_layout()
        fig.savefig(out / 'meeting_overlap_9.png', dpi=150)
        plt.close(fig)

    compare_path = root / 'v5s_final_18/analysis_v5/compare_v5_versions.json'
    if compare_path.is_file():
        comp = json.loads(compare_path.read_text())
        pairs = comp.get('paired', [])
        fig, axes = plt.subplots(1, 2, figsize=(13, 4.6))
        lab = [r['name'] for r in pairs]
        axes[0].bar([i - .2 for i in range(len(pairs))],
                    [r['a_open_min_applied'] for r in pairs], .4,
                    label='V5 (A)', color='#90a4ae')
        axes[0].bar([i + .2 for i in range(len(pairs))],
                    [r['b_open_min_applied'] for r in pairs], .4,
                    label='V5S mc012', color='#1e88e5')
        axes[0].axhline(0.10, color='red', linestyle='--', linewidth=.9)
        axes[0].set_xticks(range(len(pairs)))
        axes[0].set_xticklabels(lab, rotation=35, ha='right', fontsize=7)
        axes[0].set_ylabel('opening min applied_v (m/s)')
        axes[0].legend(fontsize=8)
        axes[0].set_title('V5 vs V5S: opening min speed')
        axes[0].grid(axis='y', alpha=.3)
        axes[1].bar([i - .2 for i in range(len(pairs))],
                    [r['a_open_below_010'] for r in pairs], .4,
                    label='V5 (A)', color='#90a4ae')
        axes[1].bar([i + .2 for i in range(len(pairs))],
                    [r['b_open_below_010'] for r in pairs], .4,
                    label='V5S mc012', color='#1e88e5')
        axes[1].set_xticks(range(len(pairs)))
        axes[1].set_xticklabels(lab, rotation=35, ha='right', fontsize=7)
        axes[1].set_ylabel('time below 0.10 m/s (s)')
        axes[1].legend(fontsize=8)
        axes[1].set_title('V5 vs V5S: opening time below 0.10')
        axes[1].grid(axis='y', alpha=.3)
        fig.tight_layout()
        fig.savefig(out / 'speed_compare_v5_v5s.png', dpi=150)
        plt.close(fig)
    print('WROTE', out)


if __name__ == '__main__':
    main()
