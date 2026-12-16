#!/usr/bin/env python3
"""Render the per-case full table from analysis_final/rows_all.csv."""
import argparse
import csv
from pathlib import Path

FIELDS = [
    ('name', '名称'), ('group', '组'), ('kind', '类型'), ('seed', 'seed'),
    ('success', '成功'), ('arrived', '到达'), ('min_clearance_m', '最小净距m'),
    ('high_risk', '高风险'), ('collision', '碰撞'), ('stop_count', '停车次数'),
    ('wait_max_s', '等待max s'), ('path_occupied_max_s', '路径占用max s'),
    ('recovery_max_s', '恢复max s'), ('unrecovered_count', '未恢复'),
    ('post_clear_ge5_count', '清空后≥5s'), ('unmotivated_max_s', '无理由卡死max s'),
    ('qp_failures', 'QP失败'), ('planner_p99_ms', 'P99 ms'),
    ('planner_max_ms', 'max ms'), ('deadline_misses_100ms', '>100ms帧'),
    ('arrival_time_s', '到达s'), ('path_length_ratio', '路径比'),
    ('max_cross_track_m', '最大横偏m'), ('max_heading_error_deg', '最大航向°'),
    ('angular_reversals', '角往复'), ('heading_sign_changes_5deg', '航向5°变号'),
    ('linear_jerk_spikes', '线jerk尖峰'), ('dynamic_interaction', '动态交互'),
]


def fmt(value):
    if value in (None, '', 'None'):
        return 'N/A'
    try:
        number = float(value)
        if number == int(number):
            return str(int(number))
        return '%.3f' % number if abs(number) < 100 else '%.1f' % number
    except (TypeError, ValueError):
        return str(value)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--analysis', type=Path, required=True)
    parser.add_argument('--matrix', default='V4')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    with (args.analysis / 'rows_all.csv').open() as stream:
        rows = [r for r in csv.DictReader(stream) if r['matrix'] == args.matrix]
    rows.sort(key=lambda r: (r['group'], r['kind'], r['name']))
    lines = ['# %s 逐场全量表（%d 例）' % (args.matrix, len(rows)), '',
             '| ' + ' | '.join(label for _, label in FIELDS) + ' |',
             '|' + '---|' * len(FIELDS)]
    for row in rows:
        lines.append('| ' + ' | '.join(fmt(row.get(key)) for key, _ in FIELDS) + ' |')
    args.output.write_text('\n'.join(lines) + '\n')
    print('WROTE', args.output, len(rows))


if __name__ == '__main__':
    main()
