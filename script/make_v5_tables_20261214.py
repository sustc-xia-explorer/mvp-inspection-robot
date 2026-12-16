#!/usr/bin/env python3
"""Write readable V5/V5S Markdown tables from analysis JSON files."""
import argparse
import json
from pathlib import Path


def f(value, digits=3):
    if value is None:
        return 'N/A'
    if isinstance(value, bool):
        return '是' if value else '否'
    if isinstance(value, float):
        return ('%.' + str(digits) + 'f') % value
    return str(value)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--final', type=Path, required=True)
    parser.add_argument('--compare', type=Path, required=True)
    args = parser.parse_args()
    out = args.final
    v5 = json.loads((args.final / 'analysis_v5.json').read_text())
    speed = {r['name']: r for r in json.loads(
        (args.final / 'analysis_speed.json').read_text()) if 'error' not in r}
    lines = ['| case | 类型 | gap m | exit | seed | 成功 | 到达s | 净距m | 车偏 y m | 行人 y m | 同时过口 | 重叠 s | 重叠净距 m | 开口 applied min/mean | <0.10 s | QP | >100ms |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in v5:
        sp = speed.get(r['name'], {})
        op = sp.get('opening_s', {})
        trig = r.get('trigger_event') or {}
        lines.append('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s/%s | %s | %s | %s |' % (
            r['name'], r['kind'], r['gap_m'], r['exit_side'], r['seed'],
            f(r['success']), f(r['arrival_time_s'], 1),
            f(r['min_clearance_m']), f(r['vehicle_opening_y_extreme']),
            f(r['ped_y_at_opening']), f(r['simultaneous_pass']),
            f(r['simultaneous_plane_overlap_s'], 2),
            f(r['overlap_min_clearance_m']),
            f(op.get('min_applied'), 4), f(op.get('mean_applied'), 4),
            f(op.get('below_applied_s'), 2),
            f(r['qp_failures']), f(r['deadline_misses_100ms'])))
    (out / 'v5s_case_table.md').write_text('\n'.join(lines) + '\n')
    stop_lines = ['| case | trigger t | 车 x/y/v | 车距 m | 预计车时/人时 s | 侧让 y | 停车道 y | 行人停等 s | 车停稳 s | 停点净距 m | 恢复 s | 到达s | 诊断 passage_braking_distance |',
                  '|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in v5:
        if r['kind'] != 'v5_stop_yield':
            continue
        tr = r.get('trigger_event') or {}
        stop_lines.append('| %s | %s | %s/%s/%s | %s | %s/%s | %s | %s | %s | %s | %s | %s | %s | %s |' % (
            r['name'], f(tr.get('trigger_time'), 2), f(tr.get('vehicle_x'), 3),
            f(tr.get('vehicle_y'), 3), f(tr.get('vehicle_v'), 3),
            f(tr.get('vehicle_distance'), 3),
            f(tr.get('vehicle_time_to_start'), 2),
            f(tr.get('pedestrian_time_to_target'), 2),
            f(tr.get('side_offset_y'), 2), f(tr.get('stop_lane_y'), 3),
            f(r['ped_stop_hold_s'], 2), f(r['vehicle_pre_stop_s'], 2),
            f(r['vehicle_stop_min_clearance_m']),
            f(r['vehicle_resume_after_stop_s'], 2),
            f(r['arrival_time_s'], 1), r.get('diag_stop_reasons')))
    (out / 'v5s_stop_table.md').write_text('\n'.join(stop_lines) + '\n')
    trigger_lines = ['| case | trigger t | 车 x/y/v | 实际车距 m | 预计车时 s | 行人预计 s | 侧让 y | 诊断 offset min/max | 侧净距 min | 软余量 min/max | passage 帧 | 策略 |',
                     '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in v5:
        if r['kind'] not in ('v5_pass_yield', 'v5_stop_yield'):
            continue
        tr = r.get('trigger_event') or {}
        trigger_lines.append('| %s | %s | %s/%s/%s | %s | %s | %s | %s | %s/%s | %s | %s/%s | %s | %s |' % (
            r['name'], f(tr.get('trigger_time'), 2), f(tr.get('vehicle_x'), 3),
            f(tr.get('vehicle_y'), 3), f(tr.get('vehicle_v'), 3),
            f(tr.get('vehicle_distance'), 3),
            f(tr.get('vehicle_time_to_start'), 2),
            f(tr.get('pedestrian_time_to_target'), 2),
            f(tr.get('side_offset_y'), 2),
            f(r.get('diag_passage_offset_min')), f(r.get('diag_passage_offset_max')),
            f(r.get('diag_passage_side_clearance_min')),
            f(r.get('diag_passage_margin_min')), f(r.get('diag_passage_margin_max')),
            r.get('diag_passage_frames'), r.get('diag_strategies')))
    (out / 'v5s_trigger_table.md').write_text('\n'.join(trigger_lines) + '\n')
    comp = json.loads(args.compare.read_text())
    comp_lines = ['| case | V5成功 | V5S成功 | V5净距 | V5S净距 | V5同时 | V5S同时 | V5车偏 | V5S车偏 | V5开口min/mean | V5S开口min/mean | V5<0.10s | V5S<0.10s |',
                  '|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in comp.get('paired', []):
        comp_lines.append('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s/%s | %s/%s | %s | %s |' % (
            r['name'], f(r['a_success']), f(r['b_success']),
            f(r['a_min_clearance']), f(r['b_min_clearance']),
            f(r['a_simultaneous']), f(r['b_simultaneous']),
            f(r['a_vehicle_y']), f(r['b_vehicle_y']),
            f(r['a_open_min_applied'], 4), f(r['a_open_mean_applied'], 4),
            f(r['b_open_min_applied'], 4), f(r['b_open_mean_applied'], 4),
            f(r['a_open_below_010'], 2), f(r['b_open_below_010'], 2)))
    (out / 'v5_compare_table.md').write_text('\n'.join(comp_lines) + '\n')
    print('WROTE tables', out)


if __name__ == '__main__':
    main()
