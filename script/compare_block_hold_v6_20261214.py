#!/usr/bin/env python3
"""Compare BLOCK hold baseline (V5S mc012) and V6-HOLD (moving_hold=1.5) runs.

Selection uses only sustained effective local-route intervals that persist to
or after t0; early flashes ending before t0 are rejected and reported
separately.  Execution and stop checks are recomputed from raw trajectories.
"""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path
import sys

import yaml

PACKAGE = Path(__file__).resolve().parents[1] / 'neupan_cpp_ros1'
sys.path.insert(0, str(PACKAGE / 'test'))
import indoor_dynamic_metrics as idm  # noqa: E402


def interp(rows, t):
    ts = [r['t'] for r in rows]
    if t <= ts[0]:
        return rows[0]
    if t >= ts[-1]:
        return rows[-1]
    i = bisect.bisect_right(ts, t) - 1
    a, b = rows[i], rows[i + 1]
    u = (t - a['t']) / max(b['t'] - a['t'], 1e-9)
    return dict(t=t, x=a['x'] + u * (b['x'] - a['x']),
                y=a['y'] + u * (b['y'] - a['y']),
                yaw=a['yaw'] + u * (b['yaw'] - a['yaw']),
                v=a['v'] + u * (b['v'] - a['v']))


def merge_true(flags, times, min_gap=0.10, min_len=0.20):
    out, start, last = [], None, None
    for flag, t in zip(flags, times):
        if flag:
            if start is None:
                start = t
            last = t
        elif start is not None:
            out.append([start, last])
            start = last = None
    if start is not None:
        out.append([start, last])
    merged = []
    for a, b in out:
        if merged and a - merged[-1][1] <= min_gap:
            merged[-1][1] = b
        else:
            merged.append([a, b])
    return [[a, b] for a, b in merged if b - a >= min_len]


def execution_from_raw(run_dir, selection_time, side):
    scenario = yaml.safe_load((run_dir / 'scenario_snapshot.yaml').read_text())
    summary = json.loads((run_dir / 'world/summary.json').read_text())
    t0_goal = float(summary['goals'][0]['wall_seconds'])
    rows = idm.load_trajectory(run_dir / 'world/trajectory.csv', t0_goal)
    if not rows:
        return None, []
    base = interp(rows, selection_time)
    flags = []
    for row in rows:
        if row['t'] < selection_time - 1e-9:
            flags.append(False)
        else:
            py = (row['y'] - base['y']) * side
            pw = (row['yaw'] - base['yaw']) * side
            flags.append(py >= 0.03 or pw >= 0.05)
    intervals = merge_true(flags, [r['t'] for r in rows])
    return (intervals[0][0] if intervals else None), intervals


def enrich(record, batch_dir):
    run_dir = Path(record['raw_dir'])
    if not run_dir.is_dir():
        run_dir = batch_dir / 'runs' / record['name']
    t0 = record['t0_truth_tail_s']
    intervals = record.get('effective_route_intervals') or []
    early = [iv for iv in intervals if iv[1] < t0 - 0.05]
    valid = [iv for iv in intervals if iv[1] >= t0 - 0.05]
    selection_time = valid[0][0] if valid else None
    selection_end = valid[0][1] if valid else None
    pre_t0 = bool(selection_time is not None and selection_time < t0 - 0.05)
    if selection_time is not None and selection_end is not None:
        if pre_t0:
            still_valid_at_t0 = bool(selection_end >= t0 + 0.20)
        else:
            still_valid_at_t0 = True
    else:
        still_valid_at_t0 = False
    example = next((e for e in record.get('route_entries_summary', [])
                    if e.get('effective') and
                    (selection_end is None or e.get('time', 0) >= selection_time - 1e-6)
                    ), None)
    example = example or record.get('example_effective_route') or {}
    y_at = example.get('y_at_blocker_x')
    side = 1.0 if (y_at or 0.0) >= 0 else -1.0 if y_at is not None else None
    exec_time = None
    if selection_time is not None and side is not None:
        exec_time, _ = execution_from_raw(run_dir, selection_time, side)
    t0_to_sel = None if selection_time is None else selection_time - t0
    t0_to_exec = None if exec_time is None else exec_time - t0
    stops = record.get('stop_records') or []
    interaction = [s for s in stops if not s['initial'] and not s['final']]
    max_stop = max([s['duration'] for s in interaction], default=0.0)
    crosses_t0_stop = any(s.get('crosses_t0') for s in interaction)
    t0_valid = bool(abs(record['blocker_truth_stop'][1]) < 1e-6 and
                    record.get('blocker_truth_stationary_to_end_s', 0) >= 10.0)
    arrived_ok = bool(record['success'] and record['arrived'] and
                      record['collision_count'] == 0 and
                      (record.get('min_clearance_m') or 0) > 0.0)
    bypass_ok = bool(record.get('bypass_and_arrived') and
                     record.get('passed_blocker') and
                     abs((record.get('crossing') or {}).get('y', 0.0)) >= 0.36)
    stop_ok = bool(max_stop <= 3.0)
    selection_ok = bool(selection_time is not None and t0_to_sel is not None and
                        t0_to_sel <= 3.0)
    execution_ok = bool(exec_time is not None and t0_to_exec is not None and
                        t0_to_exec <= 3.0)
    criteria = dict(
        arrived_no_collision=arrived_ok, bypass_ok=bypass_ok,
        stop_le_3s=stop_ok, selection_le_3s=selection_ok,
        execution_le_3s=execution_ok, t0_still_valid=t0_valid,
        no_early_flash_used=bool(selection_time is not None and
                                 (not pre_t0 or still_valid_at_t0)))
    criteria['overall_ok'] = all(criteria.values())
    failure_notes = []
    if not arrived_ok:
        failure_notes.append('not_arrived_or_collision')
    if not bypass_ok:
        failure_notes.append('bypass_failed')
    if not stop_ok:
        failure_notes.append('stop_gt_3s')
    if not selection_ok:
        failure_notes.append('selection_none' if selection_time is None
                             else 'selection_gt_3s:%.2f' % t0_to_sel)
    if pre_t0 and not still_valid_at_t0:
        failure_notes.append('early_flash_before_t0_not_used')
    if not execution_ok:
        failure_notes.append('execution_none' if exec_time is None
                             else 'execution_gt_3s:%.2f' % t0_to_exec)
    if not t0_valid:
        failure_notes.append('t0_not_sustained')
    return dict(
        name=record['name'], seed=record['seed'], version=None,
        t0_truth_s=t0, t0_key_s=record['t0_keyframe_s'],
        t0_valid=t0_valid, truth_stop=record['blocker_truth_stop'],
        stationary_to_end_s=record['blocker_truth_stationary_to_end_s'],
        vehicle_t0_front_to_surface_m=record['vehicle_at_t0']['front_to_blocker_surface_m'],
        effective_route_intervals=intervals,
        discarded_early_flash_intervals=early,
        selection_time_s=selection_time, selection_end_s=selection_end,
        t0_to_selection_s=t0_to_sel,
        selection_pre_t0=pre_t0, still_effective_at_t0=still_valid_at_t0,
        execution_time_s=exec_time, t0_to_execution_s=t0_to_exec,
        max_interaction_stop_s=max_stop,
        interaction_stop_crosses_t0=crosses_t0_stop,
        stop_records=stops,
        stop_recovery_after_stop=record.get('stop_recovery_after_stop'),
        min_clearance_m=record.get('min_clearance_m'),
        min_clearance_to_blocker_m=record.get('min_clearance_to_blocker_m'),
        collision_count=record.get('collision_count'),
        arrival_time_s=record.get('arrival_time_s'),
        crossing_y_m=(record.get('crossing') or {}).get('y'),
        bypass_and_arrived=record.get('bypass_and_arrived'),
        success=record.get('success'), arrived=record.get('arrived'),
        passed=record.get('passed'), pipeline_passed=record.get('pipeline_passed'),
        bag_ok=record.get('bag_ok'), qp_failures=record.get('qp_failures'),
        deadline_misses_100ms=record.get('deadline_misses_100ms'),
        planner_p99_ms=record.get('planner_p99_ms'),
        planner_max_ms=record.get('planner_max_ms'),
        criteria=criteria, failure_notes=failure_notes)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--baseline-json', type=Path, required=True)
    parser.add_argument('--v6-json', type=Path, required=True)
    parser.add_argument('--baseline-batch', type=Path, required=True)
    parser.add_argument('--v6-batch', type=Path, required=True)
    parser.add_argument('--output-dir', type=Path, required=True)
    args = parser.parse_args()
    rows = []
    for version, path, batch in (('V5S_mc012', args.baseline_json, args.baseline_batch),
                                 ('V6_HOLD', args.v6_json, args.v6_batch)):
        data = json.loads(path.read_text())
        for record in data:
            if 'error' in record:
                rows.append(dict(name=record.get('name'), version=version,
                                 error=record['error']))
                continue
            item = enrich(record, batch)
            item['version'] = version
            rows.append(item)
    out = args.output_dir.resolve()
    out.mkdir(parents=True, exist_ok=True)
    (out / 'block_v6_vs_baseline_analysis.json').write_text(
        json.dumps(rows, indent=2, ensure_ascii=False) + '\n')
    flat = []
    for r in rows:
        if 'error' in r:
            flat.append(dict(name=r['name'], version=r['version'],
                             error=r['error']))
            continue
        row = dict(r)
        row['criteria'] = json.dumps(r['criteria'], ensure_ascii=False)
        row['failure_notes'] = ';'.join(r['failure_notes'])
        row['effective_route_intervals'] = json.dumps(
            r['effective_route_intervals'], ensure_ascii=False)
        row['discarded_early_flash_intervals'] = json.dumps(
            r['discarded_early_flash_intervals'], ensure_ascii=False)
        row['truth_stop'] = json.dumps(r['truth_stop'], ensure_ascii=False)
        row['stop_records'] = json.dumps(r['stop_records'], ensure_ascii=False)
        row['stop_recovery_after_stop'] = json.dumps(
            r['stop_recovery_after_stop'], ensure_ascii=False)
        flat.append(row)
    keys = []
    for r in flat:
        for k in r:
            if k not in keys:
                keys.append(k)
    with (out / 'block_v6_vs_baseline_compare.csv').open('w',
                                                         newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        writer.writerows(flat)
    lines = ['# BLOCK hold 基线 V5S mc012 与 V6-HOLD 对照（3 seed）', '',
             'V6-HOLD = 同 build_v5s 节点 + `fw_mini_dual_ackermann_indoor_dynamic_v6_hold.yaml`'
             '（仅 profile 名与 dynamic_avoidance.moving_hold 8.0→1.5，其余与 v5s_mc012 相同）。'
             '有效选路只采用持续到/跨过 t0 的持续≥0.30 s 有效局部路线区间；早于 t0 结束的'
             '一闪而过有效区间单列且不采用；执行按选路后持续侧向推进≥0.03 m/航向变化≥0.05 rad 重算；'
             '连续停车为交互停车（排除首尾）。', '',
             '| version | case | seed | 到达无碰撞 | 碰撞 | 最小净距 m | 到达 s | t0 真值 s | t0 有效? | t0→选路 s (t0前?) | 持续有效区间 | 早闪弃用 | t0→执行 s | 交互最长停车 s | 交互停车跨t0 | 停车≤3s | 选路≤3s | 执行≤3s | 绕过到达 | QP | >100ms | 总体判据 | 失败/说明 |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        if 'error' in r:
            lines.append('| %s | %s | | | | | | | | | | | | | | | | | | | | ERROR | %s |' % (
                r['version'], r['name'], r['error']))
            continue
        c = r['criteria']
        lines.append('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |' % (
            r['version'], r['name'], r['seed'],
            '是' if c['arrived_no_collision'] else '否',
            r['collision_count'],
            '%.4f' % r['min_clearance_m'] if r['min_clearance_m'] is not None else 'N/A',
            '%.1f' % r['arrival_time_s'] if r['arrival_time_s'] is not None else 'N/A',
            '%.2f' % r['t0_truth_s'], '是' if r['t0_valid'] else '否',
            'N/A' if r['t0_to_selection_s'] is None else '%+.2f%s' % (
                r['t0_to_selection_s'], ' (t0前)' if r['selection_pre_t0'] else ''),
            r['effective_route_intervals'],
            r['discarded_early_flash_intervals'],
            'N/A' if r['t0_to_execution_s'] is None else '%+.2f' % r['t0_to_execution_s'],
            '%.2f' % r['max_interaction_stop_s'],
            '是' if r['interaction_stop_crosses_t0'] else '否',
            '是' if c['stop_le_3s'] else '否',
            '是' if c['selection_le_3s'] else '否',
            '是' if c['execution_le_3s'] else '否',
            '是' if c['bypass_ok'] else '否',
            r['qp_failures'], r['deadline_misses_100ms'],
            '通过' if c['overall_ok'] else '未通过',
            '; '.join(r['failure_notes'])))
    (out / 'block_v6_vs_baseline_compare.md').write_text('\n'.join(lines) + '\n')
    print('WROTE', out, 'rows', len(rows))


if __name__ == '__main__':
    main()
