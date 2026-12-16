#!/usr/bin/env python3
"""Aggregate the formal 2026-12-14 indoor matrices into CSV/JSON/Markdown.

Reads each completed run's metrics.json (written by indoor_dynamic_metrics.py)
and verification.json.  Recovery events are pooled across runs instead of
averaging per-run P90s.  Acceptance is evaluated with the user's definitions:
arrive_signal && arrived && no collision && not timed_out.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics

S1 = ['C_mixed_opposing_gap800_v040_s07',
      'C_mixed_opposing_gap800_v040_s19',
      'C_mixed_opposing_gap800_v040_s42']
S2 = ['C_mixed_cross_gap800_v040_s07',
      'C_mixed_cross_gap800_v040_s19',
      'C_mixed_cross_gap800_v040_s42']
MATRICES = {
    'V3': ['v3_acd_p12', 'v3_b_p12'],
    'V4': ['v4_final_full'],
    'PASS_M010': ['supp_pass_m010', 'supp_m010_reversal'],
    'FAST': ['fast_verify'],
}
TUNING_BATCHES = ['v4_fine_s1s2', 'v4_init_s1s2', 'v4_pass_s1s2']
SPEED_BATCHES = ['v3_speed_p15_012', 'v3_speed_p15_015']


def percentile(values, fraction):
    if not values:
        return None
    data = sorted(values)
    return data[min(len(data) - 1, math.ceil(fraction * len(data)) - 1)]


def num(value, default=None):
    try:
        out = float(value)
        return out if math.isfinite(out) else default
    except (TypeError, ValueError):
        return default


def load_run(run_dir, matrix, batch):
    verification_path = run_dir / 'verification.json'
    metrics_path = run_dir / 'metrics.json'
    verification = {}
    if verification_path.is_file():
        verification = json.loads(verification_path.read_text())
    metrics = {}
    metrics_error = None
    if metrics_path.is_file():
        metrics = json.loads(metrics_path.read_text())
    else:
        metrics_error = 'metrics.json missing'
    world = verification.get('world', {})
    row = dict(
        matrix=matrix, batch=batch, run_dir=str(run_dir),
        name=metrics.get('name') or run_dir.name,
        group=metrics.get('group'), kind=metrics.get('kind'),
        seed=metrics.get('seed'), profile=metrics.get('profile'),
        speed_label_mps=metrics.get('speed_label_mps'),
        gap_m=metrics.get('gap_m'),
        success=metrics.get('success', verification.get('success')),
        passed=metrics.get('passed', verification.get('passed')),
        pipeline_passed=metrics.get('pipeline_passed',
                                    verification.get('pipeline_passed')),
        collision=metrics.get('collision'),
        high_risk=metrics.get('high_risk'),
        arrived=metrics.get('arrived'),
        arrive_signal=metrics.get('arrive_signal',
                                  verification.get('arrived_signal')),
        timed_out=metrics.get('timed_out'),
        arrival_time_s=metrics.get('arrival_time_s'),
        min_clearance_m=metrics.get('min_clearance_m',
                                    world.get('min_true_clearance')),
        collision_count=world.get('collision_count'),
        path_length_ratio=metrics.get('path_length_ratio'),
        max_cross_track_m=metrics.get('max_cross_track_m'),
        max_heading_error_deg=metrics.get('max_heading_error_deg'),
        stop_count=metrics.get('stop_count'),
        stopped_total_s=metrics.get('stopped_total_s'),
        wait_count=metrics.get('wait_count'),
        wait_total_s=metrics.get('wait_total_s'),
        wait_max_s=metrics.get('wait_max_s'),
        wait_context_total_s=metrics.get('wait_context_total_s'),
        wait_context_max_s=metrics.get('wait_context_max_s'),
        path_occupied_total_s=metrics.get('path_occupied_total_s'),
        path_occupied_max_s=metrics.get('path_occupied_max_s'),
        recovery_count=metrics.get('recovery_count'),
        recovery_stopped_count=metrics.get('recovery_stopped_count'),
        recovery_p90_s=metrics.get('recovery_p90_s'),
        recovery_max_s=metrics.get('recovery_max_s'),
        recovery_open_at_end_count=metrics.get('recovery_open_at_end_count'),
        unrecovered_count=metrics.get('unrecovered_count'),
        recovery_no_stop_count=metrics.get('recovery_no_stop_count'),
        post_clear_ge5_count=metrics.get('post_clear_ge5_count'),
        post_clear_max_s=metrics.get('post_clear_max_s'),
        unmotivated_max_s=metrics.get('unmotivated_max_s'),
        dynamic_interaction=metrics.get('dynamic_interaction'),
        interaction_before_pass=metrics.get('interaction_before_pass'),
        observed_peak_mps=metrics.get('observed_peak_mps'),
        peak_ratio=metrics.get('peak_ratio'),
        gap_pass=metrics.get('gap_pass'),
        gap_min_clearance_m=metrics.get('gap_min_clearance_m'),
        planner_p99_ms=metrics.get('planner_p99_ms',
                                   verification.get('planner_p99_ms')),
        planner_max_ms=metrics.get('planner_max_ms',
                                   verification.get('planner_max_ms')),
        qp_failures=metrics.get('qp_failures',
                                verification.get('qp_failures')),
        deadline_misses_100ms=metrics.get('deadline_misses_100ms',
                                          verification.get('deadline_misses')),
        angular_reversals=metrics.get('angular_reversals'),
        heading_sign_changes_5deg=metrics.get('heading_sign_changes_5deg'),
        max_linear_jerk=metrics.get('max_linear_jerk'),
        linear_jerk_spikes=metrics.get('linear_jerk_spikes'),
        duration_s=metrics.get('duration_s'),
        metrics_error=metrics_error,
        recovery_events=metrics.get('recovery_events', []),
        post_clear_stalls=metrics.get('post_clear_stalls', []),
        unmotivated_standstills=metrics.get('unmotivated_standstills', []),
        avoidance_states=verification.get('avoidance_states', {}),
        stop_reasons=verification.get('stop_reasons', {}),
        bag=verification.get('bag', {}),
        log=str(run_dir / '..' / '..' / 'logs' / (run_dir.name + '.log')),
    )
    if row['kind'] is None:
        scenario = run_dir / 'scenario_snapshot.yaml'
        if scenario.is_file():
            import yaml
            meta = yaml.safe_load(scenario.read_text()).get('test_metadata', {})
            for key in ('group', 'kind', 'seed', 'speed_label_mps', 'gap_m'):
                row[key] = meta.get(key)
    return row


def summarize(rows):
    present = [r for r in rows if r.get('metrics_error') is None]
    successes = [r for r in present if r['success']]
    clear = [float(r['min_clearance_m']) for r in present
             if r['min_clearance_m'] is not None]
    arrivals = [float(r['arrival_time_s']) for r in present
                if r['arrival_time_s'] is not None]
    events = [event for r in present for event in r.get('recovery_events', [])]
    rec_stop = [event['recovery_s'] for event in events
                if event.get('had_stop') and event.get('recovery_s') is not None]
    rec_all = [event['recovery_s'] for event in events
               if event.get('recovery_s') is not None]
    p99 = [float(r['planner_p99_ms']) for r in present
           if r['planner_p99_ms'] is not None]
    pmax = [float(r['planner_max_ms']) for r in present
            if r['planner_max_ms'] is not None]
    return dict(
        cases=len(rows), analyzed=len(present),
        metrics_errors=sum(1 for r in rows if r.get('metrics_error')),
        success=len(successes),
        success_rate=(len(successes) / len(present) if present else None),
        collisions=sum(1 for r in present if r['collision']),
        high_risk=sum(1 for r in present if r['high_risk']),
        timed_out=sum(1 for r in present if r['timed_out']),
        arrive_signal=sum(1 for r in present if r['arrive_signal']),
        min_clearance=min(clear) if clear else None,
        median_clearance=statistics.median(clear) if clear else None,
        old_10cm_pass=sum(1 for v in clear if v >= 0.10),
        old_10cm_cases=len(clear),
        stop_count=sum(int(r['stop_count'] or 0) for r in present),
        stopped_total_s=sum(float(r['stopped_total_s'] or 0) for r in present),
        wait_cases=sum(1 for r in present if (r['wait_max_s'] or 0) > 0),
        wait_total_s=sum(float(r['wait_total_s'] or 0) for r in present),
        wait_max_s=max([float(r['wait_max_s'] or 0) for r in present],
                       default=0.0),
        wait_context_max_s=max([float(r['wait_context_max_s'] or 0)
                                for r in present], default=0.0),
        path_occupied_max_s=max([float(r['path_occupied_max_s'] or 0)
                                 for r in present], default=0.0),
        recovery_events=len(events),
        recovery_stopped_events=len(rec_stop),
        recovery_no_stop_events=sum(1 for e in events if not e.get('had_stop')),
        recovery_open_at_end=sum(1 for e in events if e.get('open_at_end')),
        recovery_unrecovered=sum(1 for e in events if not e.get('recovered')),
        recovery_p90_s=percentile(rec_stop, .90),
        recovery_max_s=max(rec_stop, default=None),
        recovery_p90_all_s=percentile(rec_all, .90),
        recovery_max_all_s=max(rec_all, default=None),
        recovery_over_2s=sum(1 for v in rec_stop if v > 2.0),
        recovery_over_4s=sum(1 for v in rec_stop if v > 4.0),
        post_clear_ge5_cases=sum(int(r['post_clear_ge5_count'] or 0)
                                 for r in present),
        post_clear_max_s=max([float(r['post_clear_max_s'] or 0)
                              for r in present], default=0.0),
        unmotivated_cases=sum(1 for r in present
                              if r.get('unmotivated_standstills')),
        unmotivated_max_s=max([float(r['unmotivated_max_s'] or 0)
                               for r in present], default=0.0),
        qp_failures=sum(int(r['qp_failures'] or 0) for r in present),
        deadline_misses_100ms=sum(int(r['deadline_misses_100ms'] or 0)
                                  for r in present),
        planner_p99_max=max(p99, default=None),
        planner_max=max(pmax, default=None),
        arrival_time_median_s=(statistics.median(arrivals) if arrivals else None),
        max_cross_track_m=max([float(r['max_cross_track_m']) for r in present
                               if r['max_cross_track_m'] is not None],
                              default=None),
        max_heading_error_deg=max([float(r['max_heading_error_deg'])
                                   for r in present
                                   if r['max_heading_error_deg'] is not None],
                                  default=None),
        path_length_ratio_median=(statistics.median(
            [float(r['path_length_ratio']) for r in present
             if r['path_length_ratio'] is not None]) if present else None),
    )


def group_rows(rows, key):
    groups = {}
    for row in rows:
        groups.setdefault(row.get(key), []).append(row)
    return groups


def markdown_matrix(rows, label, key='group', title='组'):
    lines = ['### %s by %s' % (label, title), '',
             '| %s | 例数 | 成功 | 成功率 | 碰撞 | 高风险<3cm | 超时 | 最小净距 m | 中位净距 m | 等待例数 | 车辆等待最长 s | 路径占用最长 s | 恢复事件(总/停车/未停车) | 恢复P90(停车) s | 恢复max(停车) s | 恢复P90(含未停车) s | 恢复max(含未停车) s | 未恢复 | 清空后≥5s | 无理由卡死 | QP失败 | 规划P99 max ms | >100ms帧 |' %
             title,
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for group, items in sorted(group_rows(rows, key).items(),
                               key=lambda item: str(item[0])):
        s = summarize(items)
        lines.append('| %s | %d | %d | %.1f%% | %d | %d | %d | %s | %s | %d | %.1f | %.1f | %d/%d/%d | %s | %s | %s | %s | %d | %d | %d | %d | %s | %d |' % (
            group, s['cases'], s['success'],
            100 * (s['success_rate'] or 0), s['collisions'], s['high_risk'],
            s['timed_out'],
            'N/A' if s['min_clearance'] is None else '%.3f' % s['min_clearance'],
            'N/A' if s['median_clearance'] is None else '%.3f' % s['median_clearance'],
            s['wait_cases'], s['wait_max_s'], s['path_occupied_max_s'],
            s['recovery_events'], s['recovery_stopped_events'],
            s['recovery_no_stop_events'],
            'N/A' if s['recovery_p90_s'] is None else '%.2f' % s['recovery_p90_s'],
            'N/A' if s['recovery_max_s'] is None else '%.2f' % s['recovery_max_s'],
            'N/A' if s['recovery_p90_all_s'] is None else '%.2f' % s['recovery_p90_all_s'],
            'N/A' if s['recovery_max_all_s'] is None else '%.2f' % s['recovery_max_all_s'],
            s['recovery_unrecovered'], s['post_clear_ge5_cases'],
            s['unmotivated_cases'], s['qp_failures'],
            'N/A' if s['planner_p99_max'] is None else '%.1f' % s['planner_p99_max'],
            s['deadline_misses_100ms']))
    return lines


def write_csv(path, rows, fields=None):
    if not rows:
        path.write_text('')
        return
    fields = fields or list(rows[0].keys())
    fields = [f for f in fields if f not in ('recovery_events', 'post_clear_stalls',
                                             'unmotivated_standstills', 'bag',
                                             'avoidance_states', 'stop_reasons')]
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields, extrasaction='ignore')
        writer.writeheader()
        writer.writerows(rows)


def paired(rows_a, rows_b, label_a, label_b):
    a = {r['name']: r for r in rows_a}
    b = {r['name']: r for r in rows_b}
    out = []
    for name in sorted(set(a) & set(b)):
        ra, rb = a[name], b[name]
        out.append(dict(
            name=name, group=ra['group'], kind=ra['kind'], seed=ra['seed'],
            success_a=ra['success'], success_b=rb['success'],
            clearance_a=ra['min_clearance_m'], clearance_b=rb['min_clearance_m'],
            clearance_delta=(None if ra['min_clearance_m'] is None or
                             rb['min_clearance_m'] is None else
                             rb['min_clearance_m'] - ra['min_clearance_m']),
            wait_a=ra['wait_max_s'], wait_b=rb['wait_max_s'],
            recovery_a=ra['recovery_max_s'], recovery_b=rb['recovery_max_s'],
            arrival_a=ra['arrival_time_s'], arrival_b=rb['arrival_time_s'],
            qp_a=ra['qp_failures'], qp_b=rb['qp_failures']))
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--batch-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, default=None)
    args = parser.parse_args()
    root = args.batch_root.resolve()
    out = (args.output or root / 'analysis').resolve()
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for matrix, batches in MATRICES.items():
        for batch in batches:
            runs = root / batch / 'runs'
            if not runs.is_dir():
                continue
            for run_dir in sorted(p for p in runs.iterdir() if p.is_dir()):
                if (run_dir / 'verification.json').is_file():
                    rows.append(load_run(run_dir, matrix, batch))
    rows.sort(key=lambda r: (r['matrix'], str(r['group']), str(r['kind']),
                             r['name']))
    write_csv(out / 'rows_all.csv', rows)
    summary = dict(generated_by='aggregate_formal_20261214.py',
                   batch_root=str(root),
                   matrices={}, groups={}, kinds={})
    for matrix in MATRICES:
        matrix_rows = [r for r in rows if r['matrix'] == matrix]
        summary['matrices'][matrix] = summarize(matrix_rows)
        summary['groups'][matrix] = {
            str(k): summarize(v) for k, v in
            sorted(group_rows(matrix_rows, 'group').items(),
                   key=lambda item: str(item[0]))}
        summary['kinds'][matrix] = {
            str(k): summarize(v) for k, v in
            sorted(group_rows(matrix_rows, 'kind').items(),
                   key=lambda item: str(item[0]))}
    # Acceptance is evaluated on the final V4 matrix.
    final_rows = [r for r in rows if r['matrix'] == 'V4']
    static = [r for r in final_rows if r['group'] == 'A']
    mixed = [r for r in final_rows if r['group'] == 'C']
    cross08 = [r for r in final_rows if r['kind'] == 'mixed_cross' and
               abs(float(r['gap_m'] or -1) - 0.8) < 1e-9]
    s_static = summarize(static)
    s_mixed = summarize(mixed)
    s_cross = summarize(cross08)
    acceptance = dict(
        static_all_success=bool(s_static['cases'] and
                                s_static['success'] == s_static['cases'] and
                                s_static['collisions'] == 0),
        mixed_success_rate=s_mixed['success_rate'],
        mixed_ge_90=bool(s_mixed['success_rate'] is not None and
                         s_mixed['success_rate'] >= 0.90),
        cross08_success_rate=s_cross['success_rate'],
        cross08_zero_collision=bool(s_cross['collisions'] == 0),
        cross08_pass=bool(s_cross['success_rate'] is not None and
                          s_cross['success_rate'] >= 0.80 and
                          s_cross['collisions'] == 0),
        recovery_p90_s=summarize(final_rows)['recovery_p90_s'],
        recovery_max_s=summarize(final_rows)['recovery_max_s'],
        recovery_p90_le_2=bool(
            summarize(final_rows)['recovery_p90_s'] is not None and
            summarize(final_rows)['recovery_p90_s'] <= 2.0),
        recovery_max_le_4=bool(
            summarize(final_rows)['recovery_max_s'] is not None and
            summarize(final_rows)['recovery_max_s'] <= 4.0),
        post_clear_ge5=summarize(final_rows)['post_clear_ge5_cases'],
        no_post_clear_long_stop=bool(
            summarize(final_rows)['post_clear_ge5_cases'] == 0),
    )
    summary['acceptance'] = acceptance
    (out / 'summary.json').write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + '\n')
    lines = ['# 正式矩阵汇总', '',
             '生成: aggregate_formal_20261214.py', '']
    for matrix in MATRICES:
        matrix_rows = [r for r in rows if r['matrix'] == matrix]
        lines += markdown_matrix(matrix_rows, matrix, 'group', '组')
        lines.append('')
        lines += markdown_matrix(matrix_rows, matrix, 'kind', '场景类型')
        lines.append('')
    lines += ['## 验收判定（最终 V4）', '',
              '```json',
              json.dumps(acceptance, indent=2, ensure_ascii=False),
              '```', '']
    (out / 'summary.md').write_text('\n'.join(lines) + '\n')
    # Paired V3 vs final V4.
    v3 = [r for r in rows if r['matrix'] == 'V3']
    pairs = paired(v3, final_rows, 'V3', 'V4')
    write_csv(out / 'paired_v3_v4.csv', pairs)
    deltas = [p['clearance_delta'] for p in pairs
              if p['clearance_delta'] is not None]
    summary['paired_v3_v4'] = dict(
        cases=len(pairs),
        both_success=sum(p['success_a'] and p['success_b'] for p in pairs),
        v3_only_success=sum(p['success_a'] and not p['success_b'] for p in pairs),
        v4_only_success=sum(p['success_b'] and not p['success_a'] for p in pairs),
        neither_success=sum(not p['success_a'] and not p['success_b']
                            for p in pairs),
        clearance_improved=sum(d > 0.0 for d in deltas),
        clearance_worsened=sum(d < 0.0 for d in deltas),
        median_clearance_delta=(statistics.median(deltas) if deltas else None),
        min_clearance_delta=(min(deltas) if deltas else None),
        max_clearance_delta=(max(deltas) if deltas else None))
    (out / 'summary.json').write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + '\n')
    # Failures of the final V4, plus V3 failures kept as evidence.
    failures = []
    for row in rows:
        if row['success']:
            continue
        failures.append(dict(
            matrix=row['matrix'], batch=row['batch'], name=row['name'],
            group=row['group'], kind=row['kind'], seed=row['seed'],
            min_clearance_m=row['min_clearance_m'],
            collision=row['collision'], high_risk=row['high_risk'],
            timed_out=row['timed_out'], arrive_signal=row['arrive_signal'],
            qp_failures=row['qp_failures'],
            planner_max_ms=row['planner_max_ms'],
            avoidance_states=json.dumps(row['avoidance_states'], ensure_ascii=False),
            stop_reasons=json.dumps(row['stop_reasons'], ensure_ascii=False),
            run_dir=row['run_dir'], log=row['log']))
    write_csv(out / 'failures.csv', failures)
    # Tuning and speed tables are collected from their own batches.
    tuning = []
    for batch in TUNING_BATCHES:
        runs = root / batch / 'runs'
        if not runs.is_dir():
            continue
        for run_dir in sorted(p for p in runs.iterdir() if p.is_dir()):
            if (run_dir / 'verification.json').is_file():
                tuning.append(load_run(run_dir, 'TUNE', batch))
    write_csv(out / 'tuning_rows.csv', tuning)
    speed = []
    for batch in SPEED_BATCHES:
        runs = root / batch / 'runs'
        if not runs.is_dir():
            continue
        for run_dir in sorted(p for p in runs.iterdir() if p.is_dir()):
            if (run_dir / 'verification.json').is_file():
                speed.append(load_run(run_dir, 'SPEED', batch))
    write_csv(out / 'speed_rows.csv', speed)
    print('WROTE', out, 'rows', len(rows), 'failures', len(failures),
          'tuning', len(tuning), 'speed', len(speed))


if __name__ == '__main__':
    main()
