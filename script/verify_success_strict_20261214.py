#!/usr/bin/env python3
"""Strictly re-check every reported success from raw verification + metrics."""
import argparse
import csv
import json
from pathlib import Path

BATCHES = ['v3_acd_p12', 'v3_b_p12', 'v4_final_full', 'v4_init_s1s2',
           'v4_pass_s1s2', 'v4_fine_s1s2', 'v3_speed_p15_012',
           'v3_speed_p15_015', 'supp_pass_m010', 'supp_m010_reversal',
           'fast_verify']


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--batch-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, default=None)
    parser.add_argument('--batches', default='')
    args = parser.parse_args()
    root = args.batch_root.resolve()
    out = (args.output or root / 'analysis_final').resolve()
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    batches = ([x.strip() for x in args.batches.split(',') if x.strip()]
               if args.batches else BATCHES)
    for batch in batches:
        runs = root / batch / 'runs'
        if not runs.is_dir():
            continue
        for run_dir in sorted(p for p in runs.iterdir() if p.is_dir()):
            vp = run_dir / 'verification.json'
            if not vp.is_file():
                continue
            v = json.loads(vp.read_text())
            metrics = json.loads((run_dir / 'metrics.json').read_text())
            world = v.get('world', {})
            arrive_signal = v.get('arrived_signal')
            metric_signal = metrics.get('arrive_signal')
            arrival = metrics.get('arrival_time_s')
            min_clear = metrics.get('min_clearance_m',
                                    world.get('min_true_clearance'))
            collisions = world.get('collision_count')
            reasons = []
            if arrive_signal is not True:
                reasons.append('arrived_signal_not_true')
            if metric_signal is not True:
                reasons.append('metrics_arrive_signal_not_true')
            if arrival is None:
                reasons.append('arrival_time_missing')
            elif not (0.0 <= float(arrival) <= 135.0):
                reasons.append('arrival_time_out_of_[0,135]')
            if min_clear is None:
                reasons.append('min_clearance_missing')
            elif float(min_clear) <= 0.0:
                reasons.append('min_clearance_le_0')
            if collisions not in (0, 0.0):
                reasons.append('collision_count_nonzero')
            if metrics.get('timed_out'):
                reasons.append('metrics_timed_out')
            counts = v.get('counts', {})
            arrived_msgs = counts.get('arrive', 0)
            if arrived_msgs <= 0:
                reasons.append('arrive_topic_missing')
            rows.append(dict(
                batch=batch, name=run_dir.name,
                reported_success=bool(metrics.get('success', v.get('success'))),
                strict_ok=not reasons,
                reasons=';'.join(reasons),
                arrived_signal=arrive_signal,
                metrics_arrive_signal=metric_signal,
                arrive_topic_msgs=arrived_msgs,
                arrival_time_s=arrival,
                min_clearance_m=min_clear,
                collision_count=collisions,
                metrics_timed_out=metrics.get('timed_out'),
                elapsed_seconds=v.get('elapsed_seconds')))
    bad = [r for r in rows if r['reported_success'] and not r['strict_ok']]
    summary = dict(
        runs=len(rows),
        reported_success=sum(r['reported_success'] for r in rows),
        strict_ok=sum(r['strict_ok'] for r in rows),
        reported_success_but_strict_fail=len(bad),
        late=sum(1 for r in rows if 'arrival_time_out_of' in r['reasons']),
        missing_signal=sum(1 for r in rows
                           if 'arrived_signal_not_true' in r['reasons'] or
                           'arrive_topic_missing' in r['reasons'] or
                           'arrival_time_missing' in r['reasons']),
        timeouts=sum(1 for r in rows if r['metrics_timed_out']),
        batches={})
    for r in rows:
        b = summary['batches'].setdefault(r['batch'], dict(
            runs=0, reported_success=0, strict_ok=0, strict_fail=0))
        b['runs'] += 1
        b['reported_success'] += int(r['reported_success'])
        b['strict_ok'] += int(r['strict_ok'])
        b['strict_fail'] += int(r['reported_success'] and not r['strict_ok'])
    (out / 'strict_success_check.json').write_text(
        json.dumps(dict(summary=summary, rows=rows, bad=bad), indent=2,
                   ensure_ascii=False) + '\n')
    with (out / 'strict_success_check.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0].keys()))
        writer.writeheader()
        writer.writerows(rows)
    lines = ['# 成功口径严格复核', '',
             '检查每条 reported success：`/neupan_arrive=true`（消息计数>0）、'
             '`arrival_time_s ∈ [0,135]`、`min_clearance > 0`、`collision_count==0`、'
             '非 metrics timed_out。`elapsed_seconds` 含启动/销毁，不用于迟到判断。', '',
             '| 批次 | 例数 | reported success | strict ok | 不一致 |',
             '|---|---|---|---|---|']
    for batch, item in summary['batches'].items():
        lines.append('| %s | %d | %d | %d | %d |' % (
            batch, item['runs'], item['reported_success'], item['strict_ok'],
            item['strict_fail']))
    lines += ['', '汇总：%s' % json.dumps(
        {k: v for k, v in summary.items() if k != 'batches'}, ensure_ascii=False)]
    (out / 'strict_success_check.md').write_text('\n'.join(lines) + '\n')
    print('WROTE', out, 'runs', len(rows), 'reported_success', summary['reported_success'],
          'strict_fail', len(bad))


if __name__ == '__main__':
    main()
