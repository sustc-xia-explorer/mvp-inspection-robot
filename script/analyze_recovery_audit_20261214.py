#!/usr/bin/env python3
"""Audit all truth-path-clear recovery events (primary: all recovered events)."""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml

PACKAGE = Path(__file__).resolve().parents[1] / 'neupan_cpp_ros1'
sys.path.insert(0, str(PACKAGE / 'test'))
import indoor_dynamic_metrics as idm  # noqa: E402


def merge_intervals(flags, times, min_gap=0.15, min_len=0.0):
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


def percentile(values, frac):
    if not values:
        return None
    data = sorted(values)
    return data[min(len(data) - 1, math.ceil(frac * len(data)) - 1)]


def analyze_run(run_dir, batch, scenario_meta=None):
    vp = run_dir / 'verification.json'
    mp = run_dir / 'metrics.json'
    if not vp.is_file() or not mp.is_file():
        return []
    v = json.loads(vp.read_text())
    m = json.loads(mp.read_text())
    scenario = yaml.safe_load((run_dir / 'scenario_snapshot.yaml').read_text())
    meta = scenario.get('test_metadata', {})
    summary = json.loads((run_dir / 'world/summary.json').read_text())
    goal = summary['goals'][0]
    t0 = float(goal['wall_seconds'])
    rows = idm.load_trajectory(run_dir / 'world/trajectory.csv', t0)
    if not rows:
        return []
    path = json.loads((run_dir / 'world/goal_001_path.json').read_text())
    dense = idm.densify(path)
    times = [r['t'] for r in rows]
    diag = json.loads((run_dir / 'diagnostics.json').read_text())
    if rows[0]['stamp'] is not None:
        offset = rows[0]['stamp'] / 1e9 - rows[0]['t']
        diag_t = [float(d.get('time', 0.0)) - offset for d in diag]
    else:
        diag_t = [float(d.get('time', 0.0)) for d in diag]
    pairs = sorted(zip(diag_t, diag), key=lambda x: x[0])
    dts = [p[0] for p in pairs]

    def diag_at(t, tol=0.25):
        if not dts:
            return {}
        i = bisect.bisect_left(dts, t)
        cand = []
        if i < len(dts):
            cand.append(pairs[i])
        if i > 0:
            cand.append(pairs[i - 1])
        best = min(cand, key=lambda x: abs(x[0] - t))
        return best[1] if abs(best[0] - t) <= tol else {}

    def wait_flag(row, d):
        if d.get('local_avoidance_blocked') == 'true':
            return True
        if str(d.get('avoidance_state', '')) in ('waiting', 'recovering'):
            return True
        reason = str(d.get('stop_reason', '')).lower()
        if 'wait' in reason or 'passage' in reason or 'occupied' in reason:
            return True
        if row['phase'] in ('local_avoidance_waiting', 'proximity_stop_wait',
                            'local_avoidance_recovering'):
            return True
        return False

    # Whole-run non-wait QP-solved <0.01 for >=5 s (independent check).
    mask5 = []
    for row in rows:
        d = diag_at(row['t'])
        mask5.append(bool(row['solved'] and abs(row['v']) < 0.01 and
                          not wait_flag(row, d)))
    run_unmot = [[a, b, b - a] for a, b in
                 merge_intervals(mask5, times, min_gap=0.1) if b - a >= 5.0]

    out = []
    for ev in m.get('recovery_events', []):
        clear = ev.get('end')
        rec = ev.get('recovery_s')
        if clear is None:
            continue
        recovered = bool(ev.get('recovered'))
        rec_time = (clear + rec) if (recovered and rec is not None) else None
        t_hi = rec_time if rec_time is not None else times[-1]
        inside = [r for r in rows if clear - 1e-9 <= r['t'] <= t_hi + 1e-9]
        near = min(rows, key=lambda r: abs(r['t'] - clear))
        ok_c, herr_c = idm.heading_ok(near, dense)
        stop_runs = merge_intervals([abs(r['v']) < 0.01 for r in inside],
                                    [r['t'] for r in inside], min_gap=0.15,
                                    min_len=0.10)
        stop_times = [(a, b, b - a) for a, b in stop_runs]
        total_stop = sum(x[2] for x in stop_times)
        max_stop = max([x[2] for x in stop_times], default=0.0)
        delayed_stop = any(a > clear + 0.05 for a, b, dur in stop_times
                           if dur >= 0.2)
        motion = 0.0
        if len(inside) > 1:
            motion = float(inside[-1]['t'] - inside[0]['t']) - total_stop
        herrs = [abs(idm.heading_ok(r, dense)[1]) for r in inside]
        states, reasons = {}, {}
        solved_rows = 0
        for r in inside:
            if r['solved']:
                solved_rows += 1
            d = diag_at(r['t'])
            state = str(d.get('avoidance_state', '') or '')
            if state:
                states[state] = states.get(state, 0) + 1
            reason = str(d.get('stop_reason', '') or '')
            if reason and reason not in ('clear', '-', 'missing'):
                reasons[reason] = reasons.get(reason, 0) + 1
        nonwait_stop = []
        for a, b, dur in stop_times:
            sub = [r for r in inside if a - 1e-9 <= r['t'] <= b + 1e-9]
            wait_any = any(wait_flag(r, diag_at(r['t'])) for r in sub)
            qp_ok = any(r['solved'] for r in sub)
            if not wait_any and qp_ok:
                nonwait_stop.append(dur)
        out.append(dict(
            batch=batch, name=run_dir.name, group=meta.get('group'),
            kind=meta.get('kind'), seed=meta.get('seed'),
            event_names=';'.join(ev.get('names', [])),
            clear_t=clear, recovery_s=rec, recovered_t=rec_time,
            recovered=recovered, open_at_end=bool(ev.get('open_at_end')),
            had_stop_pre=bool(ev.get('had_stop')),
            stop_duration_pre=ev.get('stop_duration'),
            v_at_clear=near['v'], heading_error_at_clear_deg=math.degrees(herr_c),
            stop_intervals=';'.join('%.2f-%.2f(%.2f)' % (a, b, d)
                                    for a, b, d in stop_times),
            stop_count=len(stop_times), stop_total_s=total_stop,
            stop_max_s=max_stop, delayed_stop_after_clear=delayed_stop,
            moving_s=motion,
            max_heading_error_deg=math.degrees(max(herrs)) if herrs else None,
            solved_rows=solved_rows, rows_interval=len(inside),
            states=json.dumps(states, ensure_ascii=False),
            stop_reasons=json.dumps(reasons, ensure_ascii=False),
            nonwait_stop_ge5=bool(any(d >= 5.0 for d in nonwait_stop)),
            nonwait_stop_max_s=max(nonwait_stop, default=0.0),
            run_unmotivated_intervals=json.dumps(run_unmot),
            qp_failures=m.get('qp_failures')))
    return out


def summarize(events, label):
    recovered = [e for e in events if e['recovered'] and e['recovery_s'] is not None]
    stopped = [e for e in recovered if e['had_stop_pre']]
    values = [e['recovery_s'] for e in recovered]
    svalues = [e['recovery_s'] for e in stopped]
    return dict(
        label=label, events=len(events), recovered=len(recovered),
        stopped_pre=len(stopped),
        no_pre_stop=sum(1 for e in recovered if not e['had_stop_pre']),
        open_at_end=sum(1 for e in events if e['open_at_end']),
        unrecovered=sum(1 for e in events if not e['recovered']),
        p90=percentile(values, .90), max=max(values, default=None),
        over_2=sum(1 for v in values if v > 2.0),
        over_4=sum(1 for v in values if v > 4.0),
        stopped_p90=percentile(svalues, .90),
        stopped_max=max(svalues, default=None),
        stopped_over_2=sum(1 for v in svalues if v > 2.0),
        stopped_over_4=sum(1 for v in svalues if v > 4.0),
        delayed_stop_events=sum(1 for e in recovered
                                if e['delayed_stop_after_clear']),
        postclear_stop_blocks=sum(len(json.loads(e['states'])) > 0
                                  for e in recovered))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    root = args.root.resolve()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    events = []
    for batch in ('v5s_final_18', 'v5s_remaining_129'):
        runs = root / batch / 'runs'
        if not runs.is_dir():
            continue
        for run_dir in sorted(p for p in runs.iterdir() if p.is_dir()):
            events.extend(analyze_run(run_dir, batch))
    fields = []
    for e in events:
        for k in e:
            if k not in fields:
                fields.append(k)
    with (out / 'recovery_events_audit.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(events)
    summary = dict(
        all_147=summarize(events, 'all_147'),
        chunks=dict(
            final_18=summarize([e for e in events if e['batch'] == 'v5s_final_18'],
                               'final_18'),
            remaining_129=summarize([e for e in events if e['batch'] == 'v5s_remaining_129'],
                                    'remaining_129')),
        groups={g: summarize([e for e in events if str(e['group']) == g], g)
                for g in sorted({str(e['group']) for e in events})},
        slow_events=[e for e in events if e['recovered'] and
                     e['recovery_s'] is not None and e['recovery_s'] > 2.0],
        unrecovered_events=[e for e in events if not e['recovered'] or
                            e['open_at_end']],
        any_nonwait_ge5_whole_run=[e for e in events
                                   if e['nonwait_stop_ge5'] or
                                   len(json.loads(e['run_unmotivated_intervals'])) > 0])
    (out / 'recovery_audit.json').write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + '\n')
    lines = ['# 真值路径清空后恢复审计（主口径：全部 recovered 事件，含无事前停车）', '',
             '主口径不包含未清空/未恢复事件（单独列出）；P90/max 与 >2/>4 严格按原规则 v≥0.05 且航向误差≤10°。', '',
             '| 范围 | 事件 | 已恢复 | 事前停车 | 无事前停车 | open_at_end | 未恢复 | 主P90 | 主max | >2 | >4 | 事前停车P90/max | 延后停车事件 |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for item in ([summary['all_147'],
                  summary['chunks']['final_18'],
                  summary['chunks']['remaining_129']] +
                 list(summary['groups'].values())):
        lines.append('| %s | %d | %d | %d | %d | %d | %d | %s | %s | %d | %d | %s/%s | %d |' % (
            item['label'], item['events'], item['recovered'],
            item['stopped_pre'], item['no_pre_stop'], item['open_at_end'],
            item['unrecovered'], 'N/A' if item['p90'] is None else '%.2f' % item['p90'],
            'N/A' if item['max'] is None else '%.2f' % item['max'],
            item['over_2'], item['over_4'],
            'N/A' if item['stopped_p90'] is None else '%.2f' % item['stopped_p90'],
            'N/A' if item['stopped_max'] is None else '%.2f' % item['stopped_max'],
            item['delayed_stop_events']))
    lines += ['', '## 恢复 >2 s 的事件', '']
    if summary['slow_events']:
        lines += ['| case | 组/类型/seed | clear s | 恢复 s | 事前停车 | v@clear | 航向@clear° | 清空后停车段 | 清空后累计停/最长 s | 延后停车 | 区间最大航向° | 诊断状态/原因 | 非等待≥5s |',
                  '|---|---|---|---|---|---|---|---|---|---|---|---|---|']
        for e in sorted(summary['slow_events'], key=lambda x: -x['recovery_s']):
            lines.append('| %s | %s/%s/%s | %.2f | %.2f | %s | %.3f | %.2f | %s | %.2f/%.2f | %s | %s | %s / %s | %s |' % (
                e['name'], e['group'], e['kind'], e['seed'], e['clear_t'],
                e['recovery_s'], e['had_stop_pre'], e['v_at_clear'],
                e['heading_error_at_clear_deg'], e['stop_intervals'] or '无',
                e['stop_total_s'], e['stop_max_s'], e['delayed_stop_after_clear'],
                'N/A' if e['max_heading_error_deg'] is None else '%.2f' % e['max_heading_error_deg'],
                e['states'], e['stop_reasons'], e['nonwait_stop_ge5']))
    else:
        lines.append('无。')
    lines += ['', '## 未清空/未恢复事件', '']
    if summary['unrecovered_events']:
        lines += ['| case | 组/类型/seed | clear/end | 恢复 s | open_at_end |',
                  '|---|---|---|---|---|']
        for e in summary['unrecovered_events']:
            lines.append('| %s | %s/%s/%s | %.2f | %s | %s |' % (
                e['name'], e['group'], e['kind'], e['seed'], e['clear_t'],
                'N/A' if e['recovery_s'] is None else '%.2f' % e['recovery_s'],
                e['open_at_end']))
    else:
        lines.append('无。')
    lines += ['', '## 全运行 非等待且 QP 正常 <0.01 连续 ≥5 s 复核', '']
    if summary['any_nonwait_ge5_whole_run']:
        for e in summary['any_nonwait_ge5_whole_run']:
            lines.append('- %s: %s' % (e['name'], e['run_unmotivated_intervals']))
    else:
        lines.append('全部运行（截至各自场景终止/到达）未发现此类无理由长停。')
    (out / 'recovery_audit.md').write_text('\n'.join(lines) + '\n')
    print('WROTE', out, 'events', len(events), 'slow', len(summary['slow_events']))


if __name__ == '__main__':
    main()
