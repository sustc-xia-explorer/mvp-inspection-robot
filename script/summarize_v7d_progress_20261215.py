#!/usr/bin/env python3
"""Intermediate V7D progress summary over completed runs (no re-simulation)."""
import argparse
import csv
import json
import sys
from collections import defaultdict
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import analyze_v7d_full_150_20261215 as af  # noqa: E402


def diag_info(run_dir):
    p = run_dir / 'diagnostics.json'
    if not p.is_file():
        return {}
    try:
        d = json.loads(p.read_text())
    except Exception:
        return {}
    states = defaultdict(int)
    phases = defaultdict(int)
    reasons = defaultdict(int)
    obs = pass_cnt = onc = blocked = 0
    for x in d:
        for k in ('observing_crossing', 'passing_stopped', 'oncoming_separated',
                  'local_avoidance_blocked'):
            v = str(x.get(k, '')).lower() == 'true'
            if k == 'observing_crossing' and v:
                obs += 1
            if k == 'passing_stopped' and v:
                pass_cnt += 1
            if k == 'oncoming_separated' and v:
                onc += 1
            if k == 'local_avoidance_blocked' and v:
                blocked += 1
        states[str(x.get('avoidance_state', ''))] += 1
        phases[str(x.get('motion_phase', ''))] += 1
        r = str(x.get('stop_reason', '') or '')
        if r and r not in ('clear', '-', 'missing'):
            reasons[r] += 1
    return dict(observing_frames=obs, passing_frames=pass_cnt,
                oncoming_separated_frames=onc, blocked_frames=blocked,
                avoidance_states=dict(states), motion_phases=dict(phases),
                stop_reasons=dict(reasons))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root', type=Path, default=Path('results_20261215'))
    ap.add_argument('--output', type=Path,
                    default=Path('results_20261215/v7d_progress'))
    args = ap.parse_args()
    root = args.root
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for batch in ('v7d_block', 'v7d_rest'):
        runs = root / batch / 'runs'
        if not runs.is_dir():
            continue
        for run_dir in sorted(p for p in runs.iterdir() if p.is_dir()):
            if not (run_dir / 'verification.json').is_file():
                continue
            try:
                r = af.analyze_run(run_dir, batch)
            except Exception as exc:
                rows.append(dict(batch=batch, name=run_dir.name,
                                 error='%s: %s' % (type(exc).__name__, exc)))
                continue
            vf = run_dir / 'verification.json'
            ver = json.loads(vf.read_text())
            r.update(passed_flag=ver.get('passed'),
                     motion_passed=ver.get('motion_passed'),
                     gate_wait_s=ver.get('gate_wait_s'))
            r.update(diag_info(run_dir))
            rows.append(r)
    ok = [r for r in rows if 'error' not in r]
    keys = []
    for r in ok:
        for k in r:
            if k not in keys and k not in ('speed', 'recovery_events_raw'):
                keys.append(k)
    flat = []
    for r in ok:
        row = dict(r)
        for k in ('recovery_values', 'recovery_events_raw'):
            if k in row:
                row[k] = json.dumps(row[k], ensure_ascii=False)
        for k in ('speed', 'diag_info'):
            if k in row and isinstance(row[k], (dict, list)):
                row[k] = json.dumps(row[k], ensure_ascii=False)
        row['speed_steady_min_applied'] = (r.get('speed') or {}).get('steady', {}).get('min_applied')
        row['speed_steady_min_raw'] = (r.get('speed') or {}).get('steady', {}).get('min_raw')
        row['speed_steady_below_s'] = (r.get('speed') or {}).get('steady', {}).get('below_applied_s')
        row['speed_steady_below_count'] = (r.get('speed') or {}).get('steady', {}).get('below_count')
        flat.append(row)
    if flat:
        fkeys = []
        for row in flat:
            for k in row:
                if k not in fkeys:
                    fkeys.append(k)
        with (out / 'v7d_progress_cases.csv').open('w', newline='') as f:
            w = csv.DictWriter(f, fieldnames=fkeys); w.writeheader(); w.writerows(flat)
    (out / 'v7d_progress_cases.json').write_text(
        json.dumps(ok, indent=2, ensure_ascii=False) + '\n')
    groups = defaultdict(list)
    for r in ok:
        groups[(str(r.get('group')), str(r.get('kind')))].append(r)
    glines = ['# V7D 进度分组摘要', '',
              '| group | kind | n | success | passed | collision | QP | min_clr | arrival med/max | wait总s max | stop总s max | unrecovered | old10<0.10 | 备注 |',
              '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for key in sorted(groups):
        rs = groups[key]
        n = len(rs)
        succ = sum(bool(r.get('success')) for r in rs)
        pas = sum(bool(r.get('passed_flag')) for r in rs)
        col = sum(1 for r in rs if r.get('collision_count') not in (0, 0.0))
        qp = sum(int(r.get('qp_failures') or 0) for r in rs)
        clr = min([float(r['min_clearance_m']) for r in rs if r.get('min_clearance_m') is not None], default=0)
        arr = sorted([float(r['arrival_time_s']) for r in rs if r.get('arrival_time_s') is not None])
        med = arr[len(arr)//2] if arr else 0
        mx = max(arr) if arr else 0
        wmax = max([float(r.get('wait_total_s') or 0) for r in rs], default=0)
        smax = max([float(r.get('stopped_total_s') or 0) for r in rs], default=0)
        unrec = sum(int(r.get('recovery_unrecovered') or 0) for r in rs)
        old = sum(1 for r in rs if r.get('old_10cm_pass') is False)
        glines.append('| %s | %s | %d | %d | %d | %d | %d | %.4f | %.1f/%.1f | %.2f | %.2f | %d | %d |  |' % (
            key[0], key[1], n, succ, pas, col, qp, clr, med, mx, wmax, smax, unrec, old))
    flags = []
    for r in ok:
        issues = []
        if not r.get('success'):
            issues.append('success_false')
        if r.get('passed_flag') is False:
            issues.append('passed_false')
        if r.get('collision_count') not in (0, 0.0) or r.get('collision'):
            issues.append('COLLISION')
        if int(r.get('qp_failures') or 0) > 0:
            issues.append('qp=%s' % r.get('qp_failures'))
        if int(r.get('recovery_unrecovered') or 0) > 0:
            issues.append('unrecovered')
        if r.get('old_10cm_pass') is False:
            issues.append('old10_fail')
        if r.get('timed_out'):
            issues.append('timeout')
        if float(r.get('stopped_total_s') or 0) > 3.0 and str(r.get('kind')) not in ('stay_release',):
            issues.append('stopped_total>3')
        if issues:
            flags.append((r.get('name'), r.get('batch'), r.get('kind'), ','.join(issues),
                          r.get('min_clearance_m'), r.get('arrival_time_s'),
                          r.get('wait_total_s'), r.get('stopped_total_s')))
    glines += ['', '## 标记问题例（未隐藏）', '']
    if not flags:
        glines.append('- 当前无标记问题例。')
    else:
        for f in flags:
            glines.append('- %s [%s/%s] %s clr=%s arr=%s wait=%s stop=%s' % f)
    (out / 'v7d_progress_summary.md').write_text('\n'.join(glines) + '\n')
    print('WROTE', out, 'cases', len(ok), 'groups', len(groups), 'flags', len(flags))


if __name__ == '__main__':
    main()
