#!/usr/bin/env python3
"""Side-by-side V7E vs V7D: full metrics, diagnostics misjudgment counts, slow recovery."""
import argparse
import csv
import json
from collections import defaultdict
from pathlib import Path


def fnum(v):
    if v in (None, ''):
        return None
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--v7e-cases', type=Path, required=True)
    ap.add_argument('--v7d-cases', type=Path, required=True)
    ap.add_argument('--v7e-behavior', type=Path, required=True)
    ap.add_argument('--v7d-behavior', type=Path, required=True)
    ap.add_argument('--v7e-recovery', type=Path, required=True)
    ap.add_argument('--v7d-recovery', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    def load_csv(p):
        with p.open() as f:
            return {r['name']: r for r in csv.DictReader(f)}
    ce, cd = load_csv(args.v7e_cases), load_csv(args.v7d_cases)
    be = {r['name']: r for r in json.loads(args.v7e_behavior.read_text())}
    bd = {r['name']: r for r in json.loads(args.v7d_behavior.read_text())}
    names = sorted(set(ce) & set(cd))
    rows = []
    for n in names:
        a, b = cd[n], ce[n]
        da, db = bd.get(n, {}), be.get(n, {})
        row = dict(name=n, group=b.get('group'), kind=b.get('kind'), seed=b.get('seed'))
        for label, r in (('v7d', a), ('v7e', b)):
            row[label + '_pass'] = r.get('passed')
            row[label + '_success'] = r.get('success')
            row[label + '_collision'] = r.get('collision_count')
            row[label + '_qp'] = r.get('qp_failures')
            row[label + '_clearance'] = fnum(r.get('min_clearance_m'))
            row[label + '_arrival'] = fnum(r.get('arrival_time_s'))
            row[label + '_steady_min_applied'] = fnum(r.get('steady_min_applied'))
            row[label + '_steady_below_count'] = int(r.get('steady_below_count') or 0)
            row[label + '_steady_below_s'] = fnum(r.get('steady_below_applied_s'))
            row[label + '_wait_total'] = fnum(r.get('wait_total_s'))
            row[label + '_stopped_total'] = fnum(r.get('stopped_total_s'))
            row[label + '_recovery_max'] = fnum(r.get('recovery_max_s'))
        for key in ('observing_frames', 'passing_frames', 'oncoming_separated_frames',
                    'crossing_conflict_frames', 'blocked_frames'):
            row['v7d_' + key] = int(da.get(key) or 0)
            row['v7e_' + key] = int(db.get(key) or 0)
        row['v7d_multi_passing'] = bool(da.get('multi_passing_intervals'))
        row['v7e_multi_passing'] = bool(db.get('multi_passing_intervals'))
        rows.append(row)
    keys = list(rows[0].keys()) if rows else []
    with (out / 'v7e_vs_v7d_cases.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    # Behavior by kind
    kinds = sorted({(r['group'], r['kind']) for r in rows})
    def kind_stats(bmap, keyset, field_cases, field_frames):
        outd = {}
        for g, k in kinds:
            vals = [bmap[n] for n in names if bmap.get(n, {}).get('group') == g and bmap.get(n, {}).get('kind') == k]
            outd[(g, k)] = (sum(1 for v in vals if int(v.get(field_cases) or 0) > 0),
                            sum(int(v.get(field_frames) or 0) for v in vals))
        return outd
    lines = ['# V7E vs V7D 并排比较（150 例，行为误判与关键指标）', '',
             '## 1. 诊断误报计数（oncoming_separated / passing_stopped / observing_crossing 用例数/帧数）', '',
             '| group | kind | n | V7D obs 例/帧 | V7E obs 例/帧 | V7D passing 例/帧 | V7E passing 例/帧 | V7D oncoming 例/帧 | V7E oncoming 例/帧 |',
             '|---|---|---|---|---|---|---|---|---|']
    for g, k in kinds:
        ns = [n for n in names if be.get(n, {}).get('group') == g and be.get(n, {}).get('kind') == k]
        def cf(bmap, f):
            return (sum(1 for n in ns if int(bmap.get(n, {}).get(f) or 0) > 0),
                    sum(int(bmap.get(n, {}).get(f) or 0) for n in ns))
        obd, obe = cf(bd, 'observing_frames'), cf(be, 'observing_frames')
        pad, pae = cf(bd, 'passing_frames'), cf(be, 'passing_frames')
        ond, one = cf(bd, 'oncoming_separated_frames'), cf(be, 'oncoming_separated_frames')
        lines.append('| %s | %s | %d | %d/%d | %d/%d | %d/%d | %d/%d | %d/%d | %d/%d |' % (
            g, k, len(ns), obd[0], obd[1], obe[0], obe[1], pad[0], pad[1], pae[0], pae[1],
            ond[0], ond[1], one[0], one[1]))
    # changed behavior cases
    chlines = ['', '## 2. 行为计数发生变化的具体 case', '',
               '| case | kind | V7D obs/pass/onc | V7E obs/pass/onc | V7D→V7E steady min / below | V7D→V7E recovery max | 备注 |',
               '|---|---|---|---|---|---|---|']
    changed = []
    for r in rows:
        if (r['v7d_observing_frames'], r['v7d_passing_frames'], r['v7d_oncoming_separated_frames']) != (
                r['v7e_observing_frames'], r['v7e_passing_frames'], r['v7e_oncoming_separated_frames']):
            changed.append(r)
        elif r['v7d_steady_below_count'] != r['v7e_steady_below_count']:
            changed.append(r)
    # limit list to meaningful behavior changes but keep all in CSV
    for r in changed:
        if (r['v7d_observing_frames'], r['v7d_passing_frames'], r['v7d_oncoming_separated_frames']) != (
                r['v7e_observing_frames'], r['v7e_passing_frames'], r['v7e_oncoming_separated_frames']):
            chlines.append('| %s | %s | %d/%d/%d | %d/%d/%d | %s→%s (%s→%s) | %s→%s | %s |' % (
                r['name'], r['kind'], r['v7d_observing_frames'], r['v7d_passing_frames'],
                r['v7d_oncoming_separated_frames'], r['v7e_observing_frames'],
                r['v7e_passing_frames'], r['v7e_oncoming_separated_frames'],
                r['v7d_steady_min_applied'], r['v7e_steady_min_applied'],
                r['v7d_steady_below_count'], r['v7e_steady_below_count'],
                r['v7d_recovery_max'], r['v7e_recovery_max'],
                ('新稳态<0.10' if r['v7e_steady_below_count'] > r['v7d_steady_below_count'] else '')))
    lines += chlines
    # late recovery lists
    re = json.loads(args.v7e_recovery.read_text())
    rd = json.loads(args.v7d_recovery.read_text())
    lines += ['', '## 3. 清空后恢复 >2s 事件（V7D vs V7E，全量含无停车）', '',
              '- V7D: %d 件；V7E: %d 件。' % (len(rd), len(re)), '',
              '| version | case | recovery s | 清空后 v min–max | 位移 m | 航向误差 start→end ° | 分类 |',
              '|---|---|---|---|---|---|---|']
    for ver, arr in (('V7D', rd), ('V7E', re)):
        for e in arr:
            a = e.get('after_clear') or {}
            lines.append('| %s | %s | %.2f | %.4f–%.4f | %.3f | %.2f→%.2f | %s |' % (
                ver, e['name'], e['recovery_s'], a.get('min_v', 0), a.get('max_v', 0),
                a.get('displacement_m', 0), a.get('heading_error_start_deg', 0),
                a.get('heading_error_end_deg', 0), e.get('classification')))
    # overall sums
    def total(r, key):
        return sum(fnum(x.get(key)) or 0 for x in r.values())
    lines += ['', '## 4. 指标汇总', '',
              '- V7D/V7E success: %d/%d vs %d/%d；passed: %d/%d vs %d/%d；collision: %d vs %d；QP: %d vs %d。' % (
                  sum(x.get('success') == 'True' for x in cd.values()), len(cd),
                  sum(x.get('success') == 'True' for x in ce.values()), len(ce),
                  sum(x.get('passed') == 'True' for x in cd.values()), len(cd),
                  sum(x.get('passed') == 'True' for x in ce.values()), len(ce),
                  sum(int(x.get('collision_count') or 0) for x in cd.values()),
                  sum(int(x.get('collision_count') or 0) for x in ce.values()),
                  sum(int(x.get('qp_failures') or 0) for x in cd.values()),
                  sum(int(x.get('qp_failures') or 0) for x in ce.values())),
              '- 全量最小净距 V7D %.4f / V7E %.4f；到达最大 V7D %.2f / V7E %.2f s。' % (
                  min(fnum(x.get('min_clearance_m')) for x in cd.values()),
                  min(fnum(x.get('min_clearance_m')) for x in ce.values()),
                  max(fnum(x.get('arrival_time_s')) for x in cd.values()),
                  max(fnum(x.get('arrival_time_s')) for x in ce.values())),
              '- 稳定<0.10 applied 例: V7D %d / V7E %d；总 wait V7D %.1f / V7E %.1f s；total stopped V7D %.1f / V7E %.1f s。' % (
                  sum(1 for x in cd.values() if int(x.get('steady_below_count') or 0) > 0),
                  sum(1 for x in ce.values() if int(x.get('steady_below_count') or 0) > 0),
                  sum(fnum(x.get('wait_total_s')) or 0 for x in cd.values()),
                  sum(fnum(x.get('wait_total_s')) or 0 for x in ce.values()),
                  sum(fnum(x.get('stopped_total_s')) or 0 for x in cd.values()),
                  sum(fnum(x.get('stopped_total_s')) or 0 for x in ce.values())),
              '- V7E 新稳态<0.10 案例: %s。' % ', '.join(
                  r['name'] + ' min=' + str(r['v7e_steady_min_applied']) + ' below=' + str(r['v7e_steady_below_count']) + ' pts'
                  for r in rows if r['v7e_steady_below_count'] > 0)]
    (out / 'v7e_vs_v7d_compare.md').write_text('\n'.join(lines) + '\n')
    (out / 'v7e_vs_v7d_behavior_changes.json').write_text(
        json.dumps(changed, indent=2, ensure_ascii=False) + '\n')
    print('WROTE', out, 'cases', len(rows), 'behavior_changed', len(changed))


if __name__ == '__main__':
    main()
