#!/usr/bin/env python3
"""Compare V7 observation_distance 2.0 (baseline) vs 1.8 (candidate) on BLOCK 3 seeds."""
import argparse
import csv
import json
from pathlib import Path


def probe(run):
    o = run.get('observing')
    p = run.get('passing')
    f = run.get('first_effective_route_message') or {}
    ex = run.get('execution') or {}
    cr = run.get('crossing') or {}
    vc = run.get('speed_at_crossing') or {}
    bs = run.get('bypass_speed') or {}
    rec = run.get('recovery') or {}
    obs_dur = 0.0
    if o:
        obs_dur = sum(b - a for a, b in o.get('intervals', []))
    return dict(
        name=run['name'], t0=run['t0_truth_tail_s'],
        obs_first_s=None if not o else o['first_time_s'],
        obs_first_rel_t0=None if not o else o['first_time_after_t0_s'],
        obs_duration_s=round(obs_dur, 3),
        obs_first_gap_m=None if not o else o['first_diag_observation_gap_m'],
        obs_first_true_clearance_m=None if not o else o['first_truth']['actual_clearance_m'],
        obs_first_front_surface_m=None if not o else o['first_truth']['front_to_blocker_surface_m'],
        obs_speed_min=None if not o or not o.get('speed_applied') else o['speed_applied']['min'],
        obs_speed_max=None if not o or not o.get('speed_applied') else o['speed_applied']['max'],
        obs_clearance_min_m=None if not o else o['clearance_min_m'],
        passing_first_s=None if not p else p['first_time_s'],
        passing_first_rel_t0=None if not p else p['first_time_after_t0_s'],
        passing_intervals=None if not p else p['intervals'],
        passing_frames=None if not p else p['frames'],
        passing_speed_min=None if not p or not p.get('speed_applied') else p['speed_applied']['min'],
        passing_speed_max=None if not p or not p.get('speed_applied') else p['speed_applied']['max'],
        passing_clearance_min_m=None if not p else p['clearance_min_m'],
        first_effective_s=f.get('time_s'), first_effective_rel_t0=f.get('time_after_t0_s'),
        first_effective_lateral_m=f.get('lateral_offset_m'),
        effective_intervals=run.get('effective_route_intervals'),
        pre_t0_route_max_lateral_m=run['pre_t0_routes']['max_lateral_m'],
        pre_first_effective_planned_lateral_m=run['pre_first_effective_max_planned_lateral_m'],
        pre_first_sustained_vehicle_max_y_m=run['max_abs_y_before_first_sustained_m'],
        execution_rel_t0=ex.get('t0_to_execution_s'),
        crossing_time_s=cr.get('time'), crossing_y_m=cr.get('y'),
        crossing_speed_mps=None if not vc else vc['vehicle']['applied_v'],
        bypass_speed_min=None if not bs else bs['min_applied'],
        recovery_ge_0_14_after_crossing_s=rec.get('ge_0_14_after_crossing_s'),
        recovery_after_pass_end_ge_0_14_s=rec.get('after_pass_end_ge_0_14_s'),
        low_speed_after_crossing_below_0_10_samples=rec.get('low_speed_samples_after_crossing_below_0_10'),
        end_segment_low_speed_samples=rec.get('low_speed_samples_end_segment_below_0_10'),
        longest_stop_interaction_s=run.get('longest_stop_interaction_s'),
        stop_records=run.get('stop_records'),
        min_clearance_m=run.get('min_clearance_m'),
        min_clearance_to_blocker_m=run.get('min_clearance_to_blocker_m'),
        arrival_time_s=run.get('arrival_time_s'),
        collision_count=run.get('collision_count'),
        arrived=run.get('arrived'), bypass_and_arrived=run.get('bypass_and_arrived'))


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--baseline-label', default='V7B_obs2.0')
    ap.add_argument('--baseline-json', type=Path, required=True)
    ap.add_argument('--candidate-label', default='V7B_obs1.8')
    ap.add_argument('--candidate-json', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    base = {r['name']: probe(r) for r in json.loads(args.baseline_json.read_text())}
    cand = {r['name']: probe(r) for r in json.loads(args.candidate_json.read_text())}
    names = sorted(set(base) & set(cand))
    rows = []
    for n in names:
        rows.append(dict(case=n, baseline=base[n], candidate=cand[n]))
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / 'v7b_obs_ab_compare.json').write_text(
        json.dumps(dict(baseline_label=args.baseline_label,
                        candidate_label=args.candidate_label,
                        cases=rows), indent=2, ensure_ascii=False) + '\n')
    lines = ['# V7 observation_distance A/B 对照（BLOCK 3 seed）', '',
             '基准=%s；候选=%s（仅 observation_distance 2.0→1.8，其余配置/节点相同）。' % (
                 args.baseline_label, args.candidate_label), '',
             '| case | 版本 | 首次观察 s(t0相对) | 观察时长 s | 首观察 diag gap m | 观察速度范围 m/s | 观察最小净距 m | 首次占道 s(t0相对) | 占道区间 | 首次有效路线 s(t0相对)/横偏 | t0→执行 s | 过点时间/y/速度 | 绕行最低速度 | 恢复≥0.14 s | 最小净距 m | 到达 s | 交互停车 s | 碰撞/到达/绕过 |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for row in rows:
        for label, key in ((args.baseline_label, 'baseline'), (args.candidate_label, 'candidate')):
            r = row[key]
            lines.append('| %s | %s | %s (%s) | %s | %s | %s–%s | %s | %s (%s) | %s | %s (%s) / %s | %s | %s / %s / %s | %s | %s | %s | %s | %s | %s/%s/%s |' % (
                r['name'], label, r['obs_first_s'], r['obs_first_rel_t0'],
                r['obs_duration_s'], r['obs_first_gap_m'], r['obs_speed_min'], r['obs_speed_max'],
                r['obs_clearance_min_m'], r['passing_first_s'], r['passing_first_rel_t0'],
                r['passing_intervals'], r['first_effective_s'], r['first_effective_rel_t0'],
                r['first_effective_lateral_m'], r['execution_rel_t0'],
                r['crossing_time_s'], r['crossing_y_m'], r['crossing_speed_mps'],
                r['bypass_speed_min'], r['recovery_ge_0_14_after_crossing_s'],
                r['min_clearance_m'], r['arrival_time_s'], r['longest_stop_interaction_s'],
                r['collision_count'], r['arrived'], r['bypass_and_arrived']))
    lines += ['', '## 关键差异摘要', '']
    for row in rows:
        b, c = row['baseline'], row['candidate']
        lines.append('- %s：观察时长 %.2f→%.2f s（%+.2f s），首次观察推迟 %+.2f s；首 gap %.3f→%.3f；'
                     't0→选路 %+.2f→%+.2f s；t0→执行 %+.2f→%+.2f s；过点速度 %.4f→%.4f；'
                     '过点 |y| %.3f→%.3f；最小净距 %.4f→%.4f；到达 %.1f→%.1f s；恢复≥0.14 %.2f→%s s。' % (
                         row['case'], b['obs_duration_s'], c['obs_duration_s'],
                         c['obs_duration_s'] - b['obs_duration_s'],
                         c['obs_first_s'] - b['obs_first_s'],
                         b['obs_first_gap_m'], c['obs_first_gap_m'],
                         b['first_effective_rel_t0'], c['first_effective_rel_t0'],
                         b['execution_rel_t0'], c['execution_rel_t0'],
                         b['crossing_speed_mps'], c['crossing_speed_mps'],
                         abs(b['crossing_y_m']), abs(c['crossing_y_m']),
                         b['min_clearance_m'], c['min_clearance_m'],
                         b['arrival_time_s'], c['arrival_time_s'],
                         b['recovery_ge_0_14_after_crossing_s'],
                         c['recovery_ge_0_14_after_crossing_s']))
    (args.output / 'v7b_obs_ab_compare.md').write_text('\n'.join(lines) + '\n')
    keys = []
    for row in rows:
        for ver in ('baseline', 'candidate'):
            for k in row[ver]:
                if k not in keys:
                    keys.append(k)
    with (args.output / 'v7b_obs_ab_compare.csv').open('w', newline='') as f:
        w = csv.writer(f)
        w.writerow(['case', 'version'] + keys)
        for row in rows:
            for label, ver in ((args.baseline_label, 'baseline'), (args.candidate_label, 'candidate')):
                w.writerow([row['case'], label] + [
                    json.dumps(row[ver].get(k), ensure_ascii=False)
                    if isinstance(row[ver].get(k), (list, dict)) else row[ver].get(k)
                    for k in keys])
    print('WROTE', args.output, 'cases', len(rows))


if __name__ == '__main__':
    main()
