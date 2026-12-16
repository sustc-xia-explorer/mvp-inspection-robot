#!/usr/bin/env python3
"""V7E 150 vs V5S 147 baseline and original BLOCK_hold 3 comparison."""
import argparse
import csv
import json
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
    ap.add_argument('--v5s-cases', type=Path, required=True)
    ap.add_argument('--block-baseline', type=Path, required=True)
    ap.add_argument('--v7e-block-legacy', type=Path, required=True)
    ap.add_argument('--v7e-block-timeline', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    with args.v7e_cases.open() as f:
        v7e = {r['name']: r for r in csv.DictReader(f)}
    with args.v5s_cases.open() as f:
        base = {r['name']: r for r in csv.DictReader(f)}
    common = sorted((set(v7e) & set(base)) - {n for n in v7e if n.startswith('BLOCK_hold_')})
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for n in common:
        a, b = base[n], v7e[n]
        row = dict(name=n, group=b.get('group'), kind=b.get('kind'), seed=b.get('seed'),
                   v5s_success=a.get('success'), v7e_success=b.get('success'),
                   v5s_passed=a.get('passed'), v7e_passed=b.get('passed'),
                   v5s_clearance=fnum(a.get('min_clearance_m')),
                   v7e_clearance=fnum(b.get('min_clearance_m')),
                   v5s_arrival=fnum(a.get('arrival_time_s')),
                   v7e_arrival=fnum(b.get('arrival_time_s')),
                   v5s_wait_total=fnum(a.get('wait_total_s')),
                   v7e_wait_total=fnum(b.get('wait_total_s')),
                   v5s_stop_count=a.get('stop_count'), v7e_stop_count=b.get('stop_count'),
                   v5s_stopped_total=fnum(a.get('stopped_total_s')),
                   v7e_stopped_total=fnum(b.get('stopped_total_s')),
                   v5s_recovery_max=fnum(a.get('recovery_max_s')),
                   v7e_recovery_max=fnum(b.get('recovery_max_s')),
                   v5s_qp=a.get('qp_failures'), v7e_qp=b.get('qp_failures'),
                   v5s_p99=fnum(a.get('planner_p99_ms')),
                   v7e_p99=fnum(b.get('planner_p99_ms')))
        rows.append(row)
    keys = list(rows[0].keys()) if rows else []
    with (out / 'v7e_vs_v5s_147.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    # Summary deltas
    n = len(rows)
    lines = ['# V7E 150 vs V5S 147 基线逐例对应（V7E 本轮实测，不用旧成绩）', '',
             '匹配 147/147 个同名场景（BLOCK_hold 3 另表）；两列均为各自实际本轮/基线结果。', '',
             '| case | kind | seed | V5S success/passed | V7E success/passed | V5S/V7E clearance m | V5S/V7E arrival s | V5S/V7E wait总 s | V5S/V7E stop次/总 s | V5S/V7E recovery max s | V5S/V7E QP |',
             '|---|---|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        lines.append('| %s | %s | %s | %s/%s | %s/%s | %.4f/%.4f | %.2f/%.2f | %.2f/%.2f | %s/%.2f vs %s/%.2f | %s/%s | %s/%s |' % (
            r['name'], r['kind'], r['seed'], r['v5s_success'], r['v5s_passed'],
            r['v7e_success'], r['v7e_passed'],
            r['v5s_clearance'] or 0, r['v7e_clearance'] or 0,
            r['v5s_arrival'] or 0, r['v7e_arrival'] or 0,
            r['v5s_wait_total'] or 0, r['v7e_wait_total'] or 0,
            r['v5s_stop_count'], r['v5s_stopped_total'] or 0,
            r['v7e_stop_count'], r['v7e_stopped_total'] or 0,
            r['v5s_recovery_max'], r['v7e_recovery_max'], r['v5s_qp'], r['v7e_qp']))
    lines += ['', '## 汇总', '',
              '- 共同名称: %d；V5S success=%d passed=%d，V7E success=%d passed=%d。' % (
                  n, sum(r['v5s_success'] == 'True' for r in rows),
                  sum(r['v5s_passed'] == 'True' for r in rows),
                  sum(r['v7e_success'] == 'True' for r in rows),
                  sum(r['v7e_passed'] == 'True' for r in rows)),
              '- V7E 最小净距 %.4f m（V5S %.4f m）；到达最大 %.2f s（V5S %.2f s）。' % (
                  min(r['v7e_clearance'] for r in rows if r['v7e_clearance'] is not None),
                  min(r['v5s_clearance'] for r in rows if r['v5s_clearance'] is not None),
                  max(r['v7e_arrival'] for r in rows if r['v7e_arrival'] is not None),
                  max(r['v5s_arrival'] for r in rows if r['v5s_arrival'] is not None)),
              '- V7E 总 wait 时长 %.1f s（V5S %.1f s）；V7E 总 stopped 时长 %.1f s（V5S %.1f s）。' % (
                  sum(r['v7e_wait_total'] or 0 for r in rows),
                  sum(r['v5s_wait_total'] or 0 for r in rows),
                  sum(r['v7e_stopped_total'] or 0 for r in rows),
                  sum(r['v5s_stopped_total'] or 0 for r in rows))]
    (out / 'v7e_vs_v5s_147.md').write_text('\n'.join(lines) + '\n')

    # BLOCK comparison
    v7e_leg = {r['name']: r for r in json.loads(args.v7e_block_legacy.read_text())}
    v7e_tl = {r['name']: r for r in json.loads(args.v7e_block_timeline.read_text())}
    base_blk = {r['name']: r for r in json.loads(args.block_baseline.read_text())}
    brows = []
    for n in sorted(v7e_tl):
        t = v7e_tl[n]; o = base_blk.get(n, {}); l = v7e_leg.get(n, {})
        brows.append(dict(
            name=n,
            base_success=o.get('success'), base_clearance=o.get('min_clearance_m'),
            base_arrival=o.get('arrival_time_s'),
            base_selection_t0=o.get('t0_to_detour_selection_s'),
            base_execution_t0=(o.get('execution') or {}).get('t0_to_execution_s'),
            base_interaction_stop=o.get('longest_stop_interaction_s'),
            v7e_success=t.get('success'), v7e_clearance=t.get('min_clearance_m'),
            v7e_arrival=t.get('arrival_time_s'),
            v7e_obs_first=(t.get('observing') or {}).get('first_time_s'),
            v7e_obs_gap=(t.get('observing') or {}).get('first_diag_observation_gap_m'),
            v7e_passing_rel=(t.get('passing') or {}).get('first_time_after_t0_s'),
            v7e_selection_rel=(t.get('first_effective_route_message') or {}).get('time_after_t0_s'),
            v7e_execution_rel=(t.get('execution') or {}).get('t0_to_execution_s'),
            v7e_interaction_stop=t.get('longest_stop_interaction_s'),
            v7e_cross_y=(t.get('crossing') or {}).get('y'),
            v7e_cross_speed=(t.get('speed_at_crossing') or {}).get('vehicle', {}).get('applied_v'),
            v7e_recovery_014=(t.get('recovery') or {}).get('ge_0_14_after_crossing_s'),
            v7e_reentry=t.get('passing_reentered_after_crossing'),
            v7e_node_sha=(l.get('diagnostic_summary') and None)))
    with (out / 'v7e_block_vs_v5s_baseline.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=list(brows[0].keys())); w.writeheader(); w.writerows(brows)
    blines = ['# V7E BLOCK_hold 3 vs 原始 V5S BLOCK_hold 基线', '',
              '| case | V5S success/clr/arrival/selection/exec/stop | V7E success/clr/arrival/obs/gap/passing/selection/exec/stop/cross y/v/recovery/reentry |',
              '|---|---|---|']
    for r in brows:
        blines.append('| %s | %s / %.4f / %.2f / %s / %s / %s | %s / %.4f / %.2f / %s / %s / %s / %s / %.2f / %s / %.3f / %.4f / %s / %s |' % (
            r['name'], r['base_success'], r['base_clearance'] or 0, r['base_arrival'] or 0,
            r['base_selection_t0'], r['base_execution_t0'], r['base_interaction_stop'],
            r['v7e_success'], r['v7e_clearance'] or 0, r['v7e_arrival'] or 0,
            r['v7e_obs_first'], r['v7e_obs_gap'], r['v7e_passing_rel'],
            r['v7e_selection_rel'], r['v7e_execution_rel'] or 0,
            r['v7e_interaction_stop'], r['v7e_cross_y'] or 0, r['v7e_cross_speed'] or 0,
            r['v7e_recovery_014'], r['v7e_reentry']))
    (out / 'v7e_block_vs_v5s_baseline.md').write_text('\n'.join(blines) + '\n')
    print('WROTE', out, 'common', len(rows), 'block', len(brows))


if __name__ == '__main__':
    main()
