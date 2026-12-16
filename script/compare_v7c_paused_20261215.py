#!/usr/bin/env python3
"""V7C paused snapshot: compare the 9 D_stay (A group) vs V5S baseline and
summarize the 3 V7C BLOCK_hold runs vs original baseline / V7B."""
import argparse
import csv
import json
from pathlib import Path


def rows_by_name(path):
    with Path(path).open() as f:
        return {r['name']: r for r in csv.DictReader(f)}


def fnum(v):
    if v in (None, ''):
        return None
    try:
        return float(v)
    except (TypeError, ValueError):
        return None


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--v7c-cases', type=Path, required=True)
    ap.add_argument('--v5s-baseline', type=Path, required=True)
    ap.add_argument('--v7c-rest-runs', type=Path, required=True)
    ap.add_argument('--v7c-block-legacy', type=Path, required=True)
    ap.add_argument('--v7c-block-timeline', type=Path, required=True)
    ap.add_argument('--v7b-block-timeline', type=Path, required=True)
    ap.add_argument('--block-baseline', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    v7c = rows_by_name(args.v7c_cases)
    base = rows_by_name(args.v5s_baseline)
    d_names = sorted(n for n in v7c if n.startswith('D_stay_'))
    d_rows = []
    for n in d_names:
        r = v7c[n]
        b = base.get(n, {})
        vf = args.v7c_rest_runs / n / 'verification.json'
        ver = json.loads(vf.read_text()) if vf.is_file() else {}
        row = dict(
            name=n,
            v7c_passed=ver.get('passed'), v7c_motion_passed=ver.get('motion_passed'),
            v7c_gate_wait_s=ver.get('gate_wait_s'),
            v7c_success=r.get('success'), v7c_collision=r.get('collision_count'),
            v7c_min_clearance_m=fnum(r.get('min_clearance_m')),
            v7c_arrival_s=fnum(r.get('arrival_time_s')),
            v7c_qp=r.get('qp_failures'), v7c_old10=r.get('old_10cm_pass'),
            v7c_wait_count=r.get('wait_count'), v7c_wait_total_s=fnum(r.get('wait_total_s')),
            v7c_wait_max_s=fnum(r.get('wait_max_s')),
            v7c_stop_count=r.get('stop_count'),
            v7c_stopped_total_s=fnum(r.get('stopped_total_s')),
            v7c_recovery_max_s=fnum(r.get('recovery_max_s')),
            v7c_recovery_p90_s=fnum(r.get('recovery_p90_s')),
            v7c_recovery_unrecovered=r.get('recovery_unrecovered'),
            base_passed=b.get('passed'), base_success=b.get('success'),
            base_collision=b.get('collision_count'),
            base_min_clearance_m=fnum(b.get('min_clearance_m')),
            base_arrival_s=fnum(b.get('arrival_time_s')),
            base_qp=b.get('qp_failures'),
            base_wait_count=b.get('wait_count'),
            base_wait_total_s=fnum(b.get('wait_total_s')),
            base_wait_max_s=fnum(b.get('wait_max_s')),
            base_stop_count=b.get('stop_count'),
            base_stopped_total_s=fnum(b.get('stopped_total_s')),
            base_recovery_max_s=fnum(b.get('recovery_max_s')))
        d_rows.append(row)
    args.output.mkdir(parents=True, exist_ok=True)
    (args.output / 'v7c_d_stay_vs_v5s.json').write_text(
        json.dumps(d_rows, indent=2, ensure_ascii=False) + '\n')
    with (args.output / 'v7c_d_stay_vs_v5s.csv').open('w', newline='') as f:
        keys = list(d_rows[0].keys()) if d_rows else []
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(d_rows)
    lines = ['# V7C D_stay 9 例（暂停 A 组）vs V5S 基线同种子对照', '',
             '说明：V7C 9 例为暂停前实际完成的同种子 A 组；`passed=false` 的直接原因为 '
             '`motion_passed=false`（blocked_interval 内 standstill 最长 gate_wait_s 0.66–1.82 s < '
             'require_wait_seconds=2.0 s），均 `success=true`、已到达、0 碰撞、QP 0；'
             '`D_stay_d05_s42` 最小净距 0.0928 m < 0.10（old_10cm_fail）。V7C 的等待/恢复回正较慢（4.08–9.02 s）。', '',
             '| case | V7C passed/motion | V7C gate_wait s | V7C clearance m | V7C arrival s | V7C wait 次/总 s | V7C stop 次/总 s | V7C recovery max s | V5S passed | V5S clearance m | V5S arrival s | V5S wait 次/总 s | V5S stop 次/总 s | V5S recovery max s | 碰撞/QP |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in d_rows:
        lines.append('| %s | %s/%s | %.2f | %.4f | %.2f | %s/%.2f | %s/%.2f | %.2f | %s | %.4f | %.2f | %s/%.2f | %s/%.2f | %.2f | %s/%s |' % (
            r['name'], r['v7c_passed'], r['v7c_motion_passed'], r['v7c_gate_wait_s'] or 0,
            r['v7c_min_clearance_m'] or 0, r['v7c_arrival_s'] or 0,
            r['v7c_wait_count'], r['v7c_wait_total_s'] or 0,
            r['v7c_stop_count'], r['v7c_stopped_total_s'] or 0,
            r['v7c_recovery_max_s'] or 0,
            r['base_passed'], r['base_min_clearance_m'] or 0, r['base_arrival_s'] or 0,
            r['base_wait_count'], r['base_wait_total_s'] or 0,
            r['base_stop_count'], r['base_stopped_total_s'] or 0,
            r['base_recovery_max_s'] or 0, r['v7c_collision'], r['v7c_qp']))
    (args.output / 'v7c_d_stay_vs_v5s.md').write_text('\n'.join(lines) + '\n')

    # BLOCK: V7C vs V5S baseline vs V7B.
    v7c_leg = {r['name']: r for r in json.loads(args.v7c_block_legacy.read_text())}
    v7c_tl = {r['name']: r for r in json.loads(args.v7c_block_timeline.read_text())}
    v7b_tl = {r['name']: r for r in json.loads(args.v7b_block_timeline.read_text())}
    base_blk = {r['name']: r for r in json.loads(args.block_baseline.read_text())}
    def reentry(t):
        if 'passing_reentered_after_crossing' in t:
            return t['passing_reentered_after_crossing']
        cr = (t.get('crossing') or {}).get('time')
        ivs = (t.get('passing') or {}).get('intervals') or []
        return bool(cr is not None and any(a > cr + 0.05 for a, b in ivs))
    blk_rows = []
    for n in sorted(v7c_tl):
        t = v7c_tl[n]; b = v7b_tl.get(n, {}); l = v7c_leg.get(n, {})
        o = base_blk.get(n, {})
        rec = dict(
            name=n,
            v7c_obs_first_s=(t.get('observing') or {}).get('first_time_s'),
            v7c_obs_gap_m=(t.get('observing') or {}).get('first_diag_observation_gap_m'),
            v7c_first_passing_rel_t0=(t.get('passing') or {}).get('first_time_after_t0_s'),
            v7c_first_eff_rel_t0=(t.get('first_effective_route_message') or {}).get('time_after_t0_s'),
            v7c_exec_rel_t0=(t.get('execution') or {}).get('t0_to_execution_s'),
            v7c_stop_interaction_s=t.get('longest_stop_interaction_s'),
            v7c_cross_y=(t.get('crossing') or {}).get('y'),
            v7c_cross_speed=(t.get('speed_at_crossing') or {}).get('vehicle', {}).get('applied_v'),
            v7c_recovery_014=(t.get('recovery') or {}).get('ge_0_14_after_crossing_s'),
            v7c_reentry=reentry(t),
            v7c_min_clearance=t.get('min_clearance_m'),
            v7c_arrival=t.get('arrival_time_s'),
            v7c_collision=t.get('collision_count'),
            v7b_obs_first_s=(b.get('observing') or {}).get('first_time_s'),
            v7b_eff_rel_t0=(b.get('first_effective_route_message') or {}).get('time_after_t0_s'),
            v7b_exec_rel_t0=(b.get('execution') or {}).get('t0_to_execution_s'),
            v7b_reentry=reentry(b),
            v5s_sel_t0_to=o.get('t0_to_detour_selection_s'),
            v5s_exec_t0_to=(o.get('execution') or {}).get('t0_to_execution_s'),
            v5s_longest_interaction_stop=o.get('longest_stop_interaction_s'),
            v5s_min_clearance=o.get('min_clearance_m'),
            v5s_arrival=o.get('arrival_time_s'),
            v5s_bypass=o.get('bypass_and_arrived'))
        blk_rows.append(rec)
    (args.output / 'v7c_block_vs_baselines.json').write_text(
        json.dumps(blk_rows, indent=2, ensure_ascii=False) + '\n')
    blines = ['# V7C BLOCK_hold 3 例 vs V7B / V5S 基线对照（暂停快照）', '',
              '| case | V7C 首观察 s/gap m | V7C 首次占道/有效 t0相对 s | V7C 执行 t0→s | V7C 过点 y/速度 | V7C 恢复≥0.14 s | V7C 再次误进入 | V7C 最小净距/到达/碰撞 | V7B 首观察/执行/误进入 | V5S 选路/执行/交互停车/最小净距/到达 |',
              '|---|---|---|---|---|---|---|---|---|---|']
    for r in blk_rows:
        blines.append('| %s | %s / %s | %s / %s | %.2f | %.3f / %.4f | %s | %s | %.4f / %.2f / %s | %s / %.2f / %s | %s / %s / %s / %.3f / %.2f |' % (
            r['name'], r['v7c_obs_first_s'], r['v7c_obs_gap_m'],
            r['v7c_first_passing_rel_t0'], r['v7c_first_eff_rel_t0'],
            r['v7c_exec_rel_t0'] or 0, r['v7c_cross_y'] or 0, r['v7c_cross_speed'] or 0,
            r['v7c_recovery_014'], r['v7c_reentry'],
            r['v7c_min_clearance'] or 0, r['v7c_arrival'] or 0, r['v7c_collision'],
            r['v7b_obs_first_s'], r['v7b_exec_rel_t0'] or 0, r['v7b_reentry'],
            r['v5s_sel_t0_to'], r['v5s_exec_t0_to'], r['v5s_longest_interaction_stop'],
            r['v5s_min_clearance'] or 0, r['v5s_arrival'] or 0))
    (args.output / 'v7c_block_vs_baselines.md').write_text('\n'.join(blines) + '\n')
    print('WROTE', args.output, 'D', len(d_rows), 'BLOCK', len(blk_rows))


if __name__ == '__main__':
    main()
