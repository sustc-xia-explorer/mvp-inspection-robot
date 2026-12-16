#!/usr/bin/env python3
"""V7E behavior diagnostics: observing/passing/oncoming/wait usage by kind,
stop/wait/recovery and misjudgment/re-entry checks. Read-only over runs."""
import argparse
import csv
import json
import sys
from collections import Counter, defaultdict
from pathlib import Path

import yaml

PACKAGE = Path(__file__).resolve().parents[1] / 'neupan_cpp_ros1'
sys.path.insert(0, str(PACKAGE / 'test'))
import indoor_dynamic_metrics as idm  # noqa: E402


def merge_intervals(times, flags, min_gap=0.25, min_len=0.05):
    out = []
    a = b = None
    for t, flag in zip(times, flags):
        if not flag:
            continue
        if a is None:
            a = b = t
        elif t - b <= min_gap:
            b = t
        else:
            if b - a >= min_len:
                out.append([round(a, 3), round(b, 3)])
            a = b = t
    if a is not None and b - a >= min_len:
        out.append([round(a, 3), round(b, 3)])
    return out


def diag_times(run_dir):
    summ = json.loads((run_dir / 'world/summary.json').read_text())
    t0g = float(summ['goals'][0]['wall_seconds'])
    rows = idm.load_trajectory(run_dir / 'world/trajectory.csv', t0g)
    d = json.loads((run_dir / 'diagnostics.json').read_text())
    if rows and rows[0].get('stamp') is not None:
        off = rows[0]['stamp'] / 1e9 - rows[0]['t']
    else:
        off = t0g
    pairs = sorted((float(x.get('time', 0)) - off, x) for x in d)
    return rows, [t for t, _ in pairs], [x for _, x in pairs]


def analyze_run(run_dir):
    scenario = yaml.safe_load((run_dir / 'scenario_snapshot.yaml').read_text())
    meta = scenario.get('test_metadata', {})
    metrics = json.loads((run_dir / 'metrics.json').read_text())
    rows, ts, d = diag_times(run_dir)
    def flag_intervals(key):
        flags = [str(x.get(key, '')).lower() == 'true' for x in d]
        return merge_intervals(ts, flags), sum(flags)
    obs_iv, obs_n = flag_intervals('observing_crossing')
    pass_iv, pass_n = flag_intervals('passing_stopped')
    onc_iv, onc_n = flag_intervals('oncoming_separated')
    blk_iv, blk_n = flag_intervals('local_avoidance_blocked')
    cross_iv, cross_n = flag_intervals('crossing_conflict')
    states = Counter(str(x.get('avoidance_state', '') or '') for x in d)
    phases = Counter(str(x.get('motion_phase', '') or '') for x in d)
    reasons = Counter(str(x.get('stop_reason', '') or '') for x in d
                      if str(x.get('stop_reason', '') or '') not in ('', 'clear', '-', 'missing'))
    lreasons = Counter(str(x.get('local_avoidance_reason', '') or '') for x in d
                       if str(x.get('local_avoidance_reason', '') or '') not in ('', 'clear', '-', 'missing'))
    passed = False
    vf = run_dir / 'verification.json'
    if vf.is_file():
        passed = json.loads(vf.read_text()).get('passed')
    multi_pass = bool(len(pass_iv) > 1 and any(pass_iv[i + 1][0] - pass_iv[i][1] > 0.5
                                              for i in range(len(pass_iv) - 1)))
    stops = metrics.get('stop_intervals') or []
    wait_ivs = metrics.get('wait_intervals') or []
    return dict(
        name=run_dir.name, group=meta.get('group'), kind=meta.get('kind'),
        seed=meta.get('seed'), speed=meta.get('speed_label_mps'),
        passed=passed, success=metrics.get('success'),
        collision=metrics.get('collision'), collision_count=metrics.get('collision_count'),
        min_clearance_m=metrics.get('min_clearance_m'),
        arrival_time_s=metrics.get('arrival_time_s'),
        qp_failures=metrics.get('qp_failures'),
        wait_count=metrics.get('wait_count'), wait_total_s=metrics.get('wait_total_s'),
        wait_max_s=metrics.get('wait_max_s'), stop_count=metrics.get('stop_count'),
        stopped_total_s=metrics.get('stopped_total_s'),
        recovery_count=metrics.get('recovery_count'),
        recovery_stopped_count=metrics.get('recovery_stopped_count'),
        recovery_no_stop_count=metrics.get('recovery_no_stop_count'),
        unrecovered_count=metrics.get('unrecovered_count'),
        recovery_max_s=metrics.get('recovery_max_s'),
        recovery_p90_s=metrics.get('recovery_p90_s'),
        max_cross_track_m=metrics.get('max_cross_track_m'),
        path_length_ratio=metrics.get('path_length_ratio'),
        observing_frames=obs_n, observing_intervals=obs_iv,
        passing_frames=pass_n, passing_intervals=pass_iv,
        oncoming_separated_frames=onc_n, oncoming_separated_intervals=onc_iv,
        blocked_frames=blk_n, crossing_conflict_frames=cross_n,
        multi_passing_intervals=multi_pass,
        avoidance_states=dict(states), motion_phases=dict(phases),
        stop_reasons=dict(reasons), local_avoidance_reasons=dict(lreasons),
        stop_intervals=stops, wait_intervals=wait_ivs)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root', type=Path, default=Path('results_20261215'))
    ap.add_argument('--output', type=Path,
                    default=Path('results_20261215/v7e_behavior'))
    args = ap.parse_args()
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for batch in ('v7e_block', 'v7e_rest'):
        runs = args.root / batch / 'runs'
        if not runs.is_dir():
            continue
        for rd in sorted(p for p in runs.iterdir() if p.is_dir()):
            if (rd / 'verification.json').is_file():
                try:
                    rows.append(analyze_run(rd))
                except Exception as exc:
                    rows.append(dict(name=rd.name, error='%s: %s' % (type(exc).__name__, exc)))
    ok = [r for r in rows if 'error' not in r]
    (out / 'v7e_behavior.json').write_text(
        json.dumps(ok, indent=2, ensure_ascii=False) + '\n')
    keys = []
    for r in ok:
        for k in r:
            if k not in keys:
                keys.append(k)
    with (out / 'v7e_behavior.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader()
        for r in ok:
            w.writerow({k: json.dumps(v, ensure_ascii=False) if isinstance(v, (list, dict)) else v
                        for k, v in r.items()})
    by_kind = defaultdict(list)
    for r in ok:
        by_kind[(str(r.get('group')), str(r.get('kind')))].append(r)
    lines = ['# V7E 新诊断行为使用/误判统计（按 group/kind）', '',
             '| group | kind | n | passed | obs用例/帧 | passing用例/帧 | oncoming用例/帧 | blocked用例/帧 | crossing_conflict用例/帧 | wait用例 | multi-passing区间例 | 碰撞/QP/未恢复 |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for key in sorted(by_kind):
        rs = by_kind[key]
        n = len(rs)
        def cnt(field, frames=False):
            cases = sum(1 for r in rs if (r.get(field) if frames else (r.get(field) or 0) > 0))
            if frames:
                return cases, sum(int(r.get(field) or 0) for r in rs)
            return cases
        obc, obf = cnt('observing_frames', True)
        pac, paf = cnt('passing_frames', True)
        onc_c, onc_f = cnt('oncoming_separated_frames', True)
        blc, blf = cnt('blocked_frames', True)
        crc, crf = cnt('crossing_conflict_frames', True)
        wc = sum(1 for r in rs if (r.get('wait_count') or 0) > 0)
        mp = sum(1 for r in rs if r.get('multi_passing_intervals'))
        col = sum(1 for r in rs if r.get('collision_count') not in (0, 0.0) or r.get('collision'))
        qp = sum(int(r.get('qp_failures') or 0) for r in rs)
        unrec = sum(int(r.get('unrecovered_count') or 0) for r in rs)
        lines.append('| %s | %s | %d | %d | %d/%d | %d/%d | %d/%d | %d/%d | %d/%d | %d | %d | %d/%d/%d |' % (
            key[0], key[1], n, sum(bool(r.get('passed')) for r in rs),
            obc, obf, pac, paf, onc_c, onc_f, blc, blf, crc, crf, wc, mp, col, qp, unrec))
    lines += ['', '## D_stay / C_triple_stay / stop_yield / pass_yield 行为明细', '']
    focus_kinds = {'stay_release', 'triple_stay', 'v5_stop_yield', 'v5_pass_yield'}
    lines += ['| name | kind | passed | observing 帧/区间 | passing 帧/区间 | wait 次/总/最长 s | stop 次/总 s | recovery max s | 未恢复 | 净距 m | 到达 s | QP/碰撞 |',
              '|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in ok:
        if str(r.get('kind')) not in focus_kinds:
            continue
        lines.append('| %s | %s | %s | %s/%s | %s/%s | %s/%.2f/%.2f | %s/%.2f | %s | %s | %.4f | %.2f | %s/%s |' % (
            r['name'], r['kind'], r.get('passed'), r.get('observing_frames'),
            r.get('observing_intervals'), r.get('passing_frames'),
            r.get('passing_intervals'), r.get('wait_count'),
            float(r.get('wait_total_s') or 0), float(r.get('wait_max_s') or 0),
            r.get('stop_count'), float(r.get('stopped_total_s') or 0),
            r.get('recovery_max_s'), r.get('unrecovered_count'),
            float(r.get('min_clearance_m') or 0), float(r.get('arrival_time_s') or 0),
            r.get('qp_failures'), r.get('collision_count')))
    (out / 'v7e_behavior.md').write_text('\n'.join(lines) + '\n')
    print('WROTE', out, 'cases', len(ok))


if __name__ == '__main__':
    main()
