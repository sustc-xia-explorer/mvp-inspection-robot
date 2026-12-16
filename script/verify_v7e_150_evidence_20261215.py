#!/usr/bin/env python3
"""V7E 150-case evidence table: SHA, 135s arrival, footprint/bag/link/TF,
first-last applied>=0.10 full middle interval, D timing and replay link."""
import argparse
import csv
import json
import sys
from pathlib import Path

import numpy as np

PACKAGE = Path(__file__).resolve().parents[1] / 'neupan_cpp_ros1'
sys.path.insert(0, str(PACKAGE / 'test'))
import indoor_dynamic_metrics as idm  # noqa: E402

NODE_SHA = '251d392965d63013b9e649c546a499218c2ef7d3c89c7c3557c72cab04ebc7c3'
CFG_SHA = 'b1567135a316afddb55650a9b84fe66194bcc2065cd36387a086c2209dfe9211'


def interval_time(t, mask):
    if len(t) < 2:
        return 0.0
    dt = np.diff(t)
    return float(np.sum(dt[mask[:-1] & mask[1:]]))


def analyze(rd):
    summ = json.loads((rd / 'world/summary.json').read_text())
    t0g = float(summ['goals'][0]['wall_seconds'])
    rows = idm.load_trajectory(rd / 'world/trajectory.csv', t0g)
    t = np.array([r['t'] for r in rows])
    app = np.array([r['v'] for r in rows])
    raw = np.array([r['raw_v'] for r in rows])
    m = json.loads((rd / 'metrics.json').read_text())
    v = json.loads((rd / 'verification.json').read_text())
    arr = m.get('arrival_time_s')
    before = [i for i, r in enumerate(rows) if arr is None or r['t'] <= arr + 1e-6]
    above = [i for i in before if app[i] >= 0.10 - 1e-9]
    if above:
        i0, i1 = above[0], above[-1]
        main = np.zeros(len(rows), bool); main[i0:i1 + 1] = True
        start = np.zeros(len(rows), bool); start[:i0 + 1] = True
        end = np.zeros(len(rows), bool); end[i1:] = True
        main_s, main_e = float(t[i0]), float(t[i1])
        main_app_min = float(np.min(app[main]))
        main_raw_min = float(np.min(raw[main]))
        main_below = int(np.sum(main & (app < 0.10 - 1e-9)))
        main_below_s = interval_time(t, main & (app < 0.10 - 1e-9))
        main_raw_below = int(np.sum(main & (raw < 0.10 - 1e-9)))
        main_raw_below_s = interval_time(t, main & (raw < 0.10 - 1e-9))
        main_stop = int(np.sum(main & (app < 0.01)))
        start_app_min = float(np.min(app[start])); end_app_min = float(np.min(app[end]))
        start_below = int(np.sum(start & (app < 0.10 - 1e-9)))
        end_below = int(np.sum(end & (app < 0.10 - 1e-9)))
    else:
        main_s = main_e = main_app_min = main_raw_min = None
        main_below = main_below_s = main_raw_below = main_raw_below_s = main_stop = None
        start_app_min = end_app_min = start_below = end_below = None
    topics = (v.get('bag') or {}).get('topics') or {}
    fp = (topics.get('/neupan_dynamic_sim/footprint') or {}).get('messages', 0)
    tf = v.get('tf_checks') or {}
    scenario = json.loads(json.dumps({}))  # placeholder
    return dict(
        name=rd.name, batch=rd.parent.parent.name,
        node_sha256=v.get('node_sha256'), node_sha_ok=(v.get('node_sha256') == NODE_SHA),
        profile_sha256=v.get('profile_sha256'), profile_sha_ok=(v.get('profile_sha256') == CFG_SHA),
        passed=v.get('passed'), success=v.get('success'),
        pipeline_passed=v.get('pipeline_passed'), arrived_signal=v.get('arrived_signal'),
        arrival_time_s=arr, arrival_within_135=(arr is not None and float(arr) <= 135.0),
        timed_out=m.get('timed_out'), collision_count=v.get('world', {}).get('collision_count'),
        qp_failures=v.get('qp_failures'), min_clearance_m=m.get('min_clearance_m'),
        footprint_messages=fp, footprint_ge10=fp >= 10,
        bag_required_ok=v.get('bag_required_ok'),
        bag_missing_topics=';'.join(k for k, t in ((
            'scan', '/neupan_dynamic_sim/scan'),
            ('cloud', '/neupan_dynamic_sim/obstacle_cloud'),
            ('confirmed', '/neupan_dynamic_sim/confirmed_obstacles'),
            ('diagnostics', '/neupan_dynamic_sim/diagnostics'),
            ('cmd', '/neupan_dynamic_sim/cmd_vel'),
            ('applied', '/neupan_dynamic_sim/applied_cmd_vel'),
            ('local_route', '/neupan_dynamic_sim/local_route'),
            ('plan', '/neupan_dynamic_sim/neupan_plan'),
            ('vehicle', '/neupan_dynamic_sim/vehicle'),
            ('footprint', '/neupan_dynamic_sim/footprint'),
            ('tf', '/tf')) if (topics.get(t) or {}).get('messages', 0) <= 0),
        tf_laser_ratio=tf.get('laser_ratio'), tf_base_ratio=tf.get('base_ratio'),
        tf_scan_total=tf.get('scan_total'), tf_laser_ok=tf.get('laser_ok'),
        tf_base_ok=tf.get('base_ok'),
        tf_laser_missing=(None if tf.get('scan_total') is None else
                          int(tf['scan_total'] - tf.get('laser_ok', 0))),
        tf_errors='; '.join(tf.get('errors') or []),
        scan_hz=v.get('scan_hz'),
        main_start_s=main_s, main_end_s=main_e,
        main_applied_min=main_app_min, main_raw_min=main_raw_min,
        main_below_0_10_applied_count=main_below,
        main_below_0_10_applied_s=main_below_s,
        main_below_0_10_raw_count=main_raw_below,
        main_below_0_10_raw_s=main_raw_below_s,
        main_stop_samples_lt_0_01=main_stop,
        start_applied_min=start_app_min, end_applied_min=end_app_min,
        start_below_0_10_count=start_below, end_below_0_10_count=end_below,
        wait_count=m.get('wait_count'), wait_total_s=m.get('wait_total_s'),
        wait_max_s=m.get('wait_max_s'), stop_count=m.get('stop_count'),
        stopped_total_s=m.get('stopped_total_s'),
        gate_wait_s=v.get('gate_wait_s'), motion_passed=v.get('motion_passed'),
        recovery_count=m.get('recovery_count'), recovery_max_s=m.get('recovery_max_s'),
        recovery_unrecovered=m.get('unrecovered_count'),
        replay='replays/%s/replay.html' % rd.name)


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--root', type=Path, default=Path('results_20261215'))
    ap.add_argument('--output', type=Path,
                    default=Path('results_20261215/v7e_evidence'))
    args = ap.parse_args()
    rows = []
    for batch in ('v7e_block', 'v7e_rest'):
        runs = args.root / batch / 'runs'
        if not runs.is_dir():
            continue
        for rd in sorted(p for p in runs.iterdir() if p.is_dir()):
            if (rd / 'verification.json').is_file():
                rows.append(analyze(rd))
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    keys = list(rows[0].keys()) if rows else []
    with (out / 'v7e_150_evidence.csv').open('w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=keys); w.writeheader(); w.writerows(rows)
    (out / 'v7e_150_evidence.json').write_text(
        json.dumps(rows, indent=2, ensure_ascii=False) + '\n')
    lines = ['# V7E 150 例证据核对表（SHA/到达/足迹/主区间/链路/D 计时）', '',
             '| case | batch | node_sha_ok | cfg_sha_ok | passed | arrival<=135 | collision | QP | footprint msgs | bag ok | TF laser/base (missing laser) | scan Hz | main first–last applied≥0.10 s | main applied/raw min | main <0.10 app/raw 点(时长s) | start/end applied min (below pts) | wait 次/总s | stop 次/总s | D gate_wait s | recovery max s | replay |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    bad = []
    for r in rows:
        lines.append('| %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s/%s (%s) | %.3f | %.2f–%.2f | %.4f/%.4f | %s/%s (%.2f/%.2f) | %.4f/%.4f (%s/%s) | %s/%.2f | %s/%.2f | %s | %s | %s |' % (
            r['name'], r['batch'], r['node_sha_ok'], r['profile_sha_ok'], r['passed'],
            r['arrival_within_135'], r['collision_count'], r['qp_failures'],
            r['footprint_messages'], r['bag_required_ok'], r['tf_laser_ratio'],
            r['tf_base_ratio'], r['tf_laser_missing'], r['scan_hz'] or 0,
            r['main_start_s'] or 0, r['main_end_s'] or 0,
            r['main_applied_min'] or 0, r['main_raw_min'] or 0,
            r['main_below_0_10_applied_count'], r['main_below_0_10_raw_count'],
            r['main_below_0_10_applied_s'] or 0, r['main_below_0_10_raw_s'] or 0,
            r['start_applied_min'] or 0, r['end_applied_min'] or 0,
            r['start_below_0_10_count'], r['end_below_0_10_count'],
            r['wait_count'], r['wait_total_s'] or 0,
            r['stop_count'], r['stopped_total_s'] or 0,
            r['gate_wait_s'], r['recovery_max_s'], r['replay']))
        if not (r['node_sha_ok'] and r['profile_sha_ok'] and r['passed'] and
                r['arrival_within_135'] and r['collision_count'] == 0 and
                r['qp_failures'] == 0 and r['footprint_ge10'] and
                r['bag_required_ok'] and not r['bag_missing_topics']):
            bad.append(r['name'])
    lines += ['', '总计 %d 例；证据核对不通过: %s' % (len(rows), bad or '无'),
              'TF laser 最低 %.5f；TF base 最低 %.5f；足印 topic 消息最少 %d；链路缺失例数 %d。' % (
                  min(r['tf_laser_ratio'] for r in rows),
                  min(r['tf_base_ratio'] for r in rows),
                  min(r['footprint_messages'] for r in rows),
                  sum(1 for r in rows if r['bag_missing_topics'] or not r['bag_required_ok']))]
    (out / 'v7e_150_evidence.md').write_text('\n'.join(lines) + '\n')
    print('WROTE', out, 'rows', len(rows), 'bad', len(bad))


if __name__ == '__main__':
    main()
