#!/usr/bin/env python3
"""Per-run bag topic counts, TF/timestamp match and production-topic mapping."""
import argparse
import csv
import json
from pathlib import Path

NS = '/neupan_dynamic_sim/'
TOPIC_MAP = [
    ('sensor_scan', '/scan', NS + 'scan'),
    ('obstacle_cloud', '/neupan/obstacle_cloud', NS + 'obstacle_cloud'),
    ('confirmed_obstacles', '/neupan/confirmed_obstacles', NS + 'confirmed_obstacles'),
    ('neupan_plan', '/neupan_plan', NS + 'neupan_plan'),
    ('local_route', '/neupan_local_route', NS + 'local_route'),
    ('ref_state', '/neupan_ref_state', NS + 'neupan_ref_state'),
    ('avoidance_status', '/neupan/avoidance_status', NS + 'avoidance_status'),
    ('dynamic_prediction', '/neupan/dynamic_prediction', NS + 'dynamic_prediction'),
    ('dune_points', '/dune_point_markers', NS + 'dune_points'),
    ('nrmp_points', '/nrmp_point_markers', NS + 'nrmp_points'),
    ('footprint', '/neupan/footprint', NS + 'footprint'),
    ('robot_marker', '/robot_marker', NS + 'planner_robot'),
    ('emergency_stop', '/neupan_emergency_stop', NS + 'emergency_stop'),
    ('arrive', '/neupan_arrive', NS + 'neupan_arrive'),
    ('diagnostics', '/neupan_diagnostics', NS + 'diagnostics'),
    ('cmd_vel', '/neupan_cmd_vel', NS + 'cmd_vel'),
    ('applied_cmd_vel', '/neupan_cmd_vel(feedback)', NS + 'applied_cmd_vel'),
    ('vehicle', '/robot_marker(vehicle)', NS + 'vehicle'),
    ('tf', '/tf', '/tf'),
]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--batch-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, default=None)
    parser.add_argument('--batches', default='')
    args = parser.parse_args()
    root = args.batch_root.resolve()
    out = (args.output or root / 'analysis_final').resolve()
    out.mkdir(parents=True, exist_ok=True)
    batches = ([x.strip() for x in args.batches.split(',') if x.strip()]
               if args.batches else
               ['v3_acd_p12', 'v3_b_p12', 'v4_final_full', 'v4_init_s1s2',
                'v4_pass_s1s2', 'v4_fine_s1s2', 'v3_speed_p15_012',
                'v3_speed_p15_015', 'supp_pass_m010', 'fast_verify'])
    rows = []
    summary = {}
    for batch in batches:
        runs = root / batch / 'runs'
        if not runs.is_dir():
            continue
        batch_rows = []
        for run_dir in sorted(p for p in runs.iterdir() if p.is_dir()):
            verification_path = run_dir / 'verification.json'
            if not verification_path.is_file():
                continue
            v = json.loads(verification_path.read_text())
            bag = v.get('bag') or {}
            topics = bag.get('topics') or {}
            row = dict(batch=batch, name=run_dir.name,
                       bag_msgs=bag.get('total_messages'),
                       bag_mb=(round(bag.get('size', 0) / 1e6, 2)
                               if bag.get('size') else None),
                       bag_ok=v.get('bag_required_ok'),
                       tf_laser_ratio=(v.get('tf_checks') or {}).get('laser_ratio'),
                       tf_base_ratio=(v.get('tf_checks') or {}).get('base_ratio'),
                       matched_cloud_scan=v.get('matched_cloud_scan_timestamps'),
                       matched_scan_confirmed=v.get('matched_scan_confirmed_timestamps'),
                       scan_hz=v.get('scan_hz'),
                       max_tracks=v.get('max_tracks'),
                       pipeline=v.get('pipeline_passed'))
            missing = []
            for key, production, sim in TOPIC_MAP:
                count = (topics.get(sim) or {}).get('messages', 0)
                row['msgs_' + key] = count
                if count <= 0:
                    missing.append(production)
            row['missing_topics'] = ';'.join(missing)
            batch_rows.append(row)
            rows.append(row)
        if batch_rows:
            summary[batch] = dict(
                runs=len(batch_rows),
                bag_ok=sum(bool(r['bag_ok']) for r in batch_rows),
                missing_runs=sum(1 for r in batch_rows if r['missing_topics']),
                min_scan_hz=min((r['scan_hz'] for r in batch_rows
                                 if r['scan_hz'] is not None), default=None),
                min_tf_laser=min((r['tf_laser_ratio'] for r in batch_rows
                                  if r['tf_laser_ratio'] is not None), default=None),
                min_tf_base=min((r['tf_base_ratio'] for r in batch_rows
                                 if r['tf_base_ratio'] is not None), default=None))
    (out / 'bag_topic_summary.json').write_text(
        json.dumps(dict(summary=summary, rows=len(rows)), indent=2,
                   ensure_ascii=False) + '\n')
    if rows:
        keys = list(rows[0].keys())
        with (out / 'bag_topic_matrix.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=keys)
            writer.writeheader()
            writer.writerows(rows)
    lines = ['# Bag 话题与时间同步清单', '',
             'ROS 原名→仿真命名空间：`/neupan_plan`、`/neupan_local_route`、'
             '`/neupan_ref_state`、`/neupan/obstacle_cloud`、`/neupan/confirmed_obstacles`、'
             '`/neupan/dynamic_prediction`、`/neupan/footprint`、`/neupan/avoidance_status` '
             '等节点话题映射到 `/neupan_dynamic_sim/<topic>`；`/scan` 的上游是虚拟点云，'
             '不涉及实车传感器；`/tf` 保持原名。`cmd_vel` 对应 `/neupan_cmd_vel` 输出，'
             '`applied_cmd_vel` 与 `vehicle` 是虚拟底盘反馈/可视化数据，不是实车。'
             '`missing_topics` 为空才表示用户指定话题齐全。', '',
             '| 批次 | 例数 | bag_ok | 缺话题例数 | 最小 scan Hz | 最小 TF laser | 最小 TF base |',
             '|---|---|---|---|---|---|---|']
    for batch, item in summary.items():
        lines.append('| %s | %d | %d | %d | %s | %s | %s |' % (
            batch, item['runs'], item['bag_ok'], item['missing_runs'],
            item['min_scan_hz'], item['min_tf_laser'], item['min_tf_base']))
    (out / 'bag_topic_summary.md').write_text('\n'.join(lines) + '\n')
    print('WROTE', out, 'rows', len(rows))


if __name__ == '__main__':
    main()
