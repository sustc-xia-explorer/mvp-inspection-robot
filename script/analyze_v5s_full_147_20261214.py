#!/usr/bin/env python3
"""Full 147-case V5S mc012 aggregation: 18 meeting/stop/static + 129 remaining.

Reports user-requested metrics: success/strict success, clearance, TF/bag,
planner P99/max and >100 ms, QP, recovery events (stopped/no-stop/open-at-end),
unmotivated stalls, timeouts, smoothness, sustained raw/applied speed minima
and time below 0.10, start-up/braking segments separately, and goal overshoot.
"""
import argparse
import csv
import json
import math
from pathlib import Path
import statistics

import numpy as np
import yaml

BELOW = 0.10
TOPIC_KEYS = [
    ('scan', '/neupan_dynamic_sim/scan'), ('cloud', '/neupan_dynamic_sim/obstacle_cloud'),
    ('confirmed', '/neupan_dynamic_sim/confirmed_obstacles'),
    ('plan', '/neupan_dynamic_sim/neupan_plan'),
    ('local_route', '/neupan_dynamic_sim/local_route'),
    ('ref_state', '/neupan_dynamic_sim/neupan_ref_state'),
    ('dynamic_prediction', '/neupan_dynamic_sim/dynamic_prediction'),
    ('dune', '/neupan_dynamic_sim/dune_points'),
    ('nrmp', '/neupan_dynamic_sim/nrmp_points'),
    ('footprint', '/neupan_dynamic_sim/footprint'),
    ('avoidance', '/neupan_dynamic_sim/avoidance_status'),
    ('planner_robot', '/neupan_dynamic_sim/planner_robot'),
    ('vehicle', '/neupan_dynamic_sim/vehicle'),
    ('emergency', '/neupan_dynamic_sim/emergency_stop'),
    ('arrive', '/neupan_dynamic_sim/neupan_arrive'),
    ('diagnostics', '/neupan_dynamic_sim/diagnostics'),
    ('cmd', '/neupan_dynamic_sim/cmd_vel'),
    ('applied_cmd', '/neupan_dynamic_sim/applied_cmd_vel'),
    ('tf', '/tf')]


def percentile(values, frac):
    if not values:
        return None
    data = sorted(values)
    return data[min(len(data) - 1, math.ceil(frac * len(data)) - 1)]


def runs(mask):
    out, start = [], None
    for i, flag in enumerate(mask):
        if flag and start is None:
            start = i
        elif not flag and start is not None:
            out.append((start, i - 1))
            start = None
    if start is not None:
        out.append((start, len(mask) - 1))
    return out


def mask_time(t, mask):
    if len(t) < 2:
        return 0.0
    dt = np.diff(t)
    m = mask[:-1] & mask[1:]
    return float(np.sum(dt[m]))


def max_cont_time(t, mask):
    best = 0.0
    for a, b in runs(mask):
        best = max(best, float(t[b] - t[a]))
    return best


def speed_metrics(run_dir, scenario, summary):
    goal = summary['goals'][0]
    t0 = float(goal['wall_seconds'])
    rows = []
    with (run_dir / 'world/trajectory.csv').open() as stream:
        for row in csv.DictReader(stream):
            wall = float(row['wall_seconds'])
            if wall + 1e-9 < t0:
                continue
            rows.append((wall - t0, float(row['x']), float(row['y']),
                         float(row.get('raw_v') or 0.0),
                         float(row.get('applied_v') or 0.0)))
    if not rows:
        return {}
    arr = np.array(rows)
    t, x, y = arr[:, 0], arr[:, 1], arr[:, 2]
    raw, app = arr[:, 3], arr[:, 4]
    moving = app > 0.01
    mruns = runs(moving)
    steady_list = np.zeros(len(t), dtype=bool)
    startup_list = np.zeros(len(t), dtype=bool)
    brake_list = np.zeros(len(t), dtype=bool)
    final_brake_list = np.zeros(len(t), dtype=bool)
    for k, (a, b) in enumerate(mruns):
        if b - a < 2 or float(np.max(app[a:b + 1])) < 0.02:
            continue
        peak = float(np.max(app[a:b + 1]))
        th = 0.9 * peak
        above = np.where(app[a:b + 1] >= th)[0]
        if len(above) == 0:
            continue
        se = a + int(above[0])
        bs = a + int(above[-1])
        startup_list[a:se + 1] = True
        brake_list[bs:b + 1] = True
        steady_list[se:bs + 1] = True
        if k == len(mruns) - 1:
            final_brake_list[bs:b + 1] = True

    def summarize_mask(mask):
        if not np.any(mask):
            return dict(n=0, duration_s=0.0, min_raw=None, mean_raw=None,
                        min_applied=None, mean_applied=None,
                        below_applied_s=0.0, below_raw_s=0.0,
                        below_count=0, max_continuous_below_s=0.0)
        below = mask & (app < BELOW - 1e-9)
        return dict(
            n=int(np.sum(mask)),
            duration_s=mask_time(t, mask),
            min_raw=float(np.min(raw[mask])),
            mean_raw=float(np.mean(raw[mask])),
            min_applied=float(np.min(app[mask])),
            mean_applied=float(np.mean(app[mask])),
            below_applied_s=mask_time(t, below),
            below_raw_s=mask_time(t, mask & (raw < BELOW - 1e-9)),
            below_count=int(np.sum(below)),
            below_raw_count=int(np.sum(mask & (raw < BELOW - 1e-9))),
            max_continuous_below_s=max_cont_time(t, below))

    steady = summarize_mask(steady_list)
    all_moving = summarize_mask(moving)
    startup = summarize_mask(startup_list)
    brake = summarize_mask(brake_list)
    final_brake = summarize_mask(final_brake_list)
    start_pose = scenario.get('initial_pose', [-2.8, 0.0])[:2]
    goal_xy = goal.get('goal') or scenario.get('default_goal') or [2.8, 0.0]
    dx, dy = goal_xy[0] - start_pose[0], goal_xy[1] - start_pose[1]
    total = math.hypot(dx, dy)
    if total > 1e-9:
        ux, uy = dx / total, dy / total
        proj = (x - start_pose[0]) * ux + (y - start_pose[1]) * uy
        max_proj = float(np.max(proj))
        final_proj = float(proj[-1])
    else:
        max_proj = final_proj = 0.0
    last_stop_start = None
    # Final standstill duration at the end of trajectory.
    end_stop = 0.0
    i = len(t) - 1
    while i >= 0 and abs(app[i]) < 0.01:
        i -= 1
    if i < len(t) - 1:
        end_stop = float(t[-1] - t[i + 1])
    return dict(
        steady=steady, moving_all=all_moving, startup=startup, brake=brake,
        final_brake=final_brake, final_stop_s=end_stop,
        goal_overshoot_m=max(0.0, max_proj - total),
        final_past_goal_m=max(0.0, final_proj - total),
        max_projection_m=max_proj, target_length_m=total)


def load_file(path, default=None):
    if path.is_file():
        try:
            return json.loads(path.read_text())
        except Exception:
            return default
    return default


def analyze_run(run_dir, batch):
    scenario_path = run_dir / 'scenario_snapshot.yaml'
    if not scenario_path.is_file():
        scenario_path = run_dir / 'world/scenario.yaml'
    scenario = yaml.safe_load(scenario_path.read_text())
    meta = scenario.get('test_metadata', {})
    v = load_file(run_dir / 'verification.json', {}) or {}
    m = load_file(run_dir / 'metrics.json', {}) or {}
    world = v.get('world', {})
    summary = load_file(run_dir / 'world/summary.json', {}) or {}
    arrive_msgs = (v.get('counts') or {}).get('arrive', 0)
    arrive_signal = v.get('arrived_signal')
    metric_signal = m.get('arrive_signal')
    arrival = m.get('arrival_time_s')
    min_clear = m.get('min_clearance_m', world.get('min_true_clearance'))
    collisions = world.get('collision_count')
    timed_out = bool(m.get('timed_out'))
    strict_reasons = []
    if arrive_signal is not True:
        strict_reasons.append('arrived_signal_not_true')
    if metric_signal is not True:
        strict_reasons.append('metrics_arrive_signal_not_true')
    if arrival is None:
        strict_reasons.append('arrival_time_missing')
    elif not (0.0 <= float(arrival) <= 135.0):
        strict_reasons.append('arrival_time_out_of_range')
    if min_clear is None:
        strict_reasons.append('min_clearance_missing')
    elif float(min_clear) <= 0.0:
        strict_reasons.append('min_clearance_le_0')
    if collisions not in (0, 0.0):
        strict_reasons.append('collision_count_nonzero')
    if timed_out:
        strict_reasons.append('metrics_timed_out')
    if arrive_msgs <= 0:
        strict_reasons.append('arrive_topic_missing')
    tf = v.get('tf_checks') or {}
    bag = v.get('bag') or {}
    topics = bag.get('topics') or {}
    missing_topics = [name for name, topic in TOPIC_KEYS
                      if (topics.get(topic) or {}).get('messages', 0) <= 0]
    events = m.get('recovery_events') or []
    rec_stop = [e['recovery_s'] for e in events
                if e.get('had_stop') and e.get('recovery_s') is not None]
    rec_all = [e['recovery_s'] for e in events if e.get('recovery_s') is not None]
    speed = speed_metrics(run_dir, scenario, summary) if summary else {}
    result = dict(
        batch=batch, name=run_dir.name, group=meta.get('group'),
        kind=meta.get('kind'), seed=meta.get('seed'),
        speed_label_mps=meta.get('speed_label_mps'),
        gap_m=meta.get('gap_m'),
        exit_side=(meta.get('exit_layout') or {}).get('side'),
        success=bool(v.get('success', m.get('success'))),
        strict_success=not strict_reasons,
        strict_reasons=';'.join(strict_reasons),
        passed=v.get('passed'), pipeline_passed=v.get('pipeline_passed'),
        arrived_signal=arrive_signal, arrive_msgs=arrive_msgs,
        arrival_time_s=arrival, min_clearance_m=min_clear,
        collision_count=collisions,
        collision=bool(m.get('collision')), high_risk=bool(m.get('high_risk')),
        old_10cm_pass=(None if min_clear is None else float(min_clear) >= 0.10),
        timed_out=timed_out, qp_failures=m.get('qp_failures',
                                              v.get('qp_failures')),
        planner_p99_ms=m.get('planner_p99_ms', v.get('planner_p99_ms')),
        planner_max_ms=m.get('planner_max_ms', v.get('planner_max_ms')),
        planner_mean_ms=m.get('planner_mean_ms'),
        deadline_misses_100ms=m.get('deadline_misses_100ms',
                                   v.get('deadline_misses')),
        path_length_ratio=m.get('path_length_ratio'),
        max_cross_track_m=m.get('max_cross_track_m'),
        max_heading_error_deg=m.get('max_heading_error_deg'),
        final_goal_error_m=m.get('final_goal_error_m'),
        stop_count=m.get('stop_count'),
        stopped_total_s=m.get('stopped_total_s'),
        wait_count=m.get('wait_count'), wait_total_s=m.get('wait_total_s'),
        wait_max_s=m.get('wait_max_s'),
        path_occupied_max_s=m.get('path_occupied_max_s'),
        post_clear_ge5_count=m.get('post_clear_ge5_count', 0),
        post_clear_max_s=m.get('post_clear_max_s', 0.0),
        unmotivated_count=len(m.get('unmotivated_standstills') or []),
        unmotivated_max_s=m.get('unmotivated_max_s', 0.0),
        recovery_events=len(events), recovery_stopped=len(rec_stop),
        recovery_no_stop=sum(1 for e in events if not e.get('had_stop')),
        recovery_open_at_end=sum(1 for e in events if e.get('open_at_end')),
        recovery_unrecovered=sum(1 for e in events if not e.get('recovered')),
        recovery_p90_s=(sorted(rec_stop)[min(len(rec_stop) - 1,
                                             math.ceil(.9 * len(rec_stop)) - 1)]
                        if rec_stop else None),
        recovery_max_s=max(rec_stop, default=None),
        recovery_p90_all_s=(sorted(rec_all)[min(len(rec_all) - 1,
                                                math.ceil(.9 * len(rec_all)) - 1)]
                            if rec_all else None),
        recovery_max_all_s=max(rec_all, default=None),
        angular_reversals=m.get('angular_reversals'),
        heading_sign_changes_5deg=m.get('heading_sign_changes_5deg'),
        max_linear_acceleration=m.get('max_linear_acceleration'),
        max_angular_acceleration=m.get('max_angular_acceleration'),
        max_linear_jerk=m.get('max_linear_jerk'),
        max_angular_jerk=m.get('max_angular_jerk'),
        linear_jerk_spikes=m.get('linear_jerk_spikes'),
        angular_jerk_spikes=m.get('angular_jerk_spikes'),
        tf_laser=(tf.get('laser_ratio')), tf_base=(tf.get('base_ratio')),
        tf_checks_total=tf.get('scan_total'),
        matched_cloud_scan=v.get('matched_cloud_scan_timestamps'),
        matched_scan_confirmed=v.get('matched_scan_confirmed_timestamps'),
        scan_hz=v.get('scan_hz'), max_tracks=v.get('max_tracks'),
        forecast_observed=v.get('forecast_observed'),
        bag_required_ok=v.get('bag_required_ok'),
        bag_messages=bag.get('total_messages'),
        bag_size_mb=(round(bag.get('size', 0) / 1e6, 2)
                     if bag.get('size') else None),
        missing_topics=';'.join(missing_topics),
        dynamic_interaction=m.get('dynamic_interaction'),
        interaction_before_pass=m.get('interaction_before_pass'),
        recovery_values=rec_stop,
        recovery_events_raw=events,
        speed=speed)
    return result


def summarize(rows):
    present = [r for r in rows if r.get('success') is not None]
    clear = [float(r['min_clearance_m']) for r in present
             if r.get('min_clearance_m') is not None]
    arrivals = [float(r['arrival_time_s']) for r in present
                if r.get('arrival_time_s') is not None]
    events = [e for r in present for e in r.get('recovery_events_raw', [])]
    rec_stop = [e['recovery_s'] for e in events
                if e.get('had_stop') and e.get('recovery_s') is not None]
    rec_all = [e['recovery_s'] for e in events if e.get('recovery_s') is not None]
    p99 = [float(r['planner_p99_ms']) for r in present
           if r.get('planner_p99_ms') is not None]
    pmax = [float(r['planner_max_ms']) for r in present
            if r.get('planner_max_ms') is not None]
    steady_min = [r['speed'].get('steady', {}).get('min_applied')
                  for r in present if r.get('speed')]
    steady_min = [float(x) for x in steady_min if x is not None]
    steady_below = [r['speed'].get('steady', {}).get('below_applied_s')
                    for r in present if r.get('speed')]
    steady_below = [float(x) for x in steady_below if x is not None]
    steady_below_points = [int(r['speed'].get('steady', {}).get('below_count') or 0)
                           for r in present if r.get('speed')]
    steady_min_raw = [r['speed'].get('steady', {}).get('min_raw')
                      for r in present if r.get('speed')]
    steady_min_raw = [float(x) for x in steady_min_raw if x is not None]
    startup_min = [r['speed'].get('startup', {}).get('min_applied')
                   for r in present if r.get('speed')]
    startup_min = [float(x) for x in startup_min if x is not None]
    brake_min = [r['speed'].get('final_brake', {}).get('min_applied')
                 for r in present if r.get('speed')]
    brake_min = [float(x) for x in brake_min if x is not None]
    rec_stop_p90 = percentile(rec_stop, .90)
    rec_all_p90 = percentile(rec_all, .90)

    return dict(
        cases=len(rows), success=sum(bool(r['success']) for r in present),
        success_rate=(sum(bool(r['success']) for r in present) / len(present)
                      if present else None),
        strict_success=sum(bool(r['strict_success']) for r in present),
        strict_fail=sum(bool(r['strict_success']) is False for r in present),
        pipeline=sum(bool(r['pipeline_passed']) for r in present),
        collisions=sum(1 for r in present if r.get('collision')),
        collision_count_cases=sum(1 for r in present
                                  if r.get('collision_count') not in (0, 0.0)),
        high_risk=sum(1 for r in present if r.get('high_risk')),
        old_10cm_fail=sum(1 for r in present if r.get('old_10cm_pass') is False),
        timed_out=sum(1 for r in present if r.get('timed_out')),
        min_clearance=min(clear) if clear else None,
        median_clearance=statistics.median(clear) if clear else None,
        arrival_time_median=statistics.median(arrivals) if arrivals else None,
        arrival_time_max=max(arrivals) if arrivals else None,
        recovery_events=len(events),
        recovery_stopped=len(rec_stop),
        recovery_no_stop=sum(1 for e in events if not e.get('had_stop')),
        recovery_open_at_end=sum(1 for e in events if e.get('open_at_end')),
        recovery_unrecovered=sum(1 for e in events if not e.get('recovered')),
        recovery_p90=rec_stop_p90,
        recovery_max=max(rec_stop, default=None),
        recovery_over_2_stopped=sum(1 for v in rec_stop if v > 2.0),
        recovery_over_4_stopped=sum(1 for v in rec_stop if v > 4.0),
        recovery_p90_all=rec_all_p90,
        recovery_max_all=max(rec_all, default=None),
        recovery_over_2_all=sum(1 for v in rec_all if v > 2.0),
        recovery_over_4_all=sum(1 for v in rec_all if v > 4.0),
        post_clear_ge5_cases=sum(int(r.get('post_clear_ge5_count') or 0)
                                 for r in present),
        post_clear_max=max([float(r.get('post_clear_max_s') or 0)
                            for r in present], default=0.0),
        unmotivated_cases=sum(1 for r in present if (r.get('unmotivated_count') or 0) > 0),
        unmotivated_max=max([float(r.get('unmotivated_max_s') or 0)
                             for r in present], default=0.0),
        qp_failures=sum(int(r.get('qp_failures') or 0) for r in present),
        deadline_misses_100ms=sum(int(r.get('deadline_misses_100ms') or 0)
                                  for r in present),
        planner_p99_max=max(p99, default=None),
        planner_max=max(pmax, default=None),
        steady_min_applied=min(steady_min) if steady_min else None,
        steady_min_raw=min(steady_min_raw) if steady_min_raw else None,
        startup_min_applied=min(startup_min) if startup_min else None,
        final_brake_min_applied=min(brake_min) if brake_min else None,
        steady_cases_below_010=sum(1 for v in steady_min if v < BELOW - 1e-9),
        steady_below_total_s=sum(steady_below),
        steady_below_points=sum(steady_below_points),
        tf_laser_min=min([float(r['tf_laser']) for r in present
                          if r.get('tf_laser') is not None], default=None),
        tf_base_min=min([float(r['tf_base']) for r in present
                         if r.get('tf_base') is not None], default=None),
        scan_hz_min=min([float(r['scan_hz']) for r in present
                         if r.get('scan_hz') is not None], default=None),
        bag_missing_cases=sum(1 for r in present
                              if r.get('missing_topics') or not r.get('bag_required_ok')),
        max_linear_jerk=max([float(r['max_linear_jerk']) for r in present
                             if r.get('max_linear_jerk') is not None], default=None),
        max_linear_acceleration=max([float(r['max_linear_acceleration'])
                                     for r in present
                                     if r.get('max_linear_acceleration') is not None],
                                    default=None),
        max_angular_reversals=max([int(r['angular_reversals']) for r in present
                                   if r.get('angular_reversals') is not None],
                                  default=None),
        max_goal_overshoot=max([float((r.get('speed') or {}).get('goal_overshoot_m', 0.0))
                                for r in present], default=0.0),
        max_final_past_goal=max([float((r.get('speed') or {}).get('final_past_goal_m', 0.0))
                                 for r in present], default=0.0))


def write_csv(path, rows, fields=None):
    if fields is None:
        keys = []
        for row in rows:
            for key in row:
                if key not in keys:
                    keys.append(key)
        fields = keys
    flat = []
    for row in rows:
        out = dict(row)
        for key in ('recovery_values', 'recovery_events_raw', 'speed'):
            out.pop(key, None)
        speed = row.get('speed') or {}
        for group in ('steady', 'moving_all', 'startup', 'brake', 'final_brake'):
            item = speed.get(group, {})
            for field in ('n', 'duration_s', 'min_raw', 'mean_raw',
                          'min_applied', 'mean_applied', 'below_applied_s',
                          'below_raw_s', 'below_count', 'below_raw_count',
                          'max_continuous_below_s'):
                out[group + '_' + field] = item.get(field)
        for key in ('final_stop_s', 'goal_overshoot_m', 'final_past_goal_m',
                    'max_projection_m', 'target_length_m'):
            out[key] = speed.get(key)
        flat.append(out)
    keys = []
    for row in flat:
        for key in row:
            if key not in keys:
                keys.append(key)
    with path.open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=keys)
        writer.writeheader()
        writer.writerows(flat)
    return flat


def fmt(v, d=3):
    if v is None:
        return 'N/A'
    if isinstance(v, bool):
        return '是' if v else '否'
    if isinstance(v, float):
        return ('%.' + str(d) + 'f') % v
    return str(v)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    root = args.root.resolve()
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=True)
    rows = []
    for batch in ('v5s_final_18', 'v5s_remaining_129'):
        runs = root / batch / 'runs'
        if not runs.is_dir():
            continue
        for run_dir in sorted(p for p in runs.iterdir() if p.is_dir()):
            if not (run_dir / 'verification.json').is_file():
                continue
            try:
                rows.append(analyze_run(run_dir, batch))
            except Exception as exc:
                rows.append(dict(batch=batch, name=run_dir.name,
                                 error='%s: %s' % (type(exc).__name__, exc)))
    rows_ok = [r for r in rows if 'error' not in r]
    rows_ok.sort(key=lambda r: (str(r.get('group')), str(r.get('kind')),
                                r.get('name')))
    flat = write_csv(out / 'v5s_147_cases.csv', rows_ok)
    summary = dict(total_cases=len(rows_ok), all=summarize(rows_ok),
                   groups={}, kinds={})
    for key in ('group', 'kind'):
        for value in sorted({str(r.get(key)) for r in rows_ok}):
            summary[key + 's'][value] = summarize(
                [r for r in rows_ok if str(r.get(key)) == value])
    # Meeting/stop specific merge from existing V5S analysis.
    meet = {}
    for path in (root / 'v5s_final_18/analysis_v5.json',
                 root / 'v5s_final_18/analysis_speed.json'):
        if path.is_file():
            data = json.loads(path.read_text())
            for item in data:
                meet.setdefault(item['name'], {}).update(item)
    summary['meeting18'] = dict(cases=len(meet),
        success=sum(bool(x.get('success')) for x in meet.values()),
        simultaneous=sum(bool(x.get('simultaneous_pass')) for x in meet.values()),
        min_clearance=min((x.get('min_clearance_m') for x in meet.values()
                           if x.get('min_clearance_m') is not None), default=None))
    failures = []
    for r in rows_ok:
        issues = []
        if not r['success']:
            issues.append('user_success_false')
        if not r['strict_success']:
            issues.append('strict:' + r['strict_reasons'])
        if not r['pipeline_passed']:
            issues.append('pipeline_false')
        if not r['bag_required_ok'] or r['missing_topics']:
            issues.append('bag/topic')
        if r['old_10cm_pass'] is False:
            issues.append('old_10cm_fail')
        if r['timed_out']:
            issues.append('timeout')
        if issues:
            failures.append(dict(name=r['name'], batch=r['batch'],
                                 group=r['group'], kind=r['kind'],
                                 seed=r['seed'], issues=';'.join(issues),
                                 min_clearance_m=r['min_clearance_m'],
                                 collision_count=r['collision_count'],
                                 arrival_time_s=r['arrival_time_s'],
                                 qp_failures=r['qp_failures'],
                                 deadline_misses_100ms=r['deadline_misses_100ms']))
    summary['failures'] = failures
    (out / 'v5s_147_summary.json').write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + '\n')
    write_csv(out / 'v5s_147_failures.csv', failures)
    # Recovery events list
    ev_rows = []
    for r in rows_ok:
        for e in r.get('recovery_events_raw', []):
            ev_rows.append(dict(
                name=r['name'], batch=r['batch'], group=r['group'],
                kind=r['kind'], seed=r['seed'], start=e.get('start'),
                end=e.get('end'), names=';'.join(e.get('names', [])),
                had_stop=e.get('had_stop'), stop_duration=e.get('stop_duration'),
                open_at_end=e.get('open_at_end'), recovered=e.get('recovered'),
                recovery_s=e.get('recovery_s'),
                heading_error_deg=e.get('heading_error_deg')))
    write_csv(out / 'v5s_147_recovery_events.csv', ev_rows)
    lines = ['# V5S 全 147 例汇总（18 会车/停车/静态 + 129 其余 A/B/C/D）', '',
             '成功口径：135 s 内 `/neupan_arrive=true` 且无碰撞；strict 另查消息存在、到达时间、净距>0、collision=0、非超时。'
             'D 等待、旧 10 cm、pipeline 单列，不并入成功口径。稳定行驶 speed：扣除各次启停加减速段后的持续行驶（90% 峰值前后区间，含中段低速策略）；<0.10 严格按 < 0.10 m/s；启停/制动段另列。', '',
             '## 分组', '',
             '| 组 | 例数 | 成功 | strict | 碰撞 | 高风险 | 旧10cm未过 | 超时 | 最小净距 | 到达中位/最大 s | QP | >100ms | P99 max/max ms | 恢复主口径(全部回收) P90/max s, >2/>4 | 恢复(停车事件) P90/max s, >2/>4 | 恢复事件(总/停车/无停车/未恢复) | 清空后≥5s | 无理由卡死 | 稳定最低 raw/applied | 稳定<0.10 点数/总时长 s | 越过终点 max m |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for g, s in sorted(summary['groups'].items()):
        lines.append('| %s | %d | %d | %d | %d | %d | %d | %d | %s | %s/%s | %d | %d | %s/%s | %s/%s, %d/%d | %s/%s, %d/%d | %d/%d/%d/%d | %d | %d | %s/%s | %d/%.2f | %s |' % (
            g, s['cases'], s['success'], s['strict_success'], s['collisions'],
            s['high_risk'], s['old_10cm_fail'], s['timed_out'],
            fmt(s['min_clearance']), fmt(s['arrival_time_median'], 1),
            fmt(s['arrival_time_max'], 1), s['qp_failures'],
            s['deadline_misses_100ms'], fmt(s['planner_p99_max'], 1),
            fmt(s['planner_max'], 1),
            fmt(s['recovery_p90_all'], 2), fmt(s['recovery_max_all'], 2),
            s['recovery_over_2_all'], s['recovery_over_4_all'],
            fmt(s['recovery_p90'], 2), fmt(s['recovery_max'], 2),
            s['recovery_over_2_stopped'], s['recovery_over_4_stopped'],
            s['recovery_events'], s['recovery_stopped'], s['recovery_no_stop'],
            s['recovery_unrecovered'], s['post_clear_ge5_cases'],
            s['unmotivated_cases'], fmt(s['steady_min_raw'], 4),
            fmt(s['steady_min_applied'], 4), s['steady_below_points'],
            s['steady_below_total_s'], fmt(s['max_goal_overshoot'])))
    lines += ['', '## 场景类型', '',
              '| 类型 | 例数 | 成功 | 碰撞 | 最小净距 | 到达最大 s | QP | >100ms | P99 max ms | 恢复主口径 P90/max s, >2/>4 | 恢复(停车) P90/max s, >2/>4 | 无停车恢复 | 未恢复 | 稳定最低 raw/applied | 稳定<0.10 点数/时长 s | 起/制动最低 applied | >终点 max m |',
              '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for k, s in sorted(summary['kinds'].items()):
        lines.append('| %s | %d | %d | %d | %s | %s | %d | %d | %s | %s/%s, %d/%d | %s/%s, %d/%d | %d | %d | %s/%s | %d/%.2f | %s/%s | %s |' % (
            k, s['cases'], s['success'], s['collisions'], fmt(s['min_clearance']),
            fmt(s['arrival_time_max'], 1), s['qp_failures'],
            s['deadline_misses_100ms'], fmt(s['planner_p99_max'], 1),
            fmt(s['recovery_p90_all'], 2), fmt(s['recovery_max_all'], 2),
            s['recovery_over_2_all'], s['recovery_over_4_all'],
            fmt(s['recovery_p90'], 2), fmt(s['recovery_max'], 2),
            s['recovery_over_2_stopped'], s['recovery_over_4_stopped'],
            s['recovery_no_stop'], s['recovery_unrecovered'],
            fmt(s['steady_min_raw'], 4), fmt(s['steady_min_applied'], 4),
            s['steady_below_points'], s['steady_below_total_s'],
            fmt(s['startup_min_applied'], 4),
            fmt(s['final_brake_min_applied'], 4), fmt(s['max_goal_overshoot'])))
    lines += ['', '## 异常/失败清单（%d）' % len(failures), '']
    if failures:
        lines += ['| case | 组/类型/seed | 问题 | 净距 | 到达s | QP | >100ms |',
                  '|---|---|---|---|---|---|---|']
        for f in failures:
            lines.append('| %s | %s/%s/%s | %s | %s | %s | %s | %s |' % (
                f['name'], f['group'], f['kind'], f['seed'], f['issues'],
                fmt(f['min_clearance_m'], 4), fmt(f['arrival_time_s'], 2),
                f['qp_failures'], f['deadline_misses_100ms']))
    else:
        lines.append('无。')
    lines += ['', '## 链路/时间同步', '',
              'TF laser 最小 %.4f，TF base 最小 %.4f，scan Hz 最小 %.3f；缺 bag 话题/链路不合格例数 %d。' % (
                  summary['all']['tf_laser_min'] or 0,
                  summary['all']['tf_base_min'] or 0,
                  summary['all']['scan_hz_min'] or 0,
                  summary['all']['bag_missing_cases'])]
    (out / 'v5s_147_summary.md').write_text('\n'.join(lines) + '\n')
    print('WROTE', out, 'cases', len(rows_ok), 'failures', len(failures))


if __name__ == '__main__':
    main()
