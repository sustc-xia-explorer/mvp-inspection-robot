#!/usr/bin/env python3
"""V7 BLOCK timeline: observing/passing diagnostics, t0/effective-route moments,
speeds, clearances, recovery and truth timeline. Reuses legacy analysis JSON
for t0/route/stop definitions without modifying historical outputs."""
import argparse
import bisect
import csv
import json
import math
from pathlib import Path
import sys

import yaml

PACKAGE = Path(__file__).resolve().parents[1] / 'neupan_cpp_ros1'
sys.path.insert(0, str(PACKAGE / 'test'))
import indoor_dynamic_metrics as idm  # noqa: E402


def interp_traj(rows, t):
    ts = [r['t'] for r in rows]
    if t <= ts[0]:
        return rows[0]
    if t >= ts[-1]:
        return rows[-1]
    i = bisect.bisect_right(ts, t) - 1
    a, b = rows[i], rows[i + 1]
    u = (t - a['t']) / max(b['t'] - a['t'], 1e-9)
    out = {}
    for k in ('x', 'y', 'yaw', 'v', 'raw_v'):
        if k in a:
            out[k] = a[k] + u * (b[k] - a[k])
    out['t'] = t
    return out


def interp_track(track, t):
    ts = track['t']
    if t <= ts[0]:
        return track['x'][0], track['y'][0]
    if t >= ts[-1]:
        return track['x'][-1], track['y'][-1]
    i = bisect.bisect_right(ts, t) - 1
    u = (t - ts[i]) / max(ts[i + 1] - ts[i], 1e-9)
    return (track['x'][i] + u * (track['x'][i + 1] - track['x'][i]),
            track['y'][i] + u * (track['y'][i + 1] - track['y'][i]))


def rect_circle_clearance(vx, vy, yaw, length, width, px, py, radius):
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px - vx, py - vy
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    qx = abs(lx) - length / 2.0
    qy = abs(ly) - width / 2.0
    return (math.hypot(max(qx, 0.0), max(qy, 0.0)) +
            min(max(qx, qy), 0.0) - radius)


def merge_true(times, flags, min_gap=0.20, min_len=0.05):
    raw = []
    start = last = None
    for t, flag in zip(times, flags):
        if flag:
            if start is None:
                start = last = t
            elif t - last <= min_gap:
                last = t
            else:
                raw.append([start, last])
                start = last = t
    if start is not None:
        raw.append([start, last])
    return [[round(a, 3), round(b, 3)] for a, b in raw if b - a >= min_len]


def fnum(x):
    try:
        v = float(x)
        return v if math.isfinite(v) else None
    except (TypeError, ValueError):
        return None


def analyze_run(run_dir, legacy):
    scenario = yaml.safe_load((run_dir / 'scenario_snapshot.yaml').read_text())
    meta = scenario.get('test_metadata', {})
    robot = meta.get('robot', {})
    length = float(robot.get('length', 0.495))
    width = float(robot.get('width', 0.36))
    blocker_spec = [o for o in scenario['dynamic_obstacles']['objects']
                    if o['name'] == 'blocker'][0]
    radius = float(blocker_spec.get('radius', 0.18))
    summary = json.loads((run_dir / 'world/summary.json').read_text())
    t0_goal = float(summary['goals'][0]['wall_seconds'])
    rows = idm.load_trajectory(run_dir / 'world/trajectory.csv', t0_goal)
    metrics = json.loads((run_dir / 'metrics.json').read_text())
    diagnostics = json.loads((run_dir / 'diagnostics.json').read_text())
    if rows[0].get('stamp') is not None:
        offset = rows[0]['stamp'] / 1e9 - rows[0]['t']
    else:
        offset = t0_goal
    diag = []
    for d in diagnostics:
        d2 = dict(d)
        d2['_t'] = float(d.get('time', 0.0)) - offset
        diag.append(d2)
    diag.sort(key=lambda d: d['_t'])
    dtimes = [d['_t'] for d in diag]

    track = dict(t=[], x=[], y=[], vx=[], vy=[])
    with (run_dir / 'world/dynamic_obstacles.csv').open() as stream:
        for row in csv.DictReader(stream):
            if row['name'] != 'blocker':
                continue
            track['t'].append(float(row['time']))
            track['x'].append(float(row['x']))
            track['y'].append(float(row['y']))
            track['vx'].append(float(row['vx']))
            track['vy'].append(float(row['vy']))

    t0 = float(legacy['t0_truth_tail_s'])

    def truth_at(t):
        bx, by = interp_track(track, t)
        pose = interp_traj(rows, t)
        clr = rect_circle_clearance(pose['x'], pose['y'], pose['yaw'],
                                    length, width, bx, by, radius)
        fx = pose['x'] + 0.5 * length * math.cos(pose['yaw'])
        fy = pose['y'] + 0.5 * length * math.sin(pose['yaw'])
        front_surface = math.hypot(fx - bx, fy - by) - radius
        return dict(vehicle=dict(x=round(pose['x'], 4), y=round(pose['y'], 4),
                                 yaw=round(pose['yaw'], 4),
                                 applied_v=round(pose.get('v', 0.0), 4),
                                 raw_v=round(pose.get('raw_v', 0.0), 4)),
                    blocker=dict(x=round(bx, 4), y=round(by, 4)),
                    actual_clearance_m=round(clr, 4),
                    front_to_blocker_surface_m=round(front_surface, 4))

    def diag_mask(key):
        return [str(d.get(key, '')).lower() == 'true' for d in diag]

    def intervals_for(key):
        return merge_true(dtimes, diag_mask(key), min_gap=0.25, min_len=0.05)

    def rows_in(intervals):
        out = []
        for r in rows:
            if any(a - 1e-9 <= r['t'] <= b + 1e-9 for a, b in intervals):
                out.append(r)
        return out

    def speed_summary(intervals, field='v'):
        rr = rows_in(intervals)
        if not rr:
            return None
        vals = [r.get(field) for r in rr]
        vmin = min(vals)
        vmax = max(vals)
        tmin = rr[vals.index(vmin)]['t']
        return dict(min=round(vmin, 4), max=round(vmax, 4),
                    min_t=round(tmin, 3), count=len(rr))

    obs_frames = [d for d in diag if str(d.get('observing_crossing', '')).lower() == 'true']
    pass_frames = [d for d in diag if str(d.get('passing_stopped', '')).lower() == 'true']
    onc_frames = [d for d in diag if str(d.get('oncoming_separated', '')).lower() == 'true']
    obs_intervals = intervals_for('observing_crossing')
    pass_intervals = intervals_for('passing_stopped')
    onc_intervals = intervals_for('oncoming_separated')
    obs_info = None
    if obs_frames:
        first = obs_frames[0]
        t_first = first['_t']
        tr = truth_at(t_first)
        obs_info = dict(
            first_time_s=round(t_first, 3),
            first_time_after_t0_s=round(t_first - t0, 3),
            first_diag_observation_gap_m=fnum(first.get('observation_gap_m')),
            first_diag_observation_limit_mps=fnum(first.get('observation_limit_mps')),
            first_diag_cmd_v=fnum(first.get('cmd_v')),
            first_truth=tr,
            intervals=obs_intervals, frames=len(obs_frames),
            speed_applied=speed_summary(obs_intervals),
            speed_cmd_diag=dict(
                min=round(min(fnum(d.get('cmd_v')) or 0 for d in obs_frames), 4),
                max=round(max(fnum(d.get('cmd_v')) or 0 for d in obs_frames), 4)),
            clearance_min_m=round(min(truth_at(d['_t'])['actual_clearance_m']
                                      for d in obs_frames), 4),
            gap_diag_min=round(min(fnum(d.get('observation_gap_m')) or 1e9
                                   for d in obs_frames), 4))
    pass_info = None
    if pass_frames:
        first = pass_frames[0]
        t_first = first['_t']
        pass_info = dict(
            first_time_s=round(t_first, 3),
            first_time_after_t0_s=round(t_first - t0, 3),
            first_truth=truth_at(t_first),
            intervals=pass_intervals, frames=len(pass_frames),
            speed_applied=speed_summary(pass_intervals),
            speed_cmd_diag=dict(
                min=round(min(fnum(d.get('cmd_v')) or 0 for d in pass_frames), 4),
                max=round(max(fnum(d.get('cmd_v')) or 0 for d in pass_frames), 4)),
            clearance_min_m=round(min(truth_at(d['_t'])['actual_clearance_m']
                                      for d in pass_frames), 4))
    routes = legacy.get('route_entries_summary', [])
    eff_msgs = [e for e in routes if e.get('effective')]
    pre_t0_msgs = [e for e in routes if e['time'] < t0 - 1e-6]
    eff_intervals = legacy.get('effective_route_intervals') or []
    first_sustained = eff_intervals[0] if eff_intervals else None
    first_eff_msg = eff_msgs[0] if eff_msgs else None
    at_t0 = bool(any(a <= t0 <= b for a, b in eff_intervals))
    at_t0_interval = next(([a, b] for a, b in eff_intervals if a <= t0 <= b), None)
    post_t0_msg = [e['time'] for e in eff_msgs if e['time'] >= t0 - 0.05]
    # effective message rising edges (false/absent -> true)
    rises = []
    prev_eff = False
    for e in routes:
        cur = bool(e.get('effective'))
        if cur and not prev_eff:
            rises.append(e['time'])
        prev_eff = cur
    post_t0_rises = [t for t in rises if t >= t0 - 0.05]
    pre_t0_rises = [t for t in rises if t < t0 - 0.05]
    first_sustained_start = first_sustained[0] if first_sustained else None
    pre_eff_msg = [e for e in routes if first_eff_msg is not None and
                   e['time'] < first_eff_msg['time'] - 1e-6]
    pre_first_lat = max([abs(float(e.get('lateral_offset_m') or 0.0))
                         for e in pre_eff_msg], default=None)
    first_pre_lat = None
    if pre_eff_msg:
        first_pre_lat = pre_eff_msg[-1].get('lateral_offset_m')
    pre_t0_route_lat = max([abs(float(e.get('lateral_offset_m') or 0.0))
                            for e in pre_t0_msgs], default=None)
    pre_t0_route_entries = [dict(time=round(e['time'], 3),
                                 effective=bool(e.get('effective')),
                                 lateral_offset_m=e.get('lateral_offset_m'),
                                 y_at_blocker_x=e.get('y_at_blocker_x'))
                            for e in pre_t0_msgs]
    pre_first_sustained_rows = [r for r in rows
                                if first_sustained_start is not None and
                                r['t'] < first_sustained_start - 1e-9]
    pre_t0_rows = [r for r in rows if r['t'] < t0 - 1e-9]
    max_abs_y_before_first_sustained = (round(max(abs(r['y']) for r in pre_first_sustained_rows), 4)
                                        if pre_first_sustained_rows else 0.0)
    max_abs_y_before_t0 = (round(max(abs(r['y']) for r in pre_t0_rows), 4)
                           if pre_t0_rows else 0.0)
    crossing = legacy.get('crossing') or {}
    crossing_t = crossing.get('time')
    v_cross = truth_at(crossing_t) if crossing_t is not None else None
    # min speed during bypass window: from earliest effective selection/t0 to crossing.
    bypass_start_candidates = []
    if first_sustained_start is not None:
        bypass_start_candidates.append(first_sustained_start)
    if first_eff_msg is not None:
        bypass_start_candidates.append(first_eff_msg['time'])
    bypass_start_candidates.append(t0)
    bypass_start = min(bypass_start_candidates)
    bypass_window = [r for r in rows if bypass_start - 1e-9 <= r['t'] <= (crossing_t or 1e9) + 1e-9]
    bypass_speed = None
    if bypass_window:
        vals = [r['v'] for r in bypass_window]
        vmin = min(vals)
        bypass_speed = dict(min_applied=round(vmin, 4),
                            min_t=round(bypass_window[vals.index(vmin)]['t'], 3),
                            max_applied=round(max(vals), 4),
                            raw_min=round(min(r.get('raw_v', r['v']) for r in bypass_window), 4))
    # Recovery after passing/crossing.
    def first_after(t_start, threshold):
        if t_start is None:
            return None
        for r in rows:
            if r['t'] >= t_start - 1e-9 and r['v'] >= threshold - 1e-9:
                return round(r['t'], 3)
        return None
    recovery_ge_010 = first_after(crossing_t, 0.10)
    recovery_ge_014 = first_after(crossing_t, 0.14)
    pass_end = max([b for a, b in pass_intervals], default=None) if pass_intervals else None
    recovery_after_pass_ge_014 = first_after(max(crossing_t or 0.0, pass_end or 0.0), 0.14)
    # main interval endpoints from trajectory applied speed (same rule as opposing).
    arr = metrics.get('arrival_time_s')
    before_arr = [i for i, r in enumerate(rows)
                  if arr is None or r['t'] <= arr + 1e-6]
    above_idx = [i for i in before_arr if rows[i]['v'] >= 0.10 - 1e-9]
    main_end_idx = above_idx[-1] if above_idx else len(rows) - 1
    low_speed_after_cross = None
    low_speed_end_segment = None
    if crossing_t is not None:
        after = [r for r in rows if r['t'] >= crossing_t - 1e-9 and
                 r['t'] <= float(rows[main_end_idx]['t']) + 1e-9]
        low_speed_after_cross = len([r for r in after if r['v'] < 0.10 - 1e-9])
        low_speed_end_segment = len([r for r in rows
                                     if r['t'] > float(rows[main_end_idx]['t']) + 1e-9 and
                                     r['v'] < 0.10 - 1e-9])
    # V7C additional timeline fields: deceleration onset after observation,
    # heading straightening after crossing, rejoin/re-entry evidence.
    decel_start = None
    observe_speed_time = None
    if obs_frames:
        obs_t0 = obs_frames[0]['_t']
        for r in rows:
            if r['t'] >= obs_t0 - 1e-9 and r['v'] < 0.1490 and decel_start is None:
                decel_start = round(r['t'], 3)
            if r['t'] >= obs_t0 - 1e-9 and r['v'] <= 0.1205 and observe_speed_time is None:
                observe_speed_time = round(r['t'], 3)
    straighten = None
    if crossing_t is not None:
        for r in rows:
            if r['t'] >= crossing_t - 1e-9 and abs(r['yaw']) <= 0.05:
                straighten = dict(time_s=round(r['t'], 3),
                                  after_crossing_s=round(r['t'] - crossing_t, 3),
                                  yaw_rad=round(r['yaw'], 4),
                                  y_m=round(r['y'], 4),
                                  applied_v=round(r['v'], 4))
                break
    rejoin_time = None
    for d in diag:
        if crossing_t is not None and d['_t'] >= crossing_t - 1e-9:
            if str(d.get('local_avoidance_reason', '')) == 'rejoined_original':
                rejoin_time = round(d['_t'], 3)
                break
    pass_reentry = bool(pass_intervals and crossing_t is not None and
                        any(a > crossing_t + 0.05 for a, b in pass_intervals))
    pose_at_recovery = None
    if recovery_after_pass_ge_014 is not None:
        rr = next((r for r in rows if r['t'] >= recovery_after_pass_ge_014 - 1e-9), None)
        if rr is not None:
            pose_at_recovery = dict(
                t=round(rr['t'], 3), x=round(rr['x'], 4), y=round(rr['y'], 4),
                yaw=round(rr['yaw'], 4), applied_v=round(rr['v'], 4))
    recenter = None
    if crossing_t is not None:
        for r in rows:
            if (r['t'] >= crossing_t - 1e-9 and abs(r['y']) <= 0.05 and
                    abs(r['yaw']) <= 0.05):
                recenter = dict(time_s=round(r['t'], 3),
                                after_crossing_s=round(r['t'] - crossing_t, 3),
                                y=round(r['y'], 4), yaw=round(r['yaw'], 4),
                                applied_v=round(r['v'], 4))
                break
    yaw_before_eff = None
    if first_sustained_start is not None:
        pre = [abs(r['yaw']) for r in rows if r['t'] < first_sustained_start - 1e-9]
        yaw_before_eff = round(max(pre), 4) if pre else 0.0
    out = dict(
        name=legacy['name'], seed=legacy.get('seed'), raw_dir=legacy.get('raw_dir'),
        t0_key_s=legacy.get('t0_keyframe_s'),
        t0_truth_tail_s=round(t0, 4),
        vehicle_at_t0=legacy.get('vehicle_at_t0'),
        collision_count=legacy.get('collision_count'),
        success=legacy.get('success'), arrived=legacy.get('arrived'),
        min_clearance_m=legacy.get('min_clearance_m'),
        min_clearance_to_blocker_m=legacy.get('min_clearance_to_blocker_m'),
        min_clearance_to_blocker_t=legacy.get('min_clearance_to_blocker_t'),
        arrival_time_s=legacy.get('arrival_time_s'),
        stop_records=legacy.get('stop_records'),
        longest_stop_interaction_s=legacy.get('longest_stop_interaction_s'),
        total_stop_interaction_s=legacy.get('total_stop_interaction_s'),
        observing=obs_info,
        passing=pass_info,
        oncoming_separated=dict(frames=len(onc_frames), intervals=onc_intervals),
        first_effective_route_message=(
            None if first_eff_msg is None else dict(
                time_s=round(first_eff_msg['time'], 3),
                time_after_t0_s=round(first_eff_msg['time'] - t0, 3),
                lateral_offset_m=first_eff_msg.get('lateral_offset_m'),
                y_at_blocker_x=first_eff_msg.get('y_at_blocker_x'),
                blocker_clearance_m=first_eff_msg.get('blocker_clearance_m'))),
        effective_route_intervals=eff_intervals,
        first_sustained_effective=(None if first_sustained is None else dict(
            start_s=round(first_sustained[0], 3),
            end_s=round(first_sustained[1], 3),
            start_after_t0_s=round(first_sustained[0] - t0, 3),
            selected_before_t0=bool(first_sustained[0] < t0 - 0.05))),
        effective_at_t0=dict(persisting=at_t0, interval=at_t0_interval),
        post_t0_effective_messages=dict(
            times=[round(x, 3) for x in post_t0_msg],
            relative_to_t0=[round(x - t0, 3) for x in post_t0_msg]),
        effective_rises=dict(pre_t0=[round(x, 3) for x in pre_t0_rises],
                             post_t0=[round(x, 3) for x in post_t0_rises],
                             reselected_after_t0=bool(post_t0_rises and (pre_t0_rises or len(rises) > 1))),
        pre_t0_routes=dict(max_lateral_m=pre_t0_route_lat,
                           entries=pre_t0_route_entries),
        pre_first_effective_max_planned_lateral_m=pre_first_lat,
        max_abs_y_before_first_sustained_m=max_abs_y_before_first_sustained,
        max_abs_y_before_t0_m=max_abs_y_before_t0,
        execution=legacy.get('execution'),
        crossing=crossing,
        speed_at_crossing=v_cross,
        bypass_speed=bypass_speed,
        recovery=dict(
            ge_0_10_after_crossing_s=recovery_ge_010,
            ge_0_14_after_crossing_s=recovery_ge_014,
            after_pass_end_ge_0_14_s=recovery_after_pass_ge_014,
            low_speed_samples_after_crossing_below_0_10=low_speed_after_cross,
            low_speed_samples_end_segment_below_0_10=low_speed_end_segment,
            main_end_s=round(float(rows[main_end_idx]['t']), 3),
            passing_end_s=pass_end),
        decel_start_s=decel_start,
        observe_speed_reached_s=observe_speed_time,
        straighten_after_crossing=straighten,
        pose_at_recovery_ge_0_14=pose_at_recovery,
        recenter_after_crossing=recenter,
        rejoin_original_time_s=rejoin_time,
        passing_reentered_after_crossing=pass_reentry,
        max_abs_yaw_before_effective_rad=yaw_before_eff,
        passed_blocker=legacy.get('passed_blocker'),
        bypass_and_arrived=legacy.get('bypass_and_arrived'),
        diagnostic_counts=legacy.get('diagnostic_summary'),
        route_entries=routes,
    )
    return out


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--batch', type=Path, required=True)
    ap.add_argument('--legacy-json', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    legacy = {r['name']: r for r in json.loads(args.legacy_json.read_text())}
    results = []
    for name in sorted(legacy):
        run_dir = args.batch / 'runs' / name
        results.append(analyze_run(run_dir, legacy[name]))
    out = args.output
    out.mkdir(parents=True, exist_ok=True)
    (out / 'v7_block_timeline_analysis.json').write_text(
        json.dumps(results, indent=2, ensure_ascii=False) + '\n')
    lines = ['# V7 BLOCK 时间线补充分析（基于原 analyze_block_hold_20261214.py 结果）', '',
             '定义：t0=真值阻挡者永久静止起点；首次减速观察=diag observing_crossing=true；首次确认占道=diag passing_stopped=true；'
             '首次有效绕行=最早 effective=true 的局部路线消息；持续有效区间沿用历史分析（有效路线采样持续≥0.30 s）；'
             't0 仍持续=有效区间覆盖 t0；t0 后重新选择=有效消息 false→true 且在 t0 后再次上升。'
             '前偏移同时列规划路线（路线横偏/过堵点 y）与实际车辆 |y|，保留所有 t0 前路线消息不隐藏。', '',
             '| case | t0 s | 首次观察 s(相对t0) | 首观察 diag间隔 m | 首观察真净距 m / 车头-表面 m | 观察速度范围(实际) | 观察区间 | 首确认占道 s(相对t0) | 占道速度范围 | 首次有效路线 s(相对t0) | 持续有效区间 | t0 仍持续? | t0 后有效消息(相对t0) | 重新选择? | 前规划最大横偏 m(t0前) | 有效绕行前路线最大横偏 m | 有效绕行前车辆max|y| m | 执行 t0→s | 停车最长交互 s | 过堵点 t / y m | 过堵点速度 m/s | 绕行最低速度 m/s(t) | 恢复≥0.10 s(过点后) | 恢复≥0.14 s(过点后) | 碰撞/到达/绕过 |',
             '|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|---|']
    for r in results:
        o = r['observing']
        p = r['passing']
        f = r['first_effective_route_message'] or {}
        fs = r['first_sustained_effective'] or {}
        at = r['effective_at_t0']
        ex = r['execution'] or {}
        cr = r['crossing'] or {}
        rec = r['recovery']
        bs = r['bypass_speed'] or {}
        vcross = r['speed_at_crossing'] or {}
        lines.append('| %s | %.2f | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s | %s |' % (
            r['name'], r['t0_truth_tail_s'],
            '无' if o is None else '%.2f (%+.2f)' % (o['first_time_s'], o['first_time_after_t0_s']),
            '无' if o is None else ('%s' % o['first_diag_observation_gap_m']),
            '无' if o is None else ('%.3f / %.3f' % (o['first_truth']['actual_clearance_m'], o['first_truth']['front_to_blocker_surface_m'])),
            '无' if o is None else ('%.3f–%.3f' % (o['speed_applied']['min'], o['speed_applied']['max']) if o.get('speed_applied') else '无'),
            '无' if o is None else str(o['intervals']),
            '无' if p is None else '%.2f (%+.2f)' % (p['first_time_s'], p['first_time_after_t0_s']),
            '无' if p is None else ('%.3f–%.3f' % (p['speed_applied']['min'], p['speed_applied']['max']) if p.get('speed_applied') else '无'),
            '无' if not f else '%.2f (%+.2f)' % (f['time_s'], f['time_after_t0_s']),
            str(r['effective_route_intervals']),
            '是' if at['persisting'] else '否',
            '%s (%s)' % (r['post_t0_effective_messages']['times'], r['post_t0_effective_messages']['relative_to_t0']),
            '是' if r['effective_rises']['reselected_after_t0'] else '否',
            'N/A' if r['pre_t0_routes']['max_lateral_m'] is None else '%.3f' % r['pre_t0_routes']['max_lateral_m'],
            'N/A' if r['pre_first_effective_max_planned_lateral_m'] is None else '%.3f' % r['pre_first_effective_max_planned_lateral_m'],
            '%.3f' % r['max_abs_y_before_first_sustained_m'],
            'N/A' if ex.get('execution_time_s') is None else '%+.2f' % (ex['execution_time_s'] - r['t0_truth_tail_s']),
            'N/A' if r['longest_stop_interaction_s'] is None else '%.2f' % r['longest_stop_interaction_s'],
            'N/A' if not cr else '%.2f / %.3f' % (cr.get('time'), cr.get('y')),
            'N/A' if not vcross else '%.4f' % vcross['vehicle']['applied_v'],
            'N/A' if not bs else '%.4f (%.2f)' % (bs['min_applied'], bs['min_t']),
            'N/A' if rec['ge_0_10_after_crossing_s'] is None else '%.2f (+%.2f)' % (rec['ge_0_10_after_crossing_s'], rec['ge_0_10_after_crossing_s'] - cr['time']),
            'N/A' if rec['after_pass_end_ge_0_14_s'] is None else '%.2f' % (rec['after_pass_end_ge_0_14_s']),
            '%s/%s/%s' % (r['collision_count'], r['arrived'], r['bypass_and_arrived'])))
    (out / 'v7_block_timeline_summary.md').write_text('\n'.join(lines) + '\n')
    print('WROTE', out, 'rows', len(results))


if __name__ == '__main__':
    main()
