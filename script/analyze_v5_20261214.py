#!/usr/bin/env python3
"""V5 new-group evidence metrics: simultaneous opening pass, offsets, stop/recover."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml

PACKAGE = Path(__file__).resolve().parents[1] / 'neupan_cpp_ros1'
sys.path.insert(0, str(PACKAGE / 'test'))
import indoor_dynamic_metrics as idm  # noqa: E402


def rect_circle_clearance(vx, vy, yaw, length, width, px, py, radius):
    c, s = math.cos(yaw), math.sin(yaw)
    dx, dy = px - vx, py - vy
    lx = c * dx + s * dy
    ly = -s * dx + c * dy
    qx = abs(lx) - length / 2.0
    qy = abs(ly) - width / 2.0
    return (math.hypot(max(qx, 0.0), max(qy, 0.0)) +
            min(max(qx, qy), 0.0) - radius)


def crossing_value(t, value, target, coordinate):
    for i in range(len(t) - 1):
        a, b = coordinate[i], coordinate[i + 1]
        if (a - target) * (b - target) <= 0 and a != b:
            u = (target - a) / (b - a)
            return t[i] + u * (t[i + 1] - t[i]), value[i] + u * (value[i + 1] - value[i])
    return None, None


def merge_intervals(flags, times, min_gap=0.2, min_length=0.0):
    out = []
    start = last = None
    for flag, t in zip(flags, times):
        if flag:
            if start is None:
                start = t
            last = t
        elif start is not None:
            out.append([start, last])
            start = last = None
    if start is not None:
        out.append([start, last])
    merged = []
    for a, b in out:
        if merged and a - merged[-1][1] <= min_gap:
            merged[-1][1] = b
        else:
            merged.append([a, b])
    return [[a, b] for a, b in merged if b - a >= min_length]


def analyze_run(run_dir):
    scenario = yaml.safe_load((run_dir / 'scenario_snapshot.yaml').read_text())
    meta = scenario.get('test_metadata', {})
    verification = json.loads((run_dir / 'verification.json').read_text())
    metrics = json.loads((run_dir / 'metrics.json').read_text())
    world = run_dir / 'world'
    summary = json.loads((world / 'summary.json').read_text())
    goal = summary['goals'][0]
    t0 = float(goal['wall_seconds'])
    rows = idm.load_trajectory(world / 'trajectory.csv', t0)
    station = float(meta.get('gap_station_x', 0.0))
    robot = meta.get('robot', {})
    length = float(robot.get('length', 0.495))
    width = float(robot.get('width', 0.36))
    trig_specs = [o for o in scenario['dynamic_obstacles']['objects']
                  if 'trigger' in o]
    ped = None
    tracks = {}
    dyn_path = world / 'dynamic_obstacles.csv'
    if dyn_path.is_file():
        with dyn_path.open() as stream:
            for row in csv.DictReader(stream):
                item = tracks.setdefault(row['name'], dict(
                    t=[], x=[], y=[], vx=[], vy=[], radius=float(row['radius'])))
                for key in ('t',):
                    item[key].append(float(row['time']))
                item['x'].append(float(row['x']))
                item['y'].append(float(row['y']))
                item['vx'].append(float(row['vx']))
                item['vy'].append(float(row['vy']))
    if trig_specs:
        names = {o['name'] for o in trig_specs}
        for name in tracks:
            if name in names:
                ped = tracks[name]
                break
    tr_t = np.array([r['t'] for r in rows])
    tr_x = np.array([r['x'] for r in rows])
    tr_y = np.array([r['y'] for r in rows])
    tr_yaw = np.array([r['yaw'] for r in rows])
    tr_v = np.array([r['v'] for r in rows])
    tr_clear = np.array([r['clearance'] for r in rows])
    result = dict(
        name=run_dir.name, group=meta.get('group'), kind=meta.get('kind'),
        seed=meta.get('seed'), gap_m=meta.get('gap_m'),
        success=bool(verification.get('success')),
        arrived=bool(verification.get('arrived_signal')),
        pipeline=bool(verification.get('pipeline_passed')),
        collision_count=verification.get('world', {}).get('collision_count'),
        min_clearance_m=metrics.get('min_clearance_m'),
        arrival_time_s=metrics.get('arrival_time_s'),
        qp_failures=metrics.get('qp_failures'),
        deadline_misses_100ms=metrics.get('deadline_misses_100ms'),
        recovery_max_s=metrics.get('recovery_max_s'),
        wait_max_s=metrics.get('wait_max_s'),
        stop_count=metrics.get('stop_count'),
        bag_ok=verification.get('bag_required_ok'),
        trigger_event=None, ped_max_speed=None, ped_side_offset_m=None,
        ped_y_at_opening=None, vehicle_y_at_opening=None,
        vehicle_opening_y_min=None, vehicle_opening_y_extreme=None,
        vehicle_offset_direction=None,
        exit_side=(meta.get('exit_layout') or {}).get('side'),
        expected_vehicle_side=(meta.get('exit_layout') or {}).get(
            'expected_vehicle_side'),
        vehicle_opening_speed_min=None,
        vehicle_opening_speed_mean=None,
        ped_opposite_vehicle=None,
        simultaneous_plane_overlap_s=None, simultaneous_zone_overlap_s=None,
        simultaneous_pass=None, overlap_min_clearance_m=None,
        overlap_min_vehicle_vx=None, overlap_min_ped_vx=None,
        overlap_vehicle_y_min=None, overlap_vehicle_y_max=None,
        overlap_ped_y_min=None, overlap_ped_y_max=None,
        ped_stop_hold_s=None, vehicle_pre_stop_s=None,
        vehicle_stop_min_clearance_m=None, vehicle_resume_after_stop_s=None,
        vehicle_v_at_min_distance=None,
        diag_brake_frames=None, diag_proximity_frames=None,
        diag_wait_frames=None, diag_stop_reasons=None,
        diag_passage_frames=None, diag_passage_offset_min=None,
        diag_passage_offset_max=None, diag_passage_reference_max=None,
        diag_passage_side_clearance_min=None, diag_passage_margin_min=None,
        diag_passage_margin_max=None, diag_strategies=None)
    trig_path = world / 'trigger_events.json'
    if trig_path.is_file():
        events = json.loads(trig_path.read_text())
        if events:
            result['trigger_event'] = events[0]
    # Vehicle opening measurements from the actual applied trajectory.
    in_open = (np.abs(tr_x - station) <= 0.45)
    if np.any(in_open):
        result['vehicle_opening_y_min'] = float(np.min(tr_y[in_open]))
        idx_ext = int(np.argmax(np.abs(tr_y[in_open])))
        extreme = float(tr_y[in_open][idx_ext])
        result['vehicle_opening_y_extreme'] = extreme
        result['vehicle_offset_direction'] = (
            'right' if extreme < -0.03 else 'left' if extreme > 0.03 else 'center')
        result['vehicle_opening_speed_min'] = float(np.min(tr_v[in_open]))
        result['vehicle_opening_speed_mean'] = float(np.mean(tr_v[in_open]))
    _, y_cross = crossing_value(tr_t, tr_y, station, tr_x)
    result['vehicle_y_at_opening'] = None if y_cross is None else float(y_cross)
    if ped is not None:
        pt = np.array(ped['t'])
        px = np.array(ped['x'])
        py = np.array(ped['y'])
        pvx = np.array(ped['vx'])
        pvy = np.array(ped['vy'])
        prad = float(ped['radius'])
        t_end = float(min(tr_t[-1], pt[-1]))
        grid = np.arange(0.0, t_end + 1e-9, 0.02)
        vx_g = np.interp(grid, tr_t, tr_x)
        vy_g = np.interp(grid, tr_t, tr_y)
        vyaw_g = np.interp(grid, tr_t, tr_yaw)
        vv_g = np.interp(grid, tr_t, tr_v)
        vc_g = np.interp(grid, tr_t, tr_clear)
        px_g = np.interp(grid, pt, px)
        py_g = np.interp(grid, pt, py)
        pvx_g = np.interp(grid, pt, pvx)
        pvy_g = np.interp(grid, pt, pvy)
        result['ped_max_speed'] = float(np.max(np.hypot(pvx, pvy)))
        signed_side = float(py[np.argmax(np.abs(py))])
        result['ped_side_offset_m'] = abs(signed_side)
        result['ped_side_offset_y_signed'] = signed_side
        result['ped_yield_side'] = ('pedestrian_right(+y)' if signed_side > 0
                                    else 'pedestrian_left(-y)'
                                    if signed_side < 0 else 'center')
        _, py_cross = crossing_value(grid, py_g, station, px_g)
        result['ped_y_at_opening'] = None if py_cross is None else float(py_cross)
        if result.get('vehicle_opening_y_extreme') is not None:
            result['ped_opposite_vehicle'] = bool(
                signed_side * result['vehicle_opening_y_extreme'] < 0.0)
        # Geometric simultaneous occupation of the station cross-section.
        hx = np.abs(np.cos(vyaw_g)) * length / 2.0 + np.abs(np.sin(vyaw_g)) * width / 2.0
        veh_plane = np.abs(vx_g - station) <= hx
        ped_plane = np.abs(px_g - station) <= prad
        overlap = veh_plane & ped_plane
        overlap_s = float(np.sum(overlap) * 0.02)
        zone = ((np.abs(vx_g - station) <= 0.45) &
                (np.abs(px_g - station) <= 0.45))
        zone_s = float(np.sum(zone) * 0.02)
        result['simultaneous_plane_overlap_s'] = overlap_s
        result['simultaneous_zone_overlap_s'] = zone_s
        if np.any(overlap):
            idx = np.where(overlap)[0]
            clears = [rect_circle_clearance(
                vx_g[i], vy_g[i], vyaw_g[i], length, width,
                px_g[i], py_g[i], prad) for i in idx]
            vvx = np.abs(vv_g[idx] * np.cos(vyaw_g[idx]))
            pvx_abs = np.abs(pvx_g[idx])
            result.update(
                simultaneous_pass=bool(np.min(vvx) >= 0.02 and
                                       np.min(pvx_abs) >= 0.02 and
                                       np.min(clears) > 0.0 and
                                       abs(float(np.mean(py_g[idx] - vy_g[idx]))) >= 0.30),
                overlap_min_clearance_m=float(np.min(clears)),
                overlap_min_vehicle_vx=float(np.min(vvx)),
                overlap_min_ped_vx=float(np.min(pvx_abs)),
                overlap_vehicle_y_min=float(np.min(vy_g[idx])),
                overlap_vehicle_y_max=float(np.max(vy_g[idx])),
                overlap_ped_y_min=float(np.min(py_g[idx])),
                overlap_ped_y_max=float(np.max(py_g[idx])),
                overlap_vehicle_y_mean=float(np.mean(vy_g[idx])),
                overlap_ped_y_mean=float(np.mean(py_g[idx])))
        else:
            result['simultaneous_pass'] = False
        # Pedestrian hold (stop_then_yield) and vehicle stop before contact.
        if meta.get('kind') == 'v5_stop_yield':
            trigger = result.get('trigger_event') or {}
            trigger_t = trigger.get('trigger_time')
            stop_x = station + float((meta.get('pedestrian_trigger') or {}).get(
                'stop_x_offset_m', 0.55))
            at_stop = (np.abs(px_g - stop_x) <= 0.06) & (
                np.hypot(pvx_g, pvy_g) < 0.01)
            if trigger_t is not None:
                at_stop &= grid >= trigger_t
            holds = merge_intervals(at_stop, grid, min_gap=0.15,
                                    min_length=0.15)
            if holds:
                a, b = max(holds, key=lambda x: x[1] - x[0])
                result['ped_stop_hold_s'] = float(b - a)
            stops = merge_intervals(np.abs(tr_v) < 0.01, tr_t, min_gap=0.2,
                                    min_length=0.3)
            arrive_t = metrics.get('arrival_time_s')
            candidates = []
            for a, b in stops:
                if arrive_t is not None and a >= arrive_t - 0.5:
                    continue
                if trigger_t is not None and b < trigger_t - 1.0:
                    continue
                gmask = (grid >= a) & (grid <= b)
                if not np.any(gmask):
                    continue
                clears_stop = [rect_circle_clearance(
                    vx_g[i], vy_g[i], vyaw_g[i], length, width,
                    px_g[i], py_g[i], prad)
                    for i in np.where(gmask)[0]]
                candidates.append((min(clears_stop), a, b))
            if candidates:
                min_c, a, b = min(candidates, key=lambda item: item[0])
                result['vehicle_stop_min_clearance_m'] = float(min_c)
                result['vehicle_pre_stop_s'] = float(b - a)
                resume = None
                for row in rows:
                    if row['t'] > b and row['v'] >= 0.05:
                        resume = row['t'] - b
                        break
                result['vehicle_resume_after_stop_s'] = resume
                mask = (tr_t >= a) & (tr_t <= b)
                result['vehicle_v_at_min_distance'] = float(np.min(np.abs(tr_v[mask])))
        # Diagnostics evidence of braking/approach.
        diag_path = run_dir / 'diagnostics.json'
        if diag_path.is_file():
            diagnostics = json.loads(diag_path.read_text())
            if rows and rows[0]['stamp'] is not None:
                offset = rows[0]['stamp'] / 1e9 - rows[0]['t']
                diag_t = [float(d.get('time', 0.0)) - offset for d in diagnostics]
            else:
                diag_t = [float(d.get('time', 0.0)) for d in diagnostics]
            dgrid = np.array(diag_t)
            if len(dgrid):
                states = [str(d.get('avoidance_state', '')) for d in diagnostics]
                result['diag_brake_frames'] = sum(s == 'braking' for s in states)
                result['diag_wait_frames'] = sum(s in ('waiting', 'recovering')
                                                 for s in states)
                result['diag_proximity_frames'] = sum(
                    str(d.get('proximity_stop', '')).lower() == 'true'
                    or 'proximity' in str(d.get('stop_reason', '')).lower()
                    for d in diagnostics)
                reasons = {}
                strategies = {}
                for d in diagnostics:
                    reason = str(d.get('stop_reason', '') or '')
                    if reason and reason not in ('clear', '-', 'missing'):
                        reasons[reason] = reasons.get(reason, 0) + 1
                    strategy = str(d.get('local_avoidance_strategy', '') or '')
                    if strategy:
                        strategies[strategy] = strategies.get(strategy, 0) + 1
                result['diag_stop_reasons'] = json.dumps(reasons, ensure_ascii=False)
                result['diag_strategies'] = json.dumps(strategies,
                                                       ensure_ascii=False)
                result['diag_passage_frames'] = sum(s == 'passage' for s in states)
                for key, out_key in (
                        ('passage_right_offset_m', 'diag_passage_offset'),
                        ('passage_reference_mps', 'diag_passage_reference'),
                        ('passage_side_clearance_m', 'diag_passage_side_clearance'),
                        ('passage_margin_m', 'diag_passage_margin')):
                    values = []
                    for d in diagnostics:
                        active = (str(d.get('avoidance_state', '')) == 'passage'
                                  or str(d.get('local_avoidance_strategy', ''))
                                  in ('passage_lane', 'yield'))
                        if not active:
                            continue
                        try:
                            values.append(float(d.get(key)))
                        except (TypeError, ValueError):
                            pass
                    if values:
                        if out_key == 'diag_passage_offset':
                            result['diag_passage_offset_min'] = min(values)
                            result['diag_passage_offset_max'] = max(values)
                        elif out_key == 'diag_passage_reference':
                            result['diag_passage_reference_max'] = max(values)
                        elif out_key == 'diag_passage_side_clearance':
                            result['diag_passage_side_clearance_min'] = min(values)
                        else:
                            result['diag_passage_margin_min'] = min(values)
                            result['diag_passage_margin_max'] = max(values)
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--batch', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    rows = []
    runs = args.batch / 'runs'
    for run_dir in sorted(p for p in runs.iterdir() if p.is_dir()):
        if not (run_dir / 'verification.json').is_file():
            continue
        try:
            rows.append(analyze_run(run_dir))
        except Exception as exc:  # keep errors as evidence
            rows.append(dict(name=run_dir.name,
                             error='%s: %s' % (type(exc).__name__, exc)))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.with_suffix('.json').write_text(
        json.dumps(rows, indent=2, ensure_ascii=False) + '\n')
    if rows:
        keys = []
        for row in rows:
            for key in row:
                if key not in keys:
                    keys.append(key)
        with args.output.with_suffix('.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=keys)
            writer.writeheader()
            writer.writerows(rows)
    print('WROTE', args.output, 'runs', len(rows))


if __name__ == '__main__':
    main()
