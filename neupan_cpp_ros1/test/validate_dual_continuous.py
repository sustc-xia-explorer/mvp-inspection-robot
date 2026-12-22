#!/usr/bin/env python3
"""Deterministic 4WS rolling-turn regression, including captured IPC paths.

Runs the C++ planner and the existing finite-steering 50 Hz plant offline.
No ROS master, chassis driver, or CAN connection is opened.
"""
import argparse
import csv
import hashlib
import json
import math
from pathlib import Path
import shutil
import sys

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'test'))
from validate_dual_ackermann import make_cases, plot_case, run_case
import fw_mini_sim_sensor as mid


def quality(output, case, result):
    rows = list(csv.DictReader((output/(case['name']+'.csv')).open()))
    path = np.array(json.loads((output/(case['name']+'_path.json')).read_text()))[:, :2]
    a, delta = path[:-1], np.diff(path, axis=0)
    lengths = np.linalg.norm(delta, axis=1)
    a, delta, lengths = a[lengths > 1e-8], delta[lengths > 1e-8], lengths[lengths > 1e-8]
    errors = []
    spin_angles = []
    entry = None
    for row in rows:
        if row['phase'] == 'center_spin':
            if entry is None:
                entry = float(row['yaw'])
        elif entry is not None:
            spin_angles.append(abs(math.degrees(float(row['yaw'])-entry)))
            entry = None
        if float(row['v']) < .02:
            continue
        xy = np.array([float(row['x']), float(row['y'])])
        fraction = np.clip(np.sum((xy-a)*delta, axis=1)/lengths**2, 0., 1.)
        distance = np.linalg.norm(xy-a-fraction[:, None]*delta, axis=1)
        i = int(np.argmin(distance))
        tangent = math.atan2(delta[i, 1], delta[i, 0])
        errors.append(abs(math.degrees(math.remainder(tangent-float(row['yaw']), 2*math.pi))))
    result['rolling_heading_error_p95_deg'] = float(np.percentile(errors, 95)) if errors else 0.
    result['spin_angles_deg'] = spin_angles
    # Preserve the original 10 cm effective tracking-error budget, including
    # hard vertices. Report the bounded retarget braking extension separately.
    error_budget = .10
    result['continuous_path_error_budget_m'] = error_budget
    if case.get('expect_hold'):
        result['continuous_pass'] = result['pass']
        return result
    result['continuous_pass'] = bool(result['arrived'] and not result['collision']
        and result['reverse_steps'] == 0 and result['min_clearance'] >= .12
        and result['emergency_stop_cycles'] == 0 and result['solver_failed_cycles'] == 0
        and result['max_unplanned_stall_seconds'] <= 1.5
        and result['max_path_error_without_braking_extension'] <= error_budget
        and result['rms_xy_jerk'] <= .22
        and result['max_travel_heading_error_deg'] <= 1.
        and result['max_center_spin_drift'] < .005)
    config=yaml.safe_load((output/'planner.yaml').read_text())['dual_ackermann']
    result['continuous_pass'] &= bool(
        result['max_steering_rate'] <= config['steering_rate']+1e-6
        and result['max_steering_angle_deg'] <= math.degrees(config['steering_limit'])+1e-6
        and result['max_wheel_speed'] <= config['wheel_speed_limit']+1e-6
        and result['retarget_braking_advance_m'] <= result['retarget_stopping_bound_m']+1e-6)
    if case['name'] in ('hard_90_open', 'hard_90_double', 'open_side'):
        result['continuous_pass'] &= result['spin_maneuvers'] == 0
    return result


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument('--binary', required=True, type=Path)
    p.add_argument('--planner', required=True, type=Path)
    p.add_argument('--snapshot', type=Path, help='Optional full IPC capture; otherwise use the small packaged fixture')
    p.add_argument('--output', required=True, type=Path)
    p.add_argument('--cases', default='ipc_goal_006,ipc_goal_007,hard_90_open,hard_90_double,open_side,open_rear')
    p.add_argument('--timeout', type=float, default=240.)
    p.add_argument('--no-plots', action='store_true')
    p.add_argument('--stage-timing', action='store_true', help='Requires NEUPAN_STAGE_TIMING=ON')
    args = p.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    binary = args.output/'neupan_ros1_sim_backend'
    shutil.copy2(args.binary, binary)
    planner = args.output/'planner.yaml'
    shutil.copy2(args.planner, planner)
    cases = make_cases(args.output)
    if args.snapshot:
        history=json.loads((args.snapshot/'summary.json').read_text())['goals']
        trace=list(csv.DictReader((args.snapshot/'trajectory.csv').open()))
        captured=[]
        for number in (6,7):
            record=history[number-1]
            row=next(r for r in trace if float(r['wall_seconds'])>=record['wall_seconds']
                and r['active']=='True' and r['acknowledged']=='True')
            captured.append(dict(name=f'ipc_goal_{number:03}',start=[float(row[k]) for k in ('x','y','yaw')],
                goal=record['goal'],path=json.loads((args.snapshot/f'goal_{number:03}_path.json').read_text())))
        scenario_template=yaml.safe_load((args.snapshot/'scenario.yaml').read_text())
        map_file=(args.snapshot/'map.yaml').resolve()
    else:
        fixture=json.loads((ROOT/'test/data/dual_rolling_recorded.json').read_text())
        captured=fixture['cases'];scenario_template=fixture['scenario']
        map_file=(args.output/'maps/ipc_recorded_map.yaml').resolve()
        map_file.write_text(yaml.safe_dump(fixture['map'],sort_keys=False))
    for record in captured:
        scenario={**scenario_template,'sensor':mid.sensor_config(),'map_file':str(map_file),
                  'initial_pose':record['start'],'default_goal':record['goal']}
        sp=args.output/'maps'/(record['name']+'_scenario.yaml')
        sp.write_text(yaml.safe_dump(scenario,sort_keys=False))
        cases.append({**record,'scenario':str(sp.resolve())})
    selected = args.cases.split(',')
    cases = [c for name in selected for c in cases if c['name'] == name] if args.cases != 'all' else cases
    if not cases:
        p.error('No selected cases')
    (args.output/'cases.json').write_text(json.dumps(cases, indent=2)+'\n')
    (args.output/'run.json').write_text(json.dumps(dict(vehicle_connected=False,
        binary_sha256=hashlib.sha256(binary.read_bytes()).hexdigest(),
        config_sha256=hashlib.sha256(planner.read_bytes()).hexdigest(),
        source_sha256={str(p.relative_to(ROOT)):hashlib.sha256(p.read_bytes()).hexdigest()
            for p in (Path(__file__).resolve(),ROOT/'scripts/rviz_sim.py',ROOT/'scripts/dual_ackermann_global.py',
                      ROOT/'scripts/dual_ackermann_plant.py',ROOT/'test/validate_dual_ackermann.py')},
        fixture_sha256=hashlib.sha256((ROOT/'test/data/dual_rolling_recorded.json').read_bytes()).hexdigest(),
        cases=args.cases,stage_timing=args.stage_timing), indent=2)+'\n')
    results = []
    for case in cases:
        print('START', case['name'], flush=True)
        try:
            result, world = run_case(binary.resolve(), planner.resolve(), ROOT/'models/fw_mini.bin',
                                     case, args.output, args.timeout, args.stage_timing)
        except ValueError as exc:
            result = dict(case=case['name'], arrived=False, continuous_pass=False, error=str(exc))
            results.append(result)
            (args.output/'summary.json').write_text(json.dumps(results, indent=2)+'\n')
            print(json.dumps(result), flush=True)
            continue
        result = quality(args.output, case, result)
        results.append(result)
        (args.output/'summary.json').write_text(json.dumps(results, indent=2)+'\n')
        if not args.no_plots:
            plot_case(args.output, case, world, result)
        print(json.dumps({k: result[k] for k in ('case','arrived','continuous_pass','seconds',
            'min_clearance','spin_maneuvers','max_unplanned_stall_seconds',
            'max_low_speed_including_turn_seconds','max_path_error','rms_xy_jerk',
            'rolling_heading_error_p95_deg','average_solve_ms')}), flush=True)
    return 0 if all(r['continuous_pass'] for r in results) else 1


if __name__ == '__main__':
    raise SystemExit(main())
