#!/usr/bin/env python3
"""Recompute speed and event statistics from saved traces, without a simulator."""
import argparse
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path

import numpy as np
import yaml

from audit_speed import audit


def load(path):
    return json.loads(path.read_text())


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def windows(flags):
    for active, indices in itertools.groupby(range(len(flags)), key=lambda i: bool(flags[i])):
        ids = list(indices)
        if active:
            yield ids[0], ids[-1]+1


def total_length(points):
    return sum(math.dist(a, b) for a, b in zip(points, points[1:]))


def near_floor(v, w, wait, dt, floor):
    # Preserve the raw count as well. This secondary statistic describes
    # excursions bounded by two cruising segments, away from a stop/wait.
    below = np.abs(v) < floor
    rolling = []
    for i, j in windows(below):
        if i == 0 or j == len(v) or min(np.abs(v[i:j])) < .01 or any(wait[i:j]):
            continue
        rolling.append((i, j))
    return dict(below_floor_motion_s=round(dt*sum(below & (np.abs(v) >= .01)), 3),
                rolling_dip_s=round(dt*sum(j-i for i, j in rolling), 3),
                rolling_min=min((min(v[i:j]) for i, j in rolling), default=None),
                rolling_max_yaw_rate=max((max(abs(w[i:j])) for i, j in rolling), default=None))


def audit_case(root, r, static, group, cfg_hash):
    name = r['case']
    trial = name if static or 'kind' in r else name+'_'+str(r['seed'])
    if static:
        trace = root/(name+'.csv')
        path = load(root/(name+'_path.json'))
        cfg = root/'planner.yaml'
    else:
        trace = root/trial/'trace.csv'
        path = load(root/trial/'scene.json')['path']
        cfg = root/trial/'planner.yaml'
    if not trace.exists() or digest(cfg) != cfg_hash:
        raise ValueError('Trace or profile mismatch for '+trial)
    config = yaml.safe_load(cfg.read_text())
    dt = config.get('control_period', config['step_time'])
    with trace.open() as f:
        rows = list(csv.DictReader(f))
    def array(k):
        return np.array([float(x[k]) for x in rows])
    x, y, v, w = map(array, ('x', 'y', 'v', 'w'))
    gaps = array('clearance' if static else 'gap')
    if not static and abs(min(gaps)-r['gap'])>1e-5:
        raise ValueError('Minimum gap mismatch for '+trial)
    ms = array('solve_ms' if static else 'ms')
    motion = np.diff(v)/dt
    jerk = np.diff(motion)/dt
    before_motion_speed = None
    if static:
        wait = np.array([x['phase']=='await_rotation_clearance' for x in rows])
        stops = (np.abs(v)<.01) & (array('goal_distance')>.2)
        stops[:next((i for i, value in enumerate(v) if value>=.1),len(v))]=False
        durations = [(j-i)*dt for i,j in windows(stops)]
        passed, qp = r['continuous_pass'], r['solver_failed_cycles']
        recoveries = []
        stopped, count, longest = sum(durations), len(durations), max(durations,default=0)
        stall = r['max_unplanned_stall_seconds']
        offset = r['max_path_error_without_braking_extension']
        false_before = r.get('false_motion_frames')
        tracks = false_before
    else:
        wait = array('wait')>0
        passed, qp = r['passed'], r['qp_fail']
        if 'kind' in r:
            recoveries, stall, offset = r['recovery'], r['stall'], r['max_offset']
            first = next((i for i, row in enumerate(rows) if int(row['truth_motion'])),len(rows))
            # The simulator flags truth_motion only above 0.01 m/s. For
            # slow starts also count detections before any displacement.
            before_motion_speed = int(sum(array('tracked')[:first]>0))
            start = json.loads(rows[0]['actors'])
            changed = next((i for i,row in enumerate(rows)
                            if any(math.dist(p,q)>1.e-8 for p,q in
                                   zip(start,json.loads(row['actors'])))),len(rows))
            false_before = int(sum(array('tracked')[:min(first,changed)]>0))
        else:
            r = audit(trace.parent)['stats']
            recoveries = [e['recovery'] for e in r['releases']]
            stall, offset = r['unreasoned_s'], r['offset']
            false_before = r['tracks'] if not load(trace.parent/'scene.json')['actors'] else None
        stopped, count, longest = r['stop_s'], r['stop_count'], r['longest_stop']
        tracks = r['tracks']
    ratio = None if static and (root/(name+'_replanned_path.json')).exists() else (
        total_length(list(zip(x,y)))/max(1e-9,total_length(path)))
    rates = w[abs(w)>.05]
    info=dict(group=group, trial=trial, passed=bool(passed), arrived=r['arrived'],
              hold=r.get('hold_expected',False), collision=r['collision'], clearance=r.get('min_clearance', r.get('gap')),
              seconds=r.get('seconds', r.get('time')), stop_count=count, stop_s=stopped, longest_stop_s=longest,
              wait_s=dt*sum(wait), stall_s=stall, recovery_s=recoveries, offset_m=offset, path_ratio=ratio,
              p99_ms=np.percentile(ms,99), max_ms=max(ms), qp_fail=qp, hard=r.get('hard', r.get('emergency_stop_cycles')),
              peak_v=max(v), fast_s=dt*sum(v>=.5), peak_acc=max(motion,default=0),
              peak_brake=-min(motion,default=0), peak_abs_jerk=max(abs(jerk),default=0),
              rms_jerk=math.sqrt(float(np.mean(jerk**2))) if len(jerk) else 0.,
              yaw_sign_changes=int(sum(rates[1:]*rates[:-1]<0)),
              tracks=tracks, pre_motion_tracks=false_before, before_speed_threshold=before_motion_speed,
              motion_frames=r.get('truth_motion'),
              occupied_s=r.get('occupied_s'), clock_advance_s=r.get('clock_advance'),
              **near_floor(v,w,wait,dt,config['local_avoidance']['min_cruise_speed']))
    return {k:round(float(z),6) if isinstance(z,(float,np.number)) else z for k,z in info.items()}


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('folders', nargs='+', type=Path)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--full',action='store_true',help='Require 147 exact, 117 aligned, 60 speed and 32 static runs')
    args=p.parse_args()
    versions=set()
    records={}
    replay_root=Path(__file__).resolve().parents[2]/'docs/validation/replays_147'
    for root in args.folders:
        static=(root/'cases.json').exists()
        meta=load(root/('run.json' if static else 'versions.json'))
        sig=(meta['binary_sha256'],meta['config_sha256']) if static else (meta['binary'],meta['config'])
        versions.add(sig)
        for r in load(root/'summary.json'):
            group='static' if static else ('speed' if 'kind' not in r else 'aligned' if meta['aligned'] else 'original')
            entry=audit_case(root,r,static,group,sig[1])
            key=(group,entry['trial'])
            if key in records:
                raise ValueError('Duplicate trial '+str(key))
            records[key]=entry
    if len(versions)!=1:
        raise ValueError('Cannot mix binaries/configurations')
    if args.full:
        original={p.name for p in replay_root.iterdir() if (p/'replay.html').is_file()}
        aligned={name for name in original if name.startswith(('B_', 'C_', 'D_'))}
        for group, expected in [('original',original),('aligned',aligned)]:
            found={name for g,name in records if g==group}
            if expected!=found:
                raise ValueError('Fixture list differs in '+group)
        for group,n in [('original',147),('aligned',117),('static',32),('speed',60)]:
            if sum(g==group for g,name in records)!=n:
                raise ValueError('Incomplete group '+group)
    args.output.mkdir(exist_ok=True,parents=True)
    with (args.output/'metrics.csv').open('w', encoding='utf-8-sig', newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=list(next(iter(records.values()))))
        writer.writeheader()
        writer.writerows(records.values())
    (args.output/'metrics.json').write_text(json.dumps(list(records.values()),indent=2,allow_nan=False))
    print(len(records), 'unique traces', next(iter(versions)))


if __name__=='__main__':
    main()
