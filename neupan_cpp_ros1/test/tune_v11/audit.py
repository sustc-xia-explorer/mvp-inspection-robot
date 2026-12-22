#!/usr/bin/env python3
"""Audit immutable validation results and emit unrounded per-case metrics.

The original validators remain authoritative for their own pass flags.
Extra diagnostics (all phases, all PAN iterations, truly stopped subset,
real-time scheduling and complete trajectories) are reported separately.
"""
import os
for key in ('OPENBLAS_NUM_THREADS','OMP_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS'):
    os.environ[key]='1'
import argparse
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path

import numpy as np
from evidence import (E, OUT, COUNTS, config, geometry, group, load, table, traces, positions, recoveries, lane_rows)

def export(dest, rows):
    keys=list(dict.fromkeys(k for row in rows for k in row))
    with dest.open('w',newline='',encoding='utf-8-sig') as f:
        out=csv.DictWriter(f,fieldnames=keys)
        out.writeheader()
        out.writerows(rows)

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def spans(flags):
    return [round(.1*sum(1 for _ in g),2) for k,g in itertools.groupby(flags) if k]

def percent(data,p=90):
    return float(np.percentile(data,p)) if len(data) else None

def project(path,points):
    path=np.array(path)[:,:2]
    vec=np.diff(path,axis=0)
    length=np.linalg.norm(vec,axis=1)
    good=length>1.e-9
    vec=vec[good]
    start=path[:-1][good]
    length=length[good]
    rel=points[:,None,:]-start[None,:,:]
    dot=(rel*vec).sum(axis=2)
    t=np.clip(dot/(length**2),0.,1.)
    residual=np.linalg.norm(rel-t[:,:,None]*vec,axis=2)
    i=residual.argmin(axis=1)
    return residual.min(axis=1),np.r_[0.,length.cumsum()][i]+t[np.arange(len(i)),i]*length[i],length.sum()

def route(scene,rows):
    points=np.array([[float(x['x']),float(x['y'])] for x in rows])
    if scene.get('next'):
        cut=int(round(scene['switch']/.1))
        e0,s0,_=project(scene['path'],points[:cut])
        e1,_,after=project(scene['next'],points[cut:])
        err,length=np.r_[e0,e1],s0[-1]+after
    else:
        err,_,length=project(scene['path'],points)
    if 'start' in scene:
        points=np.vstack((np.array(scene['start'][:2]),points))
    travelled=np.linalg.norm(np.diff(points,axis=0),axis=1).sum()
    return float(travelled),float(travelled/length),float(err.max())

def measure_timing(timing,static):
    labels=['solve_ms' if static else 'ms','flow_ms','dune_ms','nrmp_ms','osqp_ms']
    return np.asarray([[float(r[k]) for k in labels] for r in timing])

def timings(data):
    values={}
    for k,v in zip(('frame','flow','dune','nrmp','osqp'),data.T):
        values.update({k+'_mean_ms':float(v.mean()),k+'_p99_ms':percent(v,99),k+'_max_ms':float(v.max())})
    values['frame_over_100ms']=int((data[:,0]>100).sum())
    return values

def schedule(file):
    rows=table(file)
    actual=np.array([float(row['start_s']) for row in rows])
    assert np.all(np.diff(actual)>0.)
    dt=np.diff(actual)*1000
    active=np.array([float(row['previous_active_ms']) for row in rows[1:]])
    late=np.array([float(row['late_ms']) for row in rows])
    rpc=np.array([float(row['rpc_ms']) for row in rows])
    return dict(case=file.parent.name,steps=len(rows),intervals=len(dt),
        observed_hz=float(1000/dt.mean()),p99_interval_ms=percent(dt,99),max_interval_ms=float(dt.max()),
        max_start_late_ms=float(late.max()),rpc_p99_ms=percent(rpc,99),rpc_max_ms=float(rpc.max()),
        p99_work_ms=percent(active,99),max_work_ms=float(active.max()),
        missed_deadlines=int((late[:-1]+active>100.).sum()))

def direction_changes(rate):
    # Supplemental diagnostic only. Ignore small numerical sign changes.
    # Count a pair of observed opposite steering commands less than one
    # second apart, then mark a second reversal inside that same second.
    last=0
    active=-11
    swap=-11
    switches=oscillations=0
    for i,v in enumerate(rate):
        if abs(v)<.05:
            continue
        sign=1 if v>0. else -1
        if last!=sign and i-active<=10:
            switches+=1
            if i-swap<=10:
                oscillations+=1
            swap=i
        active=i
        last=sign
    return switches,oscillations

def strict_static_flags(r,config):
    if r['hold_expected']:
        return [] if r['continuous_pass'] else ['protect']
    d=config['dual_ackermann']
    checks=dict(arrival=r['arrived'],collision=not r['collision'],reverse=r['reverse_steps']==0,
        clearance=r['min_clearance']>=.12,emergency=r['emergency_stop_cycles']==0,qp=r['solver_failed_cycles']==0,
        stall=r['max_unplanned_stall_seconds']<=1.5,path=r['max_path_error_without_braking_extension']<=.10,
        jerk=r['rms_xy_jerk']<=.22,heading=r['max_travel_heading_error_deg']<=1.,
        drift=r['max_center_spin_drift']<.005,steering_rate=r['max_steering_rate']<=d['steering_rate']+1.e-6,
        steering=r['max_steering_angle_deg']<=math.degrees(d['steering_limit'])+1.e-6,
        wheel=r['max_wheel_speed']<=d['wheel_speed_limit']+1.e-6,
        retarget=r['retarget_braking_advance_m']<=r['retarget_stopping_bound_m']+1.e-6,
        rolling=r['case'] not in ('hard_90_open','hard_90_double','open_side') or r['spin_maneuvers']==0)
    assert all(checks.values())==r['continuous_pass'],r['case']
    return [label for label,ok in checks.items() if not ok]

def measure(d, item, device, suite):
    static=suite=='static'
    derived=[]
    virtual=None
    casename=item['case' if static else 'name']
    ident=dict(device=device,suite=suite,name=casename,kind=item.get('kind', item['case']),seed=item.get('seed'))
    rows,tm=traces(d,item)
    data=measure_timing(tm,static)
    obj=geometry(d,item)
    travel,ratio,cross=route(obj,rows)
    ctl=config(d)
    assert len(rows) and len(rows)==round(item['seconds' if static else 'time']*10)
    v=np.asarray([float(a['v']) for a in rows])
    w=np.asarray([float(a['w']) for a in rows])
    a=np.diff(v)/.1
    jerk=np.diff(a)/.1
    yaw_switches,swings=direction_changes(w)
    i_approx=int(np.argmin([float(r['clearance' if static else 'gap']) for r in rows]))
    assert np.isfinite(v).all() and np.isfinite(w).all() and np.isfinite(data).all()
    goal=np.array([float(x['goal_distance' if static else 'goal']) for x in rows])
    first=next((i for i,x in enumerate(v) if x>=.1),len(rows))
    stopped=(np.arange(len(v))>=first)&(abs(v)<.01)&(goal>.2)
    stop_times=spans(stopped)
    waits=[int(row.get('wait',0)) for row in rows]
    wait_times=spans(waits)
    # Preserve a literal independent low-speed screen, including intentional
    # centre spins, wheel alignment, goal dwell and protection holds.
    raw_zero=spans(abs(v[i])<.01 and int(row['solved']) and not waits[i]
                   for i,row in enumerate(tm))
    stationary=[abs(v[i])<.01 and goal[i]>.2 and int(row['solved']) and not waits[i]
                for i,row in enumerate(tm)]
    silent=[flag and (not static or (rows[i]['phase']=='forward' and not int(rows[i]['steering_alignment'])))
            for i,flag in enumerate(stationary)]
    gate=max(spans(stationary),default=0.)
    # Retain the original metric and independently look all the way into
    # the goal region. Old F04 sometimes stranded the robot at 11-16 cm.
    forward=[not waits[i] and int(r['solved']) and
             not int(rows[i]['arrived' if static else 'arrive']) and
             (not static or (rows[i]['phase']=='forward' and not int(rows[i]['steering_alignment'])))
             for i,r in enumerate(tm)]
    zero_command=max(spans([ok and abs(float(r['command_v' if static else 'request']))<.01
                           for ok,r in zip(forward,rows)]),default=0.)
    zero_actual=max(spans([ok and abs(speed)<.01 for ok,speed in zip(forward,v)]),default=0.)
    if static:
        gap=item['min_clearance']
        quality=item['continuous_pass']
        faults=strict_static_flags(item,ctl)
        pan_fail=sum(s[-1]!=1 for r in rows for s in json.loads(r['pan_stages']))
        assert pan_fail==item['pan_not_solved']
        qp=item['solver_failed_cycles']
        hold=item['hold_expected']
        functional=bool(quality) if hold else item['arrived'] and gap>0.
        error=item['max_path_error_without_braking_extension']
        offset=item['max_path_error']
        primary_jerk=item['rms_xy_jerk']
        events=[]
    else:
        gap=min(float(r['gap']) for r in rows)
        assert abs(gap-item['gap_exact'])<1e-7
        qp=sum(int(row['qp_fail']) for row in rows)
        assert qp==item['qp_fail']
        pan_fail=sum(int(t['pan_fail']) for t in tm)
        assert pan_fail==item['pan_fail']
        hold=False
        functional=item['arrived'] and gap>0. and item['time']<=135.
        quality=item['passed']
        faults=[]
        if not item['arrived']:faults.append('arrival')
        if gap<=0.:faults.append('collision')
        if gap<ctl['collision_threshold']:faults.append('clearance')
        if qp:faults.append('qp')
        assert quality==bool(functional and gap>=ctl['collision_threshold'] and qp==0),casename
        error=None
        offset=item.get('max_offset',cross)
        primary_jerk=item['rms_jerk']
        events=recoveries(rows,stopped) if 'occupied' in rows[0] else []
        assert [e['recovery_s'] for e in events]==item.get('recovery',[]),casename
        if 'occupied' not in rows[0]:
            virtual=lane_rows(obj,positions(obj,item,rows),rows,ctl)
            derived=recoveries(virtual,stopped)
            for event in derived:
                tick=round(event['clear_s']*10)
                event['exit']=virtual[tick]['exit']
        assert abs(gate-item['unplanned_all_phases'])<1e-6
        assert abs(sum(stop_times)-item['stop_s'])<1e-5,casename
    assert item['collision']==(gap<=0.),casename
    info=dict(**ident,hold=hold,arrived=item['arrived'],collision=item['collision'],
        functional=bool(functional),strict=bool(quality),strict_failures=','.join(faults),
        min_gap_m=gap,high_risk=gap<.03,duration_s=item['seconds' if static else 'time'],
        distance_m=travel,length_ratio=None if hold else ratio,effective_error_m=error,max_offset_m=offset,
        stop_count=len(stop_times),stops_s=round(sum(stop_times),2),longest_stop_s=max(stop_times,default=0.),
        wait_s=round(sum(wait_times),2),longest_wait_s=max(wait_times,default=0.),
        recovery_s=json.dumps([e['recovery_s'] for e in events]),
        derived_recovery_s=None if virtual is None else json.dumps([e['recovery_s'] for e in derived]),
        derived_occupied_s=None if virtual is None else sum(r['occupied'] for r in virtual)/10,
        unplanned_s=item['max_unplanned_stall_seconds' if static else 'unplanned_all_phases'],
        silent_s=max(spans(silent),default=0.),solved_zero_all_phases_s=gate,
        solved_zero_unfiltered_s=max(raw_zero,default=0.),
        solved_zero_unfiltered_periods=sum(x>=5. for x in raw_zero),
        solved_zero_command_including_goal_s=zero_command,solved_zero_actual_including_goal_s=zero_actual,
        stall_5s=bool((max(spans(silent),default=0.) if static else gate)>=5. and not hold),
        emergency=item['emergency_stop_cycles' if static else 'hard'],qp_failed_frames=qp,
        pan_unsolved=pan_fail,steps=len(rows),pan_iterations=sum(int(t['iterations' if static else 'pan']) for t in tm),
        mean_v=float(v.mean()),peak_v=float(v.max()),above_05_s=round(float((v>.5).sum()*.1),2),
        jerk_rms=primary_jerk,jerk_type='xy' if static else 'linear',
        peak_accel=float(a.max()),peak_decel=float(-a.min()),peak_abs_linear_jerk=float(abs(jerk).max()),
        max_xy_jerk=item.get('max_xy_jerk'),spins=item.get('spin_maneuvers'),
        peak_w=float(abs(w).max()),yaw_switches=yaw_switches,yaw_repeated_switches=swings,
        reverse_steps=int((v<-.001).sum()),min_sample_s=float(rows[i_approx]['t']),
        target_error_m=item.get('goal_error',float(goal[-1])),
        retarget_advance_m=item.get('retarget_braking_advance_m'),
        retarget_bound_m=item.get('retarget_stopping_bound_m'),
        yaw_travel_rad=float(np.abs(np.diff(np.unwrap([float(x['yaw']) for x in rows]))).sum()),
        hard_jerk_recovery_frames=item.get('jerk_boundary_recovery_cycles'),
        stationary_false_motion=item['false_motion_frames'] if static else (item['tracks'] if item.get('static') else None),
        truth_motion_frames=item.get('truth_motion'),occupied_s=item.get('occupied_s'),
        **timings(data),log=str((d/(casename+'.csv') if static else d/casename/'trace.csv').relative_to(E))
        if E in d.parents else str(d/(casename+'.csv') if static else d/casename/'trace.csv'))
    return (info, [{**ident,**e} for e in events],data,
            [{**ident,**e} for e in derived])

def aggregate(rows, events, times):
    assert len(rows)
    def total(field):
        return sum(row[field] or 0 for row in rows)
    def maximum(field):
        return max(row[field] for row in rows)
    nav=[r for r in rows if not r['hold']]
    recovered=[e['recovery_s'] for e in events if e['recovery_s'] is not None]
    from_stop=[e['recovery_s'] for e in events if e['stopped_during'] and e['recovery_s'] is not None]
    still=[e['recovery_s'] for e in events if e['stopped_at_clear'] and e['recovery_s'] is not None]
    report=dict(count=len(rows),nav=len(nav),hold=total('hold'),arrived=total('arrived'),
        functional=total('functional'),strict=total('strict'),collision=total('collision'),high_risk=total('high_risk'),
        min_gap_m=min(x['min_gap_m'] for x in rows),min_nav_gap_m=min(x['min_gap_m'] for x in nav),
        closest=min(rows,key=lambda x:x['min_gap_m'])['name'],
        qp_fail=total('qp_failed_frames'),pan_fail=total('pan_unsolved'),hard=total('emergency'),
        reverse_steps=total('reverse_steps'),yaw_repeated_switches=total('yaw_repeated_switches'),
        steps=total('steps'),iterations=total('pan_iterations'),false_motion=total('stationary_false_motion'),
        peak_v=maximum('peak_v'),above_05_s=round(total('above_05_s'),2),
        max_offset_m=maximum('max_offset_m'),stall_count=total('stall_5s'),max_silent_s=maximum('silent_s'),
        max_stall_s=maximum('unplanned_s'),max_stopped_s=maximum('longest_stop_s'),
        raw_zero_cases=sum(x['solved_zero_unfiltered_s']>=5 for x in rows),
        raw_zero_periods=total('solved_zero_unfiltered_periods'),
        zero_command_cases_including_goal=sum(x['solved_zero_command_including_goal_s']>=5 for x in nav),
        zero_actual_cases_including_goal=sum(x['solved_zero_actual_including_goal_s']>=5 for x in nav),
        longest_zero_command_including_goal=max(x['solved_zero_command_including_goal_s'] for x in nav),
        longest_zero_actual_including_goal=max(x['solved_zero_actual_including_goal_s'] for x in nav),
        max_wait_s=maximum('longest_wait_s'),stopped=sum(x['stops_s']>0 for x in nav),
        mean_jerk=float(np.mean([x['jerk_rms'] for x in nav])),
        moving=sum(bool(x['truth_motion_frames']) for x in rows) if rows[0]['truth_motion_frames'] is not None else None,
        occupied=sum(bool(x['occupied_s']) for x in rows) if rows[0]['occupied_s'] is not None else None,
        events=len(events),
        not_recovered=len(events)-len(recovered),p90_recovery_s=percent(recovered),
        max_recovery_s=max(recovered,default=None),stopped_events=len(from_stop),
        stopped_p90_s=percent(from_stop),stopped_max_s=max(from_stop,default=None),
        stopped_at_clear=len(still),still_p90_s=percent(still),still_max_s=max(still,default=None),
        **timings(np.vstack(times)))
    if nav[0]['suite']=='static':
        errors=[r['effective_error_m'] for r in nav]
        report.update(max_effective_m=max(errors),mean_effective_m=float(np.mean(errors)),
            over10=sum(e>.10 for e in errors),over22=sum(r['jerk_rms']>.22 for r in nav),
            violation_counts={k:sum(k in r['strict_failures'].split(',') for r in nav)
                              for k in sorted({q for r in nav for q in r['strict_failures'].split(',') if q})})
    return report

def audit(device,root,suites,folder):
    all_cases=[]
    all_events=[]
    all_derived=[]
    timings_by_group={}
    paced=[]
    combined=[]
    frozen={}
    for suite in suites:
        d,items=group(root,suite)
        static=suite=='static'
        versions=load(d/('run.json' if static else 'versions.json'))
        assert versions['vehicle_connected'] is False
        sensor=versions.get('sensor_model')
        assert sensor==frozen.setdefault('sensor_model',sensor), 'mixed calibration snapshots'
        if sensor:
            assert sensor['sensor']['model']=='Livox-Mid-360S'
            assert not sensor['ground_truth_pose_for_control'] and not sensor['ultrasound']
            assert sensor['profile']['scan_age_s']>0
        assert versions['workers']==1 or device!='ipc'
        for key,file in [('binary',d/'neupan_ros1_sim_backend'),('config',d/'planner.yaml')]:
            expected=versions[key+('_sha256' if static else '')]
            assert digest(file)==expected==frozen.setdefault(key,expected), (d,key)
        if not static:
            assert versions['names']==[x['name'] for x in items]
            assert versions['ideal_chassis']==('lag' not in suite)
            # In archived runs the fixed delay was two 100 ms ticks.
            # A calibrated run must use the recorded age, without a CLI override.
            assert versions['delay']==(None if sensor else 2)
            if sensor:
                for item in items:
                    case=d/item['name']
                    assert load(case/'sensor_model.json')==sensor
                    if 'scan_delay_s' in item:
                        assert math.isclose(item['scan_delay_s'],sensor['profile']['scan_age_s'],abs_tol=1e-6)
            assert not versions['trace']
            assert versions['paced']==(suite=='paced')
            for key,val in versions['files'].items():
                assert val==frozen.setdefault(key,val),(suite,key)
            if suite in ('matched','lag','aligned','original','paced'):
                for x in items:
                    p=d/x['name']
                    assert digest(p/('scenario_'+x['name']+'.yaml'))==x['source']
                    maps=[f for f in p.glob('*.yaml') if f.name not in ('planner.yaml','effective_scenario.yaml') and not f.name.startswith('scenario_')]
                    assert len(maps)==1 and digest(maps[0])==x['map'],p
                    assert digest(p/'planner.yaml')==frozen['config']
                    if suite in ('matched','lag','paced'):
                        assert (p/'clocks.json').exists()
        records,events,cycles=[],[],[]
        for item in items:
            info,recover,data,derived=measure(d,item,device,suite)
            all_derived.extend(derived)
            records.append(info)
            events.extend(recover)
            cycles.append(data)
            if suite=='paced':
                paced.append(schedule(d/item['name']/'wall_clock.csv'))
        summary=aggregate(records,events,cycles)
        timings_by_group[suite]=summary
        print(device,suite,summary['strict'],len(records),summary['qp_fail'],summary['pan_fail'],
              round(summary['frame_p99_ms'],2),round(summary['frame_max_ms'],2),flush=True)
        if suite!='paced':
            combined.extend(cycles)
        all_cases.extend(records)
        all_events.extend(events)
    output=dict(device=device,inputs=frozen,suites=timings_by_group,
                overall=timings(np.vstack(combined)),paced=paced)
    export(folder/(device+'_cases.csv'),all_cases)
    export(folder/(device+'_recovery.csv'),all_events)
    if all_derived:
        export(folder/(device+'_derived_recovery.csv'),all_derived)
    if paced:
        export(folder/(device+'_paced.csv'),paced)
    (folder/(device+'_summary.json')).write_text(json.dumps(output,indent=2,allow_nan=False)+'\n')
    return output

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('device', choices=('local','ipc','baseline','previous'))
    p.add_argument('root', type=Path)
    p.add_argument('--out', type=Path, default=OUT)
    p.add_argument('--suites', default=None)
    args=p.parse_args()
    suites=args.suites.split(',') if args.suites else (['static','matched'] if args.device=='baseline' else list(COUNTS))
    args.out.mkdir(exist_ok=True,parents=True)
    audit(args.device,args.root.resolve(),suites,args.out)

if __name__=='__main__':
    main()
