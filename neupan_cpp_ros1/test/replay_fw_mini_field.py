#!/usr/bin/env python3
"""Offline only: score logged inputs, or close the loop against persistent scan returns."""
from collections import Counter
import argparse
import json
import math
import sys
from pathlib import Path

import numpy as np
import yaml

PKG = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(PKG/'scripts'))
from fw_mini_2861 import Backend
from fw_mini_field import FieldSupervisor, body

CONFIG = PKG/'config/fw_mini_2861_field.yaml'
CFG = yaml.safe_load(CONFIG.read_bytes())
LIB = PKG.parent/'runtime/local_runtime'


def step(core, guard, revision, route, pose, motion, pts, stamp, tf_stamp, dt, age, new):
    reroute = guard.prepare(revision,route,pose,motion,pts,stamp,tf_stamp)
    if new:
        core.path(route)
    elif reroute:
        core.path(reroute,pose)
    cmd, held, done, info, plan = core.step(pose,pts,motion,dt,age)
    cmd, held, done = guard.apply(cmd,held,done,info)
    if held and guard.reason:
        core.call("RESET_HISTORY","ACK")
    err = np.linalg.norm(np.asarray(info['planning_pose']) - pose)
    assert err < .000001, (pose,info['planning_pose'])
    assert not (done or held) or np.max(np.abs(cmd)) == 0.
    return cmd, held, done, info


def replay(data, selected):
    frames, points = data['frames'], data['points']
    for idx,start,end,x,y,h,gx,gy,gh,old_arrived in data['routes']:
        if selected and int(idx) not in selected:
            continue
        route = [(x,y,h),(gx,gy,gh)]
        guard = FieldSupervisor(CFG,True)
        history = []
        previous = None
        with Backend(LIB,CONFIG,PKG/'models/fw_mini.bin') as core:
            for _,t,scan,tf,px,py,yaw,v,w,i,j,oldv,oldw,olda in frames[frames[:,0]==idx]:
                dt = t-previous if previous else .1
                pose = np.array([px,py,yaw])
                cmd,held,done,status = step(core,guard,idx,route,pose,(v,w),points[int(i):int(j)],
                                           scan,tf,dt,t-scan,previous is None)
                previous = t
                record = dict(t=t,scan=scan,v=v,oldv=oldv,newv=cmd[0],hold=bool(held),arrive=bool(done),
                              pose=pose.tolist(),goal=[gx,gy],**{k:status[k] for k in
                              ('planning_pose','reason','goal_distance_m','past_goal_m','goal_speed_cap',
                               'proximity_stop','proximity_departure','proximity_departure_reason',
                               'proximity_dip_m','goal_reanchored','goal_retry',
                               'detour_count','detour_reason','detour_offset_m')})
                history.append(record)
                if done:
                    assert record['goal_distance_m'] <= CFG['ipath']['arrive_threshold'] and abs(v)<.01
                    break
        bad = [e for e in history if e['reason']=='goal_missed_hold']
        states = Counter(a['reason'] for a in history)
        print(int(idx),len(history),dict(states),'miss at',round(bad[0]['t']-start,2) if bad else '-',
              'goal_min',min(e['goal_distance_m'] for e in history),'arrive',history[-1]['arrive'],flush=True)
        with open('route_%02d.jsonl'%idx,'w') as out:
            for e in history:
                print(json.dumps(e,allow_nan=False),file=out)



def timeline(data, start, end):
    """Expose a cell only on its fifth observed sweep. Keep the full history as a stress case."""
    st,ts,loc,scans = data['scan_t'],data['tf_t'],data['tf'].T,data['scan']
    angles=-math.pi+np.arange(720)*math.pi/360.
    votes=Counter()
    snapshots=[]
    for i in np.flatnonzero((st>=start-1.) & (st<end)):
        x,y,h=(np.interp(st[i],ts,row) for row in loc)
        r=scans[i]
        mask=(r>=.05)&(r<7.)
        xy=np.column_stack([x+r[mask]*np.cos(angles[mask]+h), y+r[mask]*np.sin(angles[mask]+h)])
        cells=set(map(tuple,np.rint(xy/.035).astype(int)))
        for key in sorted(cells):
            votes[key]+=1
            if votes[key]==5:
                snapshots.append((st[i]-start,*key))
    base=np.asarray(snapshots,dtype=float)
    return base[:,1:]*.035, base[:,0]


def observe(world,pose):
    q = body(world,pose)
    r2 = (q*q).sum(axis=1)
    rays = np.rint(np.arctan2(q[:,1],q[:,0])*360./math.pi).astype(int)%720
    order = np.argsort(r2)
    _,idx = np.unique(rays[order],return_index=True)
    return world[order[idx]]


def trial(name,route,world,duration,limit,seen=None,recording=None,clock_offsets=None):
    from dual_ackermann_hardware import DualHardwareLimiter
    guard=FieldSupervisor(CFG,True)
    drive=DualHardwareLimiter(dict(CFG['robot'],dual_ackermann=CFG['dual_ackermann']))
    pose=np.array(route[0],dtype=float)
    goal=np.array(route[-1][:2],dtype=float)
    positions=[pose.copy() for _ in range(11)]
    applied=[(0.,0.)]*10
    v=w=0.
    trail=[]
    status=Counter()
    minimum=math.inf
    stopped=0
    d=0.
    done=False
    epoch,offset=1.,0.
    switches=[]
    observer=[]
    with Backend(LIB,CONFIG,PKG/'models/fw_mini.bin') as core:
        if recording is not None:
            # Warm the actual planner with the recorded drift, then let it
            # control the simulated chassis. Do not feed later recorded poses.
            data,idx,start,handover=recording
            frames,points=data['frames'],data['points']
            prefix=frames[(frames[:,0]==idx)&(frames[:,1]<=start+handover)]
            if not len(prefix):
                raise ValueError('handover precedes the first planning frame')
            for n,(_,tick,scan,tf,x,y,h,v,w,i,j,oldv,oldw,_) in enumerate(prefix):
                _,_,finished,info=step(core,guard,1,route,np.array([x,y,h]),(v,w),
                    points[int(i):int(j)],scan,tf,tick-prefix[n-1,1] if n else .1,tick-scan,n==0)
                if finished:
                    raise ValueError('handover after arrival')
            epoch=tick+.1
            offset=epoch-start
            if offset-handover>.11 or handover-offset>.25:
                raise ValueError('handover outside recorded segment')
            times=epoch+np.linspace(-.2,0.,11)
            positions=list(np.column_stack([np.interp(times,data['tf_t'],q) for q in data['tf'].T]))
            pose=positions[-1].copy()
            applied=[(v,w)]*10
            drive.control=(oldv,oldw)
            print(name,'handover',round(offset,3),'pose',pose,'feedback',v,w,flush=True)
        all_points=world
        for k in range(int(duration*10)):
            if seen is not None:
                world=all_points[seen<=offset+.1*k]
            # The 50 Hz plant and sensor stamps stay on their own clocks.
            # Perturb only the planner wake-up time, including the scan age.
            t=epoch+.1*k
            late=clock_offsets[k%len(clock_offsets)] if clock_offsets else 0.
            prev=clock_offsets[(k-1)%len(clock_offsets)] if k and clock_offsets else 0.
            dt=.1+late-prev
            pts=observe(world,positions[-11])
            command,held,done,info=step(core,guard,1,route,positions[-3],(v,w),pts,t-.2,t-.04,dt,.2+late,
                                       k==0 and recording is None)
            if clock_offsets:
                observer.append({key:info[key] for key in (
                    'control_interval_s','feedback_grid_samples','steering_estimate_valid',
                    'steering_estimate_held','steering_synced','steering_rolling_sync',
                    'steering_aligning','steering_band')})
                assert abs(info['control_interval_s']-dt)<1e-7
            if info.get('detour_count',0) != (switches[-1][1] if switches else 0):
                switches.append([offset+k*.1, info['detour_count'], info['detour_offset_m'],info['detour_reason']])
            if command[0]>limit:
                command=tuple(c*limit/command[0] for c in command)
            status[info['reason']]+=1
            for i in range(5):
                u=drive.apply(command,0.,.02,emergency=held or done)
                applied.append(u)
                # Interpolate 70/50 ms acceleration/braking and 140 ms steering.
                lag=3 if u[0]>=v else 2
                v=.5*(applied[-1-lag][0]+applied[-2-lag][0])
                w=applied[-8][1] if v>.001 else 0.
                w=np.clip(w,-guard.curvature*v,guard.curvature*v)
                pose += [.02*v*math.cos(pose[2]+.01*w),.02*v*math.sin(pose[2]+.01*w),.02*w]
                d += .02*v
                positions.append(pose.copy())
            gap=np.abs(body(world,pose))-guard.half
            minimum=min(minimum,float(np.min(np.linalg.norm(np.maximum(gap,0.),axis=1))))
            error=float(np.linalg.norm(pose[:2]-goal))
            trail.append([offset+k*.1,*pose,v,w,*command,error,info['reason'],bool(done),bool(held)])
            stopped = stopped+1 if v<.001 else 0
            if (done and stopped>=3) or (guard.reason and stopped>=8) or stopped>=90 or minimum<=0.:
                break
    print(name,'arrived',done,'error %.3f gap %.3f path %.2f speed %.3f'%(error,minimum,d,v),dict(status),flush=True)
    result=dict(trajectory=trail,route=route,min_gap=minimum,detours=switches)
    if observer:
        result['observer']=observer
    Path('closed_'+name+'.json').write_text(json.dumps(result))
    return trail, minimum


def steering_jitter():
    """Run the field planner offline with jitter, including two off-grid ticks."""
    axis=np.arange(-2.,6.,.05)
    walls=np.vstack([np.column_stack([axis,axis*0+y]) for y in (-2.,2.)])
    offsets=[0.,.000988,.000134,.001,.0002,.00065]*3
    offsets[6]=.018
    for side in (-1,1):
        name='jitter_'+('left' if side>0 else 'right')
        route=[(0.,0.,0.),(3.4,side*1.1,side*.2)]
        trail,gap=trial(name,route,walls,20.,.82,clock_offsets=offsets)
        obs=json.loads(Path('closed_'+name+'.json').read_text())['observer']
        assert trail[-1][10] and trail[-1][4]==0 and gap>.12, name
        assert max(r[4] for r in trail)>.5, name
        assert [r['feedback_grid_samples'] for r in obs[:11]]==[5]*6+[0,0]+[5]*3, name
        assert [bool(r['steering_estimate_valid']) for r in obs[:11]]==(
            [False]*2+[True]*4+[False]*4+[True]), name
    for label,hit in [('front',(.345,0.)),('side',(.135,.201))]:
        name='jitter_blocked_'+label
        trail,_=trial(name,[(0.,0.,0.),(1.6,0.,0.)],np.vstack([walls,hit]),10.,.82,
                      clock_offsets=offsets)
        assert all(row[11] and not row[10] and row[6]==0 and row[4]==0 for row in trail), name


def side_departure():
    """Closed loop with fixed returns, not a replay of the measured motion."""
    axis=np.arange(-2.,4.,.05)
    walls=np.vstack([np.column_stack([axis,axis*0+y]) for y in (-2.,2.)])
    cases=[]
    for sign,side in [(1,'left'),(-1,'right')]:
        points=[(.135,sign*.277),(.152,sign*.335)]
        for offset in (0.,-.05,-.15,.15):
            cases.append((side+'_%+dcm'%round(100*offset),points,sign*offset,True))
    cases.extend([('front_block',[(.345,0.)],0.,False),
                  ('side_close',[(.135,.201)],0.,False)])
    failed=[]
    for name,points,y,should_move in cases:
        route=[(0.,0.,0.),(1.65,y,math.atan2(y,1.65))]
        trail,minimum=trial(name,route,np.vstack([walls,points]),20.,.82)
        depart=[row[6] for row in trail if row[9]=='proximity_separating']
        arrived=trail[-1][10]
        if should_move:
            ok=(arrived and minimum>=.08 and depart and max(depart)<=.18001 and
                all(row[11] and row[6]==0 for row in trail[:3]))
        else:
            ok=all(row[11] and not row[10] and row[6]==0 and row[4]==0 for row in trail)
        if not ok:
            failed.append(name)
    if failed:
        raise SystemExit('Unexpected outcomes: '+', '.join(failed))


def closed(data,selected,timed,handover=None):
    wall=np.arange(-4.,5.,.035)
    clear=np.vstack([np.column_stack([wall,wall*0+side]) for side in (-2.,2.)])
    if not selected and not timed:
        for d,limit in [(.6,.12),(1.,.82),(3.5,.82)]:
            trial('open_'+str(d),[(0.,0.,0.),(d,0.,0.)],clear,23.,limit)
        barrier=np.vstack([clear,np.column_stack([np.full(81,1.35),np.linspace(-2,2,81)])])
        trial('front_wall',[(0.,0.,0.),(2.6,0.,0.)],barrier,16.,.82)
    for idx,start,end,x,y,h,gx,gy,gh,old_arrived in data['routes']:
        if int(idx) not in (selected or [1,10,11,12,16,18,19]):
            continue
        world,seen=timeline(data,start,end)
        name=('timed' if timed else 'r')+'%02d'%idx
        warm=None
        if handover is not None:
            warm=(data,idx,start,handover)
            name+='_at_%g'%handover
        trial(name,[(x,y,h),(gx,gy,gh)],world,45.,.82,seen if timed else None,warm)


if __name__ == '__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--steering-jitter',action='store_true',
                        help='test steering observer and obstacle stops with irregular control timestamps')
    parser.add_argument('samples',type=Path,nargs='?')
    parser.add_argument('--side-departure',action='store_true',
                        help='Run stationary side returns and two mandatory holds without a recording')
    parser.add_argument('routes',nargs='*',type=int)
    parser.add_argument('--closed-loop',action='store_true')
    parser.add_argument('--timed',action='store_true')
    parser.add_argument('--handover-s',type=float,help='replay measured frames for N seconds before closing the loop')
    opts=parser.parse_args()
    if opts.steering_jitter:
        if opts.samples or opts.timed or opts.closed_loop or opts.handover_s is not None or opts.side_departure:
            parser.error('--steering-jitter is a standalone test')
        steering_jitter()
        sys.exit(0)
    if opts.side_departure:
        if opts.samples or opts.timed or opts.closed_loop or opts.handover_s is not None:
            parser.error('--side-departure is a standalone test')
        side_departure()
        sys.exit(0)
    if not opts.samples:
        parser.error('samples required except with --side-departure')
    if opts.handover_s is not None and not (opts.closed_loop and opts.timed and opts.routes
            and 0.<opts.handover_s<math.inf):
        parser.error('--handover-s requires --closed-loop --timed, a positive duration and a route ID')
    if opts.closed_loop:
        closed(np.load(opts.samples),opts.routes,opts.timed,opts.handover_s)
    else:
        replay(np.load(opts.samples),opts.routes)
