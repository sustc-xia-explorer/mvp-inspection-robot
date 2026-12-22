#!/usr/bin/env python3
"""Re-run the named replay corpus in the original World with measured-motion feedback.

Original uses the unmodified fixture clock. Aligned advances only the pedestrian
clock by an explicitly recorded amount. Neither state nor clock reaches the planner.
"""
import argparse
import csv
import hashlib
import itertools
import json
import math
from pathlib import Path
import shutil
import time
import numpy as np
import yaml

from validate_live_avoidance import PACKAGE, Probe, PlanarPlant
from rviz_sim import World
import fw_mini_sim_sensor as mid
from simulation_test import path_error

ROOT = PACKAGE.parent / 'docs/validation'


def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()


def corpus():
    files={}
    for folder in ('fixtures_p15_v5','fixtures_v5_20261214'):
        for p in (ROOT/folder).glob('scenario_*.yaml'):
            name=p.stem[len('scenario_'):]
            if name in files:
                raise ValueError('duplicate fixture '+name)
            files[name]=p
    names=sorted(p.name for p in (ROOT/'replays_147').iterdir() if (p/'replay.html').is_file())
    if len(names)!=147 or not set(names)<=set(files):
        raise RuntimeError('Missing historical fixture or replay')
    return {k:files[k] for k in names}


def phase_advance(s,c):
    # Advance the original timeline, never compress individual motions or
    # increase speed. Reactive participants still respond to the actual car.
    meta=s['test_metadata']
    if meta['kind'].startswith('v5_') or meta['kind']=='static':
        return 0.
    x=meta.get('dynamic_station_x',meta.get('station_x',0.))
    d=x-s['initial_pose'][0]-meta.get('meeting_lead_m',.6)
    return max(0.,d/meta['nominal_speed_mps']-d/c['ref_speed']-
               c['ref_speed']/(2*c['robot']['max_acce'][0])-c['dual_ackermann']['reaction_time'])


def stationary(o):
    return 'keyframes' in o and len({tuple(k[1:]) for k in o['keyframes']})==1


def run(args,name,source,folder):
    world=World(source,args.config)
    s,c=world.config,world.planner
    dt=c.get('control_period', c['step_time'])
    assert dt==.1 and s['update_rate']==50.
    pose=tuple(s['initial_pose'])
    path=world.route(pose,s['default_goal'])
    objects=s['dynamic_obstacles']['objects']
    moving=[i for i,o in enumerate(objects) if not stationary(o)]
    offset=phase_advance(s,c) if args.aligned else 0.
    plant=PlanarPlant(world.robot)
    motion=pending=(0.,0.)
    sensor=mid.Sensor(c,world.dynamic.seed,args.delay)
    rows=[]
    folder.mkdir(parents=True)
    mid.save_metadata(folder)
    (folder/"effective_scenario.yaml").write_text(yaml.safe_dump(s,sort_keys=False))
    for p in (args.config,source,world.map_file):
        shutil.copyfile(p,folder/('planner.yaml' if p==args.config else p.name))
    scene=dict(sensor=mid.sensor_config(),laser_lag_ticks=sensor.age/dt,body=[world.robot['length'],world.robot['width']],path=path,
               walls=world.scene['walls'],static=world.scene['circles'],
               actors=[dict(radius=o['radius'],stationary=stationary(o),name=o['name']) for o in objects])
    (folder/'scene.json').write_text(json.dumps(scene))
    probe=Probe(args.config,PACKAGE/'models/fw_mini.bin',folder,path)
    arrived=False
    begin=time.monotonic()
    try:
        for i in range(int(135/dt)):
            t=i*dt
            def update(now):
                world.set_dynamic_time(offset+now,dict(x=pose[0],y=pose[1],yaw=pose[2],v=motion[0],t=now))
            update(t)
            frame=world.observe(sensor,pose,motion,dt)
            if c.get('pan',{}).get('compensate_scan_age'):
                if probe.call(f'SCAN_AGE {frame.age}\n')!='ACK':
                    raise RuntimeError('Failed to set scan latency')
            result=probe.step(frame.pose,motion,frame.points,dt)
            status=json.loads(probe.call('STATUS\n'))
            xy=[d.position for d in world.dynamic.discs]
            moving_now=any(math.hypot(*world.dynamic.discs[j].velocity)>.01 for j in moving)
            occupied=any(xy[j][0]>=pose[0]-world.robot['length']/2 and
                         xy[j][0]<=pose[0]+3. and
                         abs(xy[j][1])<=world.robot['width']/2+objects[j]['radius']+c['collision_threshold']
                         for j in moving)
            r=dict(t=round(t,3),x=pose[0],y=pose[1],yaw=pose[2],v=motion[0],w=motion[1],
                   **frame.diagnostics(),request=result[0],goal=math.dist(pose[:2],path[-1]),arrive=int(result[4]),
                   hard=int(result[3]),qp_fail=int(not result[2] and result[13]!=-1),
                   ms=result[6],reason=status['reason'],wait=int(result[16]),
                   tracked=status['dynamic_tracks'],observing=int(status['observing']),
                   bypass=int(status['bypassing']),oncoming=int(status['oncoming']),
                   gap=world.clearance(pose),truth_motion=int(moving_now),occupied=int(occupied),
                   actors=json.dumps(xy,separators=(',',':')))
            if args.ideal_chassis:
                motion=tuple(result[:2])
                r.update(v=motion[0], w=motion[1])
            for j in range(5):
                if not args.ideal_chassis:
                    motion=plant.apply(pending,pose[2],dt/5)
                pose=plant.integrate(pose,motion,dt/5)
                update(t+(j+1)*dt/5)
                r['gap']=min(r['gap'],world.clearance(pose))
            pending=tuple(result[:2])
            rows.append(r)
            arrived=bool(result[4]) and math.dist(pose[:2],path[-1])<.12 and abs(motion[0])<.01
            if r['gap']<=0 or arrived:break
    finally:
        probe.close()
        if rows:
            with (folder/'trace.csv').open('w') as stream:
                w=csv.DictWriter(stream,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    (folder/'events.json').write_text(json.dumps(world.dynamic.events,indent=2))
    v=np.array([r['v'] for r in rows])
    first=next((i for i,r in enumerate(rows) if r['v']>=.1),len(rows))
    stopped=[i>=first and r['v']<.01 and r['goal']>.2 for i,r in enumerate(rows)]
    def spans(flags):
        return [round(dt*len(list(g)),3) for ok,g in itertools.groupby(flags) if ok]
    stops=spans(stopped)
    stalls=spans([f and not r['wait'] and not r['qp_fail'] for f,r in zip(stopped,rows)])
    rec=[]
    for i in range(1,len(rows)):
        if rows[i-1]['occupied'] and not rows[i]['occupied']:
            delay=next((r['t']-rows[i]['t'] for r in rows[i:] if
                        r['v']>=.05 and math.cos(r['yaw'])>=math.cos(math.radians(10))),None)
            rec.append(None if delay is None else round(delay,3))
    gap=min(r['gap'] for r in rows)
    qp=sum(r['qp_fail'] for r in rows)
    elapsed=round(len(rows)*dt,3)
    static=not moving
    success=arrived and elapsed<=135. and gap>0.
    data=dict(case=name,kind=s['test_metadata']['kind'],seed=s['test_metadata']['seed'],
              clock_advance=round(offset,5),wall_seconds=round(time.monotonic()-begin,2),
              success=success,passed=success and gap>=c['collision_threshold'] and not qp,
              arrived=arrived,collision=gap<=0,gap=round(gap,5),time=elapsed,
              stop_count=len(stops),stop_s=round(sum(stops),2),longest_stop=max(stops,default=0),
              stall=max(stalls,default=0),recovery=rec,wait_s=round(dt*sum(r['wait'] for r in rows),3),
              peak=round(float(max(v)),4),fast_s=round(dt*float(sum(v>=.5)),3),
              peak_acc=round(float(max(np.diff(v)/dt)),4),peak_brake=round(float(-min(np.diff(v)/dt)),4),
              rms_jerk=round(float(np.sqrt(np.mean((np.diff(v,n=2)/dt**2)**2))),4),
              tracks=sum(r['tracked']>0 for r in rows),static=static,
              truth_motion=sum(r['truth_motion'] for r in rows),occupied_s=round(dt*sum(r['occupied'] for r in rows),2),
              max_offset=round(max(path_error((r['x'],r['y']),path) for r in rows),4),
              p99=round(float(np.percentile([r['ms'] for r in rows],99)),3),
              max_ms=round(max(r['ms'] for r in rows),3),qp_fail=qp,hard=sum(r['hard'] for r in rows),
              source=digest(source),map=digest(world.map_file))
    (folder/'result.json').write_text(json.dumps(data,indent=2))
    return data


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--backend',type=Path,required=True)
    parser.add_argument('--config',type=Path,default=PACKAGE/'test/data/fw_mini_speed_v9_sim.yaml')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--ideal-chassis',action='store_true')
    parser.add_argument('--delay',type=int,default=None,choices=range(6))
    parser.add_argument('--cases',default='all')
    parser.add_argument('--aligned',action='store_true')
    args=parser.parse_args()
    mid.check_pause()
    Probe.backend=args.backend.resolve()
    fixtures=corpus()
    names=list(fixtures) if args.cases=='all' else args.cases.split(',')
    if not set(names)<=set(fixtures) or len(set(names))!=len(names):
        parser.error('invalid/duplicate fixture')
    args.output.mkdir(parents=True,exist_ok=True)
    versions=dict(sensor_model=mid.metadata(),binary=digest(Probe.backend),config=digest(args.config),delay=args.delay,ideal_chassis=args.ideal_chassis,
                  aligned=args.aligned,model=digest(PACKAGE/'models/fw_mini.bin'),test=digest(Path(__file__)))
    manifest=args.output/'versions.json'
    if manifest.exists() and json.loads(manifest.read_text())!=versions:
        parser.error('cannot mix binary/config/clock across resumed cases')
    manifest.write_text(json.dumps(versions,indent=2))
    summary=[]
    for name in names:
        folder=args.output/name
        if (folder/'result.json').exists():
            result=json.loads((folder/'result.json').read_text())
            assert result['source']==digest(fixtures[name])
        else:
            if folder.exists():
                folder.rename(folder.with_name(name+'.interrupted.'+str(time.time_ns())))
            result=run(args,name,fixtures[name],folder)
        summary.append(result)
        print(name,result['passed'],result['time'],result['gap'],flush=True)
        (args.output/'summary.json').write_text(json.dumps(summary,indent=2))
    return int(not all(r['passed'] for r in summary))


if __name__=='__main__':
    raise SystemExit(main())
