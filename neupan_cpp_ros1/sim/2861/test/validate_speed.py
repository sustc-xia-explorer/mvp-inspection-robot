#!/usr/bin/env python3
"""Serial C++ trials with independently selectable laser and chassis timing."""
import argparse
import csv
import hashlib
import json
import math
import random
import shutil
from pathlib import Path

import numpy as np
import yaml
from validate_live_avoidance import Probe, PACKAGE, PlanarPlant
from dual_ackermann_plant import simulation_timing
from simulation_test import clearance
from dynamic_obstacles import DynamicObstacles
import core_showcase
import fw_mini_sim_sensor as mid

CASES = ('straight', 'hall', 'turn', 'gate', 'cross20', 'cross40', 'cross60', 'cross80',
         'opposing', 'reversal', 'block', 'stay', 'occlusion', 'mixed')
DISTANCE_CASES = dict(near=1.55, middle=3.2, far=5., farhold=5., faropp=5., farslow=5.)
CASES += tuple(DISTANCE_CASES)
DEFAULT_CONFIG = PACKAGE.parent / '2861.yaml'


def make_scene(name, seed):
    if name in core_showcase.SCENES:
        return core_showcase.scene(name, seed)
    rng = random.Random(seed)
    jitter = rng.uniform(-.22, .22)
    start = (-3.5, rng.uniform(-.045, .045), 0.)
    path = [start[:2], (3.5, 0.)]
    walls = [(-4.3, -2.5, 4.3, -2.5), (4.3, -2.5, 4.3, 2.5),
             (4.3, 2.5, -4.3, 2.5), (-4.3, 2.5, -4.3, -2.5)]
    circles, actors = [], []
    x = rng.uniform(-.12, .12)
    # Conflict is scheduled against free travel, not a fixed V7 timestamp.
    meet = (x + 3.5) / .55 + 1.05 + jitter

    def actor(speed, frames):
        actors.append(dict(name=name, radius=.18, bounds=[-4., 4., -2.2, 2.2],
                           max_speed=speed, keyframes=frames))

    if name in DISTANCE_CASES:
        # Only the simulator sees this trigger. The planner gets delayed scans.
        start=(-5.8,start[1],0.)
        path=[start[:2],(5.8,0.)]
        walls=[(-6.6,-2.5,6.6,-2.5),(6.6,-2.5,6.6,2.5),
               (6.6,2.5,-6.6,2.5),(-6.6,2.5,-6.6,-2.5)]
        x=2.+x
        y=1.0+jitter/3
        if name=='faropp':
            actor(.8,[(0,x,0.),(3.7,x-1.45,0.),(6.,x-1.80,.81),(15.,-3.6,.81)])
        elif name=='farslow':
            actor(.2,[(0,x,-1.4),(3.75*1.4/.2,x,1.4)])
        elif name=='farhold':
            actor(.8,[(0,x,-y),(2.8,x,0.),(15.,x,0.),(18.,x,y)])
        else:
            actor(.8,[(0,x,-y),(3.75*y/.8,x,y)])
    if name == 'hall':
        walls.extend([(-4.3, y, 4.3, y) for y in (-1.2, 1.2)])
    if name == 'turn':
        start = (-3.5, -1.45 + jitter / 5, 0.)
        path = [start[:2], (-.7, -1.45)] + [
            (-.7 + .7 * math.sin(i*math.pi/32), -.75 - .7 * math.cos(i*math.pi/32))
            for i in range(1, 17)] + [(0., 1.9)]
        walls.extend([(-4., -.55, -.9, -.55), (-.9, -.55, -.9, 2.4), (.9, -2.4, .9, 2.4)])
    if name in ('mixed', 'gate', 'stay'):
        width = {'mixed': 1.5, 'gate': 1.0, 'stay': 1.2}[name]
        circles = [(x + dx, sign*(width/2+.2), .2)
                   for dx in (-.65, .65) for sign in (-1, 1)]
    if name == 'occlusion':
        walls.append((x-.65, -2.5, x-.65, -.68))
    if name.startswith('cross') or name in ('mixed', 'occlusion'):
        v = int(name[-2:])/100 if name.startswith('cross') else (.8 if name=='occlusion' else .4)
        y = min(1.45, v*(meet-.2)/1.875)
        t = 1.875*y/v
        actor(v, [(0,x,-y), (meet-t,x,-y), (meet+t,x,y)])
    if name == 'opposing':
        # Walk toward the vehicle, then step aside before passing it.
        actor(.8, [(0,2.4,0), (3.5,1.25,0), (5.65+jitter,1.05,.79),
                   (17.5,-3.7,.79)])
    if name == 'reversal':
        actor(.8, [(0,x,-1.4), (meet-4.2,x,-1.4), (meet,x,.28), (meet+4.3,x,-1.4)])
    if name in ('block', 'stay'):
        frames = [(0,x,-1.5), (1+jitter,x,-1.5), (5.2+jitter,x,0.)]
        if name == 'stay':
            frames.extend([(9.2+jitter,x,0.), (13.4+jitter,x,1.5)])
        actor(.7, frames)
    return start, path, walls, circles, actors


ANGLES = mid.ANGLES


def scan(state, walls, circles, frame=0):
    """Untracked single-scan diagnostic. Closed loops use a Sensor per run."""
    _,_,_,_,xy = mid.measure(state,walls,circles,frame)
    return mid.to_map(state,xy).tolist()


def trial(args, name, seed):
    config = yaml.safe_load(args.config.read_text())
    ideal = getattr(args, "ideal_chassis", False)
    dt = config.get('control_period', config['step_time'])
    assert dt == .1 and config['robot']['kinematics']=='dual_ackermann'
    out = args.output/f'{name}_{seed}'
    out.mkdir(parents=True)
    shutil.copyfile(args.config,out/'planner.yaml')
    state,path,walls,static,spec = make_scene(name,seed)
    initial_actor_time=0.
    if getattr(args, 'align_freeflow', None):
        # Shift actor start only. Use independently logged straight runs,
        # never the vehicle motion in the interaction currently under test.
        if name not in ('cross20','cross40','cross60','cross80','occlusion','mixed','reversal'):
            raise ValueError('alignment requires a timed crossing')
        x=spec[0]['keyframes'][0][1]
        def arrival(group):
            with (group/f'straight_{seed}'/'trace.csv').open() as f:
                samples=[(float(r['x']),float(r['t'])) for r in csv.DictReader(f)]
            return next(t+(x-a)*(u-t)/(b-a) for (a,t),(b,u) in zip(samples,samples[1:]) if a<=x<b)
        reference,candidate=args.align_freeflow
        delay=arrival(candidate)-arrival(reference)
        if delay<0.:
            # A faster vehicle can require advancing past the initial dwell.
            # Sample the unchanged actor curve at its new phase from tick 0.
            initial_actor_time=-delay
        else:
            for actor in spec:
                frames=actor['keyframes']
                actor['keyframes']=[frames[0]]+[(t+delay,x,y) for t,x,y in frames[1:]]
        (out/'alignment.json').write_text(json.dumps(dict(actor_delay=delay,at_x=x,
            reference_s=arrival(reference),candidate_s=arrival(candidate))))
    sensor = mid.Sensor(config,seed,args.delay)
    mid.save_metadata(out)
    (out/'scene.json').write_text(json.dumps(dict(start=state, path=path,walls=walls,
        static=static, actors=spec, sensor=mid.sensor_config(), laser_lag_ticks=sensor.age/dt, **simulation_timing(not ideal),
        initial_actor_time=initial_actor_time,chassis="ideal" if ideal else "finite")))
    actors = DynamicObstacles(dict(seed=seed,objects=spec))
    robot = dict(config['robot'],dual_ackermann=config['dual_ackermann'])
    plant = PlanarPlant(robot)
    probe = Probe(args.config,PACKAGE/'models/fw_mini.bin',out,path)
    trace, frames = [], []
    applied = (0.,0.)
    trigger=None
    arrived = False
    try:
        for i in range(1350):
            t=i*dt
            if name in DISTANCE_CASES and trigger is None:
                if actors.discs[0].position[0]-state[0]-.5*robot['length']-.18<=DISTANCE_CASES[name]:
                    trigger=t
            # A waiting pedestrian remains a genuine visible return.
            actor_t=t+initial_actor_time if name not in DISTANCE_CASES else t-trigger if trigger is not None else 0.
            actors.update(actor_t)
            frame=sensor.observe(state,walls,static+actors.surfaces(),applied,dt)
            if config.get('pan',{}).get('compensate_scan_age'):
                if probe.call(f'SCAN_AGE {frame.age}\n')!='ACK':
                    raise RuntimeError('Failed to set scan latency')
            result=probe.step(frame.pose,applied,frame.points,dt)
            status=json.loads(probe.call('STATUS\n'))
            goal=math.dist(state[:2],path[-1])
            row=dict(t=round(t,2),x=state[0],y=state[1],yaw=state[2],v=applied[0],w=applied[1],
                     **frame.diagnostics(),request=result[0],goal=goal,arrive=int(result[4]),hard=int(result[3]),
                     qp_fail=int(not result[2] and result[13]!=-1),ms=result[6],
                     tracks=status['dynamic_tracks'],observing=int(status.get('observing',False)),
                     nrmp_primary=int(status.get('nrmp_primary',False)),solver_status=int(result[13]),
                     raw=result[7],planner_gap=result[5],replans=int(result[17]),
                     staged_min_v=status.get('planned_min_v',''),terminal_v=status.get('terminal_v',''),
                     plan_ref_error=result[18],  # max optimized vs nominal position over the horizon
                     steps=status.get('prediction_steps',''),zero_s=status.get('solved_zero_seconds',''),
                     seed_heading=status.get('seed_heading',0.),
                     strategy=status.get('strategy',''),bypassing=int(status.get('bypassing',False)),
                     cap=status.get('approach_cap',''),obs_gap=status.get('observation_gap',''),
                     reason=status['reason'],wait=int(result[16]),gap=100.,
                     px=actors.discs[0].position[0] if spec else '',
                     py=actors.discs[0].position[1] if spec else '')
            if getattr(args,'save_plans',False):
                frames.append(dict(plan=json.loads(probe.call('PLAN\n')),
                                   returns=frame.points[::3], actors=actors.circles()))
            # Ideal mode applies THIS solution during [t,t+dt). The feedback
            # at the next solve is the velocity actually integrated here.
            if ideal:
                applied=tuple(result[:2])
                row.update(v=applied[0], w=applied[1])
            # The plant schedules each axis. Never queue a second control tick.
            request=tuple(result[:2])
            for j in range(5):
                if not ideal:
                    applied=plant.apply(request,state[2],dt/5)
                state=plant.integrate(state,applied,dt/5)
                actors.update(actor_t+(j+1)*dt/5 if trigger is not None or name not in DISTANCE_CASES else 0.)
                scene=dict(circles=static+actors.circles(),walls=walls)
                row['gap']=min(row['gap'],clearance(state,scene,robot['length'],robot['width']))
            trace.append(row)
            arrived=bool(result[4]) and math.dist(state[:2],path[-1])<.12 and abs(applied[0])<.01
            if row['gap']<=0 or arrived:break
    finally:
        probe.close()
        if frames:
            (out/'frames.json').write_text(json.dumps(frames,separators=(',',':')))
        if trace:
            with (out/'trace.csv').open('w') as f:
                w=csv.DictWriter(f,fieldnames=trace[0]);w.writeheader();w.writerows(trace)
    v=np.array([r['v'] for r in trace])
    mt=[r['ms'] for r in trace]
    gap=min(r['gap'] for r in trace)
    qp=sum(r['qp_fail'] for r in trace)
    stopped=[abs(r['v'])<.01 and r['goal']>.2 for r in trace]
    if any(v>.1):stopped[:np.argmax(v>.1)]=[False]*int(np.argmax(v>.1))
    report=dict(case=name,seed=seed,arrived=arrived,collision=gap<=0,gap=round(gap,5),
                time=round((i+1)*dt,2),peak=round(float(v.max()),4),fast_s=round(float((v>=.5).sum()*dt),2),
                over_half_s=round(float((v>.5).sum()*dt),2),chassis='ideal' if ideal else 'finite',
                scan_delay_s=round(sensor.age,6),stop_s=round(sum(stopped)*dt,2),qp_fail=qp,hard=sum(r['hard'] for r in trace),
                p99=round(float(np.percentile(mt,99)),2),max_ms=round(max(mt),2),
                passed=arrived and gap>=config['collision_threshold'] and qp==0)
    moving=[r for r in trace if r['tracks']]
    report.update(trigger_s=trigger,tracks=len(moving),
        first_gap=round(moving[0]['px']-moving[0]['x']-robot['length']/2-.18,3) if moving and spec else None,
        vmax_accel=round(float(np.max(np.diff(v)/dt)),4),
        vmax_decel=round(float(-np.min(np.diff(v)/dt)),4),
        rms_jerk=round(float(np.sqrt(np.mean((np.diff(v,n=2)/dt**2)**2))),4))
    (out/'result.json').write_text(json.dumps(report,indent=2))
    return report


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--backend',type=Path,required=True)
    p.add_argument('--config',type=Path,default=DEFAULT_CONFIG)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--ideal-chassis',action='store_true',
                   help='Integrate the current command without queue or actuator lag')
    p.add_argument('--save-plans', action='store_true', help='Save stage poses and sampled lidar for replay')
    p.add_argument('--cases',default=','.join(CASES))
    p.add_argument('--seeds',default='7,19,42')
    p.add_argument('--delay',type=int,default=None,choices=range(6))
    p.add_argument('--align-freeflow',nargs=2,type=Path,metavar=('BASE','CANDIDATE'),
                   help='Match relative crossing time using straight runs of the same seed')
    args=p.parse_args()
    mid.check_pause()
    Probe.backend=args.backend.resolve()
    args.output.mkdir(parents=True,exist_ok=False)
    digest=lambda p: hashlib.sha256(p.read_bytes()).hexdigest()
    (args.output/'versions.json').write_text(json.dumps(dict(sensor_model=mid.metadata(),delay=args.delay,config=digest(args.config),**simulation_timing(not args.ideal_chassis),
        binary=digest(Probe.backend),test=digest(Path(__file__)),scenes=digest(Path(core_showcase.__file__)),model=digest(PACKAGE/'models/fw_mini.bin'))))
    results=[]
    for name in args.cases.split(','):
        if name not in CASES+core_showcase.SCENES:p.error('invalid case')
        for seed in map(int,args.seeds.split(',')):
            r=trial(args,name,seed)
            results.append(r)
            print(json.dumps(r),flush=True)
            (args.output/'summary.json').write_text(json.dumps(results,indent=2))
    return int(not all(r['passed'] for r in results))


if __name__=='__main__':
    raise SystemExit(main())
