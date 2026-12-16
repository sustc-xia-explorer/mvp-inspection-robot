#!/usr/bin/env python3
"""Evaluate a planner snapshot against seeded or scripted scan-only motion."""
import argparse
import copy
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
import time

import numpy as np
import yaml

PACKAGE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PACKAGE/'scripts'))
from rviz_sim import World
from planar_kinematics import PlanarPlant
from validate_live_avoidance import Probe
from dynamic_checks import check_motion


def write_csv(path, rows):
    if not rows:return
    with path.open('w',newline='') as stream:
        w=csv.DictWriter(stream,fieldnames=list(rows[0]));w.writeheader();w.writerows(rows)


def plot_result(out,world,path,trace,moving):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Polygon,Circle,Rectangle
    fig,axes=plt.subplots(2,2,figsize=(13,9))
    ax=axes[0,0]
    for x,y,yaw,length,width in world.rectangles:
        c,s=math.cos(yaw),math.sin(yaw)
        pts=np.array([[-length/2,-width/2],[length/2,-width/2],[length/2,width/2],[-length/2,width/2]])
        ax.add_patch(Polygon(pts@np.array([[c,s],[-s,c]])+[x,y],color='.35'))
    ax.plot(*np.asarray(path).T,'--',color='seagreen',label='Static A* path')
    ax.plot([r['x'] for r in trace],[r['y'] for r in trace],color='royalblue',label='Vehicle')
    colors=plt.get_cmap('tab10')
    for i,disc in enumerate(world.dynamic.discs):
        rows=[r for r in moving if r['name']==disc.name]
        if not rows:continue
        color=colors(i);x0,x1,y0,y1=disc.bounds
        ax.add_patch(Rectangle((x0,y0),x1-x0,y1-y0,fill=False,linestyle=':',edgecolor=color))
        ax.plot([r['x'] for r in rows],[r['y'] for r in rows],color=color,label=disc.name,alpha=.7)
        first=rows[0];ax.add_patch(Circle((first['x'],first['y']),disc.radius,color=color,alpha=.3))
    ax.plot(*path[-1],'*',color='darkorange',markersize=13,label='Goal')
    ax.set_aspect('equal');ax.set_xlim(-world.width/2,world.width/2);ax.set_ylim(-world.height/2,world.height/2)
    ax.legend(fontsize=7);ax.set_title('Moving obstacles never enter the global map');ax.set_xlabel('x (m)');ax.set_ylabel('y (m)')
    t=[r['time'] for r in trace]
    axes[0,1].plot(t,[r['applied_v'] for r in trace],label='v (m/s)')
    axes[0,1].plot(t,[r['applied_w'] for r in trace],label='yaw rate (rad/s)')
    axes[0,1].legend();axes[0,1].set_title('Measured virtual-plant motion')
    axes[1,0].plot(t,[r['min_step_gap'] for r in trace],label='Min gap, including substeps')
    axes[1,0].axhline(world.planner['collision_threshold'],color='red',ls='--',label='Configured hard stop')
    axes[1,0].axhline(0,color='k',lw=.5);axes[1,0].legend();axes[1,0].set_ylabel('Body clearance (m)')
    axes[1,1].plot(t,[r['planner_ms'] for r in trace],label='Planner (ms)')
    axes[1,1].axhline(100,color='red',ls='--',label='10 Hz deadline')
    axes[1,1].legend();axes[1,1].set_ylabel('ms')
    for a in axes.flat:a.grid(alpha=.2)
    for a in axes[1,:]:a.set_xlabel('Simulation time (s)')
    fig.tight_layout();fig.savefig(out/'result.png',dpi=155);plt.close(fig)


def animate(out,world,path,trace,moving):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation,PillowWriter
    from matplotlib.patches import Polygon,Circle
    fig,ax=plt.subplots(figsize=(9,6))
    for a,b,c,d in world.scene['walls']:ax.plot([a,c],[b,d],color='.35')
    ax.plot(*np.asarray(path).T,'--',color='seagreen',label='Static global path')
    line,=ax.plot([],[],color='royalblue',label='Vehicle trace')
    body=Polygon(np.zeros((4,2)),color='royalblue');ax.add_patch(body)
    patches={};by_name={}
    for i,disc in enumerate(world.dynamic.discs):
        patches[disc.name]=Circle(disc.position,disc.radius,color=plt.get_cmap('tab10')(i))
        ax.add_patch(patches[disc.name]);by_name[disc.name]=[r for r in moving if r['name']==disc.name]
    label=ax.text(.02,.97,'',transform=ax.transAxes,va='top')
    ax.set_aspect('equal');ax.set_xlim(-world.width/2,world.width/2);ax.set_ylim(-world.height/2,world.height/2)
    ax.legend(loc='lower left');ax.set_xlabel('x (m)');ax.set_ylabel('y (m)')
    stride=max(1,len(trace)//180);frames=list(range(0,len(trace),stride))
    def draw(k):
        r=trace[k];c,s=math.cos(r['yaw']),math.sin(r['yaw']);hx,hy=world.robot['length']/2,world.robot['width']/2
        rect=np.array([[-hx,-hy],[hx,-hy],[hx,hy],[-hx,hy]])
        body.set_xy(rect@np.array([[c,s],[-s,c]])+[r['x'],r['y']])
        line.set_data([p['x'] for p in trace[:k+1]],[p['y'] for p in trace[:k+1]])
        for name,p in patches.items():
            rows=by_name[name];v=rows[min(k,len(rows)-1)];p.center=(v['x'],v['y'])
        label.set_text(f"t={r['time']:.1f}s  v={r['applied_v']:.2f}m/s  gap={r['min_step_gap']:.2f}m")
        return [body,line,label,*patches.values()]
    FuncAnimation(fig,draw,frames=frames,interval=60,blit=False).save(out/'motion.gif',writer=PillowWriter(fps=16))
    plt.close(fig)


def run(name,scenario,config,model,root,seconds,make_gif=False,plot=True):
    out=root/name;out.mkdir()
    scenario_path=out/'scenario.yaml';scenario_path.write_text(yaml.safe_dump(scenario,sort_keys=False))
    world=World(scenario_path,config)
    path=world.route(world.config['initial_pose'],world.config['default_goal'])
    digest=lambda:hashlib.sha256(np.asarray(path,dtype=float).tobytes()).hexdigest()
    path_hash=digest();map_hash=hashlib.sha256(bytes(world.occupied)).hexdigest()
    (out/'global_path.json').write_text(json.dumps(path))
    (out/'planner.yaml').write_bytes(config.read_bytes())
    probe=Probe(config,model,out,path);plant=PlanarPlant(copy.deepcopy(world.robot))
    state=list(world.config['initial_pose']);motion=(0.,0.);trace=[];moving=[];routes=[]
    low=max_low=0.;started=False;collided=False;begin=time.monotonic();last_replans=-1
    step=float(world.planner['step_time']);goal=world.config['default_goal']
    validation=scenario.get('validation',{})
    seconds=min(seconds,validation.get('seconds',seconds))
    try:
        for k in range(math.ceil(seconds/step)):
            t=k*step;world.set_dynamic_time(t)
            _,points=world.scan(state);moving.extend(world.dynamic.rows())
            # Ground-truth rotation permission is simulator-only, never a hardware sensor claim.
            rotation_gap=min([world.point_clearance(*state[:2])-world.radius]+
                [math.dist(state[:2],d.position)-d.radius-world.radius for d in world.dynamic.discs])
            probe.call('COVERAGE '+str(int(rotation_gap>=world.planner['collision_threshold']))+'\n')
            response=probe.step(state,motion,points,step);v,w=response[:2]
            if not all(math.isfinite(a) for a in (v,w)):raise RuntimeError('Nonfinite planner command')
            goal_error=math.dist(state[:2],goal)
            if abs(motion[0])>.025:started=True
            low=low+step if started and abs(motion[0])<.02 and goal_error>.2 else 0.
            max_low=max(max_low,low)
            row=dict(time=t,x=state[0],y=state[1],yaw=state[2],requested_v=v,requested_w=w,
                     applied_v=motion[0],applied_w=motion[1],min_step_gap=world.clearance(state),
                     dune_distance=response[5],solved=bool(response[2]),solver_status=int(response[13]),
                     stop=bool(response[3]),arrive=bool(response[4]),planner_ms=response[6],
                     local_active=bool(response[15]),local_blocked=bool(response[16]),
                     local_replans=int(response[17]),goal_error=goal_error,scan_points=len(points))
            if row['local_replans']!=last_replans or (row['local_blocked'] and k%50==0):
                status=json.loads(probe.call('STATUS\n'));routes.append(dict(time=t,**status));last_replans=row['local_replans']
            if response[4] and goal_error<.12:
                trace.append(row);break
            for j in range(5):
                world.set_dynamic_time(t+(j+1)*step/5)
                motion=plant.apply((v,w),state[2],step/5,emergency=bool(response[3]))
                state=plant.integrate(state,motion,step/5)
                gap=world.clearance(state);row['min_step_gap']=min(row['min_step_gap'],gap)
                if gap<=0.:collided=True;break
            trace.append(row)
            if collided:break
    finally:probe.close()
    arrived=bool(trace[-1]['arrive']) and trace[-1]['goal_error']<.12
    failures=sum(not r['solved'] and r['solver_status']!=-1 for r in trace)
    minimum=min(r['min_step_gap'] for r in trace)
    no_collision=not collided;clearance_pass=minimum+1e-6>=world.planner['collision_threshold']
    checks=check_motion([(r['time'],r['x'],r['applied_v'],r['applied_w']) for r in trace],validation,arrived)
    summary=dict(name=name,seed=world.dynamic.seed,dynamic_count=len(world.dynamic.discs),**checks,
        obstacle_speeds=[d.speed for d in world.dynamic.discs],
        arrived=arrived,collision_count=int(collided),minimum_clearance_m=minimum,
        configured_clearance_passed=clearance_pass,
        passed=checks['motion_passed'] and no_collision and clearance_pass and failures==0,
        simulated_seconds=trace[-1]['time'],goal_error_m=trace[-1]['goal_error'],
        qp_failures=failures,hard_stop_cycles=sum(r['stop'] for r in trace),
        local_wait_cycles=sum(r['local_blocked'] for r in trace),
        local_replans=max(r['local_replans'] for r in trace),longest_low_speed_s=max_low,
        planner_mean_ms=float(np.mean([r['planner_ms'] for r in trace])),
        planner_p95_ms=float(np.percentile([r['planner_ms'] for r in trace],95)),
        planner_max_ms=max(r['planner_ms'] for r in trace),
        deadline_misses=sum(r['planner_ms']>100 for r in trace),
        global_path_unchanged=digest()==path_hash,
        global_grid_unchanged=hashlib.sha256(bytes(world.occupied)).hexdigest()==map_hash,
        config_sha256=hashlib.sha256(config.read_bytes()).hexdigest(),
        model_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),
        elapsed_wall_seconds=time.monotonic()-begin,
        sensor_fov_degrees=math.degrees(world.config['sensor']['angle_max']-world.config['sensor']['angle_min']),
        input='10 Hz instantaneous ray returns, no near-body exclusion; see scenario.yaml for field of view',
        dynamic_velocity_given_to_planner=False,
        real_ros_pointcloud_pipeline=False)
    assert summary['global_path_unchanged'] and summary['global_grid_unchanged']
    write_csv(out/'trajectory.csv',trace);write_csv(out/'dynamic_obstacles.csv',moving)
    (out/'local_routes.json').write_text(json.dumps(routes))
    (out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')
    if plot:plot_result(out,world,path,trace,moving)
    if make_gif:animate(out,world,path,trace,moving)
    print(json.dumps(summary),flush=True)
    return summary


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config',type=Path,default=PACKAGE/'config/fw_mini_dual_ackermann.yaml')
    parser.add_argument('--model',type=Path,default=PACKAGE/'models/fw_mini.bin')
    parser.add_argument('--backend',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--seeds',default='7,19,42')
    parser.add_argument('--scenes',default='corridor,square',
                        help='Comma-separated dynamic scenarios. Scripted scenarios run once.')
    parser.add_argument('--seconds',type=float,default=120.)
    parser.add_argument('--cases',default='all')
    parser.add_argument('--gif',action='store_true')
    parser.add_argument('--speed-scale',type=float,default=1.,help='Reduce obstacle speed only, in (0,1]')
    parser.add_argument('--fov-deg',type=int,choices=[180,360],default=180,
                        help='Compare front coverage against ideal full planar coverage')
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=False);Probe.backend=args.backend.resolve()
    if not 0.<args.speed_scale<=1.:parser.error('speed-scale must be in (0,1]; obstacle cap is 0.8 m/s')
    selected=args.cases.split(',');reports=[]
    for scene in args.scenes.split(','):
        if not scene.isidentifier():parser.error('Invalid scenario name')
        template=yaml.safe_load((PACKAGE/f'config/scenario_dynamic_{scene}.yaml').read_text())
        scripted=any('keyframes' in obj for obj in template['dynamic_obstacles']['objects'])
        for seed in ([template['dynamic_obstacles']['seed']] if scripted else map(int,args.seeds.split(','))):
            for scale in [args.speed_scale]:
                name=f'{scene}_seed{seed}'
                if args.cases!='all' and name not in selected:continue
                scenario=copy.deepcopy(template)
                scenario['map_file']=str((PACKAGE/'config'/scenario['map_file']).resolve())
                scenario['dynamic_obstacles']['seed']=seed
                scenario['sensor']['angle_min']=-math.radians(args.fov_deg)/2
                scenario['sensor']['angle_max']=math.radians(args.fov_deg)/2
                scenario['sensor']['beams']=args.fov_deg*2+1
                for obj in scenario['dynamic_obstacles']['objects']:
                    if scripted and scale!=1.:parser.error('Scripted scenes set fixed arrival times')
                    obj['max_speed']*=scale
                    if obj['max_speed']>.8+1e-9:parser.error('Obstacle speed exceeds the requested walking-speed cap')
                reports.append(run(name,scenario,args.config.resolve(),args.model.resolve(),args.output,
                                   args.seconds,args.gif and scene=='corridor' and seed==42 and scale==1.))
                (args.output/'summary.json').write_text(json.dumps(reports,indent=2)+'\n')
    if not reports:parser.error('No matching scenario names')
    write_csv(args.output/'summary.csv',reports)
    print('TOTAL',len(reports),'ARRIVED',sum(r['arrived'] for r in reports),
          'COLLISIONS',sum(r['collision_count'] for r in reports),'STRICT PASS',sum(r['passed'] for r in reports),flush=True)
    return 0 if all(r['passed'] for r in reports) else 1


if __name__=='__main__':raise SystemExit(main())
