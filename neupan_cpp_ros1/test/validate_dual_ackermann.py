#!/usr/bin/env python3
"""Local forward-only 4WS regression. Real C++ DUNE/NRMP, inclined Mid-360S,
50Hz finite-steering plant, exact rectangular collision checks. Never uses ROS/CAN.
Static A* map grants center-spin clearance; a front scan alone does not.
"""
import argparse,csv,json,math,sys,subprocess,time,hashlib,copy,shutil
from pathlib import Path
import numpy as np
import yaml
ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from rviz_sim import World
import fw_mini_sim_sensor as mid
from planar_kinematics import PlanarPlant
from stress_omni_navigation import scenarios,room,rect

PHASES={0:'forward',1:'brake_before_turn',2:'center_spin',3:'brake_after_turn',4:'await_rotation_clearance'}

def make_cases(out):
    cases=scenarios(out)
    extras=[dict(name='open_forward',start=[0.,0.,0.],goal=[1.5,0.],obstacles=room()),
            dict(name='open_side',start=[0.,0.,0.],goal=[0.,1.5],obstacles=room()),
            dict(name='open_rear',start=[0.,0.,0.],goal=[-1.5,0.],obstacles=room()),
            dict(name='retarget_front_to_rear',start=[0.,0.,0.],goal=[2.,0.],switch_at=3.,next_goal=[-1.,0.],obstacles=room()),
            dict(name='unknown_rear_hold',start=[0.,0.,0.],goal=[-1.,0.],obstacles=room(),allow_rotation=False,expect_hold=True),
            dict(name='tight_rotation_hold',start=[3.52,0.,0.],goal=[2.5,0.],obstacles=room(),expect_hold=True)]
    for case in extras:
        name=case['name'];mp=out/'maps'/(name+'.yaml');sp=out/'maps'/(name+'_scenario.yaml')
        mp.write_text(yaml.safe_dump(dict(world=dict(width=8.,height=8.),obstacles=case.pop('obstacles')),sort_keys=False))
        cfg=yaml.safe_load((ROOT/'config/scenario_corridor.yaml').read_text());cfg.update(map_file=mp.name,initial_pose=case['start'],default_goal=case['goal'])
        sp.write_text(yaml.safe_dump(cfg,sort_keys=False));case['scenario']=str(sp);cases.append(case)
    # A forward/reverse corridor pair uses exactly the existing map.
    shutil.copy2(ROOT/'config/maps/corridor_fw_mini.yaml',out/'maps/corridor_fw_mini.yaml')
    for name,start,goal in [('corridor_forward',[-4.,0.,0.],[4.25,-.65]),('corridor_return',[4.25,-.65,0.],[-4.,0.])]:
        cfg=yaml.safe_load((ROOT/'config/scenario_corridor.yaml').read_text())
        cfg.update(map_file='corridor_fw_mini.yaml',initial_pose=start,default_goal=goal)
        sp=out/'maps'/(name+'_scenario.yaml');sp.write_text(yaml.safe_dump(cfg,sort_keys=False))
        cases.append(dict(name=name,start=start,goal=goal,scenario=str(sp)))
    for case in cases:
        sp=Path(case['scenario']);cfg=yaml.safe_load(sp.read_text())
        cfg['safety_margin']=.14
        cfg['dual_ackermann_global_planner']=dict(footprint='circle',safety_margin=.14,
            clearance_weight=6.,preferred_clearance=.28,corner_cut=.35,path_spacing=.04)
        cfg['sensor']=mid.sensor_config()
        sp.write_text(yaml.safe_dump(cfg,sort_keys=False))
    return cases


def run_case(binary,planner,model,case,out,timeout,stage_timing=False):
    mid.check_pause()
    world=World(case['scenario'],planner);state=case['start'][:];goal=case['goal'][:]
    sensor=mid.Sensor(world.planner)
    mid.save_metadata(out,case["name"]+"_sensor.json")
    if case.get('via') and not case.get('path'):
        path=[];yaw=state[2];backends=[]
        for a,b in zip(case['via'],case['via'][1:]):
            part=world.route([*a,yaw],b);backends.append(getattr(world,'route_backend','circular_grid_astar'))
            path.extend(part if not path else part[1:])
            yaw=math.atan2(part[-1][1]-part[-2][1],part[-1][0]-part[-2][0])
        world.route_backend='+'.join(sorted(set(backends)))
    else:
        path=case.get('path') or ([state[:2],goal] if case.get('expect_hold') else world.route(state,goal))
    plant=PlanarPlant(world.robot);rows=[]
    # The predictive grid and the closed-loop command clock can differ.
    measured='control_period' in world.planner
    dt=float(world.planner.get('control_period',world.planner['step_time']))
    if not 0 < dt <= world.planner['step_time']:
        raise ValueError('invalid control_period')
    dynamic=world.planner.get('dynamic_avoidance',{})
    track_motion=dynamic.get('adaptive_yield') or dynamic.get('nrmp_primary')
    first_arrival=None
    process=subprocess.Popen([str(binary),str(planner),str(model)],stdin=subprocess.PIPE,stdout=subprocess.PIPE,
        stderr=(out/(case['name']+'.log')).open('w'),text=True,bufsize=1)
    def query(line):
        process.stdin.write(line+'\n');process.stdin.flush();reply=process.stdout.readline().strip()
        if not reply:raise RuntimeError('C++ planner closed; see '+case['name']+'.log')
        return reply
    def send_path(path,replan=False):
        cmd='REPATH '+' '.join(map(str,frame.pose))+' ' if replan else 'PATH '
        payload=[]
        for i,p in enumerate(path):
            j=min(i+1,len(path)-1);theta=math.atan2(path[j][1]-p[1],path[j][0]-p[0])
            payload.extend([*p,theta])
        query(cmd+str(len(path))+' '+' '.join(map(str,payload)))
    def path_error(xy):
        p=np.array(path);aa=p[:-1];dd=np.diff(p,axis=0);den=np.sum(dd*dd,axis=1);good=den>1e-12
        aa,dd,den=aa[good],dd[good],den[good]
        f=np.clip(np.sum((np.array(xy)-aa)*dd,axis=1)/den,0.,1.)
        return float(np.linalg.norm(np.array(xy)-aa-f[:,None]*dd,axis=1).min())
    send_path(path);(out/(case['name']+'_path.json')).write_text(json.dumps(path)+'\n')
    min_gap=world.clearance(state);arrived=collision=False;maxstall=stall=0.;maxlow=low=0.
    max_steer_rate=max_wheel=max_steer=0.;speed_bad=0;unsolved=0;prevvel=np.zeros(2);prevacc=np.zeros(2)
    max_center_drift=0.;spin_origin=None;sim_begin=time.monotonic()
    retarget_anchor=None;retarget_pending=False;retarget_advance=0.;stop_bound=0.
    try:
        for tick in range(math.ceil(timeout/dt)):
            frame=world.observe(sensor,state,plant.control,dt)
            if case.get('switch_at') is not None and tick==round(case['switch_at']/dt):
                goal=case['next_goal'];path=world.route(frame.pose,goal);send_path(path,True)
                retarget_anchor=np.array(state[:2]);retarget_pending=True
                v=abs(plant.control[0]);amax=world.robot['max_acce'][0]
                jerk=world.robot['dual_ackermann'].get('command_linear_jerk',.4)
                stop_bound=v*v/(2*amax)+v*amax/jerk+v*dt+.02
                (out/(case['name']+'_replanned_path.json')).write_text(json.dumps(path)+'\n')
            # Known STATIC map only. A conservative full-yaw circle certifies
            # the whole rotational sweep, including unobserved rear sectors.
            coverage=(case.get('allow_rotation',True) and world.static_rotation_clearance(frame.pose))
            query('COVERAGE '+str(int(coverage)))
            if measured:
                query('MEASURED '+' '.join(map(str,(*plant.control,dt))))
            points=frame.points
            query('SCAN_AGE '+str(frame.age))
            answer=list(map(float,query('STEP '+' '.join(map(str,frame.pose))+' '+str(len(points))+' '+
                ' '.join(str(x) for p in points for x in p)).split()))
            # Diagnostic only. These historical fixtures contain no actors.
            # Preserve the scoring rules and STEP/APPLIED protocol.
            tracks=(json.loads(query('STATUS'))['dynamic_tracks']
                    if track_motion else 0)
            command=answer[:2];phase=int(answer[10]);stop=bool(answer[3]);arrived=bool(answer[4]);solved=bool(answer[2])
            unsolved+=not solved and not answer[9] and not arrived
            before=np.array(state);lastangles=plant.dual.steering[:]
            planned_align=False
            for sub in range(5):
                previous_angles=plant.dual.steering[:]
                actual=plant.apply(command,state[2],dt/5,emergency=stop)
                state=plant.integrate(state,actual,dt/5)
                gap=world.clearance(state);min_gap=min(min_gap,gap);collision|=gap<=0
                max_steer_rate=max(max_steer_rate,max(abs(a-b)/(dt/5) for a,b in zip(plant.dual.steering,previous_angles)))
                max_steer=max(max_steer,max(map(abs,plant.dual.steering)))
                max_wheel=max(max_wheel,max(map(abs,plant.dual.wheel_speed)))
                planned_align|=plant.dual.aligning
                speed_bad+=actual[0]<-1e-8
            arrived=arrived and abs(actual[0])<.003 and abs(actual[1])<.008
            try:
                if not measured:query('APPLIED '+' '.join(map(str,actual)))
            except RuntimeError as e:raise RuntimeError(str(e)+f'; tick={tick}, actual={actual}')
            velocity=(np.array(state[:2])-before[:2])/dt
            acceleration=(velocity-prevvel)/dt;jerk=np.linalg.norm(acceleration-prevacc)/dt
            speed=actual[0];distance=math.dist(state[:2],goal)
            current_low=abs(speed)<.02 and distance>.2 and tick*dt>2.
            low=low+dt if current_low else 0.;maxlow=max(maxlow,low)
            unplanned=current_low and phase==0 and not planned_align
            stall=stall+dt if unplanned else 0.;maxstall=max(maxstall,stall)
            if phase==2:
                if spin_origin is None:spin_origin=state[:2]
                max_center_drift=max(max_center_drift,math.dist(spin_origin,state[:2]))
            else:spin_origin=None
            # Actual translation is forward along body x; compare finite arc
            # displacement against midpoint body yaw rather than final yaw.
            yaw_mid=(before[2]+state[2])/2
            heading_error=abs(math.atan2(math.sin(math.atan2(velocity[1],velocity[0])-yaw_mid),
                                      math.cos(math.atan2(velocity[1],velocity[0])-yaw_mid))) if np.linalg.norm(velocity)>.005 else 0.
            raw_path_error=path_error(state[:2]);tracking_error=raw_path_error
            if retarget_pending:
                delta=np.array(path[1])-np.array(path[0]);position=np.array(state[:2])
                fraction=float((position-np.array(path[0])).dot(delta)/delta.dot(delta))
                if fraction>=0. and phase==0:retarget_pending=False
                else:
                    retarget_advance=max(retarget_advance,float(np.linalg.norm(position-retarget_anchor)))
                    tracking_error=float(np.linalg.norm(position-np.array(path[0])-fraction*delta))
            rows.append(dict(dynamic_tracks=tracks,t=tick*dt,x=state[0],y=state[1],yaw=state[2],command_v=command[0],command_w=command[1],
                v=actual[0],w=actual[1],phase=PHASES[phase],steering_alignment=int(planned_align),
                clearance=gap,goal_distance=distance,solved=int(solved),solver_status=int(answer[13]),
                jerk_boundary_recovery=int(answer[14]),stop=int(stop),arrived=int(arrived),
                solve_ms=answer[6],heading_error=answer[11],travel_heading_error=heading_error,
                ax=acceleration[0],ay=acceleration[1],jerk=jerk,
                path_error=raw_path_error,tracking_error=tracking_error,
                **{'steer_'+str(i):a for i,a in enumerate(plant.dual.steering)}))
            rows[-1].update(frame.diagnostics())
            if stage_timing:
                stages=json.loads(query('TIMING'))
                rows[-1].update(iterations=len(stages),flow_ms=sum(s[0] for s in stages),
                    dune_ms=sum(s[1] for s in stages),nrmp_ms=sum(s[2]+s[3] for s in stages),
                    osqp_ms=sum(s[4] for s in stages),pan_stages=json.dumps(stages))
            # At higher speeds the first target may be reached before a scheduled
            # retarget. Keep the original switch time and score only the final goal.
            if arrived and 'switch_at' in case and tick<round(case['switch_at']/dt):
                if first_arrival is None:first_arrival=(tick+1)*dt
                arrived=False
            prevvel=velocity;prevacc=acceleration
            if collision or arrived or (case.get('expect_hold') and tick*dt>=3.) or maxstall>6.:break
    finally:
        process.stdin.close();process.wait(timeout=10)
    with (out/(case['name']+'.csv')).open('w') as f:
        writer=csv.DictWriter(f,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
    errors=[r['path_error'] for r in rows]
    result=dict(case=case['name'],arrived=arrived,collision=bool(collision),min_clearance=min_gap,
        seconds=len(rows)*dt,goal_error=math.dist(state[:2],goal),final_pose=state,
        max_path_error=max(errors),rms_path_error=float(np.sqrt(np.mean(np.square(errors)))),
        max_path_error_without_braking_extension=max(r['tracking_error'] for r in rows),
        retarget_braking_advance_m=retarget_advance,retarget_stopping_bound_m=stop_bound,
        max_unplanned_stall_seconds=maxstall,max_low_speed_including_turn_seconds=maxlow,
        spin_seconds=sum(r['phase']=='center_spin' for r in rows)*dt,
        steering_alignment_seconds=sum(r['steering_alignment'] for r in rows)*dt,
        rms_xy_jerk=float(np.sqrt(np.mean([r['jerk']**2 for r in rows]))),
        rms_xy_jerk_when_translating=float(np.sqrt(np.mean([r['jerk']**2 for r in rows if r['v']>.02]))) if any(r['v']>.02 for r in rows) else 0.,
        max_xy_jerk=max(r['jerk'] for r in rows),max_xy_acceleration=max(math.hypot(r['ax'],r['ay']) for r in rows),
        average_solve_ms=float(np.mean([r['solve_ms'] for r in rows])),p95_solve_ms=float(np.percentile([r['solve_ms'] for r in rows],95)),
        max_solve_ms=max(r['solve_ms'] for r in rows),unsolved=unsolved,
        solver_failed_cycles=sum(not r['solved'] and r['solver_status']!=-1 for r in rows),
        solver_failed_braking_cycles=sum(not r['solved'] and r['solver_status']!=-1 and r['phase'] in ('brake_before_turn','brake_after_turn') for r in rows),
        non_qp_stop_cycles=sum(r['solver_status']==-1 for r in rows),
        jerk_boundary_recovery_cycles=sum(r['jerk_boundary_recovery'] for r in rows),
        emergency_stop_cycles=sum(r['stop'] for r in rows),
        max_travel_heading_error_deg=math.degrees(max(r['travel_heading_error'] for r in rows)),
        reverse_steps=speed_bad,max_center_spin_drift=max_center_drift,max_steering_rate=max_steer_rate,
        max_steering_angle_deg=math.degrees(max_steer),max_wheel_speed=max_wheel,
        hard_corner_overshoot_m=max(0.,max(r['x'] for r in rows)) if case['name']=='hard_90_open' else None,
        heading_change=abs(state[2]-case['start'][2]),hold_expected=case.get('expect_hold',False),
        wall_seconds=time.monotonic()-sim_begin)
    if 'switch_at' in case:
        result['initial_goal_arrival_s']=first_arrival
        result['retarget_executed']=retarget_anchor is not None
    result['control_period_s']=dt
    if track_motion:
        result['false_motion_frames']=sum(r['dynamic_tracks']>0 for r in rows)
    result['global_backend']=getattr(world,'route_backend','circular_grid_astar')
    result['spin_maneuvers']=sum(r['phase']=='center_spin' and (i==0 or rows[i-1]['phase']!='center_spin') for i,r in enumerate(rows))
    result['yaw_total_variation']=sum(abs(rows[i]['yaw']-rows[i-1]['yaw']) for i in range(1,len(rows)))
    result['pass']=bool(not collision and speed_bad==0 and max_center_drift<.005 and
        max_steer_rate<=world.robot['dual_ackermann'].get('steering_rate',.8)+1e-6 and
        max_steer<=world.robot['dual_ackermann'].get('steering_limit',1.1344640138)+1e-6 and
        max_wheel<=world.robot['dual_ackermann'].get('wheel_speed_limit',.25)+1e-6 and
        result['max_travel_heading_error_deg']<=1.0 and
        (not arrived and math.dist(state[:2],case['start'][:2])<.005 if case.get('expect_hold') else
         arrived and min_gap>=.12 and maxstall<=1.5 and result['max_path_error_without_braking_extension']<=.10
         and retarget_advance<=stop_bound+1e-6 and result['rms_xy_jerk']<=.22
         and result['solver_failed_cycles']==0 and result['emergency_stop_cycles']==0))
    if case['name']=='hard_90_open':
        result['pass'] &= result['spin_maneuvers']<=1 and result['yaw_total_variation']<=2.1
    return result,world


def plot_case(out,case,world,r):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.patches import Rectangle,Circle
    import matplotlib.transforms as tr
    data=list(csv.DictReader((out/(case['name']+'.csv')).open()))
    v=lambda k:np.array([float(d[k]) for d in data]);t=v('t')
    fig,axes=plt.subplots(2,2,figsize=(12,9));ax=axes[0,0]
    for x,y,yaw,l,w in world.rectangles:
        q=Rectangle((-l/2,-w/2),l,w,color='#353e48');q.set_transform(tr.Affine2D().rotate(yaw).translate(x,y)+ax.transData);ax.add_patch(q)
    for x,y,rad in world.scene['circles']:ax.add_patch(Circle((x,y),rad,color='#353e48'))
    path=json.loads((out/(case['name']+'_path.json')).read_text());ax.plot(*zip(*path),'--',c='#70a849',label='Reference')
    ax.plot(v('x'),v('y'),c='#1976d2',label='4WS actual')
    step=max(1,len(data)//12);ax.quiver(v('x')[::step],v('y')[::step],np.cos(v('yaw')[::step]),np.sin(v('yaw')[::step]),scale=15,width=.005,color='#d78b16',label='Body front')
    ax.scatter(*case['start'][:2],c='green');ax.scatter(*case.get('next_goal',case['goal']),c='red',marker='*',s=100)
    ax.set_aspect('equal');ax.set(xlim=(-world.width/2,world.width/2),ylim=(-world.height/2,world.height/2),xlabel='x (m)',ylabel='y (m)');ax.legend()
    ax=axes[0,1];ax.plot(t,v('v'),label='Forward m/s');ax.plot(t,v('w'),label='Yaw rad/s');ax.plot(t,v('command_v'),alpha=.35,label='Requested v');ax.legend();ax.grid(alpha=.3)
    ax=axes[1,0];ax.plot(t,v('clearance'),label='Exact rectangular clearance');ax.axhline(.12,c='r',ls='--');ax.plot(t,v('jerk'),alpha=.5,label='XY jerk');ax.legend();ax.grid(alpha=.3)
    ax=axes[1,1]
    for i in range(4):ax.plot(t,np.degrees(v('steer_'+str(i))),label=['LF','RF','LR','RR'][i])
    ax.set(xlabel='time (s)',ylabel='Wheel steering (deg)');ax.legend();ax.grid(alpha=.3)
    fig.suptitle(f"{case['name']} | {'PASS' if r['pass'] else 'FAIL'} | gap={r['min_clearance']:.3f}m | "
                 f"stall={r['max_unplanned_stall_seconds']:.1f}s | jerk RMS={r['rms_xy_jerk']:.3f}")
    fig.tight_layout();fig.savefig(out/(case['name']+'.png'),dpi=130);plt.close(fig)


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--binary',required=True,type=Path)
    p.add_argument('--planner',type=Path,default=ROOT/'config/fw_mini_dual_ackermann.yaml')
    p.add_argument('--model',type=Path,default=ROOT/'models/fw_mini.bin');p.add_argument('--output',type=Path,required=True)
    p.add_argument('--cases',default='all');p.add_argument('--timeout',type=float,default=360.);p.add_argument('--no-plots',action='store_true')
    a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False);specs=make_cases(a.output);reports=[]
    # Immutable per-run inputs prevent a rebuild or parameter edit from silently
    # mixing different binaries/configs across cases of a long validation run.
    (a.output/'planner.yaml').write_bytes(a.planner.read_bytes())
    binary=a.output/'neupan_ros1_sim_backend';shutil.copy2(a.binary,binary)
    a.binary=binary.resolve();a.planner=(a.output/'planner.yaml').resolve()
    (a.output/'cases.json').write_text(json.dumps(specs,indent=2)+'\n')
    (a.output/'run.json').write_text(json.dumps(dict(binary_sha256=hashlib.sha256(a.binary.read_bytes()).hexdigest(),
        planner_sha256=hashlib.sha256(a.planner.read_bytes()).hexdigest(),model_sha256=hashlib.sha256(a.model.read_bytes()).hexdigest(),
        validation_sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest(),
        scenario_count=len(specs),selected_cases=a.cases,timeout_sim_seconds=a.timeout,
        sensor_fov_degrees=360,vehicle_connected=False,
        started_local=time.strftime('%Y-%m-%d %H:%M:%S %z')),indent=2)+'\n')
    for case in specs:
        if a.cases!='all' and case['name'] not in a.cases.split(','):continue
        print('START '+case['name'],flush=True)
        try:
            result,world=run_case(a.binary,a.planner,a.model,case,a.output,a.timeout)
            if not a.no_plots:plot_case(a.output,case,world,result)
        except (ValueError,RuntimeError) as ex:
            result=dict(case=case['name'],arrived=False,**{'pass':False},error=str(ex),global_no_route=str(ex).startswith(('No route','Start/goal','Unsafe test')))
        reports.append(result);(a.output/'summary.json').write_text(json.dumps(reports,indent=2)+'\n');print(json.dumps(result),flush=True)
    # A refused route is reported separately; it is not a successful arrival.
    return 0 if all(r.get('pass') for r in reports) else 1
if __name__=='__main__':raise SystemExit(main())
