#!/usr/bin/env python3
"""Standalone composite test runner. Only PATH, pose/odometry, laser returns,
coverage and measurement age reach the C++ binary over pipes. No ROS imports.
"""
import os
for k in ('OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS','NUMEXPR_NUM_THREADS'):
    os.environ[k]='1'
import argparse,concurrent.futures,csv,hashlib,itertools,json,math,shutil,sys,traceback
from pathlib import Path
import numpy as np
import yaml
from worlds import KINDS,SEEDS,Wander,scene,scripted
S=Path(__file__).resolve().parent
P=S.parents[1]
sys.path.insert(0,str(P/'test/tune_v11'))
from matrix import Capture
import fw_mini_sim_sensor as mid
from simulation_test import clearance,path_error
from planar_kinematics import PlanarPlant
from dual_ackermann_plant import simulation_timing
from evidence import recoveries

DT=.1
SUB=5

def digest(file):
    return hashlib.sha256(Path(file).read_bytes()).hexdigest()

def put(file,value):
    tmp=file.with_name(file.name+'.tmp')
    tmp.write_text(json.dumps(value,allow_nan=False,indent=2,ensure_ascii=False))
    tmp.replace(file)

def gaps(state,people,half_length,half_width):
    c,s=math.cos(state[2]),math.sin(state[2])
    result=[]
    for x,y,r in people:
        u,v=x-state[0],y-state[1]
        dx,dy=abs(u*c+v*s)-half_length,abs(v*c-u*s)-half_width
        result.append(math.hypot(max(0.,dx),max(0.,dy))+min(0.,max(dx,dy))-r)
    return result

def longest(flags):
    return round(DT*max([0]+[sum(1 for _ in g) for z,g in itertools.groupby(flags) if z]),2)

def evaluate(task):
    opts,name=task
    try:
        out=opts.out/name
        finished=out/'measured.json'
        if finished.exists():
            return json.loads(finished.read_text())
        if out.exists():
            i=1
            while out.with_name(name+'.incomplete'+str(i)).exists():i+=1
            out.rename(out.with_name(name+'.incomplete'+str(i)))
        out.mkdir()
        kind,seed=name.rsplit('_',1)
        sc=scene(kind,int(seed))
        if opts.fixtures:
            old=json.loads((opts.fixtures/(name+'.json')).read_text())
            # A historical fixture constrains the scene, never the sensor model.
            old.update({k:sc[k] for k in ('range_m','fov_deg','rays')})
            assert old==sc
        sc.update(chassis='finite' if opts.finite else 'ideal',laser_lag_ticks=mid.SPEC['scan_age_s']/DT,sensor=mid.sensor_config(),
                  **simulation_timing(opts.finite),initial_actor_time=0.)
        put(out/'scene.json',sc)
        result=trial(opts,out,sc)
        put(finished,result)
        return result
    except Exception:
        traceback.print_exc()
        return {'name':name,'passed':False,'error':traceback.format_exc()}

def trial(opts,out,sc):
    config=opts.out/'planner.yaml'
    cfg=yaml.safe_load(config.read_text())
    bot=dict(cfg['robot'],dual_ackermann=cfg['dual_ackermann'])
    assert bot['kinematics']=='dual_ackermann' and cfg['control_period']==DT
    length,width=bot['length'],bot['width']
    half=math.hypot(length,width)/2.
    plant=PlanarPlant(bot)
    state=list(sc['start']);path=sc['path']
    assert sc['sensor']==mid.sensor_config()
    mid.save_metadata(out)
    sensor=mid.Sensor(cfg,sc['seed'])
    spec=sc['actors'];radii=[a['radius'] for a in spec]
    crowd=Wander(sc,half) if sc['mode']=='wander' else None
    fixed=dict(walls=sc['walls'],circles=sc['static'])
    Capture.backend=opts.out/'neupan_ros1_sim_backend'
    Capture.paced=False
    if opts.capture:os.environ['NEUPAN_FRAME_TRACE']='1'
    else:os.environ.pop('NEUPAN_FRAME_TRACE',None)
    os.environ.pop('NEUPAN_QP_TRACE',None)
    probe=Capture(config,P/'models/fw_mini.bin',out,path)
    applied=(0.,0.)
    trace=[];arrived=False
    min_ped=[100.]*len(spec);moving_near=[100.]*len(spec)
    points_reached=[];next_waypoint=1
    ped_ped=math.inf;ped_wall=math.inf
    x0,y0,x1,_=sc['walls'][0];y1=sc['walls'][1][-1]
    near_threshold=1.5
    try:
        for i in range(round(sc['timeout_s']/DT)):
            t=i*DT
            xy=crowd.pos if crowd else [scripted(a,t) for a in spec]
            circles=[(*p,r) for p,r in zip(xy,radii)]
            surfaces=sc['static']+[(*c,a.get('height',mid.SCENE['pedestrian_height'])) for c,a in zip(circles,spec)]
            frame=sensor.observe(state,sc['walls'],surfaces,applied,DT)
            if cfg.get('pan',{}).get('compensate_scan_age'):
                assert probe.call(f'SCAN_AGE {frame.age}\n')=='ACK'
            # An inclined 360-degree sensor cannot certify the rear sweep.
            # Require independent authorization, as on the hardware bridge.
            known=False
            assert probe.call('COVERAGE 0\n')=='ACK'
            result=probe.step(frame.pose,applied,frame.points,DT)
            status=json.loads(probe.call('STATUS\n'))
            if crowd:
                future=crowd.advance(state,applied)
                # Independent, continuously interpolated obstacle/obstacle
                # clearance, including the closest point between timestamps.
                for k,((x,y),r) in enumerate(zip(future,radii)):
                    ped_wall=min(ped_wall,x-x0-r,x1-x-r,y-y0-r,y1-y-r)
                    for j in range(k):
                        dx,dy=x-future[j][0],y-future[j][1]
                        if abs(dx)>3. or abs(dy)>3.:continue
                        u=xy[k][0]-xy[j][0]-dx
                        v=xy[k][1]-xy[j][1]-dy
                        q=min(1.,max(0.,-(u*dx+v*dy)/(u*u+v*v+1e-14)))
                        ped_ped=min(ped_ped,math.hypot(dx+q*u,dy+q*v)-r-radii[j])
                assert ped_ped>0. and ped_wall>0.
            if next_waypoint<len(path)-1 and math.dist(state[:2],path[next_waypoint])<=1.5:
                points_reached.append(round(t,2));next_waypoint+=1
            goal=math.dist(state[:2],path[-1])
            row=dict(t=round(t,2),x=state[0],y=state[1],yaw=state[2],v=applied[0],w=applied[1],
                     request=result[0],goal=goal,arrive=int(result[4]),hard=int(result[3]),
                     qp_fail=int(not result[2] and result[13]!=-1),ms=result[6],phase=int(result[10]),
                     tracks=status['dynamic_tracks'],solver_status=int(result[13]),raw=result[7],
                     planner_gap=result[5],strategy=status.get('strategy',''),reason=status.get('reason',''),
                     wait=int(result[16]),gap=100.,ped_gap=100.,fixed_gap=100.,min_sub=0,nearest=-1,
                     **frame.diagnostics(),coverage=int(known),scan_points=len(frame.points),actors=json.dumps(xy,separators=(',',':')))
            if not opts.finite:
                applied=tuple(result[:2])
                row.update(v=applied[0],w=applied[1])
            # Evaluate the actual rectangular footprint every 20 ms.
            v_cmd=tuple(result[:2])
            prev=xy
            for step in range(1,SUB+1):
                if opts.finite:applied=plant.apply(v_cmd,state[2],DT/SUB)
                state=plant.integrate(state,applied,DT/SUB)
                if crowd:
                    obs=[(x+(a-x)*step/SUB,y+(b-y)*step/SUB) for (x,y),(a,b) in zip(xy,future)]
                else:obs=[scripted(a,t+step*DT/SUB) for a in spec]
                ds=gaps(state,[(*p,r) for p,r in zip(obs,radii)],length*.5,width*.5)
                for k,g in enumerate(ds):
                    min_ped[k]=min(min_ped[k],g)
                    if math.dist(obs[k],prev[k])>=.1*DT/SUB:moving_near[k]=min(moving_near[k],g)
                prev=obs
                g1,g2=min(ds),clearance(state,fixed,length,width)
                row['ped_gap']=min(row['ped_gap'],g1)
                row['fixed_gap']=min(row['fixed_gap'],g2)
                if min(g1,g2)<row['gap']:
                    row.update(gap=min(g1,g2),min_sub=step,nearest=ds.index(g1) if g1<=g2 else -1)
            trace.append(row)
            arrived=bool(result[4]) and math.dist(state[:2],path[-1])<.12 and abs(applied[0])<.01
            if row['gap']<=0 or arrived:break
    finally:
        probe.close()
        if trace:
            with (out/'trace.csv').open('w',newline='') as f:
                writer=csv.DictWriter(f,fieldnames=trace[0]);writer.writeheader();writer.writerows(trace)
    with (out/'timing.csv').open() as f:tm=list(csv.DictReader(f))
    assert len(tm)==len(trace)
    phase=[r['phase'] for r in trace]
    v=np.array([r['v'] for r in trace]);w=np.array([r['w'] for r in trace])
    times=[r['ms'] for r in trace]
    dist=sum(math.hypot(b['x']-a['x'],b['y']-a['y']) for a,b in zip(trace,trace[1:]))
    duration=len(v)*DT
    stopped=[abs(r['v'])<.01 and r['goal']>.2 for r in trace]
    if any(v>.1):stopped[:np.argmax(v>.1)]=[False]*int(np.argmax(v>.1))
    zero=[abs(r['v'])<.01 and r['goal']>.2 and r['phase']==0 and
          not r['wait'] and int(b['solved']) for r,b in zip(trace,tm)]
    gap=min(r['gap'] for r in trace);qp=sum(r['qp_fail'] for r in trace)
    dmin=min(trace,key=lambda r:r['gap'])
    path_length=sum(math.dist(a,b) for a,b in zip(path,path[1:]))
    route_complete=arrived and next_waypoint==len(path)-1
    evts=[]
    if len(path)==2:
        lane=[dict(r,occupied=int(any(r['x']-.5*length<=x<=r['x']+3. and
              abs(y)<=.5*width+cfg['collision_threshold']+rr
              for (x,y),rr in zip(json.loads(r['actors']),radii)))) for r in trace]
        evts=recoveries(lane,stopped)
    result=dict(name=out.name,case=sc['kind'],seed=sc['seed'],chassis=sc['chassis'],frames=len(v),
          arrived=arrived,collision=gap<=0.,timeout_s=sc['timeout_s'],time=round(duration,2),
          reference_length=path_length,length=dist,ratio=dist/path_length,avg=dist/duration,
          progress_mps=path_length/duration if route_complete else None,route_complete=route_complete,
          waypoint_s=points_reached,anchor_min_m=[min(math.hypot(r['x']-x,r['y']-y) for r in trace) for x,y in path[1:-1]],
          peak=float(v.max()),over_half_s=round(float((v>.5).sum()*DT),2),
          gap=round(gap,5),gap_exact=gap,gap_s=round(dmin['t']+dmin['min_sub']*DT/SUB,2),nearest=dmin['nearest'],
          ped_gap=min(min_ped),fixed_gap=min(r['fixed_gap'] for r in trace),
          ped_minima=min_ped,near=sum(g<=near_threshold for g in min_ped),
          near_moving=sum(g<=near_threshold for g in moving_near),close=sum(g<.8 for g in min_ped),
          ped_ped=(ped_ped if math.isfinite(ped_ped) else None),ped_wall=ped_wall if crowd else None,
          offset=max(path_error((r['x'],r['y']),path) for r in trace),
          total_turn_deg=float(np.degrees(np.abs(np.diff([r['yaw'] for r in trace])).sum())),
          stop_s=round(DT*sum(stopped),2),drive_stop_s=round(DT*sum(a and p==0 for a,p in zip(stopped,phase)),2),
          spin_s=round(DT*sum(p==2 for p in phase),2),longest_stop=longest(stopped),solved_stall=longest(zero),
          stopped_count=sum(yes and (not k or not stopped[k-1]) for k,yes in enumerate(stopped)),
          wait_s=round(sum(r['wait'] for r in trace)*DT,2),events=evts,
          rms_jerk=round(float(np.sqrt(np.mean((np.diff(v,n=2)/DT**2)**2))),4),
          angular_accel_rms=float(np.sqrt(np.mean((np.diff(w)/DT)**2))),
          lateral_jerk_rms=float(np.sqrt(np.mean((np.diff(v*w)/DT)**2))),
          qp_fail=qp,hard=sum(r['hard'] for r in trace),pan_fail=sum(int(d['pan_fail']) for d in tm),
          mean_ms=float(np.mean(times)),p99=float(np.percentile(times,99)),max_ms=max(times),over100=sum(x>100 for x in times),
          passed=route_complete and gap>=cfg['collision_threshold'] and qp==0)
    return result

def main():
    p=argparse.ArgumentParser(description=__doc__)
    for k in ('binary','config','out'):p.add_argument(k,type=Path)
    p.add_argument('--fixtures',type=Path)
    p.add_argument('--kinds',default=','.join(KINDS))
    p.add_argument('--seeds',default=','.join(map(str,SEEDS)))
    p.add_argument('--cases',default='')
    p.add_argument('--finite',action='store_true')
    p.add_argument('--capture',action='store_true')
    p.add_argument('--resume',action='store_true')
    p.add_argument('-j',type=int,default=1)
    opts=p.parse_args()
    mid.check_pause()
    names=opts.cases.split(',') if opts.cases else [
        f'{k}_{seed}' for k in opts.kinds.split(',') for seed in opts.seeds.split(',')]
    assert len(names)==len(set(names)) and opts.j>0
    assert all(n.rsplit('_',1)[0] in KINDS for n in names)
    assert yaml.safe_load(opts.config.read_text())['collision_threshold']==.10
    opts.out=opts.out.resolve()
    opts.out.mkdir(parents=True,exist_ok=opts.resume)
    manifest=dict(binary=digest(opts.binary),config=digest(opts.config),names=names,sensor_model=mid.metadata(),delay=mid.SPEC["scan_age_s"]/DT,ideal_chassis=not opts.finite,
                  workers=opts.j,capture=opts.capture,mode='composite',vehicle_connected=False,**simulation_timing(opts.finite),
                  model=digest(P/'models/fw_mini.bin'),files={str(f.relative_to(P)):digest(f) for f in [
                      Path(__file__).resolve(),S/'worlds.py',S/'check_worlds.py',P/'test/tune_v11/matrix.py',
                      P/'test/tune_v11/evidence.py',P/'test/validate_speed.py',P/'test/validate_live_avoidance.py',
                      P/'scripts/planar_kinematics.py',P/'scripts/dual_ackermann_plant.py',P/'scripts/simulation_test.py']})
    fingerprint=opts.out/'versions.json'
    if opts.resume and fingerprint.exists():
        assert json.loads(fingerprint.read_text())==manifest
    else:
        shutil.copyfile(opts.config,opts.out/'planner.yaml')
        shutil.copy2(opts.binary,opts.out/'neupan_ros1_sim_backend')
        put(fingerprint,manifest)
    for k,f in [('config','planner.yaml'),('binary','neupan_ros1_sim_backend')]:
        assert manifest[k]==digest(opts.out/f)
    results=[]
    def collect(r):
        results.append(r)
        if 'error' in r:print(r['error'],flush=True);return
        print(('{name:16} {passed!s:5} goal={arrived!s:5}  t={time:5.1f} v={avg:.3f} g={gap:.3f} people={ped_gap:.3f} '
               'near={near_moving:2d} err={offset:.2f} stop={drive_stop_s:.1f} zero={solved_stall:.1f} '
               'qp={qp_fail}/{pan_fail} hard={hard} j={rms_jerk:.3f}').format(**r),flush=True)
    if opts.j>1:
        with concurrent.futures.ProcessPoolExecutor(max_workers=opts.j) as pool:
            work=[pool.submit(evaluate,(opts,n)) for n in names]
            for task in concurrent.futures.as_completed(work):collect(task.result())
    else:
        for n in names:collect(evaluate((opts,n)))
    results.sort(key=lambda r:names.index(r['name']))
    put(opts.out/'summary.json',results)
    print('Passed',sum(r['passed'] for r in results),'/',len(names),flush=True)
    if any('error' in r for r in results):return 2
    return int(any(not r['passed'] for r in results))

if __name__=='__main__':sys.exit(main())
