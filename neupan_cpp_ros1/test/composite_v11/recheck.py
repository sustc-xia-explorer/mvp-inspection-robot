"""Independently replay chassis microsteps and score the recorded scene.

This module never starts a solver. It validates scenario metadata, actual
motion, timings, clearance, event definitions and the sequence of waypoints.
"""
import csv,json,math,sys,itertools
from pathlib import Path
from functools import lru_cache
import numpy as np
S=Path(__file__).resolve().parent
P=S.parents[1]
sys.path[:0]=[str(P/'test/tune_v11'),str(P/'test'),str(P/'scripts')]
import evidence as ev
from dynamic_obstacles import DynamicObstacles
from planar_kinematics import PlanarPlant
from simulation_test import clearance,path_error
import core_showcase
from worlds import scene as world_spec,scripted,Wander
from suite import digest

def writecsv(path,rows):
    if not rows:return
    with path.open('w',encoding='utf-8-sig',newline='') as f:
        keys=list(dict.fromkeys(k for r in rows for k in r))
        writer=csv.DictWriter(f,fieldnames=keys)
        writer.writeheader()
        writer.writerows({k:(json.dumps(v,ensure_ascii=False) if isinstance(v,(dict,list)) else v) for k,v in r.items()} for r in rows)

@lru_cache(None)
def manifest(folder):
    m=ev.load(folder/'versions.json')
    assert m['config']==digest(folder/'planner.yaml')
    assert m['binary']==digest(folder/'neupan_ros1_sim_backend')
    assert m['model']==digest(P/'models/fw_mini.bin')
    assert not m['vehicle_connected'] and m['capture']
    if 'sensor_model' in m:
        spec=m['sensor_model']['profile']
        assert spec['model']=='Livox-Mid-360S'
        assert math.isclose(m['delay']*.1,spec['scan_age_s'],abs_tol=1e-9)
    else:
        assert m['delay']==2
    return m

def records(folder,results,device,profile):
    m=manifest(folder)
    for it in ev.load(folder/'summary.json'):
        if it['name'] not in m['names'] or it['name'] not in results:continue
        yield dict(device=device,profile=str(profile),name=it['name'],chassis=it['chassis'],
                   folder=str(folder),item=it)

def scenario(d,it):
    sc=ev.geometry(d,it)
    m=manifest(d)
    assert sc['initial_actor_time']==0 and sc['laser_lag_ticks']==m['delay']
    if 'sensor_model' in m:
        assert sc['sensor']==m['sensor_model']['sensor']
        assert ev.load(d/it['name']/'sensor_model.json')==m['sensor_model']
    assert sc['command_lag_ticks']==int(sc['chassis']=='finite')
    assert sc['chassis']==it['chassis']
    if it['case'] in core_showcase.SCENES:
        start,path,walls,fixed,people=core_showcase.scene(it['case'],it['seed'])
        expected=json.loads(json.dumps(dict(start=start,path=path,walls=walls,static=fixed,actors=people)))
    else:
        expected=world_spec(it['case'],it['seed'])
        if 'sensor_model' not in m and it['case']!='plaza20':
            expected.update(range_m=8.,fov_deg=180,rays=361)  # archived indoor fixtures
    assert all(sc[k]==v for k,v in expected.items()),d/it['name']
    return sc

def integrate(sc,ctl,it,rows,tm,xy):
    robot=dict(ctl['robot'],dual_ackermann=ctl['dual_ackermann'])
    length,width=robot['length'],robot['width']
    plant=PlanarPlant(robot)
    body=math.hypot(length,width)*.5
    actors=sc['actors'];radii=[a['radius'] for a in actors]
    old='mode' not in sc
    legacy=DynamicObstacles(dict(seed=it['seed'],objects=actors)) if old else None
    wander=Wander(sc,body) if sc.get('mode')=='wander' else None
    fixed=dict(walls=sc['walls'],circles=sc['static'])
    finite=sc['chassis']=='finite'
    pos=sc['start'];prev=request=(0.,0.)
    allgap=(math.inf,);human=(math.inf,)
    moving_near=[math.inf]*len(actors)
    individual=moving_near[:]
    microgap=[];walking=[];actor_path=[0.]*len(actors)
    for i,(r,d) in enumerate(zip(rows,tm)):
        t=.1*i
        assert math.dist([float(r[k]) for k in ('x','y','yaw')],pos)<1e-7
        if wander:
            assert max(math.dist(p,q) for p,q in zip(wander.pos,xy[i]))<1e-7
            future=wander.advance(pos,prev)
        elif not old:
            assert max(math.dist(scripted(a,t),p) for a,p in zip(actors,xy[i]))<1e-7
        v=tuple(float(r[k]) for k in ('v','w'))
        if finite:assert math.dist(prev,v)<1e-7
        else:assert math.dist([float(r['request']),float(d['w_request'])],v)<1e-7
        q=xy[i];closest=math.inf;pg=math.inf
        for k in range(1,6):
            if finite:v=plant.apply(request,pos[2],.02)
            pos=plant.integrate(pos,v,.02)
            ts=t+k*.02
            if old:
                legacy.update(ts)
                people=legacy.circles()
            elif wander:
                people=[(x+(a-x)*k/5,y+(b-y)*k/5,r) for (x,y),(a,b),r in zip(xy[i],future,radii)]
            else:people=[(*scripted(a,ts),a['radius']) for a in actors]
            gap=clearance(pos,fixed,length,width)
            allgap=min(allgap,(gap,ts,-1,v[0]))
            for j,circle in enumerate(people):
                h=clearance(pos,dict(circles=[circle],walls=[]),length,width)
                ds=math.dist(q[j][:2],circle[:2]);actor_path[j]+=ds
                if ds>=.002:moving_near[j]=min(moving_near[j],h)
                individual[j]=min(individual[j],h);pg=min(pg,h)
                human=min(human,(h,ts,j,v[0]))
                allgap=min(allgap,(h,ts,j,v[0]))
            closest=min(closest,gap,pg)
            q=people
        walking.append(pg if actors else None)
        assert abs(closest-float(r['gap']))<1e-6,(it['name'],i,closest,r['gap'])
        microgap.append(closest)
        prev=v
        request=float(r['request']),float(d['w_request'])
    assert abs(allgap[0]-it['gap_exact'])<1e-6
    if not old:
        assert abs(human[0]-it['ped_gap'])<1e-6
        assert it['near_moving']==sum(a<=1.5 for a in moving_near)
        assert max(abs(p-q) for p,q in zip(individual,it['ped_minima']))<1e-7
    return dict(gap_cm=100*allgap[0],gap_s=round(allgap[1],2),nearest=allgap[2],
                gap_v=allgap[3],human_cm=100*human[0] if actors else None,
                human_s=round(human[1],2) if actors else None,
                near=sum(a<=1.5 for a in individual),near_moving=sum(a<=1.5 for a in moving_near),
                close=sum(a<.80 for a in individual),walked=sum(a>.10 for a in actor_path)),walking

def material(entry):
    d=Path(entry['folder'])
    it=entry['item']
    assert manifest(d)['ideal_chassis']==(it['chassis']=='ideal')
    rows,tm=ev.traces(d,it)
    sc=scenario(d,it)
    xy=ev.positions(sc,it,rows)
    return d,it,rows,tm,sc,xy

def metrics(entry):
    d,it,rows,tm,sc,xy=material(entry)
    ctl=ev.config(d)
    frames=ev.telemetry(d,it,rows)
    assert len(frames)==len(tm)==it['frames']==len(rows) and 'plan' in frames[0]
    verified,human=integrate(sc,ctl,it,rows,tm,xy)
    v,w,yaw,x,y,gap=[np.array([float(r[key]) for r in rows]) for key in ('v','w','yaw','x','y','gap')]
    path=sc['path']
    t=np.arange(len(rows))*.1
    duration=it['time']
    speed=np.hypot(np.diff(x),np.diff(y))
    path_m=sum(math.dist(a,b) for a,b in zip(path,path[1:]))
    total=speed.sum()
    assert abs(len(rows)*.1-duration)<1e-6
    errors=[path_error((u,vv),path) for u,vv in zip(x,y)]
    stops=[abs(z)<.01 and float(a['goal'])>.2 for z,a in zip(v,rows)]
    if any(v>.1):stops[:np.argmax(v>.1)]=[False]*int(np.argmax(v>.1))
    assert abs(sum(stops)*.1-it['stop_s'])<1e-6
    spans=[sum(1 for _ in g) for flag,g in itertools.groupby(stops) if flag]
    events=[]
    if len(path)==2:
        lane=ev.lane_rows(sc,xy,rows,ctl)
        events=ev.recoveries(lane,stops)
    if 'events' in it:assert events==it['events']
    rec=[e['recovery_s'] for e in events]
    ids=[]
    for cx,cy,r in sc['static']:
        if abs(cy)<=r+ctl['collision_threshold']+ctl['robot']['width']*.5:
            ix=int(np.argmin(abs(x-cx)))
            if abs(x[ix]-cx)<.1:ids.append((cx,'L' if y[ix]>cy else 'R'))
    passed=it['passed']
    anchors=[];j=0
    for px,py in path[1:-1]:
        hit=next((i for i in range(j,len(rows)) if math.hypot(x[i]-px,y[i]-py)<=1.5),None)
        if hit is None:break
        j=hit+1;anchors.append(round(t[hit],2))
    if 'waypoint_s' in it:assert it['waypoint_s']==anchors
    assert passed==(it['arrived'] and len(anchors)==len(path)-2 and gap.min()>=.1 and not it['qp_fail'])
    assert bool(it['collision'])==bool(gap.min()<=0.)
    assert sum(int(a['hard']) for a in rows)==it['hard']
    assert sum(int(a['pan_fail']) for a in tm)==it['pan_fail']
    assert it['rms_jerk']==round(float(np.sqrt(np.mean((np.diff(v,n=2)/.1**2)**2))),4)
    lead={k:entry[k] for k in ('profile','device','chassis','name')}
    record=dict(**lead,case=it['case'],seed=it['seed'],fixed='mode' not in sc,
                success=passed,arrived=it['arrived'],waypoint_s=anchors,collision=it['collision'],
                timeout_s=sc.get('timeout_s',135),time=duration,avg=float(total/duration),length_m=float(total),
                progress_mps=path_m/duration if it['arrived'] and len(anchors)==len(path)-2 else None,
                ratio=float(total/path_m),peak_mps=float(v.max()),cruise_s=it['over_half_s'],
                **verified,offset_cm=100*max(errors),offset_s=.1*int(np.argmax(errors)),
                sides=''.join(item[1] for item in sorted(ids)),stop_s=it['stop_s'],stops=len(spans),
                longest_s=.1*max([0]+spans),drive_stop_s=it.get('drive_stop_s',it['stop_s']),
                spin_s=it.get('spin_s',0.),wait_s=.1*sum(int(r['wait']) for r in rows),
                solved_stall=it['solved_stall'],qp_fail=it['qp_fail'],pan_fail=it['pan_fail'],hard=it['hard'],
                recover=rec,turn_deg=float(np.degrees(abs(np.diff(yaw)).sum())),
                jerk=it['rms_jerk'],lat_jerk=float(np.sqrt(np.mean(np.diff(w*v)**2))/.1),
                yaw_accel=float(np.sqrt(np.mean(np.diff(w)**2))/.1),frames=len(tm),over100=it['over100'],
                risk=bool(gap.min()<.03))
    timings=np.array([[float(row[k]) for k in ('dune_ms','nrmp_ms','osqp_ms','ms','roundtrip_ms')] for row in tm])
    assert np.all(timings>=0.) and np.all(timings[:,3]+.01>=timings[:,0]+timings[:,1])
    for key,data in zip(('dune','nrmp','osqp','frame','pipe'),timings.T):
        record.update({key+'_mean':float(data.mean()),key+'_p99':float(np.percentile(data,99)),key+'_max':float(data.max())})
    return record,[dict(**lead,**e) for e in events],human,timings
