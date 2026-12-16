#!/usr/bin/env python3
"""Unmapped-obstacle closed loops: immutable global path, scan-only hazards."""
from pathlib import Path
import argparse,copy,csv,hashlib,json,math,sys,time,subprocess,select
import numpy as np
import yaml

PACKAGE=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(PACKAGE/'scripts'))
from planar_kinematics import PlanarPlant
from simulation_test import ray_range,clearance

NEAR_EXCLUSION=0.0  # Current perception keeps valid near-body returns.

class Probe:
    backend=None
    def __init__(self,config,model,out,path):
        self.log=(out/'backend.log').open('w')
        self.p=subprocess.Popen([str(self.backend),str(config),str(model),'--extended-diagnostics'],
            stdin=subprocess.PIPE,stdout=subprocess.PIPE,stderr=self.log,text=True,bufsize=1)
        request='PATH '+str(len(path))+'\n'
        for k,(x,y) in enumerate(path):
            a,b=(path[k],path[k+1]) if k+1<len(path) else (path[k-1],path[k])
            request+=f'{x} {y} {math.atan2(b[1]-a[1],b[0]-a[0])}\n'
        if self.call(request)!='READY':raise RuntimeError('Backend path setup failed')
    def call(self,request):
        self.p.stdin.write(request);self.p.stdin.flush()
        if not select.select([self.p.stdout],[],[],25.)[0]:raise RuntimeError('Core response timeout')
        answer=self.p.stdout.readline().strip()
        if not answer:raise RuntimeError('Core exited; see '+str(self.log.name))
        return answer
    def step(self,state,motion,points,dt=.1):
        if self.call(f'MEASURED {motion[0]} {motion[1]} {dt}\n')!='ACK':raise RuntimeError('Measured feedback rejected')
        request='STEP '+' '.join(map(str,state))+' '+str(len(points))+'\n'
        request+=''.join(f'{x} {y}\n' for x,y in points)
        return list(map(float,self.call(request).split()))
    def close(self):
        self.p.stdin.close();self.p.wait(timeout=5.);self.log.close()

def scan(state,scene,length,width):
    points=[]
    for angle in (-math.pi+np.arange(720)*math.pi/360):
        direction=(math.cos(state[2]+angle),math.sin(state[2]+angle))
        distance=ray_range(state[:2],direction,scene['circles'],scene['walls'],8.)
        if math.isfinite(distance) and distance>=.02:
            x,y=distance*math.cos(angle),distance*math.sin(angle)
            gap=math.hypot(max(abs(x)-length/2,0.),max(abs(y)-width/2,0.))
            if NEAR_EXCLUSION<=0. or gap>NEAR_EXCLUSION:
                points.append([state[0]+distance*direction[0],state[1]+distance*direction[1]])
    return points

def load_field_fixture():
    values=np.fromstring((PACKAGE/'test/data/field_local_avoidance_20261205.txt').read_text(),sep=' ')
    n,m=map(int,values[:2]);state=values[2:5].tolist()
    path=values[5:5+2*n].reshape(n,2).tolist();points=values[5+2*n:].reshape(m,2)
    return state,path,points

def point_world_scan(state,points,length,width):
    c,s=math.cos(state[2]),math.sin(state[2]);local=(points-state[:2])@np.array([[c,-s],[s,c]])
    gaps=np.hypot(np.maximum(abs(local[:,0])-length/2,0),np.maximum(abs(local[:,1])-width/2,0))
    radii=np.linalg.norm(local,axis=1);angle=np.arctan2(local[:,1],local[:,0])
    bins=np.rint((angle+math.pi)/(math.pi/360)).astype(int)%720;selected={}
    for i in range(len(points)):
        if not .02<=radii[i]<=8. or (NEAR_EXCLUSION>0. and gaps[i]<=NEAR_EXCLUSION):continue
        j=bins[i]
        if j not in selected or radii[i]<radii[selected[j]]:selected[j]=i
    return points[[selected[j] for j in sorted(selected)]],float(gaps.min())



def scenarios():
    return [
        dict(name='front_center',circles=[(2.,0.,.2)]),
        dict(name='front_left015',circles=[(2.,.15,.2)]),
        dict(name='front_right015',circles=[(2.,-.15,.2)]),
        dict(name='side055',circles=[(2.,.55,.2)]),
        dict(name='two_unmapped',circles=[(2.,.35,.2),(3.3,-.3,.2)],goal=[5.,0.]),
        dict(name='appears_while_driving',circles=[(2.2,.10,.2)],appear=4.),
        dict(name='disappears_while_driving',circles=[(2.,.15,.2)],disappear=10.),
        dict(name='empty_room',circles=[]),
        dict(name='narrow_clear',circles=[],half_width=.65),
        dict(name='no_feasible_detour',circles=[(2.,0.,.3)],half_width=.65,expected_arrival=False),
        dict(name='blocked_while_driving',circles=[(2.,0.,.3)],half_width=.65,appear=4.,expected_arrival=False),
        dict(name='existing_detour',circles=[(2.,.15,.2)],path=[[0.,0.],[.7,0.],[1.3,-1.],[2.7,-1.],[3.3,0.],[4.,0.]]),
        dict(name='rotated45',circles=[(2.,.15,.2)],rotation=math.pi/4),
        dict(name='right_angle_clear',circles=[],goal=[2.,2.],path=[[0.,0.],[2.,0.],[2.,2.]]),
        dict(name='field_snapshot',circles=[],field_snapshot=True),
        dict(name='heading_43deg_new_obstacle',circles=[(2.,.1,.2)],initial_pose=[0.,.43,.75]),
    ]


def run(case,cfg,model,root):
    out=root/case['name'];out.mkdir(parents=True,exist_ok=False)
    config=yaml.safe_load(cfg.read_text());body=copy.deepcopy(config['robot']);body['dual_ackermann']=config['dual_ackermann']
    plant=PlanarPlant(body);angle=case.get('rotation',0.);c,s=math.cos(angle),math.sin(angle)
    matrix=np.array([[c,-s],[s,c]])
    def rotated(x):return (matrix@np.asarray(x)).tolist()
    goal=rotated(case.get('goal',[4.,0.]));path=[rotated(p) for p in case.get('path',[[0.,0.],case.get('goal',[4.,0.])])]
    state=case.get('initial_pose',[0.,0.,angle])[:];motion=(0.,0.);half=case.get('half_width',3.)
    field_points=None
    if case.get('field_snapshot'):
        state,path,field_points=load_field_fixture();goal=path[-1]
    before=hashlib.sha256(np.asarray(path).tobytes()).hexdigest()
    corners=[(-2.,-half),(7.,-half),(7.,half),(-2.,half)]
    walls=[(*rotated(a),*rotated(b)) for a,b in zip(corners,corners[1:]+corners[:1])]
    circles=[(*rotated(q[:2]),q[2]) for q in case['circles']]
    probe=Probe(cfg,model,out,path);trace=[];hold=0;began=False;low_run=max_low=0.;started=time.monotonic()
    try:
        for k in range(1000):
            t=k*.1;visible=case.get('appear',-1)<=t<case.get('disappear',math.inf)
            scene=dict(circles=circles if visible else [],walls=walls)
            if field_points is None:
                points=scan(state,scene,body['length'],body['width'])
                true=clearance(state,scene,body['length'],body['width'])
            else:
                points,true=point_world_scan(state,field_points,body['length'],body['width'])
            r=probe.step(state,motion,points);v,w=r[:2]
            error=math.hypot(state[0]-goal[0],state[1]-goal[1]);speed=abs(motion[0])
            if speed>.025:began=True
            low_run=low_run+.1 if began and speed<.02 and error>.2 else 0.
            max_low=max(max_low,low_run)
            trace.append(dict(time=t,x=state[0],y=state[1],yaw=state[2],v=v,w=w,
                applied_v=motion[0],applied_w=motion[1],true_clearance=true,dune_distance=r[5],
                solved=bool(r[2]),solver_status=int(r[13]),stop=bool(r[3]),arrive=bool(r[4]),
                planner_ms=r[6],local_active=bool(r[15]),local_blocked=bool(r[16]),local_replans=int(r[17]),
                goal_error=error,obstacle_present=visible))
            if r[4] and error<.12:break
            hold=hold+1 if k>20 and abs(motion[0])+abs(motion[1])<.005 else 0
            if hold>=60 or true<=0.:break
            for _ in range(5):
                motion=plant.apply((v,w),state[2],.02,emergency=bool(r[3]))
                state=plant.integrate(state,motion,.02)
    finally:probe.close()
    with (out/'trajectory.csv').open('w') as f:
        writer=csv.DictWriter(f,trace[0].keys());writer.writeheader();writer.writerows(trace)
    arrived=trace[-1]['arrive'];minimum=min(r['true_clearance'] for r in trace)
    expected=case.get('expected_arrival',True);failures=sum(not r['solved'] and r['solver_status']!=-1 for r in trace)
    result=dict(name=case['name'],expected_arrival=expected,arrived=arrived,
        passed=arrived==expected and minimum>=config['collision_threshold'] and failures==0,
        collision_threshold=config['collision_threshold'],
        min_true_clearance=minimum,goal_error=trace[-1]['goal_error'],sim_seconds=trace[-1]['time'],
        collision_stop_cycles=sum(r['stop'] for r in trace),failed_qp=failures,
        longest_low_speed=max_low,local_replans=max(r['local_replans'] for r in trace),
        local_wait_cycles=sum(r['local_blocked'] for r in trace),
        max_v=max(abs(r['v']) for r in trace),max_w=max(abs(r['w']) for r in trace),
        planner_mean_ms=float(np.mean([r['planner_ms'] for r in trace])),
        planner_p95_ms=float(np.percentile([r['planner_ms'] for r in trace],95)),
        planner_max_ms=max(r['planner_ms'] for r in trace),elapsed_seconds=time.monotonic()-started,
        global_path=path,global_path_sha256=before,global_path_unchanged=before==hashlib.sha256(np.asarray(path).tobytes()).hexdigest(),
        obstacle_circles=circles,walls=walls,source_config=str(cfg),
        model_sha256=hashlib.sha256(model.read_bytes()).hexdigest(),case=case,
        clearance_source='recorded_scan_points' if field_points is not None else 'analytic_obstacle_surface')
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps({k:v for k,v in result.items() if k not in ('global_path','walls','case','obstacle_circles')}),flush=True)
    return result


def main():
    parser=argparse.ArgumentParser();parser.add_argument('--config',type=Path,default=PACKAGE/'config/fw_mini_dual_ackermann_navigation.yaml')
    parser.add_argument('--model',type=Path,default=PACKAGE/'models/fw_mini.bin')
    parser.add_argument('--backend',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True);parser.add_argument('--cases',default='all')
    parser.add_argument('--near-exclusion',type=float,default=0.0)
    parser.add_argument('--tight-passages',action='store_true')
    args=parser.parse_args();Probe.backend=args.backend.resolve();root=args.output.resolve();root.mkdir(parents=True,exist_ok=False)
    global NEAR_EXCLUSION
    if not math.isfinite(args.near_exclusion) or args.near_exclusion<0.:parser.error('invalid near exclusion')
    NEAR_EXCLUSION=args.near_exclusion
    chosen=scenarios();names=args.cases.split(',')
    if args.tight_passages:
        chosen += [dict(name='clear_passage_16cm',circles=[],half_width=.34),
                   dict(name='clear_passage_15cm',circles=[],half_width=.33)]
    if args.cases!='all':chosen=[c for c in chosen if c['name'] in names]
    result=[]
    for case in chosen:
        result.append(run(case,args.config.resolve(),args.model.resolve(),root))
        (root/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    print('TOTAL',len(result),'PASS',sum(r['passed'] for r in result),flush=True)
    return 0 if all(r['passed'] for r in result) else 1


if __name__=='__main__':raise SystemExit(main())
