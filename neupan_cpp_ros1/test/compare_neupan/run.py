#!/usr/bin/env python3
"""Single-process, CPU-only upstream v. FW-mini comparison. No ROS or CAN."""
import argparse, gzip, collections, csv, hashlib, importlib.metadata, json, math, os
from pathlib import Path
import platform, shutil, subprocess, sys, time
for var in ('OMP_NUM_THREADS','OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','NUMEXPR_NUM_THREADS'):
    os.environ[var]='1'
import numpy as np
import yaml
ROOT=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(ROOT/'test'))
from validate_speed import mid, clearance, PlanarPlant, Probe
import torch, ecos, neupan as upstream
from neupan import neupan
torch.set_num_threads(1)
torch.set_num_interop_threads(1)
torch.set_grad_enabled(False)
torch.manual_seed(7)
DT=.10
F04=ROOT/'test/data/fw_mini_speed_v11_ipc_sim.yaml'
WEIGHTS=ROOT.parent/'tools/model/fw_mini/model_5000.pth'
MODEL=ROOT/'models/fw_mini.bin'
CFG=yaml.safe_load(F04.read_text())
ROBOT=dict(CFG['robot'],dual_ackermann=CFG['dual_ackermann'])
SHARED={k:CFG[k] for k in ('receding','step_time','ref_speed','collision_threshold')}
SHARED['robot']=dict(CFG['robot'],kinematics='diff')
SHARED['ipath']={k:v for k,v in CFG['ipath'].items() if k!='arc_length_sampling'}
SHARED['pan']={k:CFG['pan'][k] for k in ('iter_num','dune_max_num','nrmp_max_num','iter_threshold')}
SHARED['adjust']={k:CFG['adjust'][k] for k in ('q_s','p_u','eta','d_max','d_min','ro_obs','bk')}
CASES=('straight','slalom','bend','door','crossing','oncoming','block','reversal')
SEEDS=(7,19,42)

def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()

def scene(name,seed):
    """8 x 7 m room. Scheduled pedestrians cannot react to planner output."""
    rng=np.random.default_rng(seed)
    k=float(rng.uniform(-.08,.08))
    r=float(rng.uniform(.16,.22))
    path=[(-3.,0.),(3.,0.)]
    walls=[(-4.,-3.,4.,-3.),(4.,-3.,4.,4.),(4.,4.,-4.,4.),(-4.,4.,-4.,-3.)]
    fixed=[]; motion=[]
    if name=='straight':
        walls.extend([(-3.6,y,3.6,y) for y in (-1.1,1.1)])
    elif name=='slalom':
        path=[(float(x),float(.42*(1-math.cos(math.pi*(x+3)/3)))) for x in np.linspace(-3.,3.,51)]
        fixed=[(-1.8,1.16+k,r),(0.,.02+k,r),(1.8,1.16+k,r)]
    elif name=='bend':
        path=[(-3.,0.)]+[(float(1.15*math.sin(a)),float(1.15*(1-math.cos(a)))) for a in np.linspace(0,math.pi/2,19)]+[(1.15,3.)]
        walls.extend([(-3.6,-1.,2.15,-1.),(2.15,-1.,2.15,3.6),(-3.6,1.,.15,1.),(.15,1.,.15,3.6)])
    elif name=='door':
        fixed=[(-1.,-.92,r),(-1.,1.,.18),(0.,k+.60+r,r),(0.,k-.60-r,r),(1.35,.92,.2)]
    elif name=='crossing':
        motion=[(0.,.15+k,-2.25),(7.5,.15+k,2.25)]
    elif name=='oncoming':
        motion=[(0.,2.9,.1+k),(3.5,.8,.1+k),(5.,.05,.83+k),(10.,-2.95,.83+k)]
        fixed=[(-.42,-1.02,.22),(.42,1.58,.20)]
    elif name=='block':
        motion=[(0.,.40+k,-1.5),(2.5,.40+k,0.),(6.5,.40+k,0.),(10.,.40+k,2.1)]
    elif name=='reversal':
        motion=[(0.,.40+k,-1.55),(3.5,.40+k,.55),(7.,.40+k,-1.55)]
    else:raise ValueError(name)
    # Explicit input spacing just below dt*ref_speed. Both implementations
    # receive the same points and headings. No straight-line shortcut at bends.
    dense=[path[0]]
    for a,b in zip(path,path[1:]):
        n=math.ceil(math.dist(a,b)/.110)
        dense.extend([(a[0]+(b[0]-a[0])*i/n,a[1]+(b[1]-a[1])*i/n) for i in range(1,n+1)])
    start=[-3.,float(rng.uniform(-.045,.045)),float(rng.uniform(-.025,.025))]
    return dict(name=name,seed=seed,start=start,path=dense,walls=walls,fixed=fixed,motion=motion)

def actor(sc,t):
    frames=sc['motion']
    if not frames:return []
    ts,x,y=zip(*frames)
    return [(float(np.interp(t,ts,x)),float(np.interp(t,ts,y)),.18)]

def route(path):
    a=np.array(path);d=np.diff(a,axis=0)
    yaw=np.arctan2(d[:,1],d[:,0])
    return [np.array([[x],[y],[yaw[min(i,len(yaw)-1)]],[1.]]) for i,(x,y) in enumerate(path)]

def metrics(stages):
    return dict(iters=len(stages),flow_ms=sum(s[0] for s in stages),
                dune_ms=sum(s[1] for s in stages),nrmp_ms=sum(s[2]+s[3] for s in stages),
                solver_ms=sum(s[4] for s in stages),stages=json.dumps(stages,separators=(',',':')))

class Native:
    def __init__(self,mode,sc,out,shared):
        self.dual=mode=='f04'
        cfg=F04 if self.dual else shared.with_name('fast.yaml') if mode=='fast' else shared
        self.probe=Probe(cfg,MODEL,out,sc['path'])
    def step(self,state,motion,points):
        if self.dual:
            # A known, obstacle-free rotational sweep is not assumed here.
            a=self.probe.step(state,motion,points,DT)
        else:
            a=list(map(float,self.probe.call('STEP '+' '.join(map(str,state))+' '+str(len(points))+' '+
                  ' '.join(str(x) for pt in points for x in pt)+'\n').split()))
        stages=json.loads(self.probe.call('TIMING\n'))
        info=json.loads(self.probe.call('STATUS\n'))
        plan=json.loads(self.probe.call('PLAN\n'))
        return dict(plan=json.dumps(plan,separators=(',',':')),frame_ms=a[6],cmd_v=a[0],cmd_w=a[1],stop=int(a[3]),arrive=int(a[4]),
                    failed=int(any(s[5]!=1 for s in stages)),tracks=info['dynamic_tracks'],**metrics(stages))
    def close(self):
        self.probe.close()

class Original:
    """Time the original layer calls without editing any upstream file."""
    def __init__(self,mode,sc,out,shared):
        self.plan=neupan.init_from_yaml(str(shared),pan=dict(SHARED['pan'],dune_checkpoint=str(WEIGHTS)))
        self.plan.set_initial_path(route(sc['path']))
        self.plan.eval()
        pan=self.plan.pan
        self.ecos=ecos.solve
        def timed(fn,key):
            def call(*args,**kwargs):
                t=time.perf_counter_ns()
                try:value=fn(*args,**kwargs)
                finally:self.parts[key].append((time.perf_counter_ns()-t)*1e-6)
                if key=='solver':self.parts['status'].append(int(value['info']['exitFlag']))
                return value
            return call
        pan.generate_point_flow=timed(pan.generate_point_flow,'flow')
        pan.dune_layer.forward=timed(pan.dune_layer.forward,'dune')
        pan.nrmp_layer.forward=timed(pan.nrmp_layer.forward,'nrmp')
        # This nested measure is diagnostic only. Never add it to NRMP.
        ecos.solve=timed(self.ecos,'solver')
    def step(self,state,motion,points):
        self.parts=collections.defaultdict(list)
        x=np.asarray(state,dtype=float).reshape(3,1)
        p=np.asarray(points,dtype=float).T
        t=time.perf_counter_ns()
        action,info=self.plan(x,p)
        elapsed=(time.perf_counter_ns()-t)*1e-6
        data=self.parts
        n=len(data['nrmp'])
        assert n==len(data['dune'])==len(data['flow'])==len(data['solver']),[n,list(map(len,data.values()))]
        stages=[[data['flow'][i],data['dune'][i],0.,data['nrmp'][i],data['solver'][i],data['status'][i]] for i in range(n)]
        plan=[] if info['arrive'] else info['state_tensor'].detach().cpu().numpy().T.tolist()
        return dict(plan=json.dumps(plan,separators=(',',':')),frame_ms=elapsed,cmd_v=float(action[0,0]),cmd_w=float(action[1,0]),
                    stop=int(info['stop']),arrive=int(info['arrive']),failed=int(any(x!=0 for x in data['status'])),tracks=None,**metrics(stages))
    def close(self):
        ecos.solve=self.ecos

def replay_inputs(sc):
    a=np.asarray(sc['path'])
    ds=np.linalg.norm(np.diff(a,axis=0),axis=1)
    ss=np.r_[0.,np.cumsum(ds)]
    yaw=np.unwrap(np.arctan2(*np.diff(a,axis=0).T[::-1]))
    sensor=mid.Sensor(CFG,sc["seed"])
    for i in range(65):
        t=DT*i;dist=.70*t
        xy=[float(np.interp(dist,ss,x)) for x in a.T]
        angle=float(np.interp(dist,ss[:-1],yaw))
        state=[xy[0],xy[1]+.025*math.cos(t),angle+.012*math.sin(t)]
        w=(float(np.interp(dist+.07,ss[:-1],yaw))-angle)/DT
        circles=sc['fixed']+[(*p,mid.SCENE['pedestrian_height']) for p in actor(sc,t)]
        frame=sensor.observe(state,sc['walls'],circles,(.70,w))
        yield list(frame.pose),[.70,w],frame.points

def feasible_request(v,w):
    # Identical gear-6 forward rolling cone for both position controllers.
    # A spin requires permission, which is absent in these moving scenarios.
    cfg=ROBOT['dual_ackermann']
    tan=math.tan(cfg['rolling_steering_limit'])
    curvature=tan/(cfg['axle_distance']/2.+cfg['track_width']*tan/2.)
    v=max(0.,min(v,ROBOT['max_speed'][0]))
    w=float(np.clip(w,-curvature*v,curvature*v))
    bound=v+.5*math.hypot(cfg['axle_distance'],cfg['track_width'])*abs(w)
    scale=min(1.,cfg['wheel_speed_limit']/max(bound,1.e-9))
    return v*scale,w*scale

def run(root,sc,kind,mode,shared,inputs):
    out=root/kind/(sc['name']+'_'+str(sc['seed']))/mode
    out.mkdir(parents=True)
    mid.save_metadata(out)
    sensor=mid.Sensor(CFG,sc["seed"])
    p=(Original if mode=='py' else Native)(mode,sc,out,shared)
    state=sc['start'][:];path=np.array(sc['path'])
    a=path[:-1];d=np.diff(path,axis=0);d2=(d*d).sum(axis=1)
    motion=(0.,0.);plant=PlanarPlant(ROBOT)
    rows=[];status='replay' if kind=='replay' else 'timeout'
    length=0.;idle=0;elapsed=0.;arrival=None
    try:
        for i in range(len(inputs) if kind=='replay' else 350):
            t=i*DT
            if kind=='replay':
                state,motion,points=inputs[i]
            else:
                circles=sc['fixed']+[(*p,mid.SCENE['pedestrian_height']) for p in actor(sc,t)]
                frame=sensor.observe(state,sc['walls'],circles,motion)
                points=frame.points
            result=p.step(state if kind=='replay' else list(frame.pose),motion,points)
            rest=result['frame_ms']-result['dune_ms']-result['nrmp_ms']-result['flow_ms']
            assert rest>=-1e-6 and np.isfinite([result['cmd_v'],result['cmd_w'],rest]).all()
            row=dict(frame=i,t=round(t,3),warmup=int(kind=='replay' and i<5),points=len(points),
                     x=state[0],y=state[1],yaw=state[2],v=motion[0],w=motion[1],
                     **result,other_ms=rest)
            rows.append(row)
            if kind=='replay':continue
            gap=math.inf
            if result['arrive'] and arrival is None:arrival=t
            request=(result['cmd_v'],result['cmd_w']) if arrival is None else (0.,0.)
            u=feasible_request(*request) if kind=='loop' else request
            row.update(limited=int(math.dist(request,u)>1.e-5),requested_v=u[0],requested_w=u[1])
            for j in range(5):
                motion=plant.apply(u,state[2],DT/5,emergency=bool(result['stop'])) if kind=='loop' else u
                state=plant.integrate(state,motion,DT/5)
                length+=abs(motion[0])*DT/5
                elapsed=t+(j+1)*DT/5
                env=dict(circles=sc['fixed']+actor(sc,elapsed),walls=sc['walls'])
                gap=min(gap,clearance(state,env,ROBOT['length'],ROBOT['width']))
                if gap<=0:break
            offset=state[:2]-a
            fraction=np.clip((offset*d).sum(axis=1)/d2,0,1)
            err=np.linalg.norm(offset-fraction[:,None]*d,axis=1).min()
            goal=math.dist(state[:2],path[-1])
            row.update(end_x=state[0],end_y=state[1],end_yaw=state[2],end_v=motion[0],end_w=motion[1],
                       gap=gap,cte=err,goal=goal,distance=length)
            if gap<=0:status='collision';break
            if arrival is not None and abs(motion[0])<.01 and abs(motion[1])<.02:
                status='arrived' if goal<=.10 else 'outside';break
            idle=idle+1 if abs(motion[0])<.01 and abs(motion[1])<.02 else 0
            if idle>=80 and (not sc['motion'] or elapsed>=sc['motion'][-1][0]+2):
                status='stopped';break
    finally:
        p.close()
        if rows:
            with (out/'frames.csv').open('w') as f:
                w=csv.DictWriter(f,fieldnames=rows[0]);w.writeheader();w.writerows(rows)
    arr=[r for r in rows if not r['warmup']]
    summary=dict(kind=kind,name=sc['name'],seed=sc['seed'],mode=mode,status=status,frames=len(arr),
                 failed=sum(r['failed'] for r in arr),over100=sum(r['frame_ms']>100 for r in arr),
                 **{k:float(np.mean([r[k] for r in arr])) for k in ('dune_ms','nrmp_ms','frame_ms','flow_ms','other_ms','iters')})
    if kind!='replay':
        summary.update(first_arrive_s=arrival,limited=sum(r['limited'] for r in rows),seconds=elapsed,mean_v=length/elapsed,peak_v=max(r['end_v'] for r in rows),
                       min_gap=min(r['gap'] for r in rows),goal=goal,rmse=float(np.sqrt(np.mean([r['cte']**2 for r in rows]))),
                       max_cte=max(r['cte'] for r in rows),length=length)
    (out/'summary.json').write_text(json.dumps(summary,indent=2))
    print(kind,sc['name'],sc['seed'],mode,len(arr),status,round(summary['frame_ms'],3),'ms/frame',flush=True)
    return summary

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--backend',type=Path,required=True)
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--smoke',action='store_true')
    args=parser.parse_args()
    mid.check_pause()
    out=args.output.resolve()
    out.mkdir(parents=True,exist_ok=False)
    Probe.backend=args.backend.resolve()
    shared=out/'shared.yaml'
    shared.write_text(yaml.safe_dump(SHARED))
    fast=dict(SHARED,pan=dict(SHARED['pan'],flush_denormals=True))
    (out/'fast.yaml').write_text(yaml.safe_dump(fast))
    shutil.copy2(F04,out/'f04.yaml')
    repo=Path(upstream.__file__).resolve().parents[1]
    sha=subprocess.check_output(['git','-C',str(repo),'rev-parse','HEAD'],text=True).strip()
    assert sha=='f5ae6d848b54aeae0340af1eb49e3a809dea00a5'
    subprocess.run(['git','-C',str(repo),'diff','--exit-code','HEAD','--','neupan'],check=True)
    source={str(p.relative_to(ROOT)):digest(p) for pat in ['core/src/*.cpp','core/include/neupan/*.hpp','core/tools/sim_backend.cpp','test/compare_neupan/run.py','scripts/dual_ackermann_plant.py','test/validate_speed.py','scripts/simulation_test.py','test/validate_live_avoidance.py','scripts/planar_kinematics.py'] for p in ROOT.glob(pat)}
    manifest=dict(sensor_model=mid.metadata(),upstream=sha,torch=torch.__version__,python=sys.version,platform=platform.platform(),
        cpu=next(s.split(':')[1].strip() for s in open('/proc/cpuinfo') if s.startswith('model name')),
        backend=digest(Probe.backend),pth=digest(WEIGHTS),model=digest(MODEL),config=digest(F04),
        versions={k:importlib.metadata.version(k) for k in ['numpy','cvxpy','cvxpylayers','ecos','diffcp','scipy']},
        seeds=SEEDS,cases=CASES,dt=DT,sources=source,threads=torch.get_num_threads())
    (out/'manifest.json').write_text(json.dumps(manifest,indent=2))
    allruns=[];ids={}
    # Freeze even sub-ULP differences in trigonometric functions between CPU
    # generations. Carry the local fixture to the second machine verbatim.
    signature=hashlib.sha256(json.dumps(mid.metadata(),sort_keys=True).encode()).hexdigest()
    frozen=out.parent/f'input_sequences_{signature}.json.gz'
    if not frozen.exists():
        records={}
        for seed in SEEDS:
            for name in CASES:
                sc=scene(name,seed)
                records[f'{name}_{seed}']=[sc,list(replay_inputs(sc))]
        with gzip.open(frozen,'wt',compresslevel=3) as fp:json.dump(records,fp,separators=(',',':'))
    with gzip.open(frozen,'rt') as fp:records=json.load(fp)
    for j,seed in enumerate(SEEDS[:1] if args.smoke else SEEDS):
        for k,name in enumerate(CASES[:1] if args.smoke else CASES):
            key=f'{name}_{seed}'
            sc,inputs=records[key]
            (out/(key+'.json')).write_text(json.dumps(sc))
            ids[key]=hashlib.sha256(json.dumps(inputs,separators=(',',':')).encode()).hexdigest()
            if args.smoke:inputs=inputs[:8]
            for kind,modes in [('replay',['py','cpp','fast','f04']),('ideal',['py','f04']),('loop',['py','f04'])]:
                n=(j+k)%len(modes)
                for mode in modes[n:]+modes[:n]:
                    allruns.append(run(out,sc,kind,mode,shared,inputs))
    (out/'inputs.json').write_text(json.dumps(ids,indent=2))
    with (out/'runs.csv').open('w') as f:
        w=csv.DictWriter(f,fieldnames=list(allruns[-1]));w.writeheader();w.writerows(allruns)
    (out/'done.json').write_text(json.dumps(dict(runs=len(allruns),smoke=args.smoke)))
    for mode in ('py','cpp','fast','f04'):
        a=[x for x in allruns if x['mode']==mode and x['kind']=='replay']
        print('replay',mode,'ms',*[round(float(np.mean([x[key] for x in a])),4) for key in ('dune_ms','nrmp_ms','frame_ms')])
        for k in ('ideal','loop'):
            b=[x for x in allruns if x['mode']==mode and x['kind']==k]
            if b:print(k,mode,'outcomes',dict(collections.Counter(x['status'] for x in b)))
if __name__=='__main__':main()
