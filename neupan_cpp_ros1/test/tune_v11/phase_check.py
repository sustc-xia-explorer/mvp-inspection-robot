#!/usr/bin/env python3
"""Shift the immutable actor timeline of the speed suite; no controller inputs change.

Open-loop actors only. The original validator still supplies trajectories,
plant, sensors, trigger semantics and score. Record each actor offset.
"""
from matrix import PKG, speed, evaluate, digest
from dynamic_obstacles import DynamicObstacles
import argparse
import concurrent.futures as cf
import json
from pathlib import Path
import random
import shutil
import sys
import time
from types import SimpleNamespace

CASES=('cross20','cross40','cross60','cross80','mixed','occlusion','reversal')
OFFSETS=(0,200,400,600,800,1000,1200,1500,1800,2100,2400,2700)

def label(n,dt):
    return f'p{dt:04d}_'+n

def one(item):
    a,n,offset=item
    key=label(n,offset)
    directory=a.output/key
    folder=a.output/'work'/key
    if a.resume and (directory/'phase_result.json').is_file():
        saved=json.loads((directory/'phase_result.json').read_text())
        assert saved['name']==key and saved['clock_advance']==offset/1000.
        return saved
    if a.resume:
        for partial in (folder,directory):
            if partial.exists():
                partial.rename(a.output/(key+'.interrupted.'+str(time.time_ns())))
    folder.mkdir(parents=True)
    bundle=SimpleNamespace(**vars(a))
    bundle.output=folder
    class Shift(DynamicObstacles):
        def update(self,elapsed,vehicle=None):
            return super().update(elapsed+offset/1000.,vehicle)
    speed.DynamicObstacles=Shift
    try:
        r=evaluate((bundle,n,None))
    finally:
        speed.DynamicObstacles=DynamicObstacles
    if 'error' in r:
        r['name']=key
        return r
    r.update(name=key,clock_advance=offset/1000.)
    staged=folder/n
    original=json.loads((staged/'scene.json').read_text())
    assert original['initial_actor_time']==0. and all('keyframes' in x for x in original['actors'])
    assert all('trigger' not in x for x in original['actors'])
    (staged/'phase.json').write_text(json.dumps(dict(advance_ms=offset,base_name=n)))
    (staged/'phase_result.json').write_text(json.dumps(r,indent=2))
    staged.rename(directory)
    folder.rmdir()
    return r

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('binary',type=Path)
    p.add_argument('config',type=Path)
    p.add_argument('output',type=Path)
    p.add_argument('-j',type=int,default=1)
    p.add_argument('--finite',action='store_true')
    p.add_argument('--seeds',default='7,19,42')
    p.add_argument('--cases',default=','.join(CASES))
    p.add_argument('--offsets',default=','.join(map(str,OFFSETS)))
    p.add_argument('--capture',action='store_true')
    p.add_argument('--only',help='Subset of named pNNNN_case_seed trials')
    p.add_argument('--sample',type=int,help='Draw one offset per case and seed, using this RNG seed')
    p.add_argument('--resume',action='store_true')
    args=p.parse_args()
    speed.mid.check_pause()
    names=args.cases.split(',')
    assert set(names)<=set(CASES)
    offsets=[int(v) for v in args.offsets.split(',')]
    assert all(0<=n<=4000 for n in offsets)
    seeds=[int(v) for v in args.seeds.split(',')]
    tasks=[(c+'_'+str(s),o) for o in offsets for c in names for s in seeds]
    if args.sample is not None:
        rng=random.Random(args.sample)
        tasks=[(c+'_'+str(s),rng.choice(offsets)) for c in names for s in seeds]
    if args.only:
        subset=set(args.only.split(','))
        tasks=[(n,o) for n,o in tasks if label(n,o) in subset]
        assert len(tasks)==len(subset)
    keys=[label(n,o) for n,o in tasks]
    assert keys and len(set(keys))==len(keys)
    out=args.output=args.output.resolve()
    out.mkdir(exist_ok=args.resume,parents=True)
    args.backend=out/'neupan_ros1_sim_backend'
    args.delay=None
    args.mode='speed'
    args.trace=args.paced=args.save_plans=False
    args.ideal_chassis=not args.finite
    files=[Path(__file__),Path(__file__).with_name('matrix.py'),Path(speed.__file__),
           PKG/'test/validate_live_avoidance.py',PKG/'scripts/dynamic_obstacles.py',
           PKG/'scripts/dual_ackermann_plant.py',PKG/'scripts/simulation_test.py']
    meta=dict(mode='phase',sensor_model=speed.mid.metadata(),binary=digest(args.binary),config=digest(args.config),workers=args.j,
              files={str(f.resolve().relative_to(PKG)):digest(f) for f in files},capture=args.capture,
              names=keys,delay=args.delay,model=digest(PKG/'models/fw_mini.bin'),
              ideal_chassis=args.ideal_chassis,vehicle_connected=False,trace=False,paced=False)
    manifest=out/'versions.json'
    if args.resume:
        assert meta==json.loads(manifest.read_text())
        assert digest(args.backend)==meta['binary'] and digest(out/'planner.yaml')==meta['config']
    else:
        shutil.copy2(args.binary,args.backend)
        shutil.copy2(args.config,out/'planner.yaml')
        manifest.write_text(json.dumps(meta,indent=2))
    args.config=out/'planner.yaml'
    finished={}
    start=time.monotonic()
    with cf.ProcessPoolExecutor(max_workers=args.j) as pool:
        for job in cf.as_completed(pool.submit(one,(args,n,off)) for n,off in tasks):
            row=job.result()
            finished[row['name']]=row
            data=[finished[k] for k in keys if k in finished]
            (out/'summary.tmp').write_text(json.dumps(data,indent=2))
            (out/'summary.tmp').replace(out/'summary.json')
            if 'error' in row:print(row['error'],flush=True)
            else:print(row['name'],'ok' if row['passed'] else 'FAIL',
              'gap=%.4f stop=%.1f hard=%d q=%d/%d'%(row['gap_exact'],row['stop_s'],row['hard'],row['qp_fail'],row['pan_fail']),flush=True)
    print('Passed',sum(bool(r.get('passed')) for r in data),'of',len(data),'elapsed',round(time.monotonic()-start,1))
    if any('error' in r for r in data):return 2
    return int(not all(r['passed'] for r in data))
if __name__=='__main__':sys.exit(main())
