#!/usr/bin/env python3
"""Run the offline speed and matched-encounter validators.

Offline processes get no map or actor data. Observe timing and QP stages by
querying the existing backend after each STEP. Writes a durable result per case.
"""
import os
for key in ('OPENBLAS_NUM_THREADS','MKL_NUM_THREADS','OMP_NUM_THREADS','NUMEXPR_NUM_THREADS'):
    os.environ[key]='1'
import argparse, concurrent.futures as cf, csv, itertools, json, math, shutil, sys, time, traceback
from pathlib import Path
from types import SimpleNamespace

PKG=Path(__file__).resolve().parents[2]
sys.path.insert(0,str(PKG/'test'))
import numpy as np
import validate_traffic_matrix as traffic
import validate_speed as speed
from dual_ackermann_plant import simulation_timing
import scene_clocks
from validate_live_avoidance import Probe
from validate_traffic_matrix import digest

base_scene=speed.make_scene

def extra_scene(name,seed):
    """Jittered endpoints occasionally exceed the original speed bound.
    Only in the additional challenge set, lengthen those segments minimally.
    """
    start,path,walls,static,actors=base_scene(name,seed)
    for actor in actors:
        old=actor['keyframes']
        frames=[old[0]]
        for a,b in zip(old,old[1:]):
            duration=1.875*math.dist(a[1:],b[1:])/actor['max_speed']
            frames.append((frames[-1][0]+max(duration,b[0]-a[0]),*b[1:]))
        actor['keyframes']=frames
    return start,path,walls,static,actors

class Capture(Probe):
    def __init__(self,config,model,out,path):
        super().__init__(config,model,out,path)
        self.timing=(out/'timing.csv').open('w')
        self.w=csv.writer(self.timing)
        self.w.writerow('tick solved status w_request phase sensed_gap ms roundtrip_ms flow_ms dune_ms nrmp_ms osqp_ms pan pan_fail stage_status'.split())
        self.tick=0
        self.origin=0.
        self.previous=None
        if self.paced:
            self.clock=(out/'wall_clock.csv').open('w')
            self.cw=csv.writer(self.clock)
            self.cw.writerow(['tick','start_s','interval_ms','previous_active_ms','late_ms','rpc_ms'])

    def step(self,*a,**kw):
        if self.paced:
            ready=time.perf_counter()
            if not self.tick:self.origin=ready
            target=self.origin+.1*self.tick
            if target>ready:time.sleep(target-ready)
        begin=time.perf_counter()
        response=super().step(*a,**kw)
        rpc=(time.perf_counter()-begin)*1000.
        if self.paced:
            self.cw.writerow([self.tick,begin-self.origin,1000*(begin-self.previous) if self.tick else '',
                              1000*(ready-self.previous) if self.tick else '',
                              1000*(begin-target),rpc])
            self.previous=begin
        stages=json.loads(self.call('TIMING\n'))
        self.w.writerow([self.tick,int(response[2]),int(response[13]),response[1],int(response[10]),response[5],
            response[6],round(rpc,5),sum(s[0] for s in stages),sum(s[1] for s in stages),
            sum(s[2]+s[3] for s in stages),sum(s[4] for s in stages),
            len(stages),sum(s[5]!=1 for s in stages),'/'.join(str(s[5]) for s in stages)])
        self.tick+=1
        return response

    def close(self):
        if self.paced:self.clock.close()
        self.timing.close()
        super().close()

def evaluate(arg):
    args,n,source=arg
    folder=args.output/n
    Capture.backend=args.backend
    Capture.paced=args.paced
    traffic.Probe=Capture
    speed.Probe=Capture
    if args.capture:os.environ["NEUPAN_FRAME_TRACE"]="1"
    else:os.environ.pop("NEUPAN_FRAME_TRACE",None)
    if args.trace:os.environ['NEUPAN_QP_TRACE']='1'
    else:os.environ.pop('NEUPAN_QP_TRACE',None)
    finished=folder/'measured.json'
    if finished.exists():return json.loads(finished.read_text())
    if folder.exists():folder.rename(folder.with_name(n+'.incomplete.'+str(time.time_ns())))
    try:
        if args.mode in ('speed','extra'):
            label,seed=n.rsplit('_',1)
            speed.make_scene=extra_scene if args.mode=='extra' else base_scene
            r=speed.trial(args,label,int(seed))
            if args.mode=='extra':
                original=base_scene(label,int(seed))[-1]
                (folder/'original_actors.json').write_text(json.dumps(original,indent=2))
        else:
            if args.mode=="matched": traffic.World=scene_clocks.matched_world_to(folder)
            r=traffic.run(args,n,source,folder)
        with (folder/'timing.csv').open() as f:diag=list(csv.DictReader(f))
        with (folder/'trace.csv').open() as f:frames=list(csv.DictReader(f))
        assert len(diag)==len(frames)>0
        duration=len(frames)*.1
        flags=[abs(float(row['v']))<.01 and float(row['goal'])>.2 and not int(row['wait']) and
               int(solver['solved']) and int(solver['phase'])==0 for row,solver in zip(frames,diag)]
        def longest(values):return max([0]+[sum(1 for _ in g) for k,g in itertools.groupby(values) if k])*.1
        # Keep the original score. Separately expose stationary intervals
        # including AwaitCoverage, and measured vs commanded motion.
        zero=[abs(float(row['v']))<.01 and float(row['goal'])>.2 and
              int(solver['solved']) for row,solver in zip(frames,diag)]
        unplanned=[z and not int(row['wait']) for z,row in zip(zero,frames)]
        r.update(raw_stopped=round(longest(zero),2),unplanned_all_phases=round(longest(unplanned),2),
                 stalled_phase4=round(longest([z and int(solver['phase'])==4 for z,solver in zip(zero,diag)]),2),
                 name=n,frames=len(frames),mean_v=sum(float(row['v']) for row in frames)/len(frames),
                 solved_stall=round(longest(flags),2),over100=sum(float(d['ms'])>100 for d in diag),
                 pan_fail=sum(int(d['pan_fail']) for d in diag),mean_ms=np.mean([float(d['ms']) for d in diag]),
                 gap_exact=min(float(row['gap']) for row in frames))
        (folder/'measured.tmp').write_text(json.dumps(r,indent=2))
        (folder/'measured.tmp').replace(finished)
        return r
    except Exception:
        traceback.print_exc()
        return dict(name=n,error=traceback.format_exc(),passed=False)

def main():
    p=argparse.ArgumentParser()
    p.add_argument('binary',type=Path)
    p.add_argument('config',type=Path)
    p.add_argument('out',type=Path)
    p.add_argument('mode',choices=('original','aligned','matched','speed','extra'))
    p.add_argument('-j',type=int,default=1)
    p.add_argument('--cases',default='all')
    p.add_argument('--seeds',default='7,19,42')
    p.add_argument('--finite',action='store_true')
    p.add_argument('--trace',action='store_true')
    p.add_argument('--resume',action='store_true')
    p.add_argument('--paced',action='store_true',help='Schedule actual STEP calls every 100 ms (serial only)')
    p.add_argument('--capture',action='store_true',help='Save frame telemetry for the offline viewer')
    args=p.parse_args()
    speed.mid.check_pause()
    if args.paced and args.j!=1: p.error('Wall clock trials must be serial')
    args.ideal_chassis=not args.finite
    args.delay=None
    args.aligned=args.mode in ('aligned','matched')
    args.save_plans=False
    seeds=list(map(int,args.seeds.split(',')))
    fixture=traffic.corpus() if args.mode not in ('speed','extra') else {k+'_'+str(s):None
        for k in speed.CASES+speed.core_showcase.SCENES for s in dict.fromkeys([7,19,42]+seeds)}
    if args.cases=='all':
        names=[n for n in fixture if int(n.rsplit('_',1)[-1].lstrip('s')) in seeds]
    else:
        names=args.cases.split(',')
    assert names and len(set(names))==len(names) and all(n in fixture for n in names)
    if args.mode=='extra' and any(int(n.rsplit('_',1)[1]) in (7,19,42) for n in names):
        p.error('Extra scenarios must have independent seeds')
    out=args.out.resolve()
    out.mkdir(exist_ok=args.resume,parents=True)
    manifest=out/'versions.json'
    version=dict(sensor_model=speed.mid.metadata(),binary=digest(args.binary),config=digest(args.config),delay=args.delay,
                 ideal_chassis=args.ideal_chassis,mode=args.mode,model=digest(PKG/'models/fw_mini.bin'),**simulation_timing(args.finite),
                 names=names,trace=args.trace,workers=args.j,vehicle_connected=False,
                 capture=args.capture,paced=args.paced,files={str(f.relative_to(PKG)):digest(f) for f in (
                    Path(__file__).resolve(),Path(scene_clocks.__file__),Path(traffic.__file__),Path(speed.__file__),PKG/'scripts/dynamic_obstacles.py',
                    PKG/'scripts/rviz_sim.py',PKG/'scripts/dual_ackermann_plant.py',PKG/'scripts/planar_kinematics.py',PKG/'scripts/simulation_test.py',
                    PKG/'test/validate_live_avoidance.py', PKG/'test/core_showcase.py')})
    args.output=out
    args.backend=out/'neupan_ros1_sim_backend'
    if args.resume:
        assert version==json.loads(manifest.read_text())
        assert digest(args.backend)==version['binary'] and digest(out/'planner.yaml')==version['config']
    else:
        shutil.copy2(args.binary,args.backend);shutil.copy2(args.config,out/'planner.yaml')
        manifest.write_text(json.dumps(version,indent=2))
    args.config=out/'planner.yaml'
    start=time.monotonic()
    done={}
    with cf.ProcessPoolExecutor(max_workers=args.j) as pool:
        for f in cf.as_completed(pool.submit(evaluate,(args,n,fixture[n])) for n in names):
            r=f.result()
            done[r['name']]=r
            rows=[done[n] for n in names if n in done]
            (out/'summary.tmp').write_text(json.dumps(rows,indent=2))
            (out/'summary.tmp').replace(out/'summary.json')
            if 'error' not in r:
                print(f"{r['name']:34} {'ok' if r['passed'] else 'FAIL'} g={r['gap']:.3f} t={r['time']:.1f} v={r['mean_v']:.3f} stop={r['stop_s']} stall={r['solved_stall']} q={r['qp_fail']}/{r['pan_fail']} hard={r['hard']} rec={r.get('recovery')}",flush=True)
    print('Passed',sum(r['passed'] for r in rows),'of',len(rows),'elapsed',round(time.monotonic()-start,1))
    if any('error' in r for r in rows):return 2
    return int(not all(r['passed'] for r in rows))
if __name__=='__main__':sys.exit(main())
