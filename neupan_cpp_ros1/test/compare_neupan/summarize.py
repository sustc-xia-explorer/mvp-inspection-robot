#!/usr/bin/env python3
"""Compute all report tables from raw CSV. No hand-entered performance figures."""
import argparse, csv, json, math, statistics, collections, hashlib
from pathlib import Path
import numpy as np
ROOT=Path(__file__).resolve().parents[2]
STAGES=('flow_ms','dune_ms','nrmp_ms','other_ms','frame_ms','solver_ms')
PLATFORMS=('local','ipc')
MODES=('py','cpp','fast','f04')
def load(p):
    return json.loads(p.read_text())
def csvrows(p):
    with p.open() as f:return list(csv.DictReader(f))
def save(out,rows):
    with out.open('w',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=list(dict.fromkeys(k for r in rows for k in r)))
        w.writeheader();w.writerows(rows)
def values(rows,k):
    return np.array([float(x[k]) for x in rows])
def stats(v):
    a=np.asarray(v)
    assert np.isfinite(a).all() and min(a)>=-1e-6
    return dict(n=len(a),mean=float(np.mean(a)),median=float(np.median(a)),p95=float(np.percentile(a,95)),
                p99=float(np.percentile(a,99)),max=float(np.max(a)),over100=int(np.count_nonzero(a>100)))
def profile(rows):
    a={k:stats(values(rows,k)) for k in STAGES}
    a['iterations']=stats(values(rows,'iters'))
    a['zero_pan']=sum(not int(r['iters']) for r in rows)
    a['flagged_frames']=int(sum(int(r['failed']) for r in rows))
    assert np.allclose(sum(values(rows,k) for k in STAGES[:4]),values(rows,'frame_ms'),rtol=0,atol=1.e-6)
    assert (values(rows,'solver_ms')<=values(rows,'nrmp_ms')+1.e-6).all()
    return a
def loop_summary(rows):
    done=[r for r in rows if r['status']=='arrived']
    return dict(n=len(rows),raw_arrivals=sum(r['first_arrive_s'] is not None for r in rows),
        limited=sum(r['limited'] for r in rows),outcomes=dict(collections.Counter(r['status'] for r in rows)),arrivals=len(done),collisions=sum(r['status']=='collision' for r in rows),
        min_gap=min(r['min_gap'] for r in rows),fast=sum(r['mean_v']>.5 for r in rows),
        mean_v=statistics.mean(r['mean_v'] for r in rows),peak=max(r['peak_v'] for r in rows),
        goal_cm=100*statistics.mean(r['goal'] for r in done) if done else None,
        rmse_cm=100*statistics.mean(r['rmse'] for r in rows),
        seconds=statistics.mean(r['seconds'] for r in done) if done else None)
def static_table(d,device,baseline):
    rows=[];timers={}
    for mode in ('v7','f04'):
        folder=d/('static_'+mode)
        data=load(folder/'summary.json')
        assert len(data)==32 and {x['case'] for x in data}==set(baseline)
        assert all(x.get('retarget_executed',True) for x in data)
        for x in data:
            n=x['case'];trace=csvrows(folder/(n+'.csv'))
            assert x['control_period_s']==.1 and abs(len(trace)*.1-x['seconds'])<1e-6
            for r in trace:
                r['frame_ms']=r['solve_ms'];r['iters']=r['iterations'];r['solver_ms']=r['osqp_ms']
                r['other_ms']=float(r['solve_ms'])-sum(float(r[k]) for k in STAGES[:3])
                r['failed']=int(r['solver_status']!='-1' and r['solved']=='0')
                assert len(json.loads(r['pan_stages']))==int(r['iters'])
            timers.setdefault(mode,[]).extend(trace)
            rows.append(dict(device=device,mode=mode,case=n,hold=x['hold_expected'],arrived=x['arrived'],
                collision=x['collision'],strict=x['continuous_pass'],seconds=x['seconds'],min_gap=x['min_clearance'],
                max_error_cm=100*x['max_path_error_without_braking_extension'],rms_jerk=x['rms_xy_jerk'],
                mean_v=float(values(trace,'v').mean()),peak_v=float(values(trace,'v').max()),
                stop=x['emergency_stop_cycles'],qp_fail=x['solver_failed_cycles'],stall_s=x['max_unplanned_stall_seconds'],
                retarget=x.get('retarget_executed'),first_goal_s=x.get('initial_goal_arrival_s'),
                old_1207_pass=baseline[n]['continuous_pass'],old_1207_seconds=baseline[n]['seconds'],
                old_1207_error_cm=100*baseline[n]['max_path_error_without_braking_extension'],
                **{k:float(values(trace,k).mean()) for k in STAGES},frame_p99=np.percentile(values(trace,'frame_ms'),99)))
    return rows,{k:profile(v) for k,v in timers.items()}
def static_summary(rows):
    nav=[x for x in rows if not x['hold']]
    done=[x for x in nav if x['arrived']]
    return dict(n=len(rows),arrived=len(done),holds=sum(r['hold'] and r['strict'] for r in rows),
        strict=sum(x['strict'] for x in rows),collision=sum(x['collision'] for x in rows),qp_fail=sum(x['qp_fail'] for x in rows),
        jerk_fail=sum(x['rms_jerk']>.22 for x in nav),cte_fail=sum(x['max_error_cm']>10 for x in nav),
        failed=[x['case'] for x in nav if not x['arrived']],min_gap=min(x['min_gap'] for x in nav),
        completed_v=statistics.mean(x['mean_v'] for x in done),mean_max_error=statistics.mean(x['max_error_cm'] for x in nav))
def main(out):
    timing=[];summary={};accuracy=[];pairs=[];loops=[];static=[];all_hashes=[]
    drawing={}
    baseline={x['case']:x for x in load(ROOT/'test/results/indoor_v7e_static_20261216/baseline_20261207/summary.json')}
    for device in PLATFORMS:
        d=out/device;root=d/'main';manifest=load(root/'manifest.json')
        ids=load(root/'inputs.json')
        assert load(root/'done.json')==dict(runs=192,smoke=False)
        assert len(ids)==24
        all_hashes.append({k:manifest[k] for k in ('upstream','model','pth','config','versions','sources','torch','seeds','cases','dt')})
        summary[device]=entry=dict(cpu=manifest['cpu'])
        drawing[device]={}
        traces=collections.defaultdict(list);active=collections.defaultdict(list)
        for key in ids:
            sc=load(root/(key+'.json'));drawing[device][key]=item=dict(scene=sc)
            runs={}
            for mode in MODES:
                td=root/'replay'/key/mode
                rows=csvrows(td/'frames.csv')
                assert len(rows)==65
                for r in rows:assert int(r['iters'])==len(json.loads(r['stages']))
                runs[mode]=[r for r in rows if r['warmup']=='0']
                assert len(runs[mode])==60
                traces[mode]+=runs[mode]
                s=profile(runs[mode])
                timing.append(dict(device=device,case=key,mode=mode,frames=60,
                                   **{k:s[k]['mean'] for k in STAGES},avg_iter=s['iterations']['mean'],
                                   frame_p99=s['frame_ms']['p99'],over100=s['frame_ms']['over100']))
            for i,(p,c,bfast,f) in enumerate(zip(*[runs[m] for m in MODES])):
                for k in ('frame','x','y','yaw','points'):
                    assert p[k]==c[k]==bfast[k]==f[k]
                if all(int(row['iters'])>0 for row in [p,c,bfast,f]):
                    for mode,row in zip(MODES,[p,c,bfast,f]):active[mode].append(row)
                a,b=[np.array(json.loads(r['plan'])) for r in (p,c)]
                delta=None
                if a.shape==b.shape==(16,3):delta=np.linalg.norm(a[1:,:2]-b[1:,:2],axis=1)
                pair=dict(fast_v_abs=abs(float(p['cmd_v'])-float(bfast['cmd_v'])),fast_w_abs=abs(float(p['cmd_w'])-float(bfast['cmd_w'])),device=device,case=key,frame=int(p['frame']),v_abs=abs(float(p['cmd_v'])-float(c['cmd_v'])),
                    w_abs=abs(float(p['cmd_w'])-float(c['cmd_w'])),stop_diff=int(p['stop']!=c['stop']),
                    horizon_rms_cm=100*float(np.sqrt(np.mean(delta**2))) if delta is not None else None,
                    **{m+'_'+k:float(x[k]) for m,x in zip(MODES,[p,c,bfast,f]) for k in STAGES})
                pairs.append(pair)
            for kind in ('ideal','loop'):
              for mode in ('py','f04'):
                folder=root/kind/key/mode
                s=load(folder/'summary.json')
                rows=csvrows(folder/'frames.csv')
                assert len(rows)==s['frames']
                assert (s['min_gap']<=0)==(s['status']=='collision')
                assert abs(min(values(rows,'gap'))-s['min_gap'])<1e-8
                assert abs(np.sqrt(np.mean(values(rows,'cte')**2))-s['rmse'])<1e-8
                profile(rows)
                loops.append(dict(device=device,**s,frame_p99=float(np.percentile(values(rows,'frame_ms'),99))))
                item[kind+mode]=dict(s=s,t=[[round(float(r[x]),5) for x in ('t','x','y','yaw','v','w','gap','cte','dune_ms','nrmp_ms','frame_ms')] for r in rows]+[[s['seconds']]+[float(rows[-1][x]) for x in ('end_x','end_y','end_yaw','end_v','end_w','gap','cte','dune_ms','nrmp_ms','frame_ms')]])
        entry['timing']={m:profile(traces[m]) for m in MODES}
        entry['active']={m:profile(active[m]) for m in MODES}
        cur=[p for p in pairs if p['device']==device]
        entry['accuracy']={k:stats([x[k] for x in cur if x[k] is not None]) for k in ('v_abs','w_abs','stop_diff','horizon_rms_cm','fast_v_abs','fast_w_abs')}
        for kind in ('loop','ideal'):
            current=[x for x in loops if x['device']==device and x['kind']==kind]
            done=collections.Counter((x['name'],x['seed']) for x in current if x['status']=='arrived')
            entry[kind]={}
            for mode in ('py','f04'):
                own=[x for x in current if x['mode']==mode]
                matched=[x for x in own if done[(x['name'],x['seed'])]==2]
                entry[kind][mode]={k:loop_summary(r) for k,r in {
                    'all':own,'paired':matched,'paired_static':[x for x in matched if x['name'] in manifest['cases'][:4]],
                    'static':[x for x in own if x['name'] in manifest['cases'][:4]],
                    'moving':[x for x in own if x['name'] in manifest['cases'][4:]]}.items() if r}
        st,t=static_table(d,device,baseline)
        static+=st
        entry['static_time']=t
        entry['static']={m:static_summary([x for x in st if x['mode']==m]) for m in ('f04','v7')}
    assert all_hashes[0]==all_hashes[1]
    hashes=[load(out/d/'main/inputs.json') for d in PLATFORMS]
    summary['identical_sequences']=sum(hashes[0][k]==hashes[1][k] for k in hashes[0])
    (out/'stats.json').write_text(json.dumps(summary,indent=2,allow_nan=False))
    save(out/'replay_timing.csv',timing);save(out/'matched_frames.csv',pairs)
    save(out/'closed_loop.csv',loops);save(out/'static32.csv',static)
    aggregate=[dict(device=d,mode=m,subset=kind,component=k,**summary[d][kind][m][k]) for d in PLATFORMS
        for kind in ('timing','active','static_time') for m in summary[d][kind] for k in STAGES]
    save(out/'breakdown.csv',aggregate)
    (out/'trajectories.json').write_text(json.dumps(drawing,separators=(',',':'),allow_nan=False))
    print('Validated',len(pairs),'matched frames,',len(loops),'closed loops,',len(static),'static runs')
if __name__=='__main__':
    parser=argparse.ArgumentParser()
    parser.add_argument('out',type=Path)
    main(parser.parse_args().out.resolve())
