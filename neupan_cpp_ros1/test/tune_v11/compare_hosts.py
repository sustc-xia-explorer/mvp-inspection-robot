#!/usr/bin/env python3
"""Check scenario identity and observed local/IPC trajectories, excluding wall time."""
import os
for k in ('OPENBLAS_NUM_THREADS', 'MKL_NUM_THREADS','OMP_NUM_THREADS'):
    os.environ[k]='1'
import argparse
import hashlib
import json
from pathlib import Path
import numpy as np
from audit import export, digest
from evidence import COUNTS, OUT, geometry, group, load, table

def read(path,static,name):
    rows=table(path/(name+'.csv' if static else name+'/trace.csv'))
    columns=['t','x','y','yaw','v','w','command_v','clearance'] if static else [
             't','x','y','yaw','v','w','request','gap']
    values=np.array([[float(r[c]) for c in columns] for r in rows])
    assert np.isfinite(values).all(),(path,name)
    return values

def compare_geometry(left,right,name):
    # Trig functions on the two hosts can round the sampled centreline
    # differently. Compare unrounded coordinates and record the actual error.
    # A route generated after a goal switch also depends on the measured pose.
    differences={}
    for key in ('path','next'):
        a,b=(np.asarray(data.pop(key,[]),dtype=float) for data in (left,right))
        assert a.shape==b.shape,(name,key,a.shape,b.shape)
        error=float(np.max(np.abs(a-b))) if a.size else 0.
        assert error<1e-10,(name,key,error)
        differences[key+'_difference_m']=error
    assert left==right,(name,'different scene inputs')
    return differences

def paired(local,ipc,suite):
    a,items=group(local,suite)
    b,verified=group(ipc,suite)
    static=suite=='static'
    manifest='run.json' if static else 'versions.json'
    va=load(a/manifest)
    vb=load(b/manifest)
    assert vb['workers']==1 and not (va['vehicle_connected'] or vb['vehicle_connected'])
    def normal(m):
        return {k:v for k,v in m.items() if k not in ('workers','binary','binary_sha256')}
    assert normal(va)==normal(vb),(suite,'different test source, model, profile or manifest')
    assert digest(a/'planner.yaml')==digest(b/'planner.yaml')
    for case,other in zip(items,verified):
        key='case' if static else 'name'
        n=case[key]
        assert n==other[key]
        errors=compare_geometry(geometry(a,case),geometry(b,other),n)
        if not static:
            for field in ('source','map','seed','clock_advance'):
                assert case.get(field)==other.get(field),(n,field)
            for rel in ('clocks.json','original_actors.json','phase.json'):
                f,g=a/n/rel,b/n/rel
                if f.exists() or g.exists():
                    assert load(f)==load(g),(n,rel)
        x=read(a,static,n)
        y=read(b,static,n)
        count=min(len(x),len(y))
        delta=np.abs(x[:count]-y[:count])
        assert not delta[:,0].any()
        gap='min_clearance' if static else 'gap_exact'
        flag='continuous_pass' if static else 'passed'
        agree=all(case[k]==other[k] for k in ('collision','arrived',flag))
        yield dict(suite=suite,name=n,local_frames=len(x),ipc_frames=len(y),
             verdicts_agree=agree,identical_values=bool(len(x)==len(y) and not delta.any()),
             max_center_difference_m=float(np.hypot(delta[:,1],delta[:,2]).max()),
             max_yaw_difference_rad=float(np.abs(np.arctan2(np.sin(delta[:,3]),np.cos(delta[:,3]))).max()),
             max_speed_difference=float(delta[:,4].max()),max_angular_difference=float(delta[:,5].max()),
             max_command_difference=float(delta[:,6].max()),max_sample_gap_difference=float(delta[:,7].max()),
             min_gap_difference_m=abs(case[gap]-other[gap]),**errors)

def check_equivalent_scenes(root,baseline):
    d,after=group(root,'matched')
    h,before=group(baseline,'matched')
    assert [r['name'] for r in before]==[r['name'] for r in after]
    original,plain=group(root,'original')
    aligned,fixed=group(root,'aligned')
    for trial,base,old,alt in zip(after,before,plain,fixed):
        n=trial['name']
        for key in ('source','map','name','seed'):
            assert trial[key]==base[key]==old[key]==alt[key],(n,key)
        assert load(d/n/'clocks.json')==load(h/n/'clocks.json'),n
        assert load(d/n/'scene.json')==load(h/n/'scene.json')==load(original/n/'scene.json')==load(aligned/n/'scene.json')
    a,items=group(root,'static')
    b,previous=group(baseline,'static')
    # A retargeted trajectory starts at the actual vehicle position when the
    # new goal arrives. Compare the inputs and original route separately.
    def normalize(path):
        return [dict(c,scenario=Path(c['scenario']).name) for c in load(path/'cases.json')]
    assert normalize(a)==normalize(b)
    for left,right in zip(items,previous):
        assert left['case']==right['case']
        scene1=geometry(a,left)
        scene2=geometry(b,right)
        for k in ('walls','rects','static','start','switch','path'):
            assert scene1.get(k)==scene2.get(k),(left['case'],k)
    return dict(static_cases=len(items),dynamic_cases=len(after),
                clocks_and_maps='identical',check='retarget route after goal switch excluded')

def summarize(rows):
    return dict(cases=len(rows),frames=sum(r['local_frames'] for r in rows),
      ipc_frames=sum(r['ipc_frames'] for r in rows),
      verdicts_agree=sum(r['verdicts_agree'] for r in rows),
      identical_values=sum(r['identical_values'] for r in rows),
      length_differences=sum(r['local_frames']!=r['ipc_frames'] for r in rows),
      **{k:max(r[k] for r in rows) for k in rows[0] if 'difference' in k})

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('local',type=Path)
    p.add_argument('ipc',type=Path,nargs='?')
    p.add_argument('--baseline',type=Path)
    p.add_argument('--out',type=Path,default=OUT)
    args=p.parse_args()
    args.out.mkdir(parents=True,exist_ok=True)
    if args.baseline:
        report=check_equivalent_scenes(args.local,args.baseline)
        (args.out/'input_check.json').write_text(json.dumps(report,indent=2))
        print('Control cases',report,flush=True)
    if args.ipc:
        rows=[]
        groups={}
        for suite in COUNTS:
            batch=list(paired(args.local,args.ipc,suite))
            groups[suite]=summarize(batch)
            print(suite,groups[suite]['identical_values'],'/',len(batch),flush=True)
            rows.extend(batch)
        export(args.out/'paired_cases.csv',rows)
        report=dict(summary=summarize(rows),suites=groups)
        (args.out/'paired_summary.json').write_text(json.dumps(report,indent=2))
        print(report['summary'])
        assert all(r['verdicts_agree'] for r in rows),'Different acceptance verdicts'

if __name__=='__main__':
    main()
