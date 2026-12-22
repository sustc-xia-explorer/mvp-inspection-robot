#!/usr/bin/env python3
"""Index the preserved experiment tree without rebuilding or overwriting any trial."""
import argparse
import difflib
import json
import math
import re
from pathlib import Path
from statistics import mean
import yaml
from audit import digest, export
from evidence import E, PKG, OUT, load, table

def order(path):
    return [int(n) if n.isdigit() else n for n in re.split(r'(\d+)',str(path))]

def fileset(folder):
    return {str(p.relative_to(folder)):p for p in folder.rglob('*') if p.is_file()}

def write_diff(out):
    prior=fileset(E/'before/core')
    current=fileset(PKG/'core')
    paths=sorted(set(prior)|set(current))
    sections=[]
    inventory=[]
    for path in paths:
        a=prior.get(path)
        b=current.get(path)
        name='neupan_cpp_ros1/core/'+path
        if a and b and digest(a)==digest(b):
            continue
        different(a,b,name,sections,inventory)
    for path in ['test/core/test_indoor_encounter.cpp','test/data/fw_mini_speed_v11_f04_indoor_sim.yaml']:
        different(None, PKG/path,'neupan_cpp_ros1/'+path,sections,inventory)
    (out/'core.patch').write_text(''.join(sections))
    export(out/'code_changes.csv',inventory)

def different(a,b,name,sections,inventory):
    sections.append('diff --git a/'+name+' b/'+name+'\n')
    if not a:
        sections.append('new file mode 100644\n')
    first=a.read_text().splitlines(keepends=True) if a else []
    second=b.read_text().splitlines(keepends=True) if b else []
    if any(lines and not lines[-1].endswith('\n') for lines in (first,second)):
        raise ValueError('An unterminated source line requires patch metadata '+name)
    sections.extend(difflib.unified_diff(first,second,
        'a/'+name if a else '/dev/null','b/'+name if b else '/dev/null'))
    inventory.append(dict(file=name,before_sha256=digest(a) if a else '',after_sha256=digest(b) if b else ''))

def dump(v):
    return json.dumps(v,ensure_ascii=False,separators=(',',':'))

def profile_changes(out):
    changes=[]
    for f in sorted((E/'profiles').glob('*.json'),key=order):
        doc=load(f)
        for key,values in doc['changes'].items():
            changes.append(dict(variant=f.stem,base=doc['base'],parameter=key,
                                previous=dump(values[0]),new=dump(values[1]),
                                yaml=str(f.with_suffix('.yaml').relative_to(E))))
    export(out/'trial_parameters.csv',changes)

def record(directory,rows,failures):
    static=(directory/'run.json').exists()
    meta=load(directory/('run.json' if static else 'versions.json'))
    config=directory/'planner.yaml'
    launch=directory/'neupan_ros1_sim_backend'
    assert digest(config)==meta['config_sha256' if static else 'config'],directory
    assert digest(launch)==meta['binary_sha256' if static else 'binary'],directory
    label=str(directory.relative_to(E))
    data=load(directory/'summary.json')
    flag='continuous_pass' if static else 'passed'
    valid=[r for r in data if 'error' not in r]
    nav=[r for r in valid if not r.get('hold_expected')]
    e='max_path_error_without_braking_extension'
    def total(s,d):
        k=s if static else d
        known=[r[k] for r in valid if k in r]
        return sum(known) if known else None
    g='min_clearance' if static else 'gap'
    j='rms_xy_jerk' if static else 'rms_jerk'
    gaps=[r.get('gap_exact',r[g]) for r in valid]
    def solved(r):
        return r[flag] if r.get('hold_expected') else r['arrived'] and not r['collision']
    # These screening attempts restored older source mtimes. Separate
    # the observed executable's data from any claims about a source variant.
    inherited=directory.name.split('_',1)[0] in {str(i) for i in range(186,196)}
    excluded='stale_incremental_objects' if inherited else (
        'incomplete' if directory.name.endswith('.interrupted') else '')
    root=dict(batch=label,suite='static' if static else meta['mode'],
              excluded_reason=excluded,
              plant='finite' if static or not meta['ideal_chassis'] else 'ideal',
              profile=yaml.safe_load(config.read_text())['profile'])
    for r in data:
        causes=[]
        name=r.get('name',r['case'] if 'case' in r else '')
        if 'error' in r:
            causes.append('input_or_runner_error')
        else:
            if not r.get('hold_expected') and not r['arrived']:
                causes.append('no_arrival')
            if r['collision']:
                causes.append('collision')
            if r.get('qp_fail',r.get('solver_failed_cycles',0)):
                causes.append('qp_failed')
            if r.get('pan_fail',r.get('pan_not_solved',0)):
                causes.append('pan_not_solved')
            if r.get('hard',r.get('emergency_stop_cycles',0)):
                causes.append('emergency')
            if r.get('unplanned_all_phases',r.get('max_unplanned_stall_seconds',0))>=5:
                causes.append('stall_5s')
            if static:
                if not r.get('hold_expected') and r.get(e,0)>.10:causes.append('tracking')
                if r.get('false_motion_frames',0):causes.append('false_motion')
                if r.get('hold_expected') and not r[flag]:causes.append('hold')
            elif r.get('gap_exact',r[g])<.10:causes.append('gap')
            # Only list pure-jerk misses as a count in the batch index.
            if not causes and not r[flag] and (not static or r.get(j,0)<=.22):
                causes.append('other_strict_criterion')
        if causes:
            failures.append(dict(**root,name=name,strict=r.get(flag,False),
                flags=','.join(causes),gap_m=r.get('gap_exact',r.get(g)),
                duration_s=r.get('time',r.get('seconds')),summary=label+'/summary.json',
                evidence=label+'/'+(name+'.log' if static else name+'/backend.log'),
                last_exception_line=r.get('error','').strip().split('\n')[-1]))
    rows.append(dict(**root,n=len(data),recorded=len(valid),errors=len(data)-len(valid),
        navigations=len(nav),arrivals=sum(r['arrived'] for r in nav),
        holds_ok=sum(r.get('hold_expected',False) and r[flag] for r in valid),
        strict=sum(r[flag] for r in valid),functional=sum(solved(r) for r in valid),
        collisions=sum(r['collision'] for r in valid),min_gap_m=min(gaps,default=None),
        max_effective_m=max([r[e] for r in nav if e in r],default=None),
        mean_jerk=mean([r[j] for r in nav if j in r]) if any(j in r for r in nav) else None,
        static_jerk_misses=sum(r[j]>.22 for r in nav) if static else None,
        qp_failures=total('solver_failed_cycles','qp_fail'),pan_not_solved=total('pan_not_solved','pan_fail'),
        emergency=total('emergency_stop_cycles','hard'),false_motion=total('false_motion_frames','not_recorded'),
        binary_sha256=digest(launch),profile_sha256=digest(config),
        retained_after_interrupt=any(directory.parent.glob(directory.name+'.log.interrupted*'))
            or any((directory.parent/'interrupted').glob(directory.name+'.*/'+directory.name))))

def index_runs(out):
    batches,issues=[],[]
    root=E/'local'
    folders=[f.parent for pattern in ('*/summary.json','*/*/summary.json')for f in root.glob(pattern)]
    folders.extend(f.parent for f in (E/'screen').glob('*/*/summary.json'))
    for d in sorted(folders,key=order):
        record(d,batches,issues)
    export(out/'trial_batches.csv',batches)
    export(out/'trial_issues.csv',issues)
    print('Indexed',len(batches),'batches',sum(b['n'] for b in batches),'trial rows',
          len(issues),'issue rows. Includes repeated, failed and screening runs.')

def last_steps(out,diagnostics):
    original=E/'local/01_trace'
    revised=diagnostics
    rows=table(original/'qp.csv')
    last={r['case']:r for r in rows}
    assert len(last)==4
    export(out/'stall_last_qp.csv',list(last.values()))
    if not (revised/'qp.csv').exists():
        return
    new=table(revised/'qp.csv')
    summary=[]
    def samples(folder,name):
        # The static CSV stores the integrated state AFTER its STEP. Associate
        # each QP with the initial pose for that frame.
        initial=next(c['start'] for c in load(folder/'cases.json') if c['name']==name)
        frames=table(folder/(name+'.csv'))
        start=dict(zip(('x','y','yaw'),initial))
        return {r['t']:dict(state=[float(s[k]) for k in ('x','y','yaw')],phase=r['phase'],
                steering=r['steering_alignment'],solved=r['solved'],cmd=r['command_v'])
                for r,s in zip(frames,[start]+frames)}
    for name,old in last.items():
        before=samples(original,name)
        after=samples(revised,name)
        original_state=before[old['t']]['state']
        def offset(row):
            return math.dist(after[row['t']]['state'][:2],original_state[:2])
        candidates=[r for r in new if r['case']==name]
        nearest=min(candidates,key=offset)
        # When the new solution first rotates in place, identify that sample
        # and the closest subsequent forward solve as two distinct rows.
        rolling=min((r for r in candidates if after[r['t']]['phase']=='forward'
                     and after[r['t']]['steering']=='0'),key=offset)
        for label,s,row in [('last_stalled',before,old),('nearest',after,nearest),
                            ('nearest_aligned_forward',after,rolling)]:
            rec=s[row['t']]
            pos=rec['state']
            summary.append(dict(sample=label,case=name,t=row['t'],x_m=pos[0],y_m=pos[1],
                distance_m=math.dist(pos[:2],original_state[:2]),yaw_rad=pos[2],
                phase=rec['phase'],steering_alignment=rec['steering'],solved=rec['solved'],
                command_v=rec['cmd'],**{k:v for k,v in row.items() if k not in ('case','t')}))
    export(out/'stall_comparison.csv',summary)

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,default=OUT)
    parser.add_argument('--diagnostics',type=Path,default=E/'diagnostics/245')
    args=parser.parse_args()
    folder=args.out
    folder.mkdir(exist_ok=True,parents=True)
    write_diff(folder)
    profile_changes(folder)
    index_runs(folder)
    last_steps(folder,args.diagnostics)
