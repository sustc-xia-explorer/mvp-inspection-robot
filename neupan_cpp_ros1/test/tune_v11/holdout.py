#!/usr/bin/env python3
"""Audit a post-selection sample and render it separately from the two-host suites."""
import argparse
import random
from pathlib import Path
from urllib.parse import urlencode

from audit import digest, measure, export
from evidence import E, OUT, load
from geometry_audit import evaluate
from replay import encode, write_page, LABELS

CASES=('cross20','cross40','cross60','cross80','mixed','occlusion','reversal')
SUITES={'holdout':'理想执行器 · 额外随机时刻','holdout-lag':'有限执行器 · 额外随机时刻'}


def collect(folder, complete, out):
    # Reconstruct the preselected pairings independently of saved results.
    randomizer=random.Random(2026122201)
    expected=[(c,s,randomizer.randrange(0,2701,10)) for c in CASES for s in range(10401,10501)]
    formal=load(complete/'phase'/'versions.json')
    all_data=[]
    host='本机'
    out.mkdir(parents=True,exist_ok=True)
    for suite,mode in zip(SUITES,('ideal','finite')):
        d=folder/mode
        meta=load(d/'versions.json')
        for key in ('files','binary','config','model','delay','capture','vehicle_connected'):
            assert meta[key]==formal[key],key
        assert meta['ideal_chassis']==(mode=='ideal')
        assert digest(d/'planner.yaml')==formal['config']
        assert digest(d/'neupan_ros1_sim_backend')==formal['binary']
        records=load(d/'summary.json')
        assert [r['name'] for r in records]==meta['names']
        assert [(r['case'],r['seed'],round(1000*r['clock_advance'])) for r in records]==expected
        for r in records:
            assert r['name']=='p%04d_%s_%d'%(round(1000*r['clock_advance']),r['case'],r['seed'])
            all_data.append((suite,d,r))
    measured,geometry,events=[],[],[]
    def stream():
        for suite,d,r in all_data:
            info,_,_,derived=measure(d,r,'local',suite)
            row=evaluate(d,r)
            info['advance_ms']=round(1000*r['clock_advance'])
            info['replay']='holdout.html#'+urlencode(dict(d=host,s=suite,n=r['name'],
                                                        t=max(0.,round(info['min_sample_s']-.6,1))))
            assert not row['sample_overlap'] and not row['nonpositive_interpolation_bound'],r['name']
            measured.append(info)
            geometry.append(dict(suite=suite,**row))
            events.extend(derived)
            yield encode(d,r,host,suite)
    meta=dict(title='定型后抽查',groups=SUITES,bundle='holdout',
              pages=dict(holdout='定型后抽查',replay='主测与基线',actuators='执行器延迟'),wheel=LABELS)
    write_page(out,'holdout',meta,stream())
    for suffix,data in [('cases',measured),('footprint',geometry),('derived_recovery',events)]:
        export(out/('holdout_'+suffix+'.csv'),data)
    for suite in SUITES:
        samples=[r for r in measured if r['suite']==suite]
        near=min(samples,key=lambda r:r['min_gap_m'])
        ev=[e['recovery_s'] for e in events if e['suite']==suite]
        print(suite,len(samples),'steps',sum(r['steps'] for r in samples),
            'gap',near['min_gap_m'],near['name'],'recoveries',len(ev),
            'missing',ev.count(None),'max',max(v for v in ev if v is not None),
            'raw near-zero',max(r['solved_zero_unfiltered_s'] for r in samples))
        assert all(r['strict'] and not (r['qp_failed_frames'] or r['pan_unsolved'] or r['emergency']
                     or r['stall_5s'] or r['collision']) for r in samples)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--samples',type=Path,default=E/'check_samples/candidate245')
    p.add_argument('--local',type=Path,default=E/'final/candidate245')
    p.add_argument('--out',type=Path,default=OUT)
    a=p.parse_args()
    collect(a.samples,a.local,a.out)
