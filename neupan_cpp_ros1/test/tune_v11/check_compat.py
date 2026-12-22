#!/usr/bin/env python3
"""Compare unrounded frames with the original F04 or the unmodified V2 profile."""
import argparse
import os
import subprocess
from pathlib import Path
from audit import export, digest
from compare_hosts import read, np
from evidence import PKG, E, load

EXTRA = ('A_gap800_s07 B_crossing_v800_s07 B_opposing_v400_s07 B_square_v200_s07 '
         'B_occlusion_v200_s07 B_blocked_v400_s07 V5_pass_gap1500_s07 '
         'V5_stop_gap1500_s07 D_stay_d04_s07').split()

def check(root, baseline, output, v2=False):
    rows=[]
    expected=digest(PKG/('config/fw_mini_dual_ackermann.yaml' if v2 else
                         'test/data/fw_mini_speed_v11_ipc_sim.yaml'))
    binary=None
    for suite in ('static','original' if v2 else 'matched'):
        a,b=baseline/suite,root/suite
        static=suite=='static'
        assert digest(a/'planner.yaml')==digest(b/'planner.yaml')==expected
        version=load(b/('run.json' if static else 'versions.json'))
        sha=digest(b/'neupan_ros1_sim_backend')
        if binary is None:binary=sha
        assert not version['vehicle_connected'] and sha==binary==version['binary_sha256' if static else 'binary']
        cols=['x','y','yaw','v','w','command_v','clearance'] if static else ['x','y','yaw','v','w','request','gap']
        field='case' if static else 'name'
        items=load(b/'summary.json')
        original={x[field]:x for x in load(a/'summary.json')}
        assert [r[field] for r in items]==(list(original) if static else EXTRA)
        for item in items:
            n=item[field]
            before=read(a,static,n)
            now=read(b,static,n)
            assert np.array_equal(before[:,0],now[:,0]),n
            assert all(item[k]==original[n][k] for k in ('arrived','collision','continuous_pass' if static else 'passed')),n
            if suite=='matched':
                assert load(a/n/'clocks.json')==load(b/n/'clocks.json')
            if not static:
                assert load(a/n/'scene.json')==load(b/n/'scene.json')
            rows.append(dict(suite=suite,name=n,original=len(before),new=len(now),
                arrival=item['arrived'],collision=item['collision'],
                strict=item['continuous_pass' if static else 'passed'],
                **dict(zip(('max_d_'+k for k in cols),np.abs(now[:,1:]-before[:,1:]).max(axis=0)))))
    export(output,rows)
    peak=max(v for row in rows for k,v in row.items() if k.startswith('max_d_'))
    print(len(rows),'cases,',sum(r['new'] for r in rows),'frames, max delta',peak)
    assert len(rows)==32+len(EXTRA) and peak==0.

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    p.add_argument('--baseline',type=Path,default=E/'baseline')
    p.add_argument('--run',type=Path,help='Only for new directories. Path to the candidate backend.')
    p.add_argument('--v2',action='store_true',help='Compare V2 static and original timing using --baseline.')
    p.add_argument('--out',type=Path)
    p.add_argument('-j',type=int,default=1)
    opts=p.parse_args()
    if opts.v2 and opts.baseline==E/'baseline':
        p.error('--v2 needs the matching V2 baseline directory')
    if opts.run:
        opts.root.mkdir(parents=True,exist_ok=False)
        env=dict(os.environ,NEUPAN_BACKEND=str(opts.run.resolve()),JOBS=str(opts.j),
                 SIM_PROFILE=str(PKG/('config/fw_mini_dual_ackermann.yaml' if opts.v2 else
                                      'test/data/fw_mini_speed_v11_ipc_sim.yaml')))
        for suite,cases in [('static','all'),('original' if opts.v2 else 'matched',','.join(EXTRA))]:
            ret=subprocess.run(['bash',str(Path(__file__).with_name('validate.sh')),
                                str(opts.root),suite,cases],env=env)
            # Baseline navigation and jerk failures must be reproduced.
            if ret.returncode not in (0,1):
                raise SystemExit(ret.returncode)
    check(opts.root,opts.baseline,opts.out or opts.root/'compat.csv',opts.v2)
