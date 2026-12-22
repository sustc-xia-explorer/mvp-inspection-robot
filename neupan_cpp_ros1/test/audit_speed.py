#!/usr/bin/env python3
"""Independently audit speed traces and render a self-contained replay."""
import argparse
import csv
import itertools
import json
import math
from pathlib import Path

import numpy as np
import yaml

from validate_live_avoidance import PACKAGE
from simulation_test import path_error


def audit(folder):
    scenario=json.loads((folder/'scene.json').read_text())
    config=yaml.safe_load((folder/'planner.yaml').read_text())
    result=json.loads((folder/'result.json').read_text())
    with (folder/'trace.csv').open() as stream:
        trace=[{k:float(v) if k not in ('reason','strategy') and v else v for k,v in r.items()} for r in csv.DictReader(stream)]
    dt=config.get('control_period', config['step_time'])
    path=scenario['path']
    body=config['robot']
    scenario['body']=[body['length'],body['width']]
    traveled=sum(math.dist((a['x'],a['y']),(b['x'],b['y'])) for a,b in zip(trace,trace[1:]))
    length=sum(math.dist(a,b) for a,b in zip(path,path[1:]))
    moving=next((i for i,r in enumerate(trace) if r['v']>.10),len(trace))
    still=[i>=moving and r['goal']>.2 and abs(r['v'])<.01 for i,r in enumerate(trace)]

    def spans(flags):
        return [round(dt*len(list(g)),3) for flag,g in itertools.groupby(flags) if flag]

    stops=spans(still)
    stalled=spans([s and not r['wait'] and not r['qp_fail'] for s,r in zip(still,trace)])
    # Keep the legacy stall field for comparison. Separate out emergency
    # holds and the optimizer's own solved standstills for primary-mode runs.
    solved_zero=spans([s and not r['wait'] and not r['qp_fail'] and not r['hard']
                       and abs(r['request'])<.01 for s,r in zip(still,trace)])
    result.update(plan_ref_error_m=max((r.get('plan_ref_error') for r in trace
                                        if not r['qp_fail'] and 'plan_ref_error' in r),default=None))
    result.update(profile=config.get('profile',''), horizon=round(config['receding']*config['step_time'],3),
                  solved_zero_s=max(solved_zero,default=0), hard_stop_s=round(dt*sum(r['hard'] for r in trace),2),
                  route_changes=max((r.get('replans',0) for r in trace),default=0),
                  late_cycles=sum(r['ms']>1000*dt for r in trace))
    # Use ground truth projected onto the original straight route, not
    # classifier output. A permanent block has no release event.
    releases=[]
    if scenario['actors']:
        assert len(path)==2
        origin=np.array(path[0])
        axis=(np.array(path[1])-origin)/length
        normal=np.array([-axis[1],axis[0]])
        theta=math.atan2(axis[1],axis[0])
        half=.5*body['width']+scenario['actors'][0]['radius']+config['collision_threshold']
        previous=False
        for i,r in enumerate(trace):
            p=np.array([r['px'],r['py']])-origin
            inside=0<=p@axis<=length and abs(p@normal)<=half
            if not inside and previous:
                t=r['t']
                after=next((s['t'] for s in trace[i:] if s['v']>=.05 and
                    math.cos(s['yaw']-theta)>=math.cos(math.radians(10))),None)
                releases.append(dict(clear=t,recovery=None if after is None else round(after-t,3)))
            previous=inside
    jerk=lambda key: round(float(max(abs(np.diff([r[key] for r in trace],n=2)),default=0.)/dt**2),3)
    result.update(first_motion=trace[moving]['t'] if moving<len(trace) else None,
                  stop_count=len(stops),longest_stop=max(stops,default=0),
                  wait_s=round(dt*sum(r['wait'] for r in trace),2),
                  unreasoned_s=max(stalled,default=0),releases=releases,
                  avg=round(traveled/result['time'],4),path_ratio=round(traveled/length,4),
                  offset=round(max(path_error((r['x'],r['y']),path) for r in trace),4),
                  peak_jerk_v=jerk('v'),peak_jerk_w=jerk('w'))
    frames=[[round(r[key],5) if key!='reason' and r[key]!='' else r[key] for key in
             ('t','x','y','yaw','v','gap','px','py','reason','request')] for r in trace]
    for frame,row in zip(frames,trace):
        terminal=row.get('terminal_v') if row.get('steps') and not row['qp_fail'] else None
        frame.extend([round(terminal,4) if terminal is not None else None,int(row['hard']),int(row['qp_fail'])])
    return dict(scene=scenario,stats=result,frames=frames)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directory',type=Path)
    base=parser.parse_args().directory
    summary=json.loads((base/'summary.json').read_text())
    runs=[audit(base/f"{r['case']}_{r['seed']}") for r in summary]
    stats=[r['stats'] for r in runs]
    (base/'audit.json').write_text(json.dumps(stats,indent=2,allow_nan=False))
    with (base/'metrics.csv').open('w') as stream:
        out=csv.DictWriter(stream,fieldnames=stats[0])
        out.writeheader()
        for r in stats:
            out.writerow(dict(r,releases=json.dumps(r['releases'])))
    template=Path(__file__).with_name('speed_replay.html').read_text()
    data=json.dumps(runs,allow_nan=False,separators=(',',':')).replace('<',r'\u003c')
    (base/'replay.html').write_text(template.replace('__RUNS__',data))


if __name__=='__main__':
    main()
