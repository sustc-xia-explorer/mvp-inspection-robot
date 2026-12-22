#!/usr/bin/env python3
"""Measure callbacks, issued-velocity arrival and planning deadlines on an isolated ROS bag."""
import argparse
import json
from pathlib import Path
import numpy as np
import rosbag
import yaml

def describe(intervals):
    period=np.asarray(intervals,dtype=float)
    return dict(n=len(period),hz=round(1./period.mean(),4),
                p99_ms=round(float(np.percentile(period,99)*1000),3),
                max_ms=round(float(period.max()*1000),3),
                over_150ms=int((period>.15).sum()))

def audit(path):
    meta=json.loads((path/'verification.json').read_text())
    config=yaml.safe_load((path/'config_snapshot.yaml').read_text())
    dt=config.get('control_period',config['step_time'])
    data=json.loads((path/'diagnostics.json').read_text())
    active=[i for i,d in enumerate(data) if int(d['solver_status'])!=-1]
    rows=data[active[0]:active[-1]+1]
    costs=np.array([float(d['planner_ms']) for d in rows])
    # 'command_interval' is clipped by the planner. Use bag receipt time
    # to measure the observed output frequency independently.
    cmd='/neupan_dynamic_sim/cmd_vel'
    diag='/neupan_dynamic_sim/diagnostics'
    stamps=[];beg=end=None
    with rosbag.Bag(str(path/'run.bag')) as bag:
        for topic,msg,stamp in bag.read_messages(topics=[cmd,diag]):
            if topic==cmd:
                stamps.append(stamp.to_sec())
            elif msg.status:
                fields={v.key:v.value for v in msg.status[0].values}
                if fields.get('solver_status','-1')!='-1':
                    if beg is None:beg=stamp.to_sec()
                    end=stamp.to_sec()
    cmds=np.array([s for s in stamps if beg<=s<=end])
    if len(cmds)<2:raise ValueError('Incomplete recording')
    result=dict(scenario=path.name,profile=config['profile'],hash=meta['profile_sha256'],
        arrived=meta['arrived_signal'],collisions=meta['world']['collision_count'],
        clearance_m=round(meta['world']['min_true_clearance'],5),
        pipeline=meta['pipeline_passed'],passed=meta['passed'],bag=meta['bag_required_ok'],
        tf=meta['tf_checks'],scan_hz=meta['scan_hz'],qp_fail=meta['qp_failures'],
        command_receipts=describe(np.diff(cmds)),diagnostic_stamps=describe(np.diff([r['time'] for r in rows])),
        active_frames=len(rows),p99_ms=round(float(np.percentile(costs,99)),3),
        max_ms=round(float(costs.max()),3),over_budget=int((costs>dt*1000.).sum()),
        peak_cmd=max(float(r['cmd_v']) for r in rows),
        physical_topics_absent=meta['physical_control_publishers_absent'])
    for name in ('callback_to_cmd_ms','scheduled_to_cmd_ms'):
        if all(name in r for r in rows):
            values=np.array([float(r[name]) for r in rows])
            result[name]=dict(p99=round(float(np.percentile(values,99)),3),
                              maximum=round(float(values.max()),3),
                              over_budget=int((values>dt*1000.).sum()))
    (path/'timing.json').write_text(json.dumps(result,indent=2)+'\n')
    print(path.name,result['passed'],result['command_receipts'],result['qp_fail'],result['over_budget'])

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders',type=Path,nargs='+')
    for folder in parser.parse_args().folders:audit(folder)
