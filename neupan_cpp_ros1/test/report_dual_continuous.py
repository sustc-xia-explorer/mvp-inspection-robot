#!/usr/bin/env python3
"""Plot captured and replayed 4WS trajectories and audit stopping envelopes."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Polygon,Circle

ROOT=Path(__file__).resolve().parents[1]
sys.path.insert(0,str(ROOT/'scripts'))
from rviz_sim import World


def read_rows(path):
    return list(csv.DictReader(path.open()))


def ros_metrics(rows,path):
    active=[r for r in rows if r['active']=='True' and r['acknowledged']=='True']
    a=np.array(path[:-1]);d=np.diff(np.array(path),axis=0);den=np.sum(d*d,axis=1)
    good=den>1e-12;a,d,den=a[good],d[good],den[good]
    low=forward=longest=longest_forward=0.;spins=0;prev='';errors=[];heading=[];yaw=[]
    phases={}
    for r in active:
        dt=float(r['dt']);phase=r['motion_phase'];phases[phase]=phases.get(phase,0.)+dt
        spins+=phase=='center_spin' and prev!=phase;prev=phase;yaw.append(float(r['yaw']))
        slow=abs(float(r['applied_v']))<.02 and float(r['goal_distance'])>.2
        low=low+dt if slow else 0.;longest=max(longest,low)
        unplanned=slow and phase=='forward_tracking' and r['steering_alignment']!='1'
        forward=forward+dt if unplanned else 0.;longest_forward=max(longest_forward,forward)
        xy=np.array([float(r['x']),float(r['y'])]);f=np.clip(np.sum((xy-a)*d,axis=1)/den,0,1)
        distances=np.linalg.norm(xy-a-f[:,None]*d,axis=1);i=int(np.argmin(distances));errors.append(float(distances[i]))
        if abs(float(r['applied_v']))>=.02 and phase=='forward_tracking':
            heading.append(abs(math.degrees(math.remainder(math.atan2(d[i,1],d[i,0])-float(r['yaw']),2*math.pi))))
    return dict(max_low_speed_seconds=longest,max_unplanned_low_speed_seconds=longest_forward,
        spin_maneuvers=spins,yaw_variation_deg=math.degrees(float(np.sum(np.abs(np.diff(yaw))))),
        heading_p95_deg=float(np.percentile(heading,95)) if heading else 0.,
        max_path_error_m=max(errors) if errors else None,phase_seconds=phases)


def overview(root,results):
    fig,axes=plt.subplots(2,2,figsize=(13,8));names=[r['case'] for r in results]
    for ax,key,label in [(axes[0,0],'max_path_error','Max reference deviation (m)'),
                         (axes[0,1],'min_clearance','Min exact body clearance (m)'),
                         (axes[1,0],'max_unplanned_stall_seconds','Unplanned low speed (s)'),
                         (axes[1,1],'rms_xy_jerk','XY jerk RMS (m/s3)')]:
        ax.bar(range(len(results)),[r.get(key,0) for r in results],color=['#2c8c69' if r['validated'] else '#c44e52' for r in results])
        ax.set_xticks(range(len(names)));ax.set_xticklabels(names,rotation=90,fontsize=7)
        ax.set_title(label);ax.grid(axis='y',alpha=.25)
    fig.tight_layout();fig.savefig(root/'validation_overview.png',dpi=150);plt.close(fig)


def draw_map(ax,world):
    for x,y,yaw,length,width in world.rectangles:
        c,s=math.cos(yaw),math.sin(yaw)
        corners=[(x+c*dx-s*dy,y+s*dx+c*dy) for dx,dy in
                 [(-length/2,-width/2),(length/2,-width/2),(length/2,width/2),(-length/2,width/2)]]
        ax.add_patch(Polygon(corners,color='#505760',alpha=.65))
    for x,y,rad in world.scene['circles']:ax.add_patch(Circle((x,y),rad,color='#505760',alpha=.65))


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--root',type=Path,required=True)
    args=parser.parse_args();r=args.root.resolve();config=yaml.safe_load((r/'release/planner.yaml').read_text())
    results=json.loads((r/'release/summary.json').read_text())
    for result in results:
        result['validated']=result.get('continuous_pass',False)
    nav=[v for v in results if not v.get('hold_expected')]
    aggregate=dict(cases=len(results),navigation_cases=len(nav),arrived=sum(v['arrived'] for v in nav),
        validated=sum(v['validated'] for v in results),expected_holds=sum(v.get('hold_expected',False) for v in results),
        failures=[v['case'] for v in results if not v['validated']],
        collisions=sum(v.get('collision',False) for v in results),
        minimum_navigation_clearance=min(v['min_clearance'] for v in nav),
        max_unplanned_low_speed=max(v['max_unplanned_stall_seconds'] for v in nav),
        mean_xy_jerk_rms=float(np.mean([v['rms_xy_jerk'] for v in nav])),
        average_planning_ms=float(np.mean([v['average_solve_ms'] for v in nav])),
        note='Same final profile in both batches; per-case means are averaged for the timing summary.')
    (r/'aggregate.json').write_text(json.dumps(aggregate,indent=2)+'\n')
    overview(r,results)
    specs={c['name']:c for c in json.loads((r/'release/cases.json').read_text())}
    targets=['hard_90_open','hard_90_double','hard_90_walled','corridor_forward']
    sys.path.insert(0,str(ROOT/'test'))
    from validate_dual_ackermann import plot_case
    for name in targets:
        case=specs[name];world=World(case['scenario'],r/'release/planner.yaml')
        result=next(x for x in results if x['case']==name).copy();result['pass']=result['validated']
        plot_case(r/'release',case,world,result)
    randoms=[v for v in results if v['case'].startswith('random_')]
    fig,axes=plt.subplots(4,4,figsize=(15,15))
    for ax in axes.flat:ax.set_visible(False)
    for ax,result in zip(axes.flat,randoms):
        ax.set_visible(True);case=specs[result['case']];world=World(case['scenario'],r/'release/planner.yaml')
        draw_map(ax,world);rows=read_rows(r/'release'/(case['name']+'.csv'))
        path=json.loads((r/'release'/(case['name']+'_path.json')).read_text())
        ax.plot(*zip(*path),'--',c='#78a947',lw=1)
        ax.plot([float(x['x']) for x in rows],[float(x['y']) for x in rows],c='#1976d2',lw=1.2)
        ax.set(xlim=(-world.width/2,world.width/2),ylim=(-world.height/2,world.height/2),
               title=f"{case['name']}: gap {result['min_clearance']:.2f} m")
        ax.set_aspect('equal');ax.grid(alpha=.2)
    fig.tight_layout();fig.savefig(r/'random_maps.png',dpi=140);plt.close(fig)
    # Compare the captured IPC session and local ROS replays. This is a
    # behavior comparison, not a same-CPU runtime benchmark.
    original=r/'original';history=json.loads((original/'summary.json').read_text())['goals']
    raw=read_rows(original/'trajectory.csv');comparison=[]
    for n in (6,7):
        goal=history[n-1];old=[q for q in raw if goal['wall_seconds']<=float(q['wall_seconds'])<=goal['arrived_wall_seconds']]
        fresh=r/f'ros_final_goal_{n:03}';new=read_rows(fresh/'world/trajectory.csv')
        path=json.loads((original/f'goal_{n:03}_path.json').read_text())
        metrics=dict(goal=n,old=ros_metrics(old,path),new=ros_metrics(new,path),
            old_seconds=goal['arrived_wall_seconds']-goal['wall_seconds'],
            new_seconds=json.loads((fresh/'summary.json').read_text())['travel_wall_seconds'])
        comparison.append(metrics)
        fig,axes=plt.subplots(2,2,figsize=(12,8))
        world=World(specs[f'ipc_goal_{n:03}']['scenario'],r/'release/planner.yaml')
        draw_map(axes[0,0],world)
        for rows,label,color in [(old,'Captured IPC V1.1','#cb7840'),(new,'Local ROS smooth','#1976d2')]:
            rows=[q for q in rows if q['active']=='True' and q['acknowledged']=='True' and q['arrived']!='True']
            t=np.array([float(q['wall_seconds']) for q in rows]);t-=t[0]
            get=lambda key:np.array([float(q[key]) for q in rows])
            x,y,yaw=get('x'),get('y'),get('yaw')
            axes[0,0].plot(x,y,label=label,color=color)
            stride=max(1,len(rows)//16);axes[0,0].quiver(x[::stride],y[::stride],np.cos(yaw[::stride]),np.sin(yaw[::stride]),color=color,scale=17,width=.003)
            axes[0,1].plot(t,get('applied_v'),color=color,label=label)
            axes[1,0].plot(t,np.degrees(np.unwrap(yaw)-yaw[0]),color=color,label=label)
            axes[1,1].plot(t,get('true_clearance'),color=color,label=label)
        axes[0,0].plot(*zip(*path),'--',color='#70a849',label='Captured reference');axes[0,0].axis('equal')
        axes[0,0].set(xlabel='x (m)',ylabel='y (m)',title=f'Goal {n}: actual path and body front')
        axes[0,1].set(xlabel='time (s)',ylabel='forward speed (m/s)')
        axes[1,0].set(xlabel='time (s)',ylabel='body yaw change (deg)')
        axes[1,1].set(xlabel='time (s)',ylabel='exact body clearance (m)')
        for ax in axes.flat:ax.legend(fontsize=8);ax.grid(alpha=.25)
        fig.tight_layout();fig.savefig(r/f'goal_{n:03}_comparison.png',dpi=150);plt.close(fig)
    (r/'ros_comparison.json').write_text(json.dumps(comparison,indent=2)+'\n')
    print(json.dumps(aggregate,indent=2));print(json.dumps(comparison,indent=2))


if __name__=='__main__':main()
