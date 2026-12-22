"""Confirm all 147 historical inputs, timeline changes and actual gap passages."""
import argparse
import collections
from copy import deepcopy
import json
import math
from pathlib import Path
from statistics import mean

import numpy as np
import yaml

from audit import digest, export
from case_tables import TERMS, casepage, cm, md, num
from evidence import E, OUT, PKG, config, group, load, table

HOSTS={'local':'本机','ipc':'工控机'}
CLOCKS=('original','aligned','matched','lag')


def stationary(o):
    return 'keyframes' in o and len({tuple(x[1:]) for x in o['keyframes']})==1


def corpus():
    root=PKG.parent/'docs/validation'
    inputs={}
    for group_name in ('fixtures_p15_v5','fixtures_v5_20261214'):
        for p in (root/group_name).glob('scenario_*.yaml'):
            key=p.stem[len('scenario_'):]
            assert key not in inputs
            inputs[key]=p
    replays={p.parent.name:p for p in (root/'replays_147').glob('*/replay.html')}
    assert len(replays)==147 and replays.keys()<=inputs.keys()
    return {n:(inputs[n],replays[n]) for n in sorted(replays)}


def verify_timeline(scenario,plan):
    original=scenario['dynamic_obstacles']
    data=scenario['test_metadata']
    expected=deepcopy(original)
    changed=0
    if data['kind']=='v5_pass_yield':
        for a in expected['objects']:
            if 'trigger' in a:
                assert a['trigger']['mode']=='yield_on_approach' and a['max_speed']==.4
                a['max_speed']=.8
                changed+=1
        assert changed==1
    assert plan['dynamic_obstacles']==expected
    assert plan['rules']==dict(ref_speed=.74,robot=dict(max_acce=[1.3]),dual_ackermann=dict(reaction_time=.12))
    times=plan['clocks']
    actors=expected['objects']
    assert len(times)==len(actors)
    for a,t in zip(actors,times):
        if stationary(a) or 'trigger' in a:
            assert t==0.
            continue
        x=data.get('dynamic_station_x',data.get('station_x',0.))
        lead=data.get('meeting_lead_m',.6)
        nominal=data['nominal_speed_mps']
        if data['kind']=='square':
            points=a['keyframes']
            x=points[0][1]
            assert len(points)==4 and all(r[1]==x for r in points)
            travel=nominal*(points[1][0]+points[2][0])/2
        else:
            travel=x-scenario['initial_pose'][0]-lead
        planned=max(0.,travel/nominal-travel/.74-.74/2.6-.12)
        assert abs(t-planned)<1.e-7,(data['kind'],a['name'],t,planned)
    return changed


def gate_geometry(s):
    actors={o['name']:o for o in s['dynamic_obstacles']['objects']}
    md=s['test_metadata']
    if md.get('gap_m') is None:
        return None
    a,b=actors['gap_low'],actors['gap_high']
    assert stationary(a) and stationary(b)
    xl,yl=a['keyframes'][0][1:]
    xh,yh=b['keyframes'][0][1:]
    low=yl+a['radius']
    high=yh-b['radius']
    assert abs(xl-xh)<1.e-8 and abs(high-low-md['gap_m'])<1.e-8
    return xl,low,high


def measure_gate(device,suite,d,item,s,g):
    xg,low,high=g
    name=item['name']
    robot=config(d)['robot']
    half_l=robot['length']/2
    half_w=robot['width']/2
    trace=table(d/name/'trace.csv')
    t,x,y,yaw,v=np.array([[float(z[k]) for k in ('t','x','y','yaw','v')] for z in trace]).T
    ix=np.flatnonzero((x[:-1]<xg)&(x[1:]>=xg))
    pose=None
    if len(ix):
        i=ix[0]
        f=(xg-x[i])/(x[i+1]-x[i])
        pos=lambda z:float((1-f)*z[i]+f*z[i+1])
        angle=pos(np.unwrap(yaw))
        half_projection=abs(math.sin(angle))*half_l+abs(math.cos(angle))*half_w
        margin=min(pos(y)-low,high-pos(y))-half_projection
        pose=(pos(t),pos(y),math.degrees(angle),pos(v),margin)
    # Require both measured shapes to intersect the gap's transverse plane
    # in the same frame. A reactive trigger alone does not count as a meeting.
    chassis=np.abs(x-xg)<=abs(np.cos(yaw))*half_l+abs(np.sin(yaw))*half_w
    objects=s['dynamic_obstacles']['objects']
    ped=np.zeros(len(t),dtype=bool)
    xy=np.array([json.loads(r['actors']) for r in trace])
    for i,a in enumerate(objects):
        if stationary(a):
            continue
        # Minimum squared distance between the disc centre and the opening.
        dx=xy[:,i,0]-xg
        dy=xy[:,i,1]-np.clip(xy[:,i,1],low,high)
        ped|=(dx**2+dy**2<=a['radius']**2)
    # Also require the projected vehicle to fit inside the opening on that tick
    # before counting it as a simultaneous in-gap encounter.
    footprint=np.abs(np.sin(yaw))*half_l+np.abs(np.cos(yaw))*half_w
    inside=(low<=y-footprint)&(y+footprint<=high)
    both=chassis & inside & ped
    data=dict(device=device,suite=suite,name=name,kind=item['kind'],seed=item['seed'],
              width_m=round(high-low,6),station_x=xg,low_y=low,high_y=high,
              passed=item['passed'],arrived=item['arrived'],collision=item['collision'],
              min_gap_m=item['gap_exact'],crossings=len(ix),spanned_opening=bool(pose and pose[-1]>=0.),
              simultaneous_ticks=int(sum(both)),vehicle_in_plane_ticks=int(sum(chassis)),
              moving_disc_in_plane_ticks=int(sum(ped)),stop_s=item['stop_s'],
              mean_speed_in_plane=float(v[chassis].mean()) if chassis.any() else None,
              minimum_speed_in_plane=float(v[chassis].min()) if chassis.any() else None)
    keys='centre_time_s centre_y_m centre_yaw_deg centre_speed_mps projected_margin_m'.split()
    data.update(zip(keys,pose or [None]*len(keys)))
    data['replay']=casepage(data,overlay=False,t=round(max(0.,pose[0]-.5),1) if pose else None)
    return data


def read_host(root,device,sources):
    result={}
    for suite in CLOCKS:
        d,items=group(root,suite)
        assert [r['name'] for r in items]==list(sources)
        result[suite]=(d,{r['name']:r for r in items})
    records=[]
    crossings=[]
    for name,(fixture,web) in sources.items():
        s=yaml.safe_load(fixture.read_text())
        meta=s['test_metadata']
        g=gate_geometry(s)
        sha=digest(fixture)
        map_sha=digest(fixture.parent/s['map_file'])
        plan=load(result['matched'][0]/name/'clocks.json')
        assert plan==load(result['lag'][0]/name/'clocks.json')
        changed=verify_timeline(s,plan)
        k=meta['kind']
        rec=dict(device=device,name=name,kind=k,seed=meta['seed'],width_m=meta.get('gap_m'),
                 speed_label_mps=meta.get('speed_label_mps'),source=str(fixture.relative_to(PKG.parent)),
                 source_sha256=sha,map_sha256=map_sha,replay_sha256=digest(web),
                 uniform_advance_s=plan['world_offset'],actor_clocks_s=json.dumps(plan['clocks']),
                 actor_names=json.dumps([o['name'] for o in s['dynamic_obstacles']['objects']]),
                 faster_trigger_actors=changed)
        for suite,(d,by_name) in result.items():
            item=by_name[name]
            assert item['source']==sha and item['map']==map_sha and item['seed']==meta['seed']
            assert item['kind']==k and item['name']==name
            rec[suite+'_truth_motion_frames']=item['truth_motion']
            trace=table(d/name/'trace.csv')
            assert sum(int(r['truth_motion']) for r in trace)==item['truth_motion']
            rec[suite+'_occupied_frames']=sum(int(r['occupied']) for r in trace)
            rec[suite+'_passed']=item['passed']
            if g is not None:
                crossings.append(measure_gate(device,suite,d,item,s,g))
        records.append(rec)
    assert sum(r['faster_trigger_actors'] for r in records)==9
    assert len(crossings)==54*len(CLOCKS)
    return records,crossings


def write(records,gates,out,hosts):
    clocks=[]
    passages=[]
    for host in hosts:
        trials=[r for r in records if r['device']==host]
        for suite,title in zip(CLOCKS,('历史原时序','原统一平移','高速相遇','高速相遇 · 有限执行器')):
            selected=[r for r in gates if r['device']==host and r['suite']==suite]
            both=sum(r['kind']=='v5_pass_yield' and r['simultaneous_ticks']>0 for r in selected)
            clocks.append([HOSTS[host],title,len(trials),sum(r[suite+'_passed'] for r in trials),
                      sum(r[suite+'_truth_motion_frames']>0 for r in trials),
                      sum(r[suite+'_occupied_frames']>0 for r in trials),
                      sum(r['spanned_opening'] for r in selected),both])
            if suite not in ('matched','lag'):
                continue
            groups=collections.defaultdict(list)
            for row in selected:
                groups[(row['kind'],row['width_m'])].append(row)
            for (kind,width),rs in sorted(groups.items(),key=lambda p:(p[0][1],p[0][0])):
                speeds=[r['centre_speed_mps'] for r in rs if r['centre_speed_mps'] is not None]
                margins=[r['projected_margin_m'] for r in rs if r['projected_margin_m'] is not None]
                worst=min(rs,key=lambda r:r['min_gap_m'])
                simultaneous=sum(r['simultaneous_ticks']>0 for r in rs)
                passages.append([HOSTS[host],'理想' if suite=='matched' else '有限',
                    '['+TERMS[kind]+']('+worst['replay']+')',num(width),len(rs),
                    sum(r['passed'] for r in rs),sum(r['spanned_opening'] for r in rs),
                    simultaneous if kind=='v5_pass_yield' else '—',num(mean(speeds) if speeds else None,3),
                    num(min(speeds,default=None),3),cm(min(margins,default=None)),cm(worst['min_gap_m'])])
    export(out/'clocks.csv',records)
    export(out/'gate_passages.csv',gates)
    doc='# 场景时序、净宽与过口实测\n\n[总览](index.html) · [147 组逐条结果](matched147.md) · [历史输入和逐目标时钟](clocks.csv) · [逐次过口数据](gate_passages.csv)\n\n'
    doc+='按历史 147 个 replay.html 所在目录名关联原 YAML 和地图，核对每组种子、文件摘要、几何与目标时钟。原 F04 对照和新版主测使用同一套高速相遇输入。18 条仅有静物，不能计为实际动态交互。真值运动指有运动目标速度超过 0.01 m/s 的帧，真值占道按原测试脚本判定。\n\n'
    doc+=md('相遇机会和实际通过情况',['设备','时序','组数','原判据通过','有真值运动','有占道','穿过指定开口 / 54','主动侧让同口 / 9'],clocks)
    doc+='历史原时序不移动行人时钟。原统一平移采用验证器给出的整场偏移。高速相遇采用固定 0.74 m/s、1.30 m/s² 和 0.12 s，根据行人站点和提前量逐目标计算应提前的秒数。d 表示起点到站点的距离减去场景设定提前量，v₀ 表示原场景的标称车速。\n\n'
    doc+='`advance = max(0, d/v₀ − d/0.74 − 0.74/(2×1.30) − 0.12)`\n\n'
    doc+='方形场景按每个目标原横穿中点反推各自 d。静物与事件触发目标时钟保持原值。9 条 v5_pass_yield 的反应型行人保留起点、触发条件、侧让规则和几何，仅在高速相遇及其有限执行版将行人速度上限从 0.4 调至 0.8 m/s。原时序和统一平移组仍用 0.4 m/s。其余行人轨迹和参数逐项相等。规划器只能看到路线、反馈和延迟激光。\n\n'
    doc+=md('各净宽和通行方式',['设备','执行','场景回放','净宽 m','条数','严格通过','穿过指定开口','行人同口','过口均速 m/s','过口最低 m/s','过口投影余量 cm','全程最小净距 cm'],passages)
    doc+='场景链接定位到各组全程最小净距最小的那条，在车身中心经过口部前约半秒开始。开口以 gap_low 与 gap_high 的圆柱表面为界，重新计算净宽并与元数据核对。取首次向前跨过两圆心连线的时刻，按相邻控制拍插值估计车心、航向和速度。过口均速与最低速度均基于各条车心通过时的速度。投影余量为当时矩形在横向上的最近边距，另列全程所有障碍的足迹净距。\n\n'
    doc+='行人同口要求同一 100 ms 采样中，车身矩形和移动圆盘均与开口线段相交，且车辆横向整体投影在开口内。该附加条件用于检验同时会车，只在主动侧让组列数。可能漏掉两次采样间很短的交会。其他混合组允许在开口前后与行人相遇。全部组保留各自原始判定。\n'
    (out/'passages.md').write_text(doc)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('local',type=Path)
    p.add_argument('ipc',type=Path,nargs='?')
    p.add_argument('--out',type=Path,default=OUT)
    args=p.parse_args()
    inputs=corpus()
    results=[]
    gates=[]
    roots={'local':args.local}
    if args.ipc:
        roots['ipc']=args.ipc
    args.out.mkdir(exist_ok=True,parents=True)
    for host,root in roots.items():
        rec,passages=read_host(root,host,inputs)
        print(host,len(rec),'inputs',len(passages),'gate observations',sum(r['spanned_opening'] for r in passages),'through')
        results.extend(rec)
        gates.extend(passages)
    write(results,gates,args.out,roots)
