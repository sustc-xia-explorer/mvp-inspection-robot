#!/usr/bin/env python3
"""Review approach, stops, and passing decisions from immutable speed logs."""
import argparse
from collections import defaultdict
from pathlib import Path
from statistics import mean, median

from audit import export, spans
from case_tables import casepage, cm, md, num
from evidence import OUT, config, geometry, group, table

SUITES=('speed','lag-speed','extra','extra-lag','more','more-lag','edge','edge-lag')
LABELS={'straight':'直行','hall':'走廊','gate':'静态门洞','cross20':'横穿 0.2','cross40':'横穿 0.4',
        'cross60':'横穿 0.6','cross80':'横穿 0.8','occlusion':'遮挡','mixed':'混合横穿',
        'opposing':'主动侧让','faropp':'5 m 对向','block':'占道不走','farhold':'远处占道',
        'stay':'停 4 s 后离开','near':'近穿 1.55 m','middle':'横穿 3.2 m','far':'横穿 5 m',
        'farslow':'慢穿 5 m','reversal':'折返'}
NAMES={'local':'本机','ipc':'工控机'}

def one(host,suite,d,r):
    name=r['name']
    rows=table(d/name/'trace.csv')
    scene=geometry(d,r)
    assert len(scene['path'])==2 and len(scene['actors'])<=1
    begin,goal=(pt[0] for pt in scene['path'])
    assert goal-begin>3.
    def first(test):
        return next((row for row in rows if test(row)),None)
    def time(row):
        return None if row is None else float(row['t'])
    def since(a,b):
        return None if a is None or b is None else round(a-b,6)
    speed=[float(z['v']) for z in rows]
    mid=[float(z['v']) for z in rows if begin+1.5<=float(z['x'])<=goal-1.5]
    assert mid,name
    first_roll=next((i for i,v in enumerate(speed) if v>.1),len(rows))
    stops=spans([i>=first_roll and abs(v)<.01 and float(z['goal'])>.2
                 for i,(v,z) in enumerate(zip(speed,rows))])
    assert abs(sum(stops)-r['stop_s'])<1.e-5,name
    settled=None
    if r['case'] in ('block','stay','farhold'):
        # These three actors finish their lateral approach exactly on the axis.
        kf=scene['actors'][0]['keyframes']
        settled=next(p[0] for p in kf if p[2]==0.)+(r['trigger_s'] or 0.)
    wait=first(lambda z:int(z['wait'])>0)
    coast=first(lambda z:z['strategy']=='nrmp_yield')
    rolling_pass=first(lambda z:z['strategy']=='nrmp_pass' and
                       (settled is None or float(z['t'])>=settled))
    first_turn=first(lambda z:abs(float(z['y']))>.1 and
                     (settled is None or float(z['t'])>=settled))
    closing=None
    if coast and scene['actors']:
        closing=float(coast['px'])-float(coast['x'])-config(d)['robot']['length']/2-scene['actors'][0]['radius']
    result=dict(device=host,suite=suite,model='finite' if 'lag' in suite else 'ideal',name=name,
        kind=r['case'],seed=r['seed'],strict=r['passed'],gap_m=r['gap_exact'],
        v_mean=mean(speed),v_peak=max(speed),middle_min=min(mid),middle_median=median(mid),
        middle_max=max(mid),middle_ticks=len(mid),middle_above_half=sum(v>.5 for v in mid),
        middle_below_tenth=sum(v<.1 for v in mid),max_abs_y_m=max(abs(float(z['y'])) for z in rows),
        stop_count=len(stops),longest_stop_s=max(stops,default=0.),stop_s=r['stop_s'],
        observation_s=time(coast),observation_longitudinal_gap_m=closing,
        wait_start_s=time(wait),actor_settled_s=settled,pass_s=time(rolling_pass),
        pass_delay_s=since(time(rolling_pass),settled),turn_s=time(first_turn),
        lateral_delay_s=since(time(first_turn),settled),trigger_s=r['trigger_s'],
        seconds=r['time'],rms_jerk=r['rms_jerk'])
    result['replay']=casepage(result,overlay=False,t=settled or time(coast))
    return result

def report(groups):
    out=['# 直行巡航、对向减速与停后绕行\n\n[回到总览](index.html) · [逐条数值与时刻](interactions.csv) · [主测 147](matched147.md)\n\n']
    out.append('本页单列速度专项和额外种子中全局目标沿正 X 方向、单行人或无行人的路线。剔除起点后及终点前各 1.5 m 只用于描述路段内的巡航速度。全程速度、停车、净距和原判定仍覆盖起终点。停车取已经起步且距终点超过 20 cm 时速度小于 0.01 m/s。计数包括同一任务在多个种子上的重复。\n\n')
    def fmt(x):return num(x,3)
    for host,title in NAMES.items():
        if not any(k[0]==host for k in groups):
            continue
        body=[]
        blocks=[]
        for model,plant in [('ideal','理想'),('finite','有限')]:
            for kind,text in LABELS.items():
                rs=groups.get((host,model,kind))
                if not rs:
                    continue
                worst=min(rs,key=lambda x:x['gap_m'])
                values=lambda k:[r[k] for r in rs if r[k] is not None]
                n=len(rs)
                body.append([plant,'['+text+']('+worst['replay']+')',n,sum(values('strict')),
                    sum(x>0. for x in values('stop_s')),num(max(values('longest_stop_s')),1),
                    cm(worst['gap_m']),fmt(min(values('middle_min'))),fmt(median(values('middle_median'))),
                    fmt(mean(values('v_mean'))),fmt(mean(values('rms_jerk')))])
                if kind in ('block','stay','farhold'):
                    a,b=values('pass_delay_s'),values('lateral_delay_s')
                    blocks.append([plant,text,n,len(a),num(median(a) if a else None),num(max(a,default=None)),
                                  len(b),num(max(b,default=None)),num(max(values('longest_stop_s')),1),
                                  sum(x>3 for x in a)])
        out.append(md(title+'分场景',['执行','最小净距回放','条数','严格通过','曾停车','最长停车 s',
                '净距 cm','路段最低 m/s','逐场路段中位数的中位数 m/s','全程均速 m/s','平均纵向 jerk'],body))
        out.append(md(title+'持续挡路或短暂停留',['执行','场景','条数','绕行决策数','决策中位 s','最慢决策 s',
                    '偏出 10 cm 条数','最慢偏出 s','最长停车 s','决策超 3 s 次数'],blocks))
    out.append('从行人关键帧完全停在线路上的时刻起算。决策为首次出现 nrmp_pass 侧向参考，偏出为车体中心首次偏离中线超过 10 cm，两者均只检查该时刻及之后。短暂停留场景要求等待且随后恢复，不能用等待时长代替绕行决策延迟。远处占道使用原仿真器触发时间。观测纵向净距按首次 nrmp_yield 时两者的 X 方向表面间距计算，未包含横向距离。测试真值只用于统计。\n')
    return ''.join(out)

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('local',type=Path)
    p.add_argument('ipc',type=Path,nargs='?')
    p.add_argument('--suites',default=','.join(SUITES))
    p.add_argument('--out',type=Path,default=OUT)
    a=p.parse_args()
    result=[]
    groups=defaultdict(list)
    for host,root in [('local',a.local),('ipc',a.ipc)]:
        if root is None:continue
        for suite in a.suites.split(','):
            assert suite in SUITES
            d,items=group(root,suite)
            for item in items:
                if item['case'] not in LABELS:continue
                row=one(host,suite,d,item)
                result.append(row)
                groups[host,row['model'],row['kind']].append(row)
    a.out.mkdir(exist_ok=True,parents=True)
    export(a.out/'interactions.csv',result)
    (a.out/'interactions.md').write_text(report(groups))
    print(len(result),'straight-route records across',len(groups),'groups')
if __name__=='__main__':
    main()
