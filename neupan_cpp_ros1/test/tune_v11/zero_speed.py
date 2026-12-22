"""Unfiltered nonwaiting solved low-speed episodes and actual heading changes."""
import argparse
import itertools
import math
from pathlib import Path
from audit import export
from case_tables import md, num, casepage
from evidence import OUT, E, load, table

HOSTS = {'baseline':'原 F04','local':'本机','ipc':'工控机'}


def interval_rows(record):
    log=E/record['log']
    static=record['suite']=='static'
    rows=table(log)
    times=rows if static else table(log.parent/'timing.csv')
    assert len(rows)==len(times)
    flags=[int(q['solved']) and not int(r.get('wait',0)) and abs(float(r['v']))<.01
           for r,q in zip(rows,times)]
    emitted=0
    first=0
    for flag,group in itertools.groupby(flags):
        size=sum(1 for _ in group)
        i,j=first,first+size
        first=j
        if not flag or size<50:
            continue
        emitted+=1
        span=rows[i:j]
        def point(r):
            return [float(r[k]) for k in ('x','y','yaw')]
        path=list(map(point,span))
        if static:
            before=point(rows[i-1]) if i>0 else next(c['start'] for c in load(log.parent/'cases.json')
                                                     if c['name']==record['name'])
            path.insert(0,before)
        yaw=sum(abs(math.remainder(b[2]-a[2],math.tau)) for a,b in zip(path,path[1:]))
        orientation=sum(r.get('phase')=='center_spin' for r in span)
        steering=sum(int(r.get('steering_alignment',0)) for r in span)
        forward=sum(r.get('phase','forward')=='forward' and not int(r.get('steering_alignment',0))
                    for r in span)
        info={k:record[k] for k in ('device','suite','name','arrived','hold','collision','log')}
        yield dict(**info,begin_s=i/10,end_exclusive_s=j/10,duration_s=size/10,
                   spin_s=orientation/10,aligning_s=steering/10,
                   forward_nonaligning_s=forward/10,abs_yaw_change_deg=math.degrees(yaw),
                   displacement_m=math.dist(path[0][:2],path[-1][:2]),
                   peak_abs_w=max(abs(float(r['w'])) for r in span),
                   goal_at_start_m=float(span[0]['goal_distance' if static else 'goal']),
                   replay=casepage(record,t=i/10,overlay=False) if record['suite']!='paced' else '')
    assert emitted==int(record['solved_zero_unfiltered_periods'])


def run(out,hosts):
    episodes=[]
    summary=[]
    detail=[]
    for h in hosts:
        rows=table(out/(h+'_cases.csv'))
        for suite,title in [('static','静态'),('matched','高速相遇'),(None,'其余所有组')]:
            subset=[r for r in rows if (r['suite']==suite if suite else r['suite'] not in ('static','matched'))]
            if not subset:
                continue
            seen=[r for r in subset if int(r['solved_zero_unfiltered_periods'])]
            group=[info for r in seen for info in interval_rows(r)]
            episodes.extend(group)
            maxzero=max(float(r['solved_zero_unfiltered_s']) for r in subset)
            summary.append([HOSTS[h],title,len(subset),len(seen),len(group),num(maxzero,1),
                            sum(float(r['solved_zero_actual_including_goal_s'])>=5. for r in subset),
                            sum(float(r['solved_zero_command_including_goal_s'])>=5. for r in subset)])
            if suite=='static':
                for r in group:
                    detail.append([HOSTS[h],'['+r['name']+']('+r['replay']+')',num(r['begin_s'],1),
                        num(r['duration_s'],1),num(r['spin_s'],1),num(r['aligning_s'],1),
                        num(r['forward_nonaligning_s'],1),num(r['abs_yaw_change_deg'],1),
                        num(r['peak_abs_w'],2),num(r['displacement_m'],3,100)])
    export(out/'zero_speed.csv',episodes)
    text='# 非等待近零速度逐段检查\n\n[交互总览](index.html) · [完整事件表](zero_speed.csv) · [原卡点的 QP 对照](stall_comparison.csv)\n\n'
    text+='原始筛选保留求解正常、没有等待标志且实速绝对值小于 0.01 m/s，连续至少 50 个 100 ms 控制拍的全部区间。不剔除终点、保护、转向或轮组对齐。筛出后再分列前进阶段的未到达样本，仍检查距目标 20 cm 内的停滞。指令近零与实速近零单独检查。\n\n'
    text+=md('原始筛选与前进阶段复查',['版本','组','总条数','原始命中条数','原始段数','最长原始 s','前进实速 ≥5 s 条数','前进指令 ≥5 s 条数'],summary)
    text+=md('静态所有命中片段',['版本','场景','开始 s','持续 s','原地转向 s','轮组对齐 s','前进且无对齐动作 s','累计转角 °','最大角速率 rad/s','首尾位移 cm'],detail)
    text+='链接定位至区间开始。原地转向记录规划阶段，轮组对齐记录执行器反馈，两者可能同时出现。前进列是该区间内处于 forward 且没有对齐动作的累计时长。静态累计转角按逐帧反馈航向的最短角差绝对值求和，位移是区间首尾车身中心距离。完整表 end_exclusive_s 不含最后端点，动态位置日志只覆盖各周期起点。\n'
    (out/'zero_speed.md').write_text(text)
    print('Raw solved near-zero periods',len(episodes))


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=OUT)
    p.add_argument('--local-only',action='store_true')
    a=p.parse_args()
    run(a.out,['baseline','local'] if a.local_only else list(HOSTS))
