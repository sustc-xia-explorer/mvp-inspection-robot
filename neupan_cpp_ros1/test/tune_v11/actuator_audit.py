"""Reintegrate delayed commands in the unchanged 50 Hz simulation plant."""
import argparse
from collections import Counter
from pathlib import Path
import math

from evidence import OUT, COUNTS, config, group, traces
from planar_kinematics import PlanarPlant

PHASES=('stopped','moving','brake_for_steering','steering_alignment')
LABELS=('保持','行驶','对齐前减速','轮组对齐')


def executed(rows, timing, cfg):
    """Associate the last 20 ms actuator substep with each 10 Hz feedback sample."""
    assert cfg['control_period']==.1
    dt=cfg['control_period']/5
    model=PlanarPlant(dict(cfg['robot'],dual_ackermann=cfg['dual_ackermann']))
    motion=pending=used=(0.,0.)
    pose=tuple(float(rows[0][k]) for k in ('x','y','yaw'))
    last='stopped'
    records=[]
    worst_pose=worst_speed=wheel=steer=slew=0.
    counts=Counter()
    for row,tm in zip(rows,timing):
        worst_pose=max(worst_pose,*(abs(float(row[k])-p) for k,p in zip(('x','y','yaw'),pose)))
        worst_speed=max(worst_speed,abs(motion[0]-float(row['v'])),abs(motion[1]-float(row['w'])))
        records.append((PHASES.index(last),used[0],used[1]))
        used=pending
        pending=(float(row['request']),float(tm['w_request']))
        for _ in range(5):
            before=model.dual.steering[:]
            motion=model.apply(used,pose[2],dt)
            pose=model.integrate(pose,motion,dt)
            last=model.dual.phase
            counts[last]+=1
            for a,b,w in zip(before,model.dual.steering,model.dual.wheel_speed):
                slew=max(slew,abs(b-a)/dt)
                steer=max(steer,abs(b))
                wheel=max(wheel,abs(w))
    assert worst_pose<1.e-8 and worst_speed<1.e-8,(worst_pose,worst_speed)
    limits=cfg['dual_ackermann']
    assert slew<=limits['steering_rate']+1.e-6 and steer<=limits['steering_limit']+1.e-6
    assert wheel<=limits['wheel_speed_limit']+1.e-6
    return records,dict(feedback_ticks=len(records),pose_max_abs=worst_pose,
        velocity_max_abs=worst_speed,max_steering_rad=steer,max_steering_slew=slew,
        max_wheel_mps=wheel,brake_s=counts['brake_for_steering']*dt,
        align_s=counts['steering_alignment']*dt)


def analyze(host,root):
    from audit import spans
    cases=[]
    events=[]
    for key in COUNTS:
        if 'lag' not in key:
            continue
        d,items=group(root,key)
        for item in items:
            rows,tm=traces(d,item)
            samples,info=executed(rows,tm,config(d))
            base=dict(device=host,suite=key,name=item['name'])
            departed=False
            flags=[]
            for i,(r,(phase,applied_v,applied_w)) in enumerate(zip(rows,samples)):
                v=float(r['v'])
                departed|=v>=.1
                stop=departed and abs(v)<.01 and float(r['goal'])>.2
                flags.append(stop)
                if not stop:
                    continue
                events.append(dict(**base,tick=i,time_s=float(r['t']),v=v,w=float(r['w']),
                    phase=PHASES[phase],previous_target_v=applied_v,previous_target_w=applied_w,
                    command_v=float(r['request']),plan_wait=int(r['wait']),
                    qp=int(tm[i]['solved']),gap_m=float(r['gap'])))
            durations=spans(flags)
            assert abs(sum(durations)-item['stop_s'])<1.e-7
            cases.append(dict(**base,**info,stop_s=sum(durations),max_stop_s=max(durations,default=0.),
                steering_stop_s=.1*sum(ok and v[0]>=2 for v,ok in zip(samples,flags)),
                stops_with_positive_request_s=.1*sum(ok and float(r['request'])>=.05 for r,ok in zip(rows,flags))))
        print(host,key,len(items),'integrated',flush=True)
    return cases,events


def report(root_pairs,out):
    from audit import export
    from case_tables import casepage, md, num
    cases=[]
    stopped=[]
    totals=[]
    records=[]
    for host,root in root_pairs.items():
        rows,events=analyze(host,root)
        cases.extend(rows)
        stopped.extend(events)
        label='本机' if host=='local' else '工控机'
        ticks=sum(r['feedback_ticks'] for r in rows)
        totals.append([label,len(rows),ticks,max(r['pose_max_abs'] for r in rows),
            max(r['velocity_max_abs'] for r in rows),num(max(r['max_steering_rad'] for r in rows),4),
            num(max(r['max_steering_slew'] for r in rows),4),num(max(r['max_wheel_mps'] for r in rows),4)])
        for r in rows:
            if r['suite']!='lag' or r['steering_stop_s']<=0:
                continue
            relevant=[e for e in events if e['suite']=='lag' and e['name']==r['name'] and
                      e['device']==r['device'] and e['phase'] in PHASES[2:]]
            first=relevant[0]
            records.append([label,'['+r['name']+']('+casepage(r,overlay=False,t=max(.1,first['time_s']-.3))+')',
              num(r['stop_s'],1),num(r['steering_stop_s'],1),num(first['time_s'],1),
              num(first['v'],3),num(first['previous_target_v'],3),num(first['command_v'],3),first['plan_wait']])
    export(out/'actuator_cases.csv',cases)
    export(out/'actuator_stopped_samples.csv',stopped)
    doc='# 有限执行器反馈与转向对齐\n\n[总览](index.html) · [每条记录](actuator_cases.csv) · [每个停车采样](actuator_stopped_samples.csv)\n\n'
    doc+='仅核对带命令排队的动态组。用原虚拟底盘模型和保留的线速度、角速度指令，在规划器之外按 50 Hz 积分。每条从首帧状态和零指令起步，每拍执行上拍指令。下拍读到的反馈来自前一段执行末尾，故当前指令可能与当时的车辆速度明显不同。按反馈时刻逐帧核对位姿和运动状态，检查各轮转角、转速对应的轮缘线速度和转角变化率。\n\n'
    doc+=md('复算范围与上限',['设备','场景','控制拍','位姿分量最大差','速度分量最大差','最大转角 rad','最大转向速率 rad/s','最大轮速 m/s'],totals)
    doc+='位姿差取 x、y、航向角各分量的绝对误差最大值。速度差取线速度和角速度各分量的绝对误差最大值。各分量分别使用 m、rad 及其每秒值。本表验证同一仿真模型的反馈一致性，不能代替底盘实测。\n\n'
    doc+=md('高速相遇中与转向调整重合的停车',['设备','定位回放','全程停车 s','与调整重合 s','首个重合时刻 s','反馈 m/s','已执行目标 m/s','当前指令 m/s','当前等待标志'],records)
    doc+='停车取起步后、距离目标超过 0.2 m 时实速绝对值低于 0.01 m/s。转向调整包含对齐前制动和轮组对齐，阶段取对应反馈前最后一个 20 ms 子步。表中列出时间重合，持续时长采用 100 ms 采样。当前等待标志来自规划器，已执行目标是产生当前反馈的那一拍输入。\n'
    (out/'actuators.md').write_text(doc)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('local',type=Path)
    p.add_argument('ipc',type=Path,nargs='?')
    p.add_argument('--out',type=Path,default=OUT)
    a=p.parse_args()
    sources={'local':a.local}
    if a.ipc:
        sources['ipc']=a.ipc
    a.out.mkdir(exist_ok=True,parents=True)
    report(sources,a.out)
