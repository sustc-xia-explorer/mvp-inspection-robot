"""Inspect every measured 10 Hz static sample, retaining the original XY jerk formula."""
import argparse
from collections import Counter
import math
from pathlib import Path
from statistics import mean
import numpy as np
from audit import export
from case_tables import casepage, md, num
from evidence import E, OUT, group, table

LABELS = {'align':'转向准备与原地转向', 'end':'距目标小于 0.6 m',
          'start':'前 1.5 s', 'turn':'行驶中转弯', 'roll':'其余行驶'}
HOSTS = {'baseline':'原 F04', 'local':'本机', 'ipc':'工控机'}


def phase(i, row):
    if row['phase'] != 'forward' or int(row['steering_alignment']):
        return 'align'
    if float(row['goal_distance']) < .6:
        return 'end'
    if i < 15:
        return 'start'
    return 'turn' if abs(float(row['w'])) > .15 else 'roll'


def read(host, root):
    d, items = group(root, 'static')
    cases = []
    counts = Counter()
    energy = Counter()
    peaks = Counter()
    for item in items:
        if item['hold_expected']:
            continue
        name = item['case']
        rows = table(d/(name+'.csv'))
        acc = np.array([[float(x[k]) for k in ('ax','ay')] for x in rows])
        jerk = np.linalg.norm(np.diff(acc, axis=0, prepend=np.zeros((1,2))), axis=1)/.1
        assert np.allclose(jerk,[float(x['jerk']) for x in rows],atol=1.e-9,rtol=0.)
        assert abs(math.sqrt(np.mean(jerk**2))-item['rms_xy_jerk']) < 1.e-8
        assert abs(jerk.max()-item['max_xy_jerk']) < 1.e-8
        # Break ties by the original recorded precision and the earliest tick.
        peak = max(range(len(rows)),key=lambda i:float(rows[i]['jerk']))
        row = rows[peak]
        category = phase(peak,row)
        peaks[category] += 1
        for i,x in enumerate(rows):
            label=phase(i,x)
            counts[label]+=1
            energy[label]+=jerk[i]**2
        flags=sum(int(x['jerk_boundary_recovery']) for x in rows)
        assert flags==item['jerk_boundary_recovery_cycles']
        r=dict(device=host,suite='static',name=name,arrived=item['arrived'],
               ticks=len(rows),rms_xy=item['rms_xy_jerk'],peak_xy=item['max_xy_jerk'],
               peak_tick_s=round(peak*.1,1),peak_interval_end_s=round((peak+1)*.1,1),
               group=category,phase=row['phase'],speed_mps=float(row['v']),yaw_rate=float(row['w']),
               boundary_at_peak=int(row['jerk_boundary_recovery']),boundary_ticks=flags)
        r['replay']=casepage(r,t=r['peak_tick_s'],overlay=False)
        cases.append(r)
    assert len(cases)==30 and sum(peaks.values())==30
    groups=[]
    for k in LABELS:
        groups.append(dict(device=host,group=k,ticks=counts[k],time_share=counts[k]/sum(counts.values()),
                           squared_jerk_share=energy[k]/sum(energy.values()),
                           rms_xy=math.sqrt(energy[k]/counts[k]) if counts[k] else None,peaks=peaks[k]))
    return cases,groups


def build(sources,out):
    cases,groups,stats=[],[],[]
    for host,root in sources.items():
        batch,summary=read(host,root)
        groups.extend(summary)
        cases.extend(batch)
        stats.append([HOSTS[host],sum(r['arrived'] for r in batch),
                      num(mean(r['rms_xy'] for r in batch),3),num(max(r['peak_xy'] for r in batch),3),
                      sum(r['boundary_ticks'] for r in batch),sum(r['boundary_at_peak'] for r in batch),
                      sum(r['rms_xy']>.22 for r in batch)])
    export(out/'jerk_peaks.csv',cases)
    export(out/'jerk_groups.csv',groups)
    text='# 静态平滑性逐帧复核\n\n[返回交互总览](index.html) · [静态对照](static32.md) · [全部峰值](jerk_peaks.csv) · [按阶段统计](jerk_groups.csv)\n\n'
    text+='保留每一帧，含起步、等待、转向和到达。原测试器每 0.1 s 取车体中心的平面位移，依次差分成速度、加速度和 jerk，初始速度与加速度置零。此处从原始 ax、ay 复算，逐帧核对 jerk 模长及整条 RMS、峰值。原 F04 的 4 条停滞记录按实际结束处截断。\n\n'
    text+=md('每版 30 条导航',['版本','到达','逐条 RMS 均值','最大峰值','边界恢复帧数','峰值同帧有恢复','RMS > 0.22'],stats)
    text+='jerk 单位 m/s³。边界恢复指按当前加速度继续收敛仍会越过速度边界时，NRMP 在相应通道启用恢复约束。此标志和动作分组用于定位，不能单独推断超限原因。\n\n'
    text+=md('分段统计',['版本','动作','帧数','时间占比','jerk 平方和占比','段内 RMS','全场峰值落在这里的条数'],
        [[HOSTS[r['device']],LABELS[r['group']],r['ticks'],num(r['time_share'],1,100)+'%',
          num(r['squared_jerk_share'],1,100)+'%',num(r['rms_xy'],3),r['peaks']] for r in groups])
    text+='各动作互斥，按表中顺序归类。转向准备包括转向对齐或非前进行驶阶段。前 1.5 秒按控制周期起点计算。行驶中转弯定义为其余帧里实际角速度绝对值大于 0.15 rad/s。占比按全组所有记录的总帧数与 jerk 平方和统计，段内 RMS 逐帧计算。\n\n'
    use='ipc' if 'ipc' in sources else 'local'
    text+=md(HOSTS[use]+'逐条峰值',['场景','控制拍 s','动作','当拍速度 m/s','角速度 rad/s','峰值','整条 RMS','边界恢复帧数'],
        [['['+r['name']+']('+r['replay']+')',num(r['peak_tick_s'],1),LABELS[r['group']],num(r['speed_mps'],3),
          num(r['yaw_rate'],3),num(r['peak_xy'],3),num(r['rms_xy'],3),r['boundary_ticks']]
         for r in sorted(cases,key=lambda x:-x['peak_xy']) if r['device']==use])
    text+='链接指向峰值所在的控制拍。回放下方可选“加速度与 jerk”，点击“jerk 峰值”定位。静态数值取该拍结束时的位姿，时间轴沿用原日志的周期起点。\n'
    (out/'smoothness.md').write_text(text)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('local',type=Path)
    p.add_argument('ipc',type=Path,nargs='?')
    p.add_argument('--baseline',type=Path,default=E/'baseline')
    p.add_argument('--out',type=Path,default=OUT)
    a=p.parse_args()
    roots={'baseline':a.baseline,'local':a.local}
    if a.ipc:
        roots['ipc']=a.ipc
    a.out.mkdir(exist_ok=True,parents=True)
    build(roots,a.out)
