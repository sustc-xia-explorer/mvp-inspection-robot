#!/usr/bin/env python3
"""Review the existing 32-case regression. Never calls the planner or a simulator."""
import argparse
import csv
import json
import math
from collections import Counter
from pathlib import Path
import yaml
from replay_markup import validate_markup

HERE = Path(__file__).resolve().parent
TITLES = {
    'bar_auto_180': '自动绕杆 180°', 'bar_retarget_moving': '绕杆中途换目标',
    'bar_wrap_below': '从下方绕杆', 'bar_wrap_above': '从上方绕杆',
    'hard_90_open': '开阔直角', 'hard_90_double': '连续双直角',
    'hard_90_walled': '带墙直角', 'short_acute_zigzag': '短距锐角折线',
    'open_forward': '空场直行', 'open_side': '侧向目标', 'open_rear': '后方目标',
    'retarget_front_to_rear': '前方改后方目标', 'unknown_rear_hold': '后方未知保护',
    'tight_rotation_hold': '旋转空间不足保护', 'corridor_forward': '走廊去程',
    'corridor_return': '走廊返程', 'ipc_goal_006': '实录目标 006', 'ipc_goal_007': '实录目标 007'}
MODES = ('f04','v7')
PLATFORMS = ('ipc','local')
NO_SPIN = {'hard_90_open','hard_90_double','open_side'}
KEYS = ('x','y','yaw','v','w','command_v','tracking_error','jerk','clearance','goal_distance','solved','dynamic_tracks')
def read(path):
    return json.loads(path.read_text())
def check(run, case, config, rows):
    """Reconstruct continuous_pass, including the separate protected-hold branch."""
    hold=bool(case.get('expect_hold'))
    assert hold==run['hold_expected'] and len(rows)>0
    dt=run['control_period_s']
    assert dt==.1 and abs(run['seconds']-len(rows)*dt)<1.e-7
    assert all(abs(float(r['t'])-i*dt)<1.e-7 for i,r in enumerate(rows))
    assert abs(max(float(r['tracking_error']) for r in rows)-run['max_path_error_without_braking_extension'])<1.e-8
    rms=math.sqrt(sum(float(r['jerk'])**2 for r in rows)/len(rows))
    assert abs(rms-run['rms_xy_jerk'])<1.e-8
    assert sum(int(r['stop']) for r in rows)==run['emergency_stop_cycles']
    assert sum(r['solved']=='0' and r['solver_status']!='-1' for r in rows)==run['solver_failed_cycles']
    limits=config['dual_ackermann']
    checks={'碰撞':not run['collision'],'倒车':run['reverse_steps']==0,
            '转向速率':run['max_steering_rate']<=limits['steering_rate']+1.e-6,
            '转角':run['max_steering_angle_deg']<=math.degrees(limits['steering_limit'])+1.e-6,
            '轮速':run['max_wheel_speed']<=limits['wheel_speed_limit']+1.e-6,
            '原地漂移':run['max_center_spin_drift']<.005,
            '运动方向':run['max_travel_heading_error_deg']<=1.0}
    if hold:
        checks['保护停车']=not run['arrived'] and math.dist(run['final_pose'][:2],case['start'][:2])<.005
    else:
        checks.update({'未到达':run['arrived'],'停滞':run['max_unplanned_stall_seconds']<=1.5,
                       '偏差':run['max_path_error_without_braking_extension']<=.10,'jerk':rms<=.22,
                       '净距':run['min_clearance']>=.12,'急停':not run['emergency_stop_cycles'],
                       'QP 失败':not run['solver_failed_cycles'],
                       '换目标制动距离':run['retarget_braking_advance_m']<=run['retarget_stopping_bound_m']+1.e-6})
        if run['case'] in NO_SPIN:checks['禁用原地旋转']=run['spin_maneuvers']==0
    issues=[k for k,v in checks.items() if not v]
    assert (not issues)==run['continuous_pass'],(case['name'],issues)
    return issues

def inspect(folder,case,run,config):
    name=case['name']
    with (folder/(name+'.csv')).open() as f:rows=list(csv.DictReader(f))
    issues=check(run,case,config,rows)
    stop=0;longest=0;first=None
    for i,r in enumerate(rows):
        idle=(abs(float(r['v']))<.02 and float(r['goal_distance'])>.2 and float(r['t'])>2.
              and r['phase']=='forward' and r['steering_alignment']=='0')
        stop=(stop+1) if idle else 0
        if stop>longest:longest=stop;first=i+1-stop
    assert abs(longest/10-run['max_unplanned_stall_seconds'])<1.e-7
    stall=rows[first:first+longest] if longest>15 else []
    start=[case['start'][:2] if not first else [float(rows[first-1][k]) for k in ('x','y')]]
    xy=start+[[float(r['x']),float(r['y'])] for r in stall]
    spath=sum(math.dist(a,b) for a,b in zip(xy,xy[1:]))
    peak=max(range(len(rows)),key=lambda i:float(rows[i]['tracking_error']))
    jerk=max(range(len(rows)),key=lambda i:float(rows[i]['jerk']))
    motion=sum(int(r['dynamic_tracks'])>0 for r in rows)
    if 'false_motion_frames' in run:assert run['false_motion_frames']==motion
    if stall:
        assert all(int(r['solved']) and not int(r['stop']) and not int(r['dynamic_tracks'])
                   and all(s[5]==1 for s in json.loads(r['pan_stages'])) for r in stall)
    summary=dict(issues=issues,hold=run['hold_expected'],arrived=run['arrived'],seconds=round(run['seconds'],1),
        gap=run['min_clearance']*100,err=run['max_path_error_without_braking_extension']*100,
        jerk=run['rms_xy_jerk'],jerk_max=run['max_xy_jerk'],vmax=max(float(r['v']) for r in rows),
        exceed=sum(float(r['tracking_error'])>.10 for r in rows)/10,
        peak_t=peak/10,peak_v=float(rows[peak]['v']),jerk_t=jerk/10,goal=run['goal_error'],
        longest=longest/10,stall_t=first/10 if stall else None,stall_solved=sum(int(r['solved']) for r in stall),
        stall_distance_mm=spath*1000 if stall else None,
        stall_requested=max((abs(float(r['command_v'])) for r in stall),default=None),
        stall_gap_cm=float(rows[-1]['clearance'])*100 if stall else None,
        stall_heading_deg=math.degrees(float(rows[-1]['heading_error'])) if stall else None,
        spin=run['spin_maneuvers'],qp_fail=run['solver_failed_cycles'],emergency=run['emergency_stop_cycles'],
        motion=motion if 'false_motion_frames' in run else None,
        stopped_at=list(map(float,run['final_pose'][:2])) if stall else None,
        retarget_advance=run['retarget_braking_advance_m']*100 if 'switch_at' in case else None,
        retarget_bound=run['retarget_stopping_bound_m']*100 if 'switch_at' in case else None)
    path=read(folder/(name+'_path.json'))
    update=read(folder/(name+'_replanned_path.json')) if 'switch_at' in case else None
    frames=[[round(float(r[k]),6) for k in KEYS] for r in rows]
    return dict(s=summary,frames=frames,path=path,update=update)

def make(out):
    data={};records=[]
    for platform in PLATFORMS:
        folders={k:out/platform/('static_'+k) for k in MODES}
        runs={k:{x['case']:x for x in read(f/'summary.json')} for k,f in folders.items()}
        cfg={k:yaml.safe_load((f/'planner.yaml').read_text()) for k,f in folders.items()}
        cases=read(folders['f04']/'cases.json')
        assert [c['name'] for c in cases]==[c['name'] for c in read(folders['v7']/'cases.json')]
        assert len(cases)==len(runs['f04'])==len(runs['v7'])==32
        maps=folders['f04']/'maps'
        data[platform]={}
        for case in cases:
            name=case['name']
            sc=yaml.safe_load((maps/Path(case['scenario']).name).read_text())
            env=yaml.safe_load((maps/Path(sc['map_file']).name).read_text())
            obs=[]
            for o in env['obstacles']:
                po=o['pose'];sh=o['shape']
                obs.append([po['x'],po['y'],sh['radius']] if sh['type']=='circle' else
                           [po['x'],po['y'],po.get('yaw',0),sh['length'],sh['width']])
            rob=cfg['f04']['robot']
            entry=dict(title=TITLES.get(name,'随机布局 '+name.split('_')[-1]),start=case['start'],goal=case['goal'],
                       switch=case.get('switch_at'),next=case.get('next_goal'),obs=obs,size=[rob['length'],rob['width']])
            for k in MODES:
                entry[k]=inspect(folders[k],case,runs[k][name],cfg[k])
                x=entry[k]['s']
                records.append(dict(device=platform,version=k,case=name,title=entry['title'],**dict(x,issues='、'.join(x['issues']) or '通过')))
            data[platform][name]=entry
        if platform=='local':
            for n,x in data['local'].items():
                for k in MODES:assert x[k]['s']['issues']==data['ipc'][n][k]['s']['issues']
    with (out/'static32_audit.csv').open('w',encoding='utf-8-sig') as f:
        w=csv.DictWriter(f,fieldnames=list(records[0]))
        w.writeheader();w.writerows(records)
    page=(HERE/'static32.html').read_text().replace('__CASES__',json.dumps(data,ensure_ascii=False,separators=(',',':'),allow_nan=False))
    validate_markup(page)
    (out/'static32.html').write_text(page)
    return data

def report(out,data):
    a=data['ipc']
    lines=['# 静态 32 组逐项复核 · 2026-12-21',
       '', '[静态逐场回放](static32.html)　[逐项复算 CSV](static32_audit.csv)　[新场景对比](index.html)','',
       '原始数据来自两台设备上 V7 和 F04 的 128 次回归。逐条重算原判据，两端的每项通过与失败标签一致。以下数值以工控机为准。V7 是当前低速 C++ 对照，和新场景中使用的原版 Python 是两个不同的对照对象。','',
       '## 为什么 F04 只有 2/32','',
       '通过的 2 项要求停住不动。30 条导航中，26 条到达，4 条停滞。30 条都超过了原低速平顺性阈值，24 条同时超出 10 cm 偏差预算。没有碰撞、净距不足、急停、求解失败、倒车、转向或轮速超限。','',
       '| 互斥分组 | 数量 |','|---|---:|']
    counts=Counter(tuple(x['f04']['s']['issues']) for x in a.values())
    for issues,n in counts.items():
        lines.append('| '+('、'.join(issues) if issues else '按要求保持停车')+f' | {n} |')
    lines+=['','## 4 条未到达','',
        '时间从该场景的仿真起点计。非计划停滞要求已过 2 s、距当前目标 >0.20 m、处于前进阶段、未在转向对齐且实际线速度 <0.02 m/s。连续超过 1.5 s 即超限，脚本在超过 6 s 后提前结束。因此 6.1 s 是已观测的时长，后续能否恢复未知。','',
        '| 场景 | 停滞窗口 s | 终点还差 m | 停滞期移动 mm | 停滞期指令峰值 m/s | 末帧净距 cm | 末帧航向差 ° |','|---|---:|---:|---:|---:|---:|---:|']
    for n,x in a.items():
        f=x['f04']['s']
        if f['stall_t'] is None:continue
        lines.append(f"| [{n}](static32.html#{n}) | {f['stall_t']:.1f}–{f['seconds']:.1f} | {f['goal']:.2f} | {f['stall_distance_mm']:.2f} | {f['stall_requested']:.7f} | {f['stall_gap_cm']:.2f} | {f['stall_heading_deg']:+.1f} |")
    lines+=['','这 4 段共 244 帧全部求解成功，各次记录的 OSQP 状态均为 1。没有动态轨迹、急停、转向对齐或旋转等待。两条走廊末段在同一侧，车辆中心 y 均约 −0.914 m。记录的速度指令本身已经近零。','',
       '### 停车前发生了什么','',
       '以下时刻采用 CSV 的区间起点。转角取四个轮子的最大绝对值，行驶中的转角上限为 35°。航向差使用规划器记录的 heading_error，与验收中的运动方向误差分开统计。','',
       '- 自动绕杆 180° 起步就要大幅调整方向。1.1 s 时转角 35°、实速 0.059 m/s，2.1 s 时降到 0.009 m/s，最后仍有 81° 航向差。全程最大有效偏差只有 8.41 cm。',
       '- 随机 14891 在 15.0 s 的实速为 0.123 m/s，转角达到 35°，0.5 s 后速度接近零。最终航向差 7.2°，仍差 5.49 m。',
       '- 走廊去程在 4.9 s 仍以 0.798 m/s 行驶，净距 22.4 cm。5.4 s 转角达到 35°，指令降至 0.093 m/s、实速仍有 0.284 m/s。5.9 s 已停下，车身未回正。',
       '- 走廊返程在 27.9 s 的实速为 0.349 m/s，1 s 后停住。停滞时轮角仅约 4.1°，说明这四次停车不能全部归因于转角达到上限。','',
       '### 为什么未自动脱困','',
       'F04 配置启用 nrmp_primary，关闭 nrmp_static_recovery。规划器监测已求解的零速，但此模式会跳过静态脱困重规划。这解释了为什么已有的静态恢复分支没有接管。只靠当时记录的指令和状态，无法证明最初使速度降到零的是哪一个代价项或约束。真值净距和优化器预测代价的距离定义也不能直接互换。相关代码见 core/src/neupan_planner.cpp 第 538、715 和 860 行，配置见 test/data/fw_mini_speed_v11_ipc_sim.yaml。','',
       '## 完整判据与读表方法','',
       '- 导航需要到达，无碰撞、倒车、急停和 QP 失败，最小足迹净距 ≥12 cm。非计划停滞最长 ≤1.5 s。最大有效偏差 ≤10 cm，换目标制动延伸另验。平面 jerk RMS ≤0.22 m/s³。','- 运动方向误差 ≤1°、原地旋转中心漂移 <5 mm。轮角、转向速率、轮速分别按该配置验收。开阔直角、双直角和侧向目标不能原地转向。保护停车则检查保持未到达、位置漂移 <5 mm、无碰撞且满足运动学限制。',
       '- 表中的偏差是车身中心到输入参考折线的最大有效距离，与终点残差分开统计。超限累计按每帧 0.1 秒计算。jerk 用世界坐标系平面位移差分计算，包含起步、停车与转弯。表中时长为本次实际运行时长，提前停滞的 4 组没有到达时间。',
       '- 逐帧 CSV 的 t 是区间起点，位置与速度是本周期 5 个子步执行后的值。回放从原始起点开始，第一行数据在 0.1 s 呈现。峰值按钮跳到该帧末端。两台设备的停滞窗口和轨迹可以不同，例如走廊返程本机 34.7 s、工控机 35.0 s。','',
       '| 序号 | 场景 | F04 结果 | 时长 s | 最小净距 cm | 最大偏差 cm | 偏差超限 s | jerk RMS | V7 最大偏差 cm | V7 结果 |',
       '|---:|---|---|---:|---:|---:|---:|---:|---:|---|']
    for i,(n,x) in enumerate(a.items(),1):
        f=x['f04']['s'];v=x['v7']['s']
        result='保护通过' if f['hold'] else ('已到达，' if f['arrived'] else '')+'、'.join(f['issues'])
        lines.append(f"| {i} | [{x['title']} · {n}](static32.html#{n}) | {result} | {f['seconds']:.1f} | {f['gap']:.2f} | {f['err']:.2f} | {f['exceed']:.1f} | {f['jerk']:.3f} | {v['err']:.2f} | {'、'.join(v['issues']) or '通过'} |")
    previous=[f"{n}（{x['v7']['s']['err']:.2f} cm）" for n,x in a.items() if x['v7']['s']['issues']]
    lines+=['','## 低速 V7 对照','',
        'V7 的 30 条导航均到达，2 项保持停车正常。按原标准通过 29/32。仅 '+'、'.join(previous)+' 超过 10 cm。两版都按同样的判据复算。','',
        '## 需要区分的现象','','[走廊去程停滞截图](static32_stall.png)　[带墙直角最大偏差截图](static32_corner.png)','',
        '- 上方绕杆在第 3.1 s 的记录里偏离参考线 64.54 cm，此时车速 0.444 m/s、净距 1.31 m。全程有 9.3 s 偏差超过 10 cm。该场景到达，主要问题是轨迹形状。','- 带墙直角 15.9 s 到达，偏差峰值 20.39 cm，V7 为 8.65 cm。F04 在约 7.0 s 切入弯道内侧，此时约 0.425 m/s。最小净距仍有 56.4 cm。','- 空场直行的横向偏差为 0，jerk RMS 为 1.40 m/s³，仍未通过。F04 线加速度上限 1.30 m/s²，V7 为 0.20 m/s²。历史验收阈值固定，不能把 jerk 超限直接等同于求解故障或实际乘坐感受。','- 绕杆换目标的第一个目标在 7.8 s 已到达，8.0 s 才切换。本轮约束下该场景没有检验高速移动中换目标。前方改后方目标的制动延伸 8.51 cm，在 17.29 cm 界限内。',
        '- 工控机 F04 在 random_5519、random_9311、random_11549、random_12671 分别记录到 9、2、2、5 帧动态轨迹。静态地图中这属于误检，4 项均已到达，和上述 4 项停滞不重合。','',
        '建议先处理静态已求解零速时的恢复，再看转弯几何与前瞻距离，最后单独处理加减速平顺性。本次复核未改算法、参数或阈值。']
    (out/'static32.md').write_text('\n'.join(lines)+'\n')
    print('Verified',sum(counts.values()),'cases per profile and device',counts)
if __name__=='__main__':
    p=argparse.ArgumentParser()
    p.add_argument('output',type=Path)
    out=p.parse_args().output.resolve()
    report(out,make(out))
