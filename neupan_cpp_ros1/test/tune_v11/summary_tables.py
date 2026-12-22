#!/usr/bin/env python3
"""Write directly auditable group and timing tables. No resampling or test selection."""
import argparse
from collections import Counter
from pathlib import Path
from statistics import mean
import yaml
from audit import export, percent
from case_tables import casepage, cm, md, num, yes, TERMS
from evidence import load, table, OUT, TITLES, COUNTS, PHASE_GROUPS

DEVICES={'baseline':'旧 F04 本机','local':'新版本机','ipc':'新版工控机'}
def checked(label,d):
    return f"{d[label]}/{d['count']}"

def build(folder):
    docs=['# 分组结果和计算耗时\n\n[返回交互总览](index.html) · [静态 32 条](static32.md) · [各机原 F04 对照](history_static.md) · [高速相遇 147 条](matched147.md) · [时序与过口](passages.md) · [相遇决策与实际动作](interactions.md) · [底盘反馈复核](actuators.md) · [零速逐段核对](zero_speed.md) · [静态 jerk 复核](smoothness.md) · [参数对照](parameters.md)\n\n']
    summaries={k:load(folder/(k+'_summary.json')) for k in DEVICES}
    rows={k:table(folder/(k+'_cases.csv')) for k in DEVICES}
    pair=load(folder/'paired_summary.json')
    data,stages=[],[]
    by_group=table(folder/'subgroups.csv')
    docs.append('以两机各自的实测结果计数。功能通过要求按时到达且无碰撞，保护项要求正确保持。严格通过沿用对应原脚本的全部判据。静态 jerk 是平面值，动态 jerk 是纵向值，单位均为 m/s³。停车取已起步且距终点大于 20 cm 时速率低于 0.01 m/s 的连续区间。等待按核心状态单独统计。\n\n')
    primary=[]
    for device,title in DEVICES.items():
        ss=summaries[device]['suites']
        assert len(rows[device])==sum(v['count'] for v in ss.values())
        for k,s in ss.items():
            assert s['count']==COUNTS[k]
            data.append(dict(device=device,suite=k,**s))
            if k not in ('static','matched','lag','speed','lag-speed','original','aligned','paced'):
                continue
            primary.append([title,TITLES[k],checked('functional',s),checked('strict',s),s['collision'],cm(s['min_gap_m']),
                            s['stopped'],s['zero_command_cases_including_goal'],num(s['mean_jerk'],3)])
    docs.append(md('基线和主要回归', ['版本','组','功能','严格','碰撞','最小净距 cm','曾停车条数','已解零指令 ≥5 s 条数','平均 jerk RMS'],primary))
    for dev in ('local','ipc'):
        groups=summaries[dev]['suites']
        body=[]
        for k,s in groups.items():
            closest=next(r for r in rows[dev] if r['suite']==k and r['name']==s['closest'])
            nearest=cm(s['min_gap_m'])
            nearest='['+nearest+']('+casepage(closest,overlay=False,t=max(.1,float(closest['min_sample_s'])-.4))+')'
            body.append([TITLES[k],s['count'],s['strict'],s['collision'],nearest,s['high_risk'],s['hard'],s['qp_fail'],s['pan_fail'],
                         s['zero_command_cases_including_goal'],s['zero_actual_cases_including_goal'],num(s['frame_p99_ms']),num(s['frame_max_ms'])])
        docs.append(md(DEVICES[dev]+'全部批次', ['测试','次数','严格','碰撞','最小净距 cm','<3 cm','硬停帧','QP 失败帧','PAN 内未解','指令零速 ≥5 s','实速近零 ≥5 s','帧 P99 ms','帧最大 ms'],body))
    docs.append('表中最小净距链接定位到该条的最近采样附近。零速两列为已解、未等待、未到达，含目标附近，排除保护用例、静态转向和轮组对齐。补充组存在相同的种子或时间点，多轮和双机数据不能当作独立样本估计事故概率。\n\n')
    derived=[]
    for d in ('baseline','local','ipc'):
        for r in by_group:
            if r['device']!=d or r['suite']!='matched':continue
            derived.append([DEVICES[d],TERMS.get(r['kind'],r['kind']),r['count'],r['strict'],r['collision'],cm(r['gap_m']),
                    r['stopped_cases'],num(r['wait_s'],1),num(r['max_recovery_s'],1),r['missing_recovery'],
                    num(r['mean_duration_s'],1),num(r['mean_speed'],3),cm(r['max_offset_m'])])
    docs.append(md('147 组按障碍物行为拆分',['版本','场景','数','严格','碰撞','净距 cm','曾停','累计等待 s','恢复最慢 s','未恢复','平均用时 s','均速 m/s','最大偏移 cm'],derived))
    docs.append('恢复最慢只统计已恢复事件。清空当帧同时满足速度和航向条件记为 0 秒。无清空事件或没有可用测量时用横线。均速包含起步、停等和收尾，主动绕障的横向偏移包含避让路径本身。\n\n')
    rec=[]
    for dev in DEVICES:
        for k,s in summaries[dev]['suites'].items():
            if k not in ('matched','lag','original','aligned'):continue
            rec.append([DEVICES[dev],TITLES[k],s['moving'],s['occupied'],s['events'],s['not_recovered'],num(s['p90_recovery_s'],2),
                        num(s['max_recovery_s'],1),s['stopped_events'],s['stopped_at_clear'],num(s['still_p90_s'],2),num(s['still_max_s'],1)])
    docs.append(md('路径清空与恢复',['版本','组','真值移动条数','占道条数','清空次数','未恢复','P90 s','最慢 s','曾停且恢复','清空时仍停且恢复','该子集 P90 s','该子集最慢 s'],rec))
    docs.append('每次清空采用历史脚本的占道规则。每项清空及对应起步时刻、航向误差、恢复时延在 [本机](local_recovery.csv)、[工控机](ipc_recovery.csv) 和 [基线](baseline_recovery.csv) 表内。\n\n')
    supplemental=[]
    for dev in ('local','ipc'):
        file=folder/(dev+'_derived_recovery.csv')
        derived=table(file)
        for suite in summaries[dev]['suites']:
            entries=[e for e in derived if e['suite']==suite]
            if not entries:
                continue
            observed=[float(e['recovery_s']) for e in entries if e['recovery_s']]
            still=[float(e['recovery_s']) for e in entries if e['recovery_s'] and yes(e['stopped_at_clear'])]
            supplemental.append([DEVICES[dev],TITLES[suite],len(entries),len(entries)-len(observed),
                sum('behind' in e['exit'] for e in entries),num(percent(observed),2),num(max(observed,default=None),1),
                sum(x>2. for x in observed),len(still),num(max(still,default=None),1)])
    docs.append(md('速度与错时专项的通道状态回算',['设备','组','清空次数','未恢复','包含越过车尾','P90 s','最慢 s','超过 2 s','清空时仍停且恢复','该子集最慢 s'],supplemental))
    docs.append('原速度脚本不记录占用。沿用历史 147 的直行规则，按 10 Hz 行人关键帧插值和车辆位姿回算。首个行人位置逐帧核对原日志。行人离开车道、车辆绕过行人均可能结束占用。此表独立于历史 147 原判据和实测恢复记录。[本机逐事件](local_derived_recovery.csv) · [工控机逐事件](ipc_derived_recovery.csv)\n\n')
    times=[]
    for dev in ('local','ipc'):
        s=summaries[dev]
        for k in ('static','matched','lag','paced','all'):
            group=s['overall'] if k=='all' else s['suites'][k]
            label='全部非实钟' if k=='all' else TITLES[k]
            for prefix,stage in [('flow','点流'),('dune','DUNE'),('nrmp','NRMP'),('osqp','其中 OSQP'),('frame','整帧')]:
                values=[group[prefix+'_'+mode+'_ms'] for mode in ('mean','p99','max')]
                stages.append(dict(device=dev,suite=k,stage=prefix,mean_ms=values[0],p99_ms=values[1],max_ms=values[2]))
                times.append([DEVICES[dev],label,stage,*[num(v,3) for v in values]])
    docs.append(md('每帧耗时，单位 ms',['设备','组','阶段','均值','P99','最大值'],times))
    docs.append('每帧按实际 PAN 迭代次数累计各阶段。OSQP 计入 NRMP，整帧还包含参考轨迹、数据处理和保护逻辑。整帧是离线核心计算时间。传感器模拟、进程通信与记录耗时另用实钟测量。并行运行时会有 CPU 争用。\n\n')
    paced=[]
    for d in ('local','ipc'):
        for s in summaries[d]['paced']:
            paced.append([DEVICES[d],s['case'],s['intervals'],num(s['observed_hz'],4),
                          *[num(s[k],3) for k in ('p99_interval_ms','max_interval_ms','rpc_p99_ms','rpc_max_ms','p99_work_ms','max_work_ms')],s['missed_deadlines']])
    docs.append(md('100 ms 实钟回放',['设备','场景','间隔数','Hz','间隔 P99','间隔最大','调用 P99','调用最大','整轮 P99','整轮最大','超期次数'],paced))
    docs.append('时间列单位为 ms。三条实钟测试单独串行执行，在每轮完成后等待下一时刻。只验证仿真后端及本地进程通信。\n\n')
    records=[]
    for suite,s in pair['suites'].items():
        records.append([TITLES[suite],s['cases'],s['verdicts_agree'],s['length_differences'],s['frames'],s['ipc_frames'],cm(s['max_center_difference_m']),cm(s['min_gap_difference_m'])])
    docs.append(md('两机同场复核',['组','数','判定一致','帧数不同','本机帧数','工控机帧数','最大位置差 cm','最小净距差的最大值 cm'],records))
    docs.append('逐帧位置比较到两机都存在的最后一帧，长度差异另列。见 [逐条匹配](paired_cases.csv)。\n')
    export(folder/'device_groups.csv',data)
    export(folder/'stage_times.csv',stages)
    (folder/'results.md').write_text(''.join(docs))

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=OUT)
    build(p.parse_args().out)
