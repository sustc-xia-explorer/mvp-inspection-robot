#!/usr/bin/env python3
"""Build per-case Chinese tables, subgroups, and independent audit records."""
import argparse
import collections
import json
from pathlib import Path
import statistics
import urllib.parse
import yaml
from audit import export,percent
from evidence import E,OUT,PKG,load,table,TITLES
from replay import BUNDLES

PAGE={k:b for b,s in BUNDLES.items() for k in s}
TERMS=dict(static='四档固定净宽',blocked='临时堵路',crossing='横穿',gate='门洞',
    occlusion='遮挡',opposing='对向',reversal='折返',square='多点横穿',
    mixed_cross='混合横穿',triple_stay='混合停留',stay_release='停留后启动',
    v5_pass_yield='主动侧让',v5_static='宽通道静态',v5_stop_yield='停后侧让')
def yes(v):
    assert v in ('True','False'),v
    return v=='True'

def md(title,head,body):
    lines=['## '+title,'','| '+' | '.join(head)+' |','|'+'|'.join(['---']*len(head))+'|']
    for v in body:
        assert len(v)==len(head)
        lines.append('| '+' | '.join(map(str,v))+' |')
    return '\n'.join(lines)+'\n\n'

def num(x,d=2,scale=1):
    return '—' if x=='' or x is None else f'{float(x)*scale:.{d}f}'

def cm(x):return num(x,2,100)

def casepage(r,host=None,overlay=True,t=None,root=''):
    dev={'ipc':'工控机','local':'本机','baseline':'F04','previous':'F04-IPC'}[host or r['device']]
    query=dict(d=dev,s=r['suite'],n=r['name'])
    if overlay and not dev.startswith('F04') and r['suite'] in ('matched','static'):query['compare']=1
    if t is not None:query['t']=t
    return root+PAGE[r['suite']]+'.html#'+urllib.parse.urlencode(query)

def outcome(r):
    if yes(r['hold']):return '保护通过' if yes(r['strict']) else '保护失败'
    if yes(r['collision']):return '碰撞'
    if not yes(r['arrived']):return '未到达'
    if yes(r['strict']):return '通过'
    return '到达，'+('jerk' if r['strict_failures']=='jerk' else r['strict_failures'])+' 超限'

def recover(r):
    events=json.loads(r['recovery_s'])
    return ' / '.join(num(d,1) if d is not None else '未恢复' for d in events) or '—'

def stats(name,rows):
    def total(k):return sum(float(r[k]) for r in rows)
    def col(k):return [float(r[k]) for r in rows]
    def count(k):return sum(yes(x[k]) for x in rows)
    events=[t for r in rows for t in json.loads(r['recovery_s'])]
    timed=[t for t in events if t is not None]
    return dict(suite=rows[0]['suite'],device=rows[0]['device'],kind=name,count=len(rows),
        arrived=count('arrived'),functional=count('functional'),strict=count('strict'),
        collision=count('collision'),risk=count('high_risk'),gap_m=min(col('min_gap_m')),
        stopped_cases=sum(v>0 for v in col('stop_count')),stop_count=int(total('stop_count')),
        total_stop_s=round(total('stops_s'),3),longest_stop_s=max(col('longest_stop_s')),
        wait_s=round(total('wait_s'),3),longest_wait_s=max(col('longest_wait_s')),
        p90_recovery_s=percent(timed),max_recovery_s=max(timed,default=None),
        clear_events=len(events),missing_recovery=len(events)-len(timed),
        mean_duration_s=statistics.mean(col('duration_s')),max_time_s=max(col('duration_s')),
        mean_speed=statistics.mean(col('mean_v')),peak_speed=max(col('peak_v')),
        mean_jerk=statistics.mean(col('jerk_rms')),max_offset_m=max(col('max_offset_m')),
        max_length_ratio=max((float(r['length_ratio']) for r in rows if r['length_ratio']),default=None),
        hard=total('emergency'),unplanned_5s=count('stall_5s'),qp_fail=total('qp_failed_frames'),
        pan_fail=total('pan_unsolved'),max_ms=max(col('frame_max_ms')))

def subgroups(rows):
    groups=collections.defaultdict(list)
    for row in rows:
        if row['suite']!='static':groups[row['suite'],row['kind']].append(row)
    return [stats(kind,rs) for (suite,kind),rs in groups.items()]

def tables(folder):
    local=table(folder/'local_cases.csv')
    base=table(folder/'baseline_cases.csv')
    ipc=table(folder/'ipc_cases.csv')
    lookup=lambda rows:{(r['suite'],r['name']):r for r in rows}
    pairs,old=lookup(ipc),lookup(base)
    assert set(pairs)==set(lookup(local))
    export(folder/'subgroups.csv',subgroups(base)+subgroups(local)+subgroups(ipc))
    intro='[返回总览](index.html) · [本机完整数据](local_cases.csv) · [工控机完整数据](ipc_cases.csv) · [原 F04](baseline_cases.csv)\n\n'
    intro+='点击场景名查看工控机轨迹。静态叠加工控机自己的原 F04 车身中心线，动态叠加原 F04 本机同输入轨迹。下表以“原 F04 → 新版”给出本机同输入对照。右端两列为工控机实测。各项保留原测试器的严格结果。用时含停车，未到达时为测试中止时间。净距和偏差用 cm，时间用 s，jerk RMS 用 m/s³。每场的日志路径在相应 CSV 的 log 列，相对于 neupan_cpp_ros1/test/results/v11_tuning_20261221/。\n\n'
    for suite,n,title in [('static',32,'静态 32 组'),('matched',147,'高速相遇 147 组')]:
        subset=[r for r in local if r['suite']==suite]
        assert len(subset)==n
        body=[]
        for r in subset:
            key=suite,r['name']
            o,b=old[key],pairs[key]
            def compare(k,fn=str):
                return fn(o[k])+' → '+fn(r[k])
            vals=['['+r['name']+']('+casepage(b)+')', outcome(o)+' → '+outcome(r),
                  compare('min_gap_m',cm),compare('duration_s',lambda x:num(x,1))]
            if suite=='static':
                vals.extend([compare('effective_error_m',cm),compare('jerk_rms',lambda x:num(x,3)),
                    compare('unplanned_s',lambda x:num(x,1)),r['spins'],cm(r['target_error_m'])])
            else:
                vals.extend([compare('stop_count'),compare('wait_s',lambda x:num(x,1)),
                    recover(o)+' → '+recover(r),cm(r['max_offset_m']),num(r['peak_v'],3)])
            vals.extend([outcome(b),cm(b['min_gap_m'])+' / '+num(b['frame_p99_ms'])])
            body.append(vals)
        head=['场景','原判定 → 新判定','净距','用时']
        head+=['有效偏差','平面 jerk','最长非计划低速','原地转向次','终点误差'] if suite=='static' else [
                '停车次数','等待','恢复各次','最大偏移','峰速 m/s']
        head+=['工控机判定','净距 / P99 ms']
        doc='# '+title+'逐场对照\n\n'+intro
        if suite=='static':
            doc+='保护用例按要求保持静止，终点距离仅供定位。转向制动段按原脚本单独判定，逐场原始偏差见 CSV 的 max_offset_m。\n\n'
        else:
            doc+='清空后首次满足速度 ≥0.05 m/s 且航向误差 ≤10° 的时差为恢复时间。0 表示清空时已达标，横线表示没有清空事件。一次测试的多个事件按发生顺序分列。停车按速度统计，等待按状态统计。\n\n'
        (folder/(suite+str(n)+'.md')).write_text(doc+md('同场对照',head,body))
    issues=[]
    for row in base+local+ipc:
        if yes(row['strict']) and not (yes(row['stall_5s']) or int(row['pan_unsolved'])
               or float(row['solved_zero_command_including_goal_s'])>=5):
            continue
        source=E/row['log']
        sequence=table(source)
        assert sequence and source.exists()
        final=sequence[-1]
        if row['suite']=='static':
            if not yes(row['arrived']):layer='几何与控制，前进首拍速度受转向锥及净距代价共同抑制'
            elif 'path' in row['strict_failures']:layer='参考路径与控制，偏差及 jerk'
            else:layer='控制，平面 jerk'
        elif yes(row['collision']) or float(row['min_gap_m'])<.10:
            layer='运动预测与通过时机，'+TERMS.get(row['kind'],row['kind'])
        elif not yes(row['arrived']):
            layer='几何与控制，通道入口停滞' if float(final['goal'])>.2 else '目标收敛，停止在到达半径以外'
        elif int(row['qp_failed_frames']) or int(row['pan_unsolved']):
            layer='QP 求解与可达约束'
        else:layer='等待判别，已解零速'
        issues.append(dict(device=row['device'],suite=row['suite'],name=row['name'],strict=row['strict'],
             reasons=row['strict_failures'],diagnostic_layer=layer,
             solved_zero_including_goal_s=row['solved_zero_command_including_goal_s'],
             distance_to_goal_last_m=final.get('goal',final.get('goal_distance')),
             peak_jerk_t_s=(max(sequence,key=lambda z:float(z['jerk']))['t'] if 'jerk' in final else None),
             log=row['log'],replay=casepage(row)))
    export(folder/'case_issues.csv',issues)
    return issues

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--out',type=Path,default=OUT)
    folder=parser.parse_args().out
    print(len(tables(folder)),'quality or diagnostic issues, including the old baseline')
