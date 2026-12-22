"""Compare each host to its own recorded F04 static run, with frame checks."""
import argparse
from pathlib import Path
from statistics import mean
import numpy as np
from audit import digest, export, strict_static_flags
from case_tables import casepage, cm, md, num
from compare_hosts import compare_geometry, read
from evidence import E, OUT, PKG, config, geometry, group, load

BENCH=PKG/'test/results/neupan_benchmark_20261221'
TITLES={'local':'本机','ipc':'工控机'}


def same_inputs(a,b):
    def normalized(d):
        return [dict(r,scenario=Path(r['scenario']).name) for r in load(d/'cases.json')]
    assert normalized(a)==normalized(b)
    left=load(a/'summary.json')
    right=load(b/'summary.json')
    assert len(left)==len(right)==32
    deltas={}
    for x,y in zip(left,right):
        assert x['case']==y['case'] and x['hold_expected']==y['hold_expected']
        before=geometry(a,x)
        after=geometry(b,y)
        # A new target is replanned from the actual position at the switch.
        for obj in (before,after):
            obj.pop('next',None)
        deltas[x['case']]=compare_geometry(before,after,x['case'])['path_difference_m']
    return deltas


def entries(host,root,history,reference):
    old=history/host/'static_f04'
    current,items=group(root,'static')
    path_delta=same_inputs(old,current)
    assert digest(old/'planner.yaml')==digest(reference/'planner.yaml')
    meta=load(old/'run.json')
    assert not meta['vehicle_connected'] and digest(old/'planner.yaml')==meta['config_sha256']
    original=load(old/'summary.json')
    result=[]
    for a,b in zip(original,items):
        n=a['case']
        before=read(old,True,n)
        check=read(reference,True,n)
        if host=='local':
            assert np.array_equal(before,check),n
        info=dict(device=host,name=n,suite='static',hold=a['hold_expected'],
                  source=str((old/(n+'.csv')).relative_to(PKG)),source_sha256=digest(old/(n+'.csv')),
                  original_equal_local=bool(np.array_equal(before,check)),
                  original_ticks=len(before),candidate_ticks=len(read(current,True,n)),
                  initial_path_max_abs_difference_m=path_delta[n])
        for version,value,d in [('before',a,old),('after',b,current)]:
            info[version+'_flags']=','.join(strict_static_flags(value,config(d)))
            for k in ('arrived','continuous_pass','collision','seconds','min_clearance',
                      'max_path_error_without_braking_extension','rms_xy_jerk','max_unplanned_stall_seconds',
                      'spin_maneuvers','solver_failed_cycles','emergency_stop_cycles'):
                info[version+'_'+k]=value[k]
        info['replay']=casepage(info)
        info['historical_replay']=casepage(info,host='previous' if host=='ipc' else 'baseline',overlay=False)
        result.append(info)
    return result


def build(history,baseline,roots,out):
    results=[]
    summary=[]
    for host,root in roots.items():
        data=entries(host,root,history,baseline/'static')
        results+=data
        print(host,len(data),'static records, equal to local F04 rerun',sum(r['original_equal_local'] for r in data))
        nav=[r for r in data if not r['hold']]
        for v,label in [('before','历史 F04'),('after','室内候选')]:
            def col(k):
                return [r[v+'_'+k] for r in nav]
            err=col('max_path_error_without_braking_extension')
            jerks=col('rms_xy_jerk')
            summary.append([TITLES[host],label,sum(col('arrived')),sum(r[v+'_continuous_pass'] for r in data),
                       sum(col('collision')),cm(min(col('min_clearance'))),cm(max(err)),cm(mean(err)),sum(x>.1 for x in err),
                       num(mean(jerks),3),sum(x>.22 for x in jerks),num(max(col('max_unplanned_stall_seconds')),1)])
    export(out/'history_static.csv',results)
    text='# 在各自设备上对照历史静态 32 条\n\n[交互总览](index.html) · [逐条数据](history_static.csv) · [四个卡点](stall_comparison.csv) · [新旧配置](parameters.md)\n\n'
    text+='同一设备取 2026-12-21 基准包的 static_f04 原记录和本次 245 结果。核对原场景描述、地图几何、初始路径和换目标时刻，换目标后的路线从实际车位重算。旧工控机与旧本机轨迹存在数值差异，分别取各自保留文件。本机另用冻结后端重跑 32 条，时间戳、位置、航向、速度、角速度、前进指令和净距逐帧与原本机记录相等。\n\n'
    text+=md('各机自身对照',['设备','版本','导航到达 / 30','严格通过 / 32','导航碰撞','导航净距 cm','有效误差最大 cm','有效误差均值 cm','>10 cm','平均 jerk','>0.22','最长非计划低速 s'],summary)
    text+='统计量除严格通过外均取 30 条导航，包含旧版的四条中断记录。误差均值取各场最大有效误差的算术平均，jerk 取各场平面 RMS 的算术平均。逐行“旧 → 新”按设备呈现，历史用时可能被未到达截断。\n\n'
    for h in roots:
        vals=[]
        for r in results:
            if r['device']!=h:
                continue
            def pair(k,f):
                return f(r['before_'+k])+' → '+f(r['after_'+k])
            def verdict(key):
                return '保护' if r['hold'] and r[key+'_continuous_pass'] else '到达' if r[key+'_arrived'] else '失败'
            vals.append(['['+r['name']+']('+r['replay']+')','[原始记录]('+r['historical_replay']+')',
                         verdict('before')+' → '+verdict('after'),pair('seconds',lambda x:num(x,1)),pair('min_clearance',cm),
                         pair('max_path_error_without_braking_extension',cm),pair('rms_xy_jerk',lambda x:num(x,3)),
                         pair('max_unplanned_stall_seconds',lambda x:num(x,1))])
        text+=md(TITLES[h],['叠加回放','旧版单放','功能','用时 s','净距 cm','有效偏差 cm','平面 jerk','最长非计划低速 s'],vals)
    (out/'history_static.md').write_text(text)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('local',type=Path)
    p.add_argument('ipc',type=Path,nargs='?')
    p.add_argument('--history',type=Path,default=BENCH)
    p.add_argument('--baseline',type=Path,default=E/'baseline')
    p.add_argument('--out',type=Path,default=OUT)
    a=p.parse_args()
    roots={'local':a.local}
    if a.ipc:
        roots['ipc']=a.ipc
    a.out.mkdir(exist_ok=True,parents=True)
    build(a.history,a.baseline,roots,a.out)
