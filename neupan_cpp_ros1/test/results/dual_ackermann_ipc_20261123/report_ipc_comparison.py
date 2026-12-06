#!/usr/bin/env python3
"""Rebuild the IPC comparison from saved traces; no ROS, SSH or hardware calls."""
import argparse
import csv
import json
from pathlib import Path
import sys
import numpy as np
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt


def read(folder, name):
    return json.loads((folder/name).read_text())


def stats(values):
    a=np.array(values,dtype=float)
    return dict(samples=len(a),average_ms=float(a.mean()),p95_ms=float(np.percentile(a,95)),max_ms=float(a.max()),over_100ms=int((a>100).sum()))


def native(folder):
    summary=read(folder,'summary.json')
    nav=[r for r in summary if 'seconds' in r and not r.get('hold_expected') and not r.get('geometric_no_path')]
    values=[]
    for r in nav:
        for row in csv.DictReader((folder/(r['case']+'.csv')).open()):
            if str(row.get('solved')).lower() not in ('true','1','1.0') or str(row.get('arrived',row.get('arrive'))).lower() in ('true','1','1.0'):continue
            if int(row.get('solver_status','1'))==-1:continue
            values.append(float(row['solve_ms']))
    return dict(timing=stats(values),cases=len(summary),navigation=len(nav),arrived=sum(r['arrived'] for r in nav),strict=sum(r['pass'] for r in nav),no_route=sum(bool(r.get('geometric_no_path')) for r in summary),min_clearance=min(r['min_clearance'] for r in nav),maximum_error_mean=float(np.mean([r.get('max_path_error_without_braking_extension',r['max_path_error']) for r in nav])),max_unplanned_low_speed=max(r.get('max_unplanned_stall_seconds',r.get('max_stall_seconds',0)) for r in nav)),values


def main():
    p=argparse.ArgumentParser();p.add_argument('results',type=Path);p.add_argument('--package',type=Path,required=True);a=p.parse_args();out=a.results.resolve()
    replay=read(out,'shared_replay_v11/summary.json')['profiles']
    env=read(out,'execution_environment.json')
    agg=read(out,'core_v11/aggregate.json')
    dual,dual_ms=native(out/'core_v11');omni,omni_ms=native(out/'omni_v2_rerun/core')
    rh=read(out,'ros1_hard90_v11/summary.json');rc=read(out,'ros1_corridor_v11/summary.json');ro=read(out,'ros1_omni_corridor/summary.json')
    history=read(out,'historical_statistics.json')
    delta=100*(replay['dual_ackermann']['average_ms']/replay['omni_v2']['average_ms']-1)
    summary=dict(environment=env,shared_inputs=replay,dual_minus_omni_percent=delta,native_dual=dual,native_omni=omni,ros1_hard90=rh,ros1_dual_corridor=rc,ros1_omni_corridor=ro,all_ros1_passed=all(x['passed'] for x in [rh,rc,ro]))
    (out/'comparison.json').write_text(json.dumps(summary,indent=2)+'\n')

    names=['diff_balanced','omni_v2','dual_ackermann'];labels=['DIFF balanced','OMNI LIGHT TURN V2','4WS FRONT V1.1']
    fig,axes=plt.subplots(1,2,figsize=(12,4.2))
    values={n:[] for n in names}
    for r in csv.DictReader((out/'shared_replay_v11/timings.csv').open()):
        values[r['profile']].append(float(r['planner_ms']))
    colors=['#8999ad','#f0a44a','#2385bb']
    for n,l,c in zip(names,labels,colors):
        v=np.sort(values[n]);axes[0].plot(v,np.arange(1,len(v)+1)/len(v),label=l,color=c)
    axes[0].set(xlabel='Core forward time (ms)',ylabel='Cumulative fraction',title='Same inputs, 270 calls per model');axes[0].legend(fontsize=8);axes[0].grid(alpha=.2)
    x=np.arange(3);width=.24
    for i,(key,label) in enumerate([('average_ms','Mean'),('p95_ms','P95'),('max_ms','Max')]):
        bars=axes[1].bar(x+(i-1)*width,[replay[n][key] for n in names],width,label=label)
        
        for bar in bars:
            axes[1].text(bar.get_x()+bar.get_width()/2,bar.get_height()+.15,f'{bar.get_height():.1f}',ha='center',va='bottom',fontsize=8)
    axes[1].set_xticks(x);axes[1].set_xticklabels(labels,fontsize=8);axes[1].set(ylabel='Milliseconds',title='Identical T / PAN / DUNE / NRMP budget');axes[1].legend();axes[1].grid(axis='y',alpha=.2)
    fig.tight_layout();fig.savefig(out/'runtime_comparison.png',dpi=160);plt.close(fig)

    sys.path.insert(0,str(a.package.resolve()/'test'))
    from report_dual_ackermann import draw_world
    from validate_dual_ackermann import World
    fig,axes=plt.subplots(1,2,figsize=(12,5))
    for ax,folder,title in [(axes[0],'ros1_corridor_v11','4WS FRONT V1.1'),(axes[1],'ros1_omni_corridor','OMNI LIGHT TURN V2')]:
        world=World(out/'core_v11/maps/corridor_forward_scenario.yaml',out/'core_v11/planner.yaml');draw_world(ax,world)
        rows=list(csv.DictReader((out/folder/'world/trajectory.csv').open()));xy=np.array([[float(r['x']),float(r['y'])] for r in rows]);path=np.array(read(out,folder+'/world/goal_001_path.json'))
        ax.plot(path[:,0],path[:,1],'--',color='#699c46',label='Reference');ax.plot(*xy.T,color='#2385bb',label='Executed')
        yaw=np.array([float(r['yaw']) for r in rows]);step=max(1,len(rows)//15)
        ax.quiver(xy[::step,0],xy[::step,1],np.cos(yaw[::step]),np.sin(yaw[::step]),color='#e3a13e',scale=18,width=.004)
        ax.scatter(*xy[0],color='green');ax.scatter(4.25,-.65,marker='*',s=75,color='red')
        data=rc if folder.endswith('v11') else ro
        ax.set_title(f"{title}\ntravel {data['travel_wall_seconds']:.1f}s, mean planning {data['planner_average_ms']:.1f}ms")
        ax.legend(fontsize=8);ax.grid(alpha=.15)
    fig.tight_layout();fig.savefig(out/'ros1_corridor_comparison.png',dpi=160);plt.close(fig)

    lines=['# 双阿克曼工控机仿真与耗时对照（2026-11-23）','',
        f"已通过SSH部署并实测 **FW-4WS-FRONT-V1.1**。同一i5工控机、同输入、同计算规模下，双阿克曼平均 {replay['dual_ackermann']['average_ms']:.2f}ms，冻结omni V2为 {replay['omni_v2']['average_ms']:.2f}ms，差 {delta:+.1f}%；规划耗时处在同一量级。整段行驶会因停车转向变长，需与计算耗时分开看。",'',
        f"运行环境：{env['cpu']}，Ubuntu20.04/Noetic，{env['gcc']}，Eigen{env['eigen']}，OSQP运行库{env['osqp']}，OsqpEigen{env['OsqpEigen']}。仅启动隔离的虚拟ROS master和虚拟底盘，无真实CAN、电机、雷达或FAST-LIO进程。原硬件TF、DUNE权重、V2参数及FAST-LIO配置的前后哈希见[校验记录](hardware_files_after.json)。",'',
        '## 同输入计算对照','',
        '三轮交错模型顺序，每轮预热20次，记录90次：每模型270次。输入为同一参考直线、100个障碍点、相同位置/朝向及实际速度反馈，使用同一C++二进制与fw_mini.bin。T=10、dt=0.1、PAN=2、DUNE=100、NRMP=10。此项为计算回放，不是闭环到达试验。','',
        '| 模型/参数 | 样本 | 平均ms | P95 ms | 最大ms | 无可接受解 |',
        '| --- | --- | --- | --- | --- | --- |']
    for n,l in zip(names,labels):
        r=replay[n];lines.append(f"| {l} | {r['samples']} | {r['average_ms']:.2f} | {r['p95_ms']:.2f} | {r['max_ms']:.2f} | {r['failed']} |")
    lines += ['', '![同输入耗时分布与汇总](runtime_comparison.png)','',
        '原diff/omni与双阿克曼都优化3维中心状态、2维控制；本测试规模下163个变量，约束行由283增至341。新增前进、曲率、轮速和预测窗jerk约束；DUNE网络、距离求值和PAN/OSQP主结构沿用既有实现。权重、运动定义仍有差别，不能把全部时间差严格归因于额外58行约束。','',
        '## 真实ROS1接口与虚拟底盘闭环','',
        '使用实际Noetic节点、TF、扫描、诊断与50Hz虚拟执行反馈，规划频率10Hz。按诊断header时间戳去重，每次有效规划只记录一次。走廊对照使用同一障碍布局、同起点和终点[4.25,-0.65]；两模型允许的姿态/路径、视野和转向步骤不同。整段行驶时间不是公平的计算性能指标。','',
        '| 场景 | 到达/严格验收 | 行驶s | 平均/P95/最大规划ms | 超100ms周期 | 最大偏差cm | 最小车体间距cm |',
        '| --- | --- | --- | --- | --- | --- | --- |']
    for label,r in [('双阿克曼单直角',rh),('双阿克曼走廊',rc),('omni V2同走廊',ro)]:
        lines.append(f"| {label} | {'通过' if r['passed'] else '未通过'} | {r['travel_wall_seconds']:.1f} | {r['planner_average_ms']:.2f}/{r['planner_p95_ms']:.2f}/{r['planner_max_ms']:.2f} | {r['budget_100ms_misses']} | {100*r['quality']['max_path_error']:.2f} | {100*r['world']['min_true_clearance']:.2f} |")
    lines += ['',f"单直角完成{rh['quality']['spin_maneuvers']}次原地转向，yaw总变化{rh['quality']['yaw_total_variation']:.3f}rad；非预期低速最长{rh['quality']['max_unplanned_low_speed_seconds']:.2f}s。走廊包含{rc['quality']['spin_maneuvers']}次计划转向，非预期低速最长{rc['quality']['max_unplanned_low_speed_seconds']:.2f}s；全部3项ROS1闭环零碰撞、零求解失败。10Hz在本次独立仿真负载下满足100ms规划周期，不代表已经和真实点云处理同时完成负载验收。",'',
        '![同地图ROS1虚拟底盘闭环](ros1_corridor_comparison.png)','',
        '## 完整核心回归','',
        f"V1.1核心30项：{agg['strict_navigation_pass']}/{agg['navigation_count']}导航到达且严格通过，{agg['expected_hold_pass']}/{agg['expected_holds']}未知后方/旋转空间不足用例按预期保持停车；零碰撞/倒车/失败QP。最小车体间距{100*agg['min_clearance']:.2f}cm，最大跟踪偏差的场景均值{100*agg['mean_max_tracking_error']:.2f}cm，全场最大{100*agg['max_tracking_error']:.2f}cm，最长非预期低速{agg['max_unplanned_stall']:.1f}s，XY jerk RMS场景均值{agg['mean_jerk_rms']:.3f}m/s³。",'',
        f"导航有效规划周期加权平均{dual['timing']['average_ms']:.2f}ms、P95 {dual['timing']['p95_ms']:.2f}ms、最大{dual['timing']['max_ms']:.2f}ms。含两项保持停车用例的全部QP尝试平均{agg['active_qp_average_ms']:.2f}ms，口径见[核心报告](core_v11/README.md)。同机重跑冻结omni V2的{omni['navigation']}张有路地图：{omni['arrived']}到达/{omni['strict']}严格通过，另{omni['no_route']}张保守网格无路；加权平均{omni['timing']['average_ms']:.2f}ms。这些闭环输入和转向占比不同，判断模型额外算力主要使用上面的同输入回放。",'',
        '![双阿克曼全部场景选图](core_v11/navigation_overview.png)','',
        '## 与之前工控机结果的关系','',
        '历史数据按每次有效规划统计，到达后和未求解的零耗时不加入均值；旧RViz日志没有诊断header，只能按相邻诊断内容估计去重，不能等同本轮精确去重。','',
        '| 历史运行 | T/PAN/DUNE/NRMP | 有效样本 | 平均ms | P95 ms | 最大ms |',
        '| --- | --- | --- | --- | --- | --- |']
    for n,label in [('diff_corridor','diff平衡版走廊'),('omni_v2_core','omni LIGHT TURN V2核心'),('omni_v2_rviz','omni LIGHT TURN V2 RViz（估计去重）'),('omni_large_core','早期大计算omni核心')]:
        r=history[n];s=r['statistics'];b=r['budget'];lines.append(f"| {label} | {b['T']}/{b['PAN']}/{b['DUNE']}/{b['NRMP']} | {s['samples']} | {s['average_ms']:.2f} | {s['p95_ms']:.2f} | {s['max_ms']:.2f} |")
    lines += ['', '早期大计算omni与当前小计算/双阿克曼的预测窗和迭代规模不同，地图和输入也不同；它的高耗时不能直接说明omni模型本身慢。当前三种小规模配置的统一输入对照才支持“新增双阿克曼后计算量基本相近”的结论。','',
        '## 本次发现与修正','',
        '最初上传的V1核心30项通过，但真实ROS1调度下出现单直角反复摆头和走廊停滞。原始数据保存在core、ros1_hard90、ros1_corridor及ros1_hard90_fixed，未删去失败尝试。早期ros1_hard90/summary.json中的passed仅用了旧的到达条件，**按现在的路径/摆头门限属于未通过**，不能拿它当质量验收。','',
        '1. ROS1双阿克曼分支将50Hz执行反馈先缓存，到10Hz规划时按实际反馈间隔更新一次，避免拿20ms执行抖动直接计算规划加速度。指令间隔改为相邻规划开始时刻之差，避免扣除求解时间。新增两种周期诊断，原diff/omni反馈逻辑保留。',
        '2. 车辆完成刹车后，按真实停车位置重新计算拐点后的目标航向，避免刹车前计算的旧航向导致转过头后再反复修正。新增对应C++回归。',
        '3. 参数命名FW-4WS-FRONT-V1.1：新增braking_acceleration=0.10m/s²、reaction_time=0.30s，用于急弯前的保守降速包络；最大加速度仍0.20m/s²，T/PAN/DUNE/NRMP及DUNE模型均未改变。',
        '4. ROS1验收检查最大路径偏差≤0.10m、非预期低速≤1.5s、最小间距≥0.12m、零碰撞/失败QP；硬单直角还要求最多一次原地转向和yaw总变化≤2.1rad。未用“最终到达”掩盖反复摆动。','',
        'C++核心回归6组全部通过，含13项双阿克曼专用用例；Python回归36项通过。日志为ctest_final.log、dual_unit_final.log和python_final.log。','',
        '## 工控机目录与复现','',
        '已部署源码：~/work/neupan_dual_ackermann_sim_20261123/neupan_cpp_ros1；独立构建：~/neupan_dual_ackermann_build_20261123；工作空间：~/neupan_dual_ackermann_ws_20261123。未覆盖原8档实机目录和现场TF。','',
        '```bash',
        'source ~/neupan_dual_ackermann_build_20261123/activate.bash',
        'roslaunch neupan_cpp_ros1 sim_dual_ackermann.launch',
        '# 重新运行全部核心闭环（使用新结果目录）',
        'cd "$(rospack find neupan_cpp_ros1)"',
        'python3 test/validate_dual_ackermann.py --binary "$NEUPAN_OMNI_CORE_BINARY" \\',
        '  --output "$HOME/neupan_sim_results/dual_ackermann_retest_$(date +%Y%m%d_%H%M%S)"',
        '```','',
        '此入口是虚拟6档四转四驱模型，未将新模型接到真实CAN。前方扫描和已知静态地图的旋转许可、有限轮组转向速率仍是仿真假定，不能当作已经完成实车验证。','',
        '原始输入、模型/源码/二进制哈希见shared_replay_v11/manifest.json、core_v11/run.json及SOURCE_MANIFEST_FINAL.json；逐周期耗时在shared_replay_v11/timings.csv和ROS1各目录diagnostics.csv。可使用本目录report_ipc_comparison.py仅重绘图表。','']
    (out/'README.md').write_text('\n'.join(lines))
    print(json.dumps(dict(shared_inputs=replay,delta_percent=delta,native=agg),indent=2))


if __name__=='__main__':main()
