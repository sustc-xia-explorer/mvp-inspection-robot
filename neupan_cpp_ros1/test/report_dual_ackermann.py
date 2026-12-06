#!/usr/bin/env python3
"""Render saved local 4WS simulations. Does not run a planner or any hardware."""
import argparse
import csv
import json
import math
import platform
from pathlib import Path

import numpy as np
import yaml
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
from matplotlib.patches import Circle, Rectangle
from matplotlib.transforms import Affine2D

from validate_dual_ackermann import World, plot_case


def draw_world(ax, world):
    for x, y, yaw, length, width in world.rectangles:
        patch = Rectangle((-length/2, -width/2), length, width, color='#353e48')
        patch.set_transform(Affine2D().rotate(yaw).translate(x, y)+ax.transData)
        ax.add_patch(patch)
    for x, y, radius in world.scene['circles']:
        ax.add_patch(Circle((x, y), radius, color='#353e48'))
    ax.set_aspect('equal')
    ax.set(xlim=(-world.width/2, world.width/2), ylim=(-world.height/2, world.height/2))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    parser.add_argument('--skip-case-plots', action='store_true')
    parser.add_argument('--record-local-host', action='store_true',
                        help='Only use when this host actually ran these simulations')
    parser.add_argument('--execution-site', choices=['local', 'ipc'], default='local',
                        help='Label the actual execution machine; does not change the simulation')
    args = parser.parse_args()
    out = args.output.resolve()
    if args.record_local_host:
        cpu = next((s.split(':', 1)[1].strip() for s in Path('/proc/cpuinfo').read_text().splitlines()
                    if s.startswith('model name')), 'unknown')
        (out/'execution_host.json').write_text(json.dumps(dict(cpu=cpu,
            system=platform.platform(), python=platform.python_version(),
            location=args.execution_site,
            execution='native C++ core, Python virtual plant; no ROS or hardware'), indent=2)+'\n')
    reports = json.loads((out/'summary.json').read_text())
    cases = json.loads((out/'cases.json').read_text())
    by_name = {r['case']: r for r in reports}
    profile=yaml.safe_load((out/'planner.yaml').read_text()).get('profile','FW-4WS-FRONT-V1')
    sampled = [r for r in reports if 'seconds' in r]
    navigation = [r for r in sampled if not r['hold_expected']]
    arrivals = [r for r in navigation if r['arrived']]
    hold = [r for r in sampled if r['hold_expected']]
    all_rows = []
    for report in sampled:
        with (out/(report['case']+'.csv')).open() as stream:
            all_rows.extend(csv.DictReader(stream))
    active = [float(r['solve_ms']) for r in all_rows if int(r['solver_status']) != -1]
    aggregate = dict(
        scenario_count=len(reports), navigation_count=len(reports)-len(hold),
        arrived=len(arrivals), strict_navigation_pass=sum(r['pass'] for r in navigation),
        expected_holds=len(hold), expected_hold_pass=sum(r['pass'] for r in hold),
        global_no_route=sum(r.get('global_no_route', False) for r in reports),
        failed_cases=[r['case'] for r in reports if not r['pass']],
        collisions=sum(r['collision'] for r in sampled),
        reverse_steps=sum(r['reverse_steps'] for r in sampled),
        min_clearance=min(r['min_clearance'] for r in navigation),
        mean_max_tracking_error=np.mean([r['max_path_error_without_braking_extension'] for r in navigation]),
        max_tracking_error=max(r['max_path_error_without_braking_extension'] for r in navigation),
        mean_rms_path_error=np.mean([r['rms_path_error'] for r in navigation]),
        mean_goal_error=np.mean([r['goal_error'] for r in arrivals]),
        max_goal_error=max(r['goal_error'] for r in arrivals),
        max_unplanned_stall=max(r['max_unplanned_stall_seconds'] for r in navigation),
        max_low_speed_including_turn=max(r['max_low_speed_including_turn_seconds'] for r in navigation),
        mean_jerk_rms=np.mean([r['rms_xy_jerk'] for r in navigation]),
        mean_jerk_rms_when_translating=np.mean([r['rms_xy_jerk_when_translating'] for r in navigation]),
        max_jerk_rms=max(r['rms_xy_jerk'] for r in navigation),
        max_steering_rate=max(r['max_steering_rate'] for r in sampled),
        max_wheel_speed=max(r['max_wheel_speed'] for r in sampled),
        max_spin_drift=max(r['max_center_spin_drift'] for r in sampled),
        max_travel_heading_error_deg=max(r['max_travel_heading_error_deg'] for r in sampled),
        solver_failed_cycles=sum(r['solver_failed_cycles'] for r in sampled),
        jerk_boundary_recovery_cycles=sum(r['jerk_boundary_recovery_cycles'] for r in sampled),
        emergency_stop_cycles=sum(r['emergency_stop_cycles'] for r in sampled),
        last_pan_non_solved_cycles=sum(int(r['solver_status']) not in (-1, 1) for r in all_rows),
        sampled_cycles=len(all_rows), qp_attempt_cycles=len(active),
        active_qp_average_ms=np.mean(active), active_qp_p95_ms=np.percentile(active, 95),
        active_qp_max_ms=max(active),
    )
    aggregate = {k: float(v) if isinstance(v, np.floating) else v for k, v in aggregate.items()}
    (out/'aggregate.json').write_text(json.dumps(aggregate, indent=2)+'\n')

    for case in cases:
        result = by_name.get(case['name'])
        if not result or 'seconds' not in result:
            continue
        # Prefer portable saved maps if the results directory has been copied.
        scenario = out/'maps'/(case['name']+'_scenario.yaml')
        if not scenario.exists():
            scenario = Path(case['scenario'])
        world = World(scenario, out/'planner.yaml')
        if not args.skip_case_plots:
            plot_case(out, case, world, result)

    selection = ['bar_auto_180', 'bar_wrap_below', 'hard_90_open', 'short_acute_zigzag',
                 'corridor_forward', 'corridor_return', 'random_1103', 'random_4409',
                 'random_5519', 'random_6619', 'random_9311', 'random_14891']
    fig, axes = plt.subplots(3, 4, figsize=(16, 12))
    for ax, name in zip(axes.flat, selection):
        report = by_name.get(name)
        case = next((c for c in cases if c['name'] == name), None)
        if not report or not case:
            ax.set_visible(False)
            continue
        world = World(out/'maps'/(name+'_scenario.yaml'), out/'planner.yaml')
        draw_world(ax, world)
        if 'seconds' in report:
            rows = list(csv.DictReader((out/(name+'.csv')).open()))
            xy = np.array([[float(r['x']), float(r['y'])] for r in rows])
            yaw = np.array([float(r['yaw']) for r in rows])
            path = json.loads((out/(name+'_path.json')).read_text())
            ax.plot(*zip(*path), '--', c='#79a644', lw=1, label='Reference')
            ax.plot(*xy.T, c='#1976d2', lw=1.5, label='Actual')
            step = max(1, len(rows)//8)
            ax.quiver(xy[::step, 0], xy[::step, 1], np.cos(yaw[::step]), np.sin(yaw[::step]),
                      scale=12, color='#d78816', width=.007)
            ax.scatter(*case['start'][:2], color='green', s=15)
            ax.scatter(*case.get('next_goal', case['goal']), marker='*', color='red', s=60)
            ax.set_title(f"{name}: {'PASS' if report['pass'] else 'FAIL'}\ngap {report['min_clearance']:.2f} m", fontsize=10)
        else:
            ax.set_title(name+': NO ROUTE', fontsize=10)
        ax.grid(alpha=.15)
    fig.suptitle(profile+': forward translation, front-only scan, known-map spin clearance', fontsize=14)
    fig.tight_layout()
    fig.savefig(out/'navigation_overview.png', dpi=140)
    plt.close(fig)

    y = np.arange(len(navigation))
    fig, axes = plt.subplots(1, 4, figsize=(17, 12), sharey=True)
    specs = [('max_path_error_without_braking_extension', 100., 'Max tracking error (cm)', 10.),
             ('min_clearance', 100., 'Minimum footprint clearance (cm)', 12.),
             ('max_unplanned_stall_seconds', 1., 'Unplanned low speed (s)', 1.5),
             ('rms_xy_jerk', 1., 'XY jerk RMS (m/s^3)', .22)]
    for ax, (key, factor, title, threshold) in zip(axes, specs):
        ax.barh(y, [r[key]*factor for r in navigation],
                color=['#3183b9' if r['pass'] else '#c75146' for r in navigation])
        ax.axvline(threshold, c='#d27922', ls='--')
        ax.set_title(title, fontsize=10)
        ax.set_yticks(y)
        ax.set_yticklabels([r['case'] for r in navigation], fontsize=8)
        ax.grid(axis='x', alpha=.2)
    axes[0].invert_yaxis()
    fig.suptitle('Identical controller on all navigation cases; deliberate spin/alignment excluded from unplanned stalls')
    fig.tight_layout()
    fig.savefig(out/'metrics_overview.png', dpi=140)
    plt.close(fig)
    write_readme(out, reports, aggregate)
    print(json.dumps(aggregate, indent=2))


def write_readme(out, reports, a):
    host_file = out/'execution_host.json'
    host = json.loads(host_file.read_text()) if host_file.exists() else {}
    cpu = host.get('cpu', '原始运行未记录CPU型号')
    ipc = host.get('location') == 'ipc'
    site = '工控机' if ipc else '本地'
    scope = ('这是工控机上的无ROS核心闭环与计算耗时实测，不是实车验收；ROS1接口验证另行记录。'
             if ipc else '这是本地运动学验证，不是工控机实测，也不是Noetic RViz运行记录或实车验收。')
    transport = ('本轮经SSH部署到独立仿真目录，不启动CAN或实车。' if ipc else '本轮未连接SSH/CAN或使能小车。')
    profile=yaml.safe_load((out/'planner.yaml').read_text()).get('profile','FW-4WS-FRONT-V1')
    hard = next((r for r in reports if r['case'] == 'hard_90_open'), {})
    retarget = next((r for r in reports if r['case'] == 'retarget_front_to_rear'), {})
    text = f'''# {profile}：双阿克曼{site}闭环仿真

结果为真实C++ DUNE/PAN/OSQP核心与50Hz虚拟底盘的闭环数据。底盘按已确认的6档双阿克曼能力建模，前后轴对称反向转向、车体侧偏为零；平移只向车头前方。**{scope}**

| 项目 | 结果 |
| --- | --- |
| 导航到达 / 严格通过 | {a['arrived']}/{a['navigation_count']}、{a['strict_navigation_pass']}/{a['navigation_count']} |
| 预期保持停车的防护用例 | {a['expected_hold_pass']}/{a['expected_holds']}，不计入到达数 |
| 全局无路拒绝 / 碰撞 / 倒车步 | {a['global_no_route']} / {a['collisions']} / {a['reverse_steps']} |
| 导航最小真实车体间距 | {a['min_clearance']*100:.2f} cm |
| 各场景最大跟踪偏差均值 / 全场最大 | {a['mean_max_tracking_error']*100:.2f} / {a['max_tracking_error']*100:.2f} cm |
| 各场景RMS路径偏差均值（保留原始刹车段） | {a['mean_rms_path_error']*100:.2f} cm |
| 终点误差均值 / 最大 | {a['mean_goal_error']*100:.2f} / {a['max_goal_error']*100:.2f} cm |
| 最长非预期低速 | {a['max_unplanned_stall']:.1f} s |
| 含计划旋转/就位的最长低速 | {a['max_low_speed_including_turn']:.1f} s |
| XY jerk RMS场景均值：全程 / 仅平移 | {a['mean_jerk_rms']:.3f} / {a['mean_jerk_rms_when_translating']:.3f} m/s³ |
| 单场景最大jerk RMS | {a['max_jerk_rms']:.3f} m/s³ |
| 无可接受QP解周期 / 紧急停车周期 | {a['solver_failed_cycles']} / {a['emergency_stop_cycles']} |
| 末次PAN子迭代非Solved状态的周期 | {a['last_pan_non_solved_cycles']}；前面子迭代若已得到可接受解，单独计数 |
| 反馈速度边界恢复周期 | {a['jerk_boundary_recovery_cycles']}/{a['qp_attempt_cycles']}，不从jerk统计中删除 |
| 虚拟轮组最大转角速率 / 轮线速度 | {a['max_steering_rate']:.3f} rad/s / {a['max_wheel_speed']:.3f} m/s |

运行CPU：**{cpu}**。有QP尝试的规划周期平均 **{a['active_qp_average_ms']:.2f} ms**、P95 **{a['active_qp_p95_ms']:.2f} ms**、最大 **{a['active_qp_max_ms']:.2f} ms**；到达后不再求解的周期未加入这组三项耗时。它们只含核心forward，不含Python全局搜索、点云处理、ROS通信和实车执行。不同CPU、地图、视野或运动模型的数据不能直接用于判断算法性能差异；与历史及同机对照的结果另行列出。

![路径、实际轨迹与车头方向](navigation_overview.png)

![所有导航场景的间距、偏差、低速和jerk](metrics_overview.png)

## 统一参数和测试条件

- 参数快照：[planner.yaml](planner.yaml)，源配置名：`config/fw_mini_dual_ackermann.yaml`。全部地图使用同一套参数，没有按图单独改权重。
- 手册车体495×360mm，轴距350mm、轮距250mm；原地旋转中心近似为车体几何中心。转角65°、转角速率0.8rad/s等是保守仿真假定，尚未用6档硬件反馈辨识。
- 10步×0.1s预测，PAN/DUNE/NRMP规模2/100/10；参考速度0.15m/s、最高前进0.18m/s、角速度0.40rad/s。速度变化惩罚[16,8]。
- 只给局部规划器前方180°、0.05～8m的二维扫描；没有伪造后方雷达点。旋转许可另由已知静态地图检查完整外接圆及0.10m余量。未知后方或空间不足的两例保持不动。
- 8个绕障/硬折线场景、14张固定种子随机室内图、6个前/侧/后目标与防护用例、走廊往返2例。随机室内含正方形8×8m与长方形10×6m，6～22个内部障碍（另有一例5个），包含圆柱与不同角度矩形。这是固定种子回归，不是独立盲测。
- 仿真全局路径先用圆形膨胀的8邻接A*；过于保守而无路时用矩形姿态网格的前进/停车转向搜索。它是仿真器的全局路径模块，不是NeuPAN内部自带的实机全局规划。
- 碰撞/间距按每20ms的实际姿态矩形检测，CSV每0.1s记录。XY jerk由这些位置记录差分计算，包含转弯产生的项；同时报告全程及仅平移区间RMS。

## 验收口径与边界

导航需到达、零碰撞/倒车、矩形最小间距≥0.12m、最大跟踪偏差≤0.10m、非预期低速≤1.5s、XY jerk RMS≤0.22m/s³，无可接受QP解及紧停周期均为0；同时核对虚拟轮组转角/速率/轮速与旋转中心漂移。硬单直角还要求最多一次原地转向、yaw总变化≤2.1rad，防止只靠到达掩盖反复摆头。

计划旋转和舵机就位没有算作“非预期低速”，原始含旋转的最长低速仍列在上表。角速度0.4rad/s时，90°匀速部分就需要3.93秒；不能把整段有意转向都要求压到1.5秒内。零速时保持轮角，避免终点轮组反复回正。

QP按执行反馈约束首步，并约束完整预测窗的jerk。若实际反馈的速度/加速度组合已处在jerk可行域外，继续严格限制jerk会强迫倒车或超速；此时仅对相关分量放松jerk，优先恢复到速度边界，保留加速度、曲率和轮速约束，记录`jerk_boundary_recovery`。线速度恢复到零时也同步恢复滚动角速度到零。该例外不是“每个周期jerk都严格≤0.40”的保证，实际轨迹的jerk统计完整保留。

车头沿当前局部目标/路径方向前进，绕障不要求始终指向最终终点。前/侧/后目标若需要大转向，先刹车再转；终点验收为位置，不强制满足RViz目标箭头的最终yaw。有限转角时序与中心运动学为串联近似，未辨识轮胎侧滑、悬架、真实转向/驱动时延、三维雷达遮挡和动态障碍。前向行驶也不能替代转弯时后车角的自由空间检查。

单直角：原地转向 {hard.get('spin_maneuvers', '—')} 次，外侧过冲 {100*hard.get('hard_corner_overshoot_m', 0):.2f}cm，最大原始路径偏差 {100*hard.get('max_path_error', 0):.2f}cm。

移动中将目标突然改到车后时，必须先沿原车头方向刹停，不能立即倒车。该例保留的原始最大路径距离为 **{100*retarget.get('max_path_error', 0):.2f}cm**，刹车前移 **{100*retarget.get('retarget_braking_advance_m', 0):.2f}cm**，本次速度/加速度/jerk下停车包络 **{100*retarget.get('retarget_stopping_bound_m', 0):.2f}cm**；只有这段短暂的反向改目标刹车延长线，另按横向偏差验收，未把原始距离删掉或改写成厘米以下。

走廊地图布局保持原样；本版终点[4.25,-0.65]满足转向余量，未沿用旧omni的[4.4,-0.5]终点。物体、种子、初始姿态、目标和路径均保存在[maps](maps/)与[cases.json](cases.json)。本轮未改现场TF、DUNE权重或冻结的V2配置。{transport}

## 每个场景

下表“最大偏差”使用原始轨迹到参考路径的距离，保留反向改目标时的刹车延长段；验收用的另计横向偏差和所有原始数值在[summary.json](summary.json)、CSV中。

| 场景与图 | 结果 | 最小间距cm | 最大偏差cm | 终点误差cm | jerk RMS：全程/平移 | 非预期低速s |
| --- | --- | --- | --- | --- | --- | --- |
'''
    for r in reports:
        name = r['case']
        if 'seconds' not in r:
            text += f"| {name} | 拒绝/错误：{r.get('error', '')} | — | — | — | — | — |\n"
            continue
        state = '预期停车' if r['hold_expected'] and r['pass'] else ('通过' if r['pass'] else '未通过')
        goal_error = '—' if r['hold_expected'] else format(r['goal_error']*100, '.2f')
        text += (f"| [{name}]({name}.png) | {state} | {r['min_clearance']*100:.2f} | "
                 f"{r['max_path_error']*100:.2f} | {goal_error} | "
                 f"{r['rms_xy_jerk']:.3f}/{r['rms_xy_jerk_when_translating']:.3f} | {r['max_unplanned_stall_seconds']:.1f} |\n")
    text += '''
## 复现和原始证据

从`neupan_cpp_ros1`目录执行（需已有Eigen/OSQP/OsqpEigen/yaml-cpp/GTest及Python numpy/yaml/matplotlib）：

```bash
bash tools/validate_dual_ackermann.sh "$HOME/neupan_sim_results/dual_ackermann_$(date +%Y%m%d_%H%M%S)"
```

该脚本最多使用2个编译任务，先跑C++回归，再以同一参数跑全部场景并绘图。退出0要求所有场景通过；全局无路拒绝不会冒充到达通过。已有数据重绘（不重跑、不连接硬件）：

```bash
python3 test/report_dual_ackermann.py /path/to/these/results
```

Noetic交互入口是`roslaunch neupan_cpp_ros1 sim_dual_ackermann.launch`；本报告数据由无ROS后端生成，ROS1接口运行结果另行记录。

[aggregate.json](aggregate.json)为汇总数据，[run.json](run.json)记录运行输入哈希；每个CSV对应实际执行轨迹，`*_path.json`/`*_replanned_path.json`记录路径。原生可执行文件不随结果入库，可由同一源码重新构建。
'''
    (out/'README.md').write_text(text)


if __name__ == '__main__':
    main()
