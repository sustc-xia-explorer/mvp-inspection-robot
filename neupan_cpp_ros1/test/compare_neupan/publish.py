#!/usr/bin/env python3
"""Build a self-contained offline replay and text report from verified tables."""
import json, sys, csv
from pathlib import Path
from statistics import mean
from replay_markup import validate_markup
from summarize import load, PLATFORMS, MODES, STAGES
HERE=Path(__file__).resolve().parent
names={'py':'原版 Python','cpp':'C++ 同模型','fast':'同模型 + FTZ','f04':'C++ F04'}
def write(root):
    s=load(root/'stats.json')
    assert s['identical_sequences']==24
    dashboard=(HERE/'dashboard.html').read_text().replace('__STATS__',json.dumps(s,separators=(',',':'))).replace('__DATA__',(root/'trajectories.json').read_text())
    assert 'NaN' not in dashboard and '__DATA__' not in dashboard
    validate_markup(dashboard)
    (root/'index.html').write_text(dashboard)
    report=['# NeuPAN 双平台对照实验 · 2026-12-21','',
      '[交互回放](index.html) · [静态 32 组回放](static32.html) · [逐项诊断](static32.md) · [可编辑汇报](report.pptx) · [PDF](report.pdf) · [分段计时](breakdown.csv) · [逐帧配对](matched_frames.csv) · [闭环结果](closed_loop.csv) · [静态 32 组](static32.csv)','']
    for d,title in [('local','本机'),('ipc','工控机')]:
        a=s[d];g=a['timing'];p=g['py'];f=g['f04']
        ratios=[p[m]['mean']/f[m]['mean'] for m in ('dune_ms','nrmp_ms','frame_ms')]
        report.extend([f"## {title}　{a['cpu']}",'',
           f"同样的 1,440 帧，F04 的 DUNE 加速 **{ratios[0]:.2f} 倍**，NRMP 加速 **{ratios[1]:.2f} 倍**，整帧加速 **{ratios[2]:.2f} 倍**。下表均为 ms，每帧累计所有 PAN 迭代。超时计数采用整帧耗时 >100 ms。",'',
           '| 实现 | 迭代/帧 | 点流 | DUNE | NRMP | 其中求解器 | 其余 | 整帧均值 | P95 | P99 | 最大 | 超时帧 |',
           '|---|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|---:|'])
        for mode in MODES:
            m=g[mode];t=m['frame_ms']
            vals=[m[k]['mean'] for k in ('iterations','flow_ms','dune_ms','nrmp_ms','solver_ms','other_ms','frame_ms')]+[t[k] for k in ('p95','p99','max')]
            report.append('| '+names[mode]+' | '+' | '.join(f'{x:.3f}' for x in vals)+f" | {t['over100']} |")
        u=a['active'];num=u['py']['frame_ms']['n'];rate=u['py']['frame_ms']['mean']/u['f04']['frame_ms']['mean']
        err=a['accuracy'];t=err['horizon_rms_cm']
        report.extend(['',f"只统计四组均进入优化器的 {num} 帧，整帧仍加速 {rate:.2f} 倍。C++ 同模型仅打开极小浮点数归零，DUNE 均值从 {g['cpp']['dune_ms']['mean']:.3f} 降至 {g['fast']['dune_ms']['mean']:.3f} ms。未开启时请直接比较两行原始耗时。",'',
        f"同模型差速 C++ 对原版的首步线速度 MAE 为 {err['v_abs']['mean']:.6f} m/s，角速度 MAE 为 {err['w_abs']['mean']:.6f} rad/s，停车状态分歧 {round(err['stop_diff']['mean']*1440)} 帧。开启 FTZ 后两项 MAE 为 {err['fast_v_abs']['mean']:.6f} m/s、{err['fast_w_abs']['mean']:.6f} rad/s。两侧均有完整预测的 {t['n']} 帧，未来 15 个时刻位置 RMS 逐帧均值 {t['mean']:.4f} cm、P95 {t['p95']:.4f} cm。该值反映移植一致性。",'',
        '| 执行模型 | 算法 | 报到达 | 停稳到达 | 碰撞 | 最小净距 cm | 全程均速 m/s | 静态 RMSE cm | 限幅帧 |','|---|---|---:|---:|---:|---:|---:|---:|---:|'])
        for k,model in [('ideal','理想'),('loop','四轮转向')]:
            for m in ['py','f04']:
                x=a[k][m];z=x['all']
                report.append(f"| {model} | {names[m]} | {z['raw_arrivals']} | {z['arrivals']}/24 | {z['collisions']} | {z['min_gap']*100:.2f} | {z['mean_v']:.3f} | {x['static']['rmse_cm']:.2f} | {z['limited']} |")
        report.append('')
        for k,model in [('ideal','理想'),('loop','四轮转向')]:
            x,y=[a[k][m] for m in ('py','f04')]
            if 'paired' in x:
                xp,yp=x['paired'],y['paired']
                report.append(f"只看双方都停稳到达的 {xp['n']} 条{model}轨迹，平均用时为原版 {xp['seconds']:.2f} s、F04 {yp['seconds']:.2f} s，停车残差均值分别为 {xp['goal_cm']:.2f}、{yp['goal_cm']:.2f} cm。")
            if 'paired_static' in x:
                xp,yp=x['paired_static'],y['paired_static']
                report.append(f"双方都完成的 {xp['n']} 条{model}静态轨迹上，横向 RMSE 分别为 {xp['rmse_cm']:.2f}、{yp['rmse_cm']:.2f} cm。")
            else:report.append(f"{model}的静态场景没有双方同时停稳到达的配对，不能从全样本 RMSE 推断配对成功场景的精度。")
            report.append('')
        report.extend(['### 历史静态场景','',
            '| 版本 | 导航到达 | 保护停车 | 碰撞 | QP 失败帧 | 偏差超限 | jerk 超限 | 原判据通过 | 最小净距 cm |','|---|---:|---:|---:|---:|---:|---:|---:|---:|'])
        for m in ('v7','f04'):
            x=a['static'][m]
            report.append(f"| {m.upper()} | {x['arrived']}/30 | {x['holds']}/2 | {x['collision']} | {x['qp_fail']} | {x['cte_fail']} | {x['jerk_fail']} | {x['strict']}/32 | {100*x['min_gap']:.2f} |")
        st=a['static']['f04']
        report+=['','F04 未到达的导航场景为 '+('、'.join(st['failed']) or '无')+'。旧判据同时要求最小净距 ≥0.12 m、有效偏差 ≤0.10 m、平面 jerk RMS ≤0.22 m/s³ 和非计划停车 ≤1.5 s 等，超限原因可以重叠。','']
    report+=['''## 如何解释结果

- **速度**。加速比采用同一设备的整帧算术平均值之比，包含每帧全部 PAN 迭代与提前返回。计时使用单调时钟，排除初始化、激光生成、进程通信、记录、ROS 和底盘响应。100 ms 对应 10 Hz 规划预算，不能据此承诺完整控制链路频率。
- **算法**。原版为 [hanruihua/NeuPAN f5ae6d8](https://github.com/hanruihua/NeuPAN/tree/f5ae6d848b54aeae0340af1eb49e3a809dea00a5)，使用未修改的 neupan 包、CPU Torch、CVXPYLayers 和 ECOS。当前 C++ 使用 Eigen 与 OSQP。两端各自编译，均为 Release、单线程，先本机再工控机，全程串行。两机各有一份 manifest.json、模型权重核对结果和源码哈希。
- **公平性**。使用同一 FW-mini DUNE 权重、0.495 × 0.36 m 足迹、15 × 0.15 s 预测、0.10 s 控制周期、0.74 m/s 参考和 0.82 m/s 最大速度。各组最多 2 次 PAN、100 个 DUNE 点和 10 个 NRMP 点。共享参数见 main/shared.yaml。原版支持差速运动学，F04 引入双阿克曼、弯道速度规划、速度变化约束、动态轨迹估计和紧凑 QP。对整套实现的提速不能全部归因于编程语言。fast.yaml 仅在同模型移植上切换 flush_denormals。输入为逐帧世界坐标激光点，不提供行人身份、真值速度或未来轨迹。原版可选的外部速度输入未使用。
- **时间分解**。点流生成单列。DUNE 包含网络推理与距离排序。Python 统计 NRMP 层整个 forward，C++ 累加 buildFaFb 与 solve。其余为路径生成、外层逻辑、收敛判断与计时开销等。solver_ms 已包含在 NRMP 内，Python 取 ecos.solve，C++ 取 solveProblem，两者接口开销不同。原始 frames.csv 的 stages 逐迭代存放点流、DUNE、系数、优化、求解器子区间和状态码。Python 的系数时间并入优化。ECOS 状态 0、OSQP 状态 1 表示正常求解。若早退，没有调用的阶段计 0。
- **同帧测试**。预先生成 24 段扫描，每段 65 帧，姿态沿预设路径运动。这一层只测运算与输出差异。各段前 5 帧标为预热，保留在原始数据中。其余 60 帧全部进入主统计。两机同一压缩输入文件，逐段核验 SHA-256。实现顺序按场景与种子轮换。
- **独立闭环**。8 × 7 m 场地，直行、S 弯、带墙转角、1.2 m 门洞、横穿、对向侧让、停留 4 s 再离开与折返。种子 7、19、42。前向 180°、361 束、8 m 范围。每次仿真上限 35 s，动作当帧执行，不额外加入通信延时。每 20 ms 以真值矩形和圆柱、墙面复核净距，≤0 判碰撞。离散采样不能排除采样间隙内的接触。
- **底盘**。理想模式直接积分各自的 v 和 ω。四轮转向模式给双方使用相同的只前进滚动曲率和轮速上限，不授予原地旋转许可，随后按同一有限转向、加速度与 jerk 模型积分。原版差速控制不含此车的执行约束。第一次尝试在 S 弯产生不可执行的轮角，证据在 verification/first_attempt，整轮作废并在加入共同执行约束后从头重测。没有对任一规划器作逐场调参。
- **到达和精度**。首次到达信号后请求零速，要求车速 <0.01 m/s、角速度 <0.02 rad/s、距目标 ≤0.10 m 且无碰撞。停稳在容差外记 outside。静止连续 8 s 且动态时间表结束至少 2 s 记 stopped。平均速度为各场实际路程除以各自运行时间后的均值。静态 RMSE 对车身中心到最近参考线段的距离取均方根，再对 12 条静态轨迹等权平均，未到达场景只含运行过的路段。动态绕障的离线距离不单独作为跟踪精度。
- **历史回归**。与 12 月 16 日保存的 32 组逐一核对几何、目标与切换时刻。复跑当前 V7 低速配置和 F04，另附 12 月 7 日存档列。预测步长和控制周期分离，底盘每帧 5 个子步，换目标前若已抵达则等待原定切换时刻，按最终目标评分。原脚本的连续通行判据保持不变。
- **外推限制**。结果只适用于上述地图、采样、算法与硬件。相同输入帧前后相关，三种子不足以给出实际医院人群中的可靠性保证。上车默认配置和限速未改动，高速仿真结果不能代替底盘验证。
''']
    (root/'README.md').write_text('\n'.join(report))
if __name__=='__main__':write(Path(sys.argv[1]).resolve())
