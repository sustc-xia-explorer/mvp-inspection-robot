# 双阿克曼连续转弯：FW-4WS-SMOOTH-TURN-V1

2026-11-26，本地验证。`sim_dual_ackermann.launch` 默认选择 [fw_mini_dual_ackermann_smooth.yaml](config/fw_mini_dual_ackermann_smooth.yaml)。100°以内的前行转弯使用连续滚动参考；超过100°的重新定向保留制动、完整扫掠空间许可、原地旋转和刹停后恢复前进。角度使用当前车头与前视方向的夹角，以及未平滑路径折角；不是只比较车头与最终终点的连线。

当前交互仿真采用已知静态地图、前方180°扫描、真实C++ DUNE/NRMP/PAN、50 Hz有限转向速率虚拟底盘。硬件入口读取的 `fw_mini_dual_ackermann.yaml` 与本文件分开。11月26日验证仅在本地执行。

2026-12-02更新：已通过SSH同步到工控机的原仿真工程及实车工程，并重新编译。原仿真环境入口现在加载本配置；4个关键核心场景及隔离ROS连续双直角复测通过。实车默认配置仍保留现场40 cm停车阈值和0.05 m/s限速，没有启动真实底盘。路径、启动命令、结果和回退方法见[工控机部署记录](DEPLOYMENT_IPC_20261202_CN.md)。

## 原日志的问题

原工控机启动环境为 `~/neupan_dual_ackermann_build_20261123/activate.bash`，实际加载 `~/work/neupan_dual_ackermann_sim_20261123/neupan_cpp_ros1`，其配置为V1.1：车头误差超过30°或路径折角达到35°时进入停车转向。因此普通直角也会停车，小幅纠偏会反复经历轮组换向、原地旋转和恢复前进。

已保存完整ROS日志、7次目标路径、参数及12 MB原始轨迹：[原始快照与全部尝试](test/results/dual_smooth_20261126/)。最后两条路径分别运行39.06 s和90.16 s，最长连续低速8.14 s和13.82 s，原地转向1次和5次。旧日志的规划耗时约25 ms，这些多秒停顿主要发生在运动阶段切换。

仅提高转向门限、仅降低速度、只切换到路径切线航向等候选尝试均保留在结果目录。其中部分在核心仿真通过、ROS实际闭环仍出现过冲或停滞，未选作最终方案。

## 最终修改

1. `continuous_turns` 将普通弯道与大角度重新定向分开；100°以内不主动触发停车原地转向，超过100°仍执行旋转空间许可检查。
2. `curvature_reference` 用前视点构造前进曲率，生成满足滚动转向角、转向速率、速度和加速变化限制的参考轨迹。DUNE、NRMP和PAN继续计算最终控制量，碰撞、速度、加速度与jerk约束照常执行。
3. 车辆绕过折点后，按连续投影和进入下一路段的实际进度推进参考，避免参考位置留在车辆后面。终点的采样索引余量改为8；到达距离仍为0.10 m，解决停在终点前几厘米却未满足末端索引的问题。
4. 仿真全局规划沿用历史diff/omni的Python A*、障碍膨胀、简化和Bezier平滑。新增车头方向连续、曲率受限的起步连接段；短侧向目标可先走圆弧再接入路线。空间不足时，静态地图检查完整扫掠空间后可生成大于100°的重新定向路线。
5. 外接圆拒绝、实际矩形可通过的窄通道仍使用朝向栅格备用A*，并对小角度折线作有限半径圆弧处理。连接段检查沿曲线朝向变化的矩形轮廓，不把前方扫描当作车尾可通行证明。
6. 没有障碍点时不再向新模型QP添加虚构的零法向障碍约束，改善冷启动的数值收敛；没有接受未收敛的求解结果。

曲率、圆弧及起步处理在 [dual_ackermann_global.py](scripts/dual_ackermann_global.py)，参考轨迹和阶段切换在 [neupan_planner.cpp](core/src/neupan_planner.cpp)。diff和omni的现有运动模型保留，相关数值回放测试继续执行。

## 参数

| 参数 | 数值 | 作用 |
|---|---:|---|
| `dual_ackermann.continuous_turns` | true | 连续转弯策略 |
| `dual_ackermann.curvature_reference` | true | 可执行曲率参考 |
| `heading_enter` / `corner_angle` | 1.745329252 rad，100° | 大角度停车旋转门限 |
| `heading_exit` | 0.104719755 rad，6° | 掉头后交接门限 |
| `lookahead` | 0.45 m | 前视距离 |
| `ref_speed` | 0.15 m/s | 参考前进速度 |
| `robot.max_speed` | [0.18 m/s, 0.40 rad/s] | 前进与车身角速度上限 |
| `robot.max_acce` | [0.20 m/s², 0.60 rad/s²] | 加速度上限 |
| `command_linear_jerk` / `command_angular_jerk` | 0.40 / 1.20 | 首步和预测时域控制变化限制 |
| `adjust.q_s` / `p_u` | [4, 4, 1] / 1.0 | 参考历史diff配置，减少航向反复修正 |
| `control_change_weight` | [16, 8] | 控制变化惩罚 |
| `d_min` / `d_max` | 0.14 / 0.24 m | 碰撞优化距离范围，减轻窄通道低速停滞 |
| `collision_threshold` | 0.08 m | 本次仿真硬停车阈值 |
| `arrive_threshold` / `arrive_index_threshold` | 0.10 m / 8 | 终点距离和末端采样索引余量 |
| 全局 `corner_cut` / `path_spacing` | 0.60 / 0.03 m | 平滑范围及路径采样间距 |

几何沿用原验证模型：轮廓0.495 × 0.360 m，轴距0.350 m，轮距0.250 m。滚动转向角上限35°、原地旋转转向角上限65°、转向速率0.8 rad/s、轮速上限0.25 m/s为原仿真假定。DUNE仍使用匹配这套轮廓的 `models/fw_mini.bin`。

仿真使用0.08 m停车阈值，与原工控机仿真保持一致；当前硬件流程的0.40 m停车设置需要单独验收。模型中的转向速率和执行延迟也需要实车辨识。

## 运行与回退

核心测试无需ROS：

```bash
cd ~/work/mvp_ws/src/neupan_cpp/neupan_cpp_ros1
bash tools/validate_dual_continuous.sh
```

脚本编译C++核心，执行单元测试和32场景闭环，保存逐步CSV、地图、参考路径、参数、源码指纹和图表。最后两条实录路径已制成小型 [JSON测试夹具](test/data/dual_rolling_recorded.json)，不需要复制完整工控机日志即可运行。

在已编译本次源码的ROS1环境中：

```bash
roslaunch neupan_cpp_ros1 sim_dual_ackermann.launch
```

可显式指定：

```bash
roslaunch neupan_cpp_ros1 sim_dual_ackermann.launch \
  config_file:="$(rospack find neupan_cpp_ros1)/config/fw_mini_dual_ackermann_smooth.yaml" \
  output:="$HOME/neupan_sim_results/dual_smooth_$(date +%Y%m%d_%H%M%S)"
```

本次本地ROS1测试环境为 `~/work/neupan_dual_smooth_ros_build_20261126/activate.bash`；验证使用 `use_rviz:=false` 和独立ROS master，速度话题限定在 `/neupan_sim/`。本地报告中的图由实际记录绘制。打开图形窗口需要ROS1 RViz。

历史V1.1可显式选择 `config/fw_mini_dual_ackermann.yaml`；原硬件文件当前包含40 cm停车设置。复现11月23日的旧仿真时，应使用原结果快照中的 `planner.yaml`，其中停车阈值为8 cm。

## 历史A*快照

- diff：`~/work/neupan_noetic_bundle/neupan_cpp/neupan_cpp_ros1/scripts/rviz_sim.py`。
- omni LIGHT-TURN-V2：`~/work/neupan_omni_light_turn_v2_noetic_bundle_20261028/neupan_cpp_ros1/scripts/rviz_sim.py`。
- [diff归档说明](../docs/archive/20261028/root/DIFF_ARCHIVE_CN.md)保留了归档分支、标签及当时的仿真范围。

两份历史源码未覆盖。本次使用的是仿真程序里的Python A*；包内 `src/astar_global_node.cpp` 是另一个ROS全局规划入口。

## 数据与图表

全部原始记录、失败候选、最终批次及ROS日志位于 [dual_smooth_20261126](test/results/dual_smooth_20261126/README.md)。该报告区分原工控机墙钟时间、本地ROS墙钟时间和核心仿真时间；不同CPU的时间不作为同机性能提升证明。

![倒数第二条路径](test/results/dual_smooth_20261126/goal_006_comparison.png)
![最后一条路径](test/results/dual_smooth_20261126/goal_007_comparison.png)
