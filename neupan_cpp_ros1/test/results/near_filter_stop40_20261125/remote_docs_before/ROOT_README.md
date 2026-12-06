# FW-mini NeuPAN ROS1：实机流程与双阿克曼仿真

默认实车启动已切换为 **FW-4WS-FRONT-V1.1、6档双阿克曼**。一键脚本、硬件launch与默认规划节点使用 `config/fw_mini_dual_ackermann.yaml`，车体沿车头方向前进，急弯停车后转动车身。8档omni及diff保留为显式选择的历史入口。

| 文档 | 用途 |
|---|---|
| [本 README](README.md) | 当前入口与范围 |
| [V2 参数说明](FW_OMNI_LIGHT_TURN_V2_CN.md) | 参数位置、单位、仿真结果和首次实机限速 |
| [完整硬件启动流程](FW_MINI_HARDWARE_CN.md) | 编译、雷达、FAST-LIO、原 TF、CAN、桥接、目标、使能、记录和停车 |
| [双阿克曼模型与参数](FW_DUAL_ACKERMANN_CN.md) | 6档四转四驱运动学、车头朝向约束、局部仿真和结果 |

历史 diff、安装排查、仿真与上游对照报告已移入 [文档归档](docs/archive/20261028/README.md)。结果数据仍保留在 `neupan_cpp_ros1/test/results/`，原始 Markdown 另有压缩快照，未删除历史记录。

## 6档双阿克曼仿真

配置在 [fw_mini_dual_ackermann.yaml](neupan_cpp_ros1/config/fw_mini_dual_ackermann.yaml)，选择 `robot.kinematics: dual_ackermann`。车体只沿车头方向前进，急弯或侧后方目标先停车、核对旋转空间、转动车身再前进；不会保持车身不转而向后横移。仿真只提供前方180°扫描，已知静态地图另外检查原地转向的完整车体扫掠空间。

```bash
cd ~/work/mvp_ws/src/neupan_cpp
bash neupan_cpp_ros1/tools/validate_dual_ackermann.sh
```

脚本编译并运行真实C++核心、50Hz有限转向速率虚拟底盘，输出CSV与图表；不会连接SSH、雷达、CAN或电机。Noetic RViz入口为 `roslaunch neupan_cpp_ros1 sim_dual_ackermann.launch`。模型假定、测试范围及与历史diff的区别见 [双阿克曼说明](FW_DUAL_ACKERMANN_CN.md)。

2026-11-22本地回归：**28/28导航场景到达，2/2盲区或旋转空间不足用例按预期停车**；零碰撞/倒车，导航最小间距17.9cm，最长非预期低速0.4s。单硬直角一次原地转向，外侧过冲0cm。该结果基于已知静态地图与仿真假定，不是6档实车验收。[完整数据、32张图与验收口径](neupan_cpp_ros1/test/results/dual_ackermann_20261122/README.md)。

![双阿克曼本地仿真](neupan_cpp_ros1/test/results/dual_ackermann_20261122/navigation_overview.png)

2026-11-23增加工控机隔离验证：源码在 `~/work/neupan_dual_ackermann_sim_20261123/neupan_cpp_ros1`，加载 `source ~/neupan_dual_ackermann_build_20261123/activate.bash` 后使用同一虚拟launch。当前V1.1修复ROS1反馈周期与刹停后转向目标；[完整工控机耗时对照及图表](neupan_cpp_ros1/test/results/dual_ackermann_ipc_20261123/README.md)区分单周期规划与整段行驶耗时。未覆盖原硬件目录和现场TF，未运行真实底盘。

工控机V1.1最终结果：**28/28导航严格通过、2/2防护停车**，零碰撞/倒车/失败QP；核心平均16.14ms、P95 24.66ms、最大35.07ms。统一输入各270次回放：双阿克曼22.79ms、omni V2 22.49ms、diff平衡版22.46ms。两种统计的地图/运动阶段不同，比较模型额外计算量使用后者。ROS1单直角与走廊闭环也通过；计划停车转向会增加整段行驶时间。

## 当前6档实机启动

一键与节点默认入口均已使用6档；桥接仍从禁用状态启动。完整步骤见[硬件流程](FW_MINI_HARDWARE_CN.md)。

同步并编译本次源码后，在工控机运行：

```bash
cd ~/work/mvp_ws/src/neupan_cpp
bash script/start_fw_mini.sh
```

[启动脚本](script/start_fw_mini.sh) 自动加载ROS1环境，依次启动雷达、现有安装TF、8m局部点云、FAST-LIO、二维扫描、PEAK底盘驱动及NeuPAN/桥接，默认录bag并在图形桌面打开RViz。参数为 **FW-4WS-FRONT-V1.1**、双阿克曼档6，规划器与桥接共用前进上限0.05m/s；桥接保持禁用，现场检查后再手动使能。

本次近距修正新增C++节点，更新旧版本后需先运行 `neupan_cpp_ros1/tools/build_hardware.sh`。只看近处障碍、完全不启动底盘/桥接/规划器时使用：

```bash
bash script/start_fw_mini.sh --perception-only --rviz
```

一键导航默认关闭FAST-LIO全量PCD缓存，避免内存持续增长；在线地图、点云、rosbag及CSV照常输出。需要保存三维PCD时显式加 `--save-pcd`，并预先保留旧地图。点云密度参数及完整负载检查见 [硬件流程](FW_MINI_HARDWARE_CN.md)。

此前完整启动负载检查：约9750点/帧、10 Hz点云，全套待机整机CPU约11.4%，叠加独立10 Hz规划计算约15.7%；规划平均35.8 ms、最大47.3 ms。这是近距分支加入前的历史数据，新感知结果见 [近距验证目录](neupan_cpp_ros1/test/results/near_obstacle_20261121/)。

雷达已多次调整安装姿态，本次保持工控机现场 `neupan_cpp_ros1/launch/fw_mini_tf.launch` 内容不变，不用本地历史TF覆盖现场标定。一键脚本读取并校验当前安装外参，FAST-LIO内部雷达—IMU外参、既有感知参数及DUNE权重不变，详见 [硬件流程](FW_MINI_HARDWARE_CN.md)。

`--dry-run` 预览流程，`--check-only` 只读检查，`--perception-only` 仅感知，`--bridge-only` 用于独立底盘接口检查，`--no-rviz` 用于SSH。按 `peak_usb` 自动识别当前can0/can2；日志保存到 `~/neupan_hardware_results/startup_时间_PID/`。Ctrl+C清理本次进程，复用的节点保留。完整步骤见 [硬件流程第0节](FW_MINI_HARDWARE_CN.md#0-一键启动当前完整流程2026-11-21)。

## 本次接口

```text
MID360S原始点 → 有效性/近距/自车检查、现有TF、8m裁剪
    ├─ /livox/lidar_local（保留地面和每点时间）→ FAST-LIO2定位 → 原有TF树
    └─ 当帧地面剔除 → /neupan/obstacle_cloud → /scan
TF + /scan + 目标/外部路径 → C++ NeuPAN 双阿克曼V1.1
    → /neupan_cmd_vel（车体系 v>=0、vy=0、w为rad/s）
    → 6档硬件桥接（默认禁用，前进上限0.05m/s）
    → /ctrl_cmd（v为m/s，w转为deg/s，y=0）→ yhs_can_control → PEAK → FW-mini
/ctrl_fb → 真实速度/角速度 → /fw_mini/measured_cmd_vel → MPC执行反馈
```

ROS1底盘驱动、雷达网络、FAST-LIO内部外参、安装TF和DUNE权重沿用原配置。近距软件盲区由0.5m降到0.05m，扫描距离为0.02～8m、高度为0.03～1.00m；仅避障分支拟合并剔除地面。参数集中在 [fw_mini_perception.yaml](neupan_cpp_ros1/config/fw_mini_perception.yaml)。原始避障分支不做体素降采样或跨帧积累，也未做FAST-LIO去畸变；该次检查为静止感知，移动绕障另验。近距感知参数不因本次底盘切换而改变；运动模型使用双阿克曼YAML。

**当前默认控制档为6，车体X前进、Y不输出、Z轴角速度控制转向。** 原地转向沿用V1.1完整扫掠空间许可条件，默认不从前向扫描推断车尾安全；现场停稳检查后可调用 `/fw_mini_bridge/allow_rotation`，流程及20秒许可失效条件见硬件说明。规划器读取真实 `/ctrl_fb` 反馈，桥接不模拟实车舵机就位。

## 当前完成的验证

V2 已有工控机仿真：19/19 有路场景通过，另三张保守网格无路；RViz 6/6 目标到达，零碰撞，核心/RViz最长低速分别0.7/1.28 s。历史数据与算法对照见 [归档报告](neupan_cpp_ros1/docs/archive/20261028/IPC_OMNI_COMPARISON_20261028_CN.md)。

新硬件接口已做纯逻辑测试和独立 ROS1 master/模拟底盘消息测试，检查横纵速度映射、限幅、指令/反馈超时、手柄接管、急停与档位不匹配。实车已验证档位与X/Y方向；当前反馈了负Y方向蛇形及轮组反复转向，仍待分析连续运动日志，尚未完成实车稳定性验收。

2026-11-21近距感知：保持现场TF不变，20秒实采点云/扫描各201帧、约10Hz，近障碍201/201帧保留；按现有TF估算最近点距车头约11～16cm。过滤＋地面CPU约3.3%单核、内存13.7MiB，未启动底盘。[实测图表与限定范围](neupan_cpp_ros1/test/results/near_obstacle_20261121/README.md)同时记录4cm小物体的合成测试、8m裁剪及地面剔除结果。

从更新包进入：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028/neupan_cpp_ros1
bash tools/build_hardware.sh
source ~/neupan_omni_hardware_build/activate.bash
```

其余终端与运动步骤请按 [硬件流程](FW_MINI_HARDWARE_CN.md) 执行。桥接的首次0.05 m/s输出上限单独配置，未改动已验证的V2规划YAML。


2026-11-24默认实车接口切换：本地及工控机原实机项目已更新为6档双阿克曼；构建环境保留历史路径 `~/neupan_omni_hardware_build/activate.bash`。默认节点命令为 `roslaunch neupan_cpp_ros1 fw_mini_hardware.launch`，无需再传档位。私有ROS接口测试和部署校验见[切换记录](neupan_cpp_ros1/test/results/dual_hardware_20261124/README.md)，未启动真实底盘或使能运动。
