# FW-mini NeuPAN ROS1：双阿克曼实机导航与避障

**截至2026-12-06，6档双阿克曼实机绕障已基本通过。** 项目已接通MID360S、FAST-LIO2定位、C++ NeuPAN局部避障与FW-mini底盘控制，并完成真实车辆运动测试。基本通过表示已完成基础绕障与目标到达验证；近距感知、个别路线的持续零速和距离策略仍有待调整，具体记录见下文。

当前发布同步本地已完成的代码、配置、硬件启动流程、二维/三维地图保存与加载、仿真数据和诊断记录。按本次要求，**保留20 cm近点移除、现有TF、模型权重及其余参数**；先前提出的取消近点移除、14 cm路线验收/24 cm优先绕行规则暂未实施。本次没有连接或重新部署已关机的工控机。

## 当前实现

- **运动模型**：默认`robot.kinematics: dual_ackermann`、固件6档，车体沿车头方向前进；100°以内优先连续滚动转弯，更大角度重定向保留制动和原地旋转许可。历史diff、omni模型仍可显式选择。
- **核心算法**：`neupan_cpp_ros1/core/`中的DUNE、PAN、NRMP，以Eigen前向推理和OSQP优化部署；DUNE训练仍由Python完成，实车加载导出的`.bin`。
- **局部避障**：当帧障碍点确认、扫描时间戳匹配TF、局部绕行候选与前行SE(2)搜索、障碍移开后重接原始路径。近距规划停车与人工禁用、真实急停/故障分别处理。
- **全局导航**：导航入口用FAST-LIO点云生成二维占据栅格，再由双阿克曼全局规划器生成兼顾曲率的A*路径；原直控入口接收目标并生成参考路线，不额外启动全局A*。
- **地图复用**：配对保存二维YAML/PGM和三维PCD；重启后加载保存地图，在RViz通过`2D Pose Estimate`标注起点，定位就绪后再导航。
- **底盘接口**：`scripts/fw_mini_hardware_bridge.py`读取真实`/ctrl_fb`，对命令限速并转换角速度单位；桥接初始禁用，保留超时、遥控接管、反馈故障与旋转许可处理。

## 当前参数与待处理问题

以下为本次提交的YAML快照，历史报告中的数值以各自测试时的配置为准。

| 项目 | 当前值/位置 |
|---|---|
| 参数文件 | [直控](neupan_cpp_ros1/config/fw_mini_dual_ackermann.yaml)、[全局导航](neupan_cpp_ros1/config/fw_mini_dual_ackermann_navigation.yaml) |
| 参数方案 | `FW-4WS-SMOOTH-NAV-V1`，6档双阿克曼 |
| 参考/最大线速度 | 0.15 / 0.18 m/s |
| 最大角速度 | 0.40 rad/s |
| 线/角加速度 | 0.20 m/s² / 0.60 rad/s² |
| 近点移除 | [感知配置](neupan_cpp_ros1/config/fw_mini_perception.yaml)：距当前车身外轮廓20 cm以内的点仅从避障分支移除，定位输入保留 |
| 当前硬停车阈值 | `collision_threshold: 0.01`，沿用本次空旷场地测试值 |
| QP间隙变量 | `adjust.d_min: 0.14`、`adjust.d_max: 0.24`；包含避障松弛项，不是实际净间距的硬保证 |
| 已有路线检查 | `collision_threshold + local_avoidance.replan_margin` = 0.01 + 0.04 = 0.05 m |
| 新绕行候选验收 | `collision_threshold + local_avoidance.clearance_margin` = 0.01 + 0.08 = 0.09 m；起点附近渐增额外余量 |

**距离策略尚未统一。** 20 cm近点移除会丢弃近处真实障碍的返回，1 cm硬停不能据此视为可靠的近场保护。最近一次停滞中，路线最窄净空约9.5～9.8 cm，通过了路线验收，但QP持续求解成功并输出零速；同一实录输入移除障碍点后恢复约0.15 m/s。停车期间桥接保持使能，故障计数2332没有新增。因此该段问题在于路线验收与局部优化要求不协调，不是硬停触发或本次新增反馈故障。

该停车段及离线回放的[核对结论](docs/validation/qp_zero_speed_20261206/conclusion.json)、[输入回放对照](docs/validation/qp_zero_speed_20261206/frozen_input_replay.json)、[路线净空复核](docs/validation/qp_zero_speed_20261206/route_clearance_checks.json)已留档。回放固定实录位姿和路线，不等同于新的闭环避障通过测试。后续待雷达安装调整完成后，再统一感知保留范围、路线余量、QP间隙与停车阈值。

## 编译与硬件启动

项目源码目录为`~/work/mvp_ws/src/neupan_cpp`；GitHub检出后的仓库根目录对应这里的`neupan_cpp`根目录。已有底盘和Livox工作空间时，从项目根目录执行：

```bash
bash neupan_cpp_ros1/tools/build_hardware.sh
source ~/neupan_omni_hardware_build/activate.bash
```

环境文件保留历史命名，默认实车模型已是6档双阿克曼。完整依赖、CAN、网络、TF、命令与反馈检查见[硬件流程](FW_MINI_HARDWARE_CN.md)，建图到导航的操作顺序见[完整流程](FW_MINI_MAPPING_TO_NAVIGATION_CN.md)。现场雷达重新安装后，应先重新核对安装TF，不用历史标定直接替代新位置。

只启动感知、查看近场点云：

```bash
bash script/start_fw_mini.sh --perception-only --rviz
```

直控/局部避障入口：

```bash
bash script/start_fw_mini.sh --rviz --speed-limit 0.18
```

在线建图与全局/局部导航入口：

```bash
bash script/start_fw_mini_navigation.sh --rviz --speed-limit 0.18 --save-pcd
```

保存地图时，在另一个加载环境的终端执行：

```bash
rosservice call /fastlio_grid_map/save_map "{}"
```

默认二维地图保存到`~/neupan_maps/2d`，三维点云保存到`~/neupan_maps/3d`。下次加载配对地图：

```bash
bash script/start_fw_mini_navigation.sh --rviz --speed-limit 0.18 \
  --map-file "$HOME/neupan_maps/2d/<保存的地图名>.yaml"
```

在RViz标注`2D Pose Estimate`，定位就绪后再设置目标。完整地图配对、重定位和重启方法见[保存地图导航说明](SAVED_MAP_NAVIGATION_CN.md)。所有硬件入口的桥接初始禁用，现场使能与旋转许可按硬件流程操作；`--dry-run`预览启动项，`--check-only`只读检查。

## 数据流与诊断

```text
MID360S → 有效性、8 m裁剪、车体过滤、现有安装TF
  ├─ /livox/lidar_local → FAST-LIO2 → 位姿/TF与注册点云
  └─ 避障质量检查、地面剔除、20 cm近点移除
       → /neupan/obstacle_cloud → /scan → 点确认 → C++ NeuPAN
在线/保存的占据栅格 → 全局A* → /initial_path（仅全局导航入口）
C++ NeuPAN → /neupan_cmd_vel → 6档硬件桥接 → /ctrl_cmd → 原厂CAN驱动
/ctrl_fb → /fw_mini/measured_cmd_vel → 执行反馈与状态检查
```

RViz的`/neupan/confirmed_obstacles`显示真正参与规划的二维点集；`/neupan_local_route`显示当前局部路线。结合`/neupan_diagnostics`和`/fw_mini/diagnostics`区分优化零速、路线无解、近距停车与桥接禁用。启动日志、参数快照、bag与底盘CSV保存到`~/neupan_hardware_results/startup_时间_PID/`。

## 验证记录

| 范围 | 结果与证据 |
|---|---|
| 实机基础绕障 | 已基本通过；保留近距感知及个别路线零速的待处理项，见本页当前状态与实录回放 |
| 2026-12-06局部恢复闭环 | 16/16按预期验收：14到达，2无通路保持停车；[场景数据与轨迹图](neupan_cpp_ros1/test/results/noise_recovery_20261206/README.md) |
| 发布前C++回归 | 67项通过；[本次复核结果](docs/validation/release_20261206/summary.json)，[原接口验证XML](neupan_cpp_ros1/test/results/persistent_noise_20261206/README.md) |
| 发布前Python与启动脚本 | 硬件约束/分析18项、规划停车保护6项、启动脚本26项通过；[本次复核结果](docs/validation/release_20261206/summary.json) |
| 隔离ROS接口 | 真实C++感知/规划节点、模拟反馈；细杆与低可信点检查、3次近距停车/恢复、人工禁用及反馈丢失锁停通过；同上目录 |
| 双阿克曼历史工控机仿真 | V1.1：28导航、2防护停车通过；[运行耗时与diff/omni对照](neupan_cpp_ros1/test/results/dual_ackermann_ipc_20261123/README.md) |

自动测试使用各自留档的配置，不能将不同日期的参数与通过率直接混用。当前1 cm调试阈值与“14 cm验收、24 cm优先”的待实施方案已明确区分。

![局部路线恢复前后对照](neupan_cpp_ros1/test/results/noise_recovery_20261206/recovery_comparison.png)

## 说明文档

- [从扫图到导航的完整流程](FW_MINI_MAPPING_TO_NAVIGATION_CN.md)
- [硬件启动、CAN、雷达、TF与桥接](FW_MINI_HARDWARE_CN.md)
- [二维/三维地图保存与加载](SAVED_MAP_NAVIGATION_CN.md)
- [6档双阿克曼运动模型](FW_DUAL_ACKERMANN_CN.md)及[连续转弯仿真](neupan_cpp_ros1/DUAL_ACKERMANN_SMOOTH_CN.md)
- [局部孤立点、路线重接与搜索恢复](NEUPAN_NOISE_AND_RECOVERY_FIX_20261206_CN.md)
- [持续噪点与规划距离停车恢复](NEUPAN_PERSISTENT_NOISE_FIX_20261206_CN.md)
- [现场路线阻塞记录](NEUPAN_LOCAL_ROUTE_BLOCKED_20261206_CN.md)及[搜索停滞记录](NEUPAN_LOCAL_AVOIDANCE_STUCK_20261206_CN.md)
- [2026-11-26至12-05改动记录](CHANGES_20261126_20261204.md)
- [历史安装、diff/omni、调参与对照报告归档](docs/archive/20261028/README.md)

本项目基于[上游neupan_cpp](https://github.com/zhangkaiyuan007/neupan_cpp)，保留其许可证及来源说明。当前FW-mini ROS1算法入口位于`neupan_cpp_ros1/core/`；根目录`libneupan/`及归档参数用于保留上游/早期版本对照。
