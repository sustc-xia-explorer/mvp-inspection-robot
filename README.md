# FW-mini NeuPAN ROS1：双阿克曼实机导航与避障

## 2026-12-17 实机低速基线

`--indoor-v7` 选择 V7E，参考线速度 0.15 m/s，上限 0.18 m/s，窄道判定 1.2 m。保留默认入口原配置。雷达安装俯仰角更新为 30.669518°，仅适用于对应安装位置。规划、感知和安装 TF 与当天 00:26 实机运行的配置快照逐文件一致。这里记录配置版本，未做提速实车验收。

以下命令仅检查参数。直控、全局导航、动态仿真、室内验证和两套双阿克曼静态回归入口都接受同一个选项。

```bash
bash script/start_fw_mini.sh --indoor-v7 --dry-run
bash script/start_fw_mini_navigation.sh --indoor-v7 --dry-run
bash script/start_dynamic_avoidance.sh crossing --indoor-v7 --check-only
bash script/start_indoor_validation.sh indoor_mixed --indoor-v7 --check-only
bash neupan_cpp_ros1/tools/validate_dual_ackermann.sh --indoor-v7 --check-only
bash neupan_cpp_ros1/tools/validate_dual_continuous.sh --indoor-v7 --check-only
```

## 2026-12-16 室内 V7E 带墙直角复测

本次将 [V7E 配置](neupan_cpp_ros1/config/profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v7.yaml) 的 `local_avoidance.passage_width` 从 1.9 m 调到 1.2 m。工控机沿用原 32 组静态仿真中的 `hard_90_walled` 地图、参考路径及规划器二进制。通道宽度仍为 1.8 m，本次仅复测这一项。

| 窄道判定阈值 | 最大路径偏差 | 最小净距 | 到达时间 | 连续行驶判定 |
| --- | ---: | ---: | ---: | --- |
| 1.9 m | 37.28 cm | 33.88 cm | 69.4 s | 未通过 |
| 1.2 m | 8.65 cm | 59.95 cm | 60.7 s | 通过 |

新配置下的最大路径偏差低于原有 10 cm 限值，未发生碰撞、求解失败或非计划停滞。

实机导航通过 `--indoor-v7` 选择 V7E，未指定时使用 V2。下方命令只检查启动配置。

```bash
bash script/start_fw_mini_navigation.sh --indoor-v7 --check-only --no-rviz
```

实机架空验证已加载该配置并收到 6 档反馈。桥接保持禁用，70 帧控制输出均为零，角速度反馈绝对值峰值为 0.25°/s。严格零速检查未通过，驱动已关闭。未下发导航目标，未做实车行驶测试。

## 当前实现

- **运动模型**：默认`robot.kinematics: dual_ackermann`、固件6档，车体沿车头方向前进；100°以内优先连续滚动转弯，更大角度重定向保留制动和原地旋转许可。历史diff、omni模型仍可显式选择。
- **核心算法**：`neupan_cpp_ros1/core/`中的DUNE、PAN、NRMP，以Eigen前向推理和OSQP优化部署；DUNE训练仍由Python完成，实车加载导出的`.bin`。
- **局部避障**：当帧障碍点确认、扫描时间戳匹配TF、局部绕行候选与前行SE(2)搜索、障碍移开后重接原始路径。运动估计仅用世界坐标下的已观测点；静止表面匹配和连续运动确认减少误判，短时历史用于保持绕行，PAN按预测时刻更新障碍位置。硬停车仍依据当前观测距离。
- **全局导航**：导航入口用FAST-LIO点云生成二维占据栅格，再由双阿克曼全局规划器生成兼顾曲率的A*路径；原直控入口接收目标并生成参考路线，不额外启动全局A*。
- **地图复用**：配对保存二维YAML/PGM和三维PCD；重启后加载保存地图，在RViz通过`2D Pose Estimate`标注起点，定位就绪后再导航。
- **底盘接口**：`scripts/fw_mini_hardware_bridge.py`读取真实`/ctrl_fb`，对命令限速并转换角速度单位；桥接初始禁用，保留超时、遥控接管、反馈故障与旋转许可处理。

## 当前参数与待处理问题

下表列出 V2 默认配置。使用 `--indoor-v7` 时以文首链接的 V7E 参数文件为准。

| 项目 | 当前值/位置 |
|---|---|
| 参数文件 | [直控](neupan_cpp_ros1/config/fw_mini_dual_ackermann.yaml)、[全局导航](neupan_cpp_ros1/config/fw_mini_dual_ackermann_navigation.yaml) |
| 参数方案 | `FW-4WS-BALANCED-DYNAMIC-V2`，6档双阿克曼 |
| 参考/最大线速度 | 0.12 / 0.18 m/s |
| 最大角速度 | 0.40 rad/s |
| 线/角加速度 | 0.20 m/s² / 0.60 rad/s² |
| 指令线/角jerk上限 | 0.60 m/s³ / 1.50 rad/s³，与现有有限转向底盘仿真的响应上限对齐 |
| 动态预测与记忆 | 局部绕行缓冲预测 0.35 秒，历史与运动保持均为 1.8 秒，QP 仍预测 10 × 0.1 秒 |
| 动态确认 | 连续3帧运动证据，移动速度门限0.12 m/s；世界坐标表面匹配距离0.01 m |
| 动态绕行范围 | 预览8 m、最大横向偏移1.6 m、重试间隔0.2秒；静态预览仍为5 m |
| 近点移除 | [感知配置](neupan_cpp_ros1/config/fw_mini_perception.yaml)：`obstacle_min_clearance: 0.0`，关闭车身外20 cm近点排除；有效性、车体与地面过滤仍保留 |
| 当前硬停车阈值 | `collision_threshold: 0.10`，车身净距估计10 cm |
| QP间隙变量 | `adjust.d_min: 0.12`、`adjust.d_max: 0.18`；包含避障松弛项，不是实际净间距的硬保证 |
| 已有路线检查 | `collision_threshold + local_avoidance.replan_margin` = 0.10 + 0.04 = 0.14 m |
| 新绕行候选验收 | `collision_threshold + local_avoidance.clearance_margin` = 0.10 + 0.28 = 0.38 m，起点附近渐增额外余量 |
| Hybrid搜索回退验收 | 0.10 + min(0.28, 2 × 0.04) = 0.18 m；已有14 cm净空路线可继续跟踪 |
| 近距停车释放 | 3帧有效、求解成功的新扫描满足14 cm释放距离；人工/真实急停等锁停仍需现场处理 |
| 安装TF | [fw_mini_tf.launch](neupan_cpp_ros1/launch/fw_mini_tf.launch)，俯仰角 30.670°，静止IMU无法测出yaw；详见[硬件流程](FW_MINI_HARDWARE_CN.md) |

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
