# NeuPAN ROS1：FW-mini运动模型与接口

当前实际核心位于 `core/`，硬件入口默认参数已改为 [FW-4WS-FRONT-V1.1](config/fw_mini_dual_ackermann.yaml)、6档双阿克曼。当前6档桥接在 `scripts/fw_mini_hardware_bridge.py`，原 `fw_mini_bridge.py` 保留为diff历史兼容。

新增 **FW-4WS-FRONT-V1.1** 双阿克曼模型，选择 [fw_mini_dual_ackermann.yaml](config/fw_mini_dual_ackermann.yaml) 中的 `robot.kinematics: dual_ackermann`。本次完成本地及工控机Noetic虚拟底盘闭环，保留显式选择的diff、omni入口，硬件默认已切换为双阿克曼；[模型与参数说明](../FW_DUAL_ACKERMANN_CN.md)。

- [项目入口](../README.md)
- [V2参数与首次实机限速](../FW_OMNI_LIGHT_TURN_V2_CN.md)
- [完整硬件启动流程](../FW_MINI_HARDWARE_CN.md)
- [6档双阿克曼本地仿真](../FW_DUAL_ACKERMANN_CN.md)
- [历史仿真与对照报告](../docs/archive/20261028/README.md)

在已有底盘工作空间的工控机上，从本目录执行：

```bash
bash tools/build_hardware.sh
source ~/neupan_omni_hardware_build/activate.bash
```

默认硬件入口为 `roslaunch neupan_cpp_ros1 fw_mini_hardware.launch`（档位6），一键入口为项目根目录的 `bash script/start_fw_mini.sh`。规划器和桥接共用0.05m/s首次前进限速；车体vy=0，w从rad/s转为原厂deg/s，MPC读取 `/fw_mini/measured_cmd_vel` 的实际反馈。桥接默认禁用；原厂驱动启动仍会使能电机。原地转向使用 `/fw_mini_bridge/allow_rotation` 的现场空间检查许可，详见[硬件流程](../FW_MINI_HARDWARE_CN.md)。

继续做纯仿真：

```bash
roslaunch neupan_cpp_ros1 sim_complete.launch
bash tools/validate_light_turn.sh core
```

这两个入口只控制虚拟机器人。核心/ROS1仿真结果仍保留在 `test/results/`；本次实机接口测试证据在 [hardware_interface_20261028](test/results/hardware_interface_20261028/README.md)。

双阿克曼使用独立入口，同样不启动真实底盘：

```bash
bash tools/validate_dual_ackermann.sh
# 在ROS1 Noetic环境打开可交互的虚拟车：
roslaunch neupan_cpp_ros1 sim_dual_ackermann.launch
```

本机以无ROS的C++核心运行验证；2026-11-23另在i5工控机上完成实际Noetic节点与虚拟底盘的无界面闭环。工控机使用独立构建 `~/neupan_dual_ackermann_build_20261123`，未启动真实底盘或打开RViz窗口。新模型尚未完成6档实车验收。

工控机V1.1核心30项全部通过（28导航、2防护停车）；同输入各270次回放平均22.79ms，omni V2 22.49ms、diff平衡版22.46ms。

[工控机耗时、历史diff/omni对照与图表](test/results/dual_ackermann_ipc_20261123/README.md)同时保留初次V1失败尝试和V1.1修正说明。

2026-11-22历史V1本地回归为28/28导航通过、2/2防护停车，零碰撞/倒车；参数快照、30条轨迹、逐场景图与汇总图见 [dual_ackermann_20261122](test/results/dual_ackermann_20261122/README.md)。

2026-11-21近距感知已增加8m原始点云分支和仅避障地面剔除；现场TF保持不变。参数在 [fw_mini_perception.yaml](config/fw_mini_perception.yaml)，实测结果与图表在 [near_obstacle_20261121](test/results/near_obstacle_20261121/README.md)。更新旧版本后重新执行 `tools/build_hardware.sh`。只看真实雷达、定位和扫描而不启动底盘/桥接/规划器：

```bash
cd ..
bash script/start_fw_mini.sh --perception-only --rviz
```

同步补丁时保留现场 `launch/fw_mini_tf.launch` 和标定记录，本地历史TF不能覆盖现场安装标定。


2026-11-24实机默认切换及私有ROS验证：[记录与原始日志](test/results/dual_hardware_20261124/README.md)。保留历史名称的 `neupan_omni_hardware_build` 环境目前加载6档模型；此前 `sim_complete.launch`/`omni.launch` 仍可显式运行历史omni仿真，6档仿真继续使用 `sim_dual_ackermann.launch`。
