# NeuPAN ROS1：FW-mini V2 全向接口

当前实际核心位于 `core/`，默认参数为 [FW-OMNI-LIGHT-TURN-V2](config/profiles/ros1/fw_mini_omni_light_turn_v2.yaml)。本次实机接口在 `scripts/fw_mini_hardware_bridge.py`，原 `fw_mini_bridge.py` 保留为diff历史兼容。

- [项目入口](../README.md)
- [V2参数与首次实机限速](../FW_OMNI_LIGHT_TURN_V2_CN.md)
- [完整硬件启动流程](../FW_MINI_HARDWARE_CN.md)
- [历史仿真与对照报告](../docs/archive/20261028/README.md)

在已有底盘工作空间的工控机上，从本目录执行：

```bash
bash tools/build_hardware.sh
source ~/neupan_omni_hardware_build/activate.bash
```

硬件启动的 `ctrl_gear` 必须填写已验证横移模式的实测反馈值；当前7与8尚未核定。首次桥接限制合成速度为0.05m/s，默认禁用，不自动启动CAN或底盘电机。底盘驱动、感知和TF的独立启动顺序见硬件流程。

继续做纯仿真：

```bash
roslaunch neupan_cpp_ros1 sim_complete.launch
bash tools/validate_light_turn.sh core
```

这两个入口只控制虚拟机器人。核心/ROS1仿真结果仍保留在 `test/results/`；本次实机接口测试证据在 [hardware_interface_20261028](test/results/hardware_interface_20261028/README.md)。
