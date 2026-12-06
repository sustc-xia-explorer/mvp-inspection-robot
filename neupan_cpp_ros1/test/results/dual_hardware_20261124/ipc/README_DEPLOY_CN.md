# 默认实车入口切换至6档双阿克曼（2026-11-24）

本地 `work/mvp_ws/src/neupan_cpp` 与工控机 `~/work/neupan_fw_mini_hardware_update_20261028` 均已替换控制入口；本地核心回归通过，工控机已完成Noetic硬件节点重新编译。当前默认为 **FW-4WS-FRONT-V1.1、dual_ackermann、ctrl_gear=6**。这轮只做编译、只读检查及私有ROS模拟接口验证，未启动真实CAN驱动或使能实车。

## 默认入口

| 入口 | 当前行为 |
| --- | --- |
| `bash script/start_fw_mini.sh` | 感知、原TF、FAST-LIO、PEAK驱动、6档规划器与默认禁用桥接 |
| `roslaunch neupan_cpp_ros1 fw_mini_hardware.launch` | 默认6档、双阿克曼YAML；启动规划器和禁用桥接，不启动CAN驱动 |
| `roslaunch neupan_cpp_ros1 fw_mini.launch` | 上述硬件launch的默认别名 |
| `roslaunch neupan_cpp_ros1 neupan_cpp_ros1.launch` | 默认双阿克曼规划节点，须已有感知/TF/桥接 |

配置在 `config/fw_mini_dual_ackermann.yaml`。首次0.05m/s限速通过运行时参数同时传入规划器速度界、参考速度与桥接；源YAML仍保留0.18m/s最高速度、0.15m/s参考速度，未改此前仿真参数。环境目录保留历史名称 `~/neupan_omni_hardware_build/activate.bash`。

## 控制与反馈变化

- C++输出车体系 `[v,w]`，v非负、vy=0。桥接输出 `ctrl_cmd_gear=6`、x=v、y=0、z=w×180/π；原厂驱动z字段是度/秒。
- 新增独立硬件限幅器。联动处理前进速度、曲率、轮速及加速度；滚动与原地旋转经零指令切换。不把仿真轮组就位时序当作实车反馈。
- `/ctrl_fb`转为 `/fw_mini/measured_cmd_vel`，角速度转回rad/s，供MPC使用。`/fw_mini/applied_cmd_vel`继续记录发送命令，不能冒充实测。
- 原地旋转保留V1.1完整扫掠空间许可条件：桥接使能、车辆停稳且现场确认车尾空间后，操作者调用 `/fw_mini_bridge/allow_rotation`。许可最长20s，平移、故障或禁用后失效；旋转中撤销则停车并禁用。不从前向扫描自动推断车尾安全。
- 默认禁用、急停/断流锁止、手柄接管、档位核对和重复命令发布者检查继续保留。

## 验证结果

| 检查 | 结果 |
| --- | --- |
| 本地/工控机C++核心回归 | 6/6组通过，含14项双阿克曼用例及新增加的规划/桥接一致限速用例 |
| 本地/工控机Python接口回归 | 43/43通过 |
| 一键脚本离线回归 | 20/20通过 |
| 实际Noetic默认硬件launch + 模拟底盘 | 通过，539条控制消息；私有master，未连接真实CAN |
| 显式选择旧omni桥接的私有ROS回归 | 通过，759条消息；旧模型保持可用 |
| 三个launch默认参数展开 | 确认dual_ackermann YAML、真实反馈、0.05m/s；两个带桥接入口档位6 |
| 文件/消息/编译路径只读检查 | 通过 |
| 完整实机只读预检查 | 当前未识别到PEAK适配器，未执行真实CAN启动 |
| 现场TF/近距配置/权重保护 | 前后哈希一致，7个文件保持原样 |
| 验证后控制/建图进程 | 已清理，未启动真实硬件进程 |

私有ROS用例故意让模拟实际速度等于发送命令的一半，以验证规划器读取的是实测反馈。检查6档序列化、正向与角速度映射、默认禁用、禁止横移/倒车、规划/桥接限速一致、未知后方保持停车、现场许可后才转向、撤销许可和反馈丢失停车。

首轮接口测试因模拟扫描时间戳比TF晚约0.1ms，触发原有扫描超时保护并拒绝使能。修正测试夹具，让同帧扫描和TF使用相同时间戳后通过；没有放宽真实节点的TF/超时检查。首轮日志在 `ipc/transport`，最终结果在 `ipc/transport_v2`，失败尝试保留。

本次未用真实6档运动来辨识转向时延、摩擦/低速阈值或轮组响应。此前30项核心闭环及i5耗时对照仍见[11月23日报告](../dual_ackermann_ipc_20261123/README.md)，不能用接口测试替代实车稳定性验收。

## 工控机使用与回退

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028
bash script/start_fw_mini.sh
```

先接回PEAK PCAN-USB并确认底盘供电。脚本默认不调用运动使能；原厂驱动启动仍会按原配置使能电机。完整步骤、使能和原地旋转许可见[硬件流程](../../../../FW_MINI_HARDWARE_CN.md)。

旧文件及旧节点二进制备份在工控机：

`~/neupan_hardware_results/dual_update_20261124/before_gear6_hardware.tar.gz`

回退需要恢复对应源码并重新编译，不能混用两版模型和节点；备份不会自动覆盖当前版本。现场TF和感知配置未包含在覆盖包内。部署文件清单与哈希为本目录 `UPDATE_MANIFEST.json`，实际参数展开、测试日志、保护文件校验与私有ROS轨迹在 `ipc/`。
