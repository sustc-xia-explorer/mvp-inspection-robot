# FW-mini 6档双阿克曼：硬件启动流程

> 2026-12-05：本次扫图到导航请按[当前完整流程](FW_MINI_MAPPING_TO_NAVIGATION_CN.md)执行，参考0.15 m/s、最大0.18 m/s / 0.40 rad/s，直控/导航参数已对齐。下文保留历次硬件配置和排查记录，早期速度、模型名称及反馈处理说明以[最新改动记录](CHANGES_20261126_20261204.md)和当前流程为准。

2026-12-04：按本次要求设置参考/最大线速度0.30m/s、最大角速度1.20rad/s（约68.75°/秒），轮速约束同步设为0.30m/s，转弯仍受轮速与曲率联动限幅。线/角加速度上限仍为0.20m/s²与0.60rad/s²。参数在下一次启动生效，桥接仍默认禁用；本次速度设置不等于已修复实测速度接近零时的起转受限问题，历史低速仿真结果也不作为本次速度的实车验收。

2026-12-04：现场“使能成功、前进片刻后停车”已定位为扫描先于TF到达引发的软件停车锁存。同步处理修复及验证见[扫描/TF同步说明](neupan_cpp_ros1/SCAN_TF_SYNC_CN.md)。不修改安装TF、40cm停车阈值或0.05m/s限速；旧进程须正常退出后再加载修复版。

2026-12-03：准备做建图、全局及局部导航整体验证时，使用[新的全局导航流程](FW_MINI_GLOBAL_NAVIGATION_CN.md)和 `script/start_fw_mini_navigation.sh`。它增加真实地图A*及路径超时停车，采用独立的连续转弯导航配置，现场TF/CAN与40cm停车设置保留。下文原 `start_fw_mini.sh` 流程仍可显式运行。

2026-11-24起，默认实车入口已切换为 **FW-4WS-FRONT-V1.1、6档双阿克曼**。原8档omni说明保留在[切换前归档](docs/archive/20261124/before_gear6_FW_MINI_HARDWARE_CN.md)。硬件仍为Ubuntu20.04/Noetic、MID360S、FAST-LIO2和外置PEAK PCAN-USB；现场安装TF、FAST-LIO外参与DUNE车身权重保持原配置。当前雷达网络配置见3.1；2026-11-25新增的20cm避障近点移除和40cm停车阈值见3.2。

## 1. 本次默认值与映射

| 项目 | 默认值 |
| --- | --- |
| 一键入口 | `bash script/start_fw_mini.sh` |
| 带桥接的节点入口 | `roslaunch neupan_cpp_ros1 fw_mini_hardware.launch` 或 `fw_mini.launch` |
| 仅规划节点入口 | `roslaunch neupan_cpp_ros1 neupan_cpp_ros1.launch`；须已有感知、TF和桥接 |
| 模型/参数 | `dual_ackermann`；`config/fw_mini_dual_ackermann.yaml`，FW-4WS-FRONT-V1.1 |
| 底盘控制档 | **6**；桥接拒绝将dual_ackermann命令发送到其他档 |
| 控制含义 | 车体 `linear.x=v>=0`、`linear.y=0`、`angular.z=w` |
| 原厂消息 | `ctrl_cmd_gear=6`、`ctrl_cmd_x_linear=v`、`ctrl_cmd_y_linear=0`、`ctrl_cmd_z_angular=w*180/pi` |
| 实际反馈 | `/ctrl_fb` → `/fw_mini/measured_cmd_vel`；角速度度/秒转为弧度/秒，接收时刻打戳 |
| 规划器执行反馈 | `/fw_mini/measured_cmd_vel`，不再把桥接命令当作实际运动 |
| 前进速度上限 | **0.30m/s**；参考速度0.30m/s，按本次要求设置 |
| 避障近点移除 | **0.20m**，从当前矩形车身外轮廓测量，包含20cm边界；仅避障分支 |
| 紧急停车阈值 | **0.40m**，当前车身净距估计低于门限时发布零速和软件急停 |
| 角速度/加速度上限 | YAML的1.20rad/s、0.20m/s²和0.60rad/s²；轮速上限0.30m/s，滚动时仍受曲率及轮速联动界约束 |
| 运动使能 | 桥接默认禁用，仍由操作者手动调用enable服务 |

当前两个硬件YAML（直接目标与全局导航）的参考/最大线速度均为0.30m/s，角速度上限1.20rad/s；硬件launch与一键入口的默认speed_limit同为0.30m/s。原仿真基线 `fw_mini_dual_ackermann_smooth.yaml` 保留0.15m/s参考、0.18m/s上限和0.40rad/s角速度，便于复现历史结果。需要低速检查时，可显式传入 `--speed-limit 0.05`，仍会同时限制规划器参考速度和桥接；该选项只限制线速度。

桥接不模拟轮组就位或伪造实车速度：原厂固件负责6档底盘运动学，MPC使用真实控制反馈。桥接只做前进、转向、轮速、曲率、加速度及模式切换限幅。正常MPC预测窗仍保留V1.1的jerk约束；独立桥接限幅不额外宣称每一步均满足jerk硬界。

## 2. 更新后编译与环境

此次SSH直接更新的工控机项目为：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028
NEUPAN_DRIVER_WS="$HOME/work/mvp_ws" bash neupan_cpp_ros1/tools/build_hardware.sh
source ~/neupan_omni_hardware_build/activate.bash
readlink -f "$(rospack find neupan_cpp_ros1)"
```

`readlink`应指向上述项目的`neupan_cpp_ros1`。构建目录保留历史名称`neupan_omni_hardware_build`、工作空间仍为`neupan_omni_hardware_ws`；**名字保留omni，里面当前编译的是6档双阿克曼入口**。不需要加载上一次独立仿真的`neupan_dual_ackermann_build_20261123`环境。

本地开发源码仍为`~/work/mvp_ws/src/neupan_cpp`。更换代码路径时在实际源码中重新编译，不要混用其他复制目录的activate.bash。不要再次解压20261028旧包覆盖新文件；同步时保留现场`launch/fw_mini_tf.launch`、`config/calibration/`、感知参数及权重。

## 3. 一键启动

在未加载ROS2的工控机终端执行：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028
bash script/start_fw_mini.sh
```

脚本依次加载Noetic、`~/work/ws_livox/devel/setup.bash`、`~/work/mvp_ws/devel/setup.bash`与本项目硬件环境，并执行：

1. 检查模型、消息、源码/编译版本及唯一的`peak_usb`接口。CAN编号可能为can0或can2，以实际驱动映射为准。
2. 启动或复用非仿真ROS master，开始录bag。
3. 启动MID360S原始CustomMsg与IMU；读取现场安装TF并补齐缺失发布者，不改外参。
4. 启动8m过滤和地面剔除。定位分支保留地面和近点；避障分支另外移除车身外20cm以内的点。
5. 启动FAST-LIO2，默认关闭全量PCD内存积累，等待map→base_link位姿。
6. 将避障点云投影为base_link下的`/scan`：0.02～8m、高度0.03～1.00m。
7. 配置/复用PEAK 500kbit/s接口，启动原厂底盘驱动，等待控制和IO反馈。
8. 启动6档双阿克曼C++规划器及桥接；桥接保持禁用，规划器等待目标。

**原厂驱动启动会按原配置使能驱动和转向电机；运动桥接仍禁用。** 一键脚本不设置目标、不调用运动使能、不发送测试脉冲。已有控制节点或其他`/ctrl_cmd`发布者会使脚本退出，避免重复接管。

常用选项：

```bash
bash script/start_fw_mini.sh --dry-run       # 只预览，不运行命令
bash script/start_fw_mini.sh --check-only    # 只读检查，不启动节点或配置CAN
bash script/start_fw_mini.sh --no-rviz       # SSH无图形桌面
bash script/start_fw_mini.sh --can-interface can0
bash script/start_fw_mini.sh --perception-only --rviz  # 仅感知，不启动底盘/桥接
bash script/start_fw_mini.sh --bridge-only   # 感知+6档桥接，输入/fw_mini/test_cmd
```

`--speed-limit`同时限制规划器和桥接的前进速度，不自动提高角速度上限。启动就绪后保持前台终端，Ctrl+C先禁用桥接，再关闭本次创建的节点；复用的节点不关闭。

### 3.1 MID360S 网络配置（2026-11-25核对）

脚本通过`msg_MID360s.launch`读取`~/work/ws_livox/src/livox_ros_driver2/config/MID360s_config.json`。这份配置位于雷达工作空间，不在`neupan_cpp_ros1/config/`内。

| 项目 | 当前核对值 |
| --- | --- |
| 雷达IP，`lidar_configs[0].ip` | `192.168.1.124` |
| 工控机雷达网卡 | `enp3s0`，`192.168.1.125/24` |
| 接收地址，`Mid360s.host_net_info[0].host_ip` | `192.168.1.125` |
| 本次SDK发现的雷达序列号 | `ARMCP7E0031024` |

本次故障是配置仍写着旧雷达IP`192.168.1.188`，而实际设备为`192.168.1.124`。驱动进程可以启动、也能收到UDP包，但日志反复出现`Can not get index`及`Storage point data failed`，没有发布有效点云/IMU，最终触发脚本的45秒等待超时。能ping通实际雷达，并不代表驱动配置中的设备地址正确。

本地及工控机配置已仅修改上述雷达IP；端口、主机地址、安装TF、FAST-LIO外参与过滤参数未变。工控机旧配置备份位于`~/neupan_hardware_results/livox_ip_fix_20261125/MID360s_config.before.json`。JSON修改后需要重启雷达驱动，无须重新编译。再次更换雷达时，应核对实际IP与这里的配置是否一致。

仅验证感知链路：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028
bash script/start_fw_mini.sh --perception-only --no-rviz --no-record
```

此入口不启动CAN底盘、运动桥接或规划器。修复后实际运行该入口并连续采样15秒：原始点云10.02Hz、IMU194.02Hz、FAST-LIO点云10.01Hz、`/scan`10.00Hz，`map→base_link`可用。测试后已关闭本次感知节点，CAN保持DOWN。采样记录见`neupan_cpp_ros1/test/results/livox_startup_20261125/validation.json`。

### 3.2 20cm近点移除与40cm停车（2026-11-25）

当前使用下列配置，原始点云、安装TF和FAST-LIO内部外参不改动：

| 文件 | 参数 | 当前值 |
| --- | --- | --- |
| `neupan_cpp_ros1/config/fw_mini_perception.yaml` | `obstacle_min_clearance` | `0.20`m；设为0可关闭此项过滤 |
| `neupan_cpp_ros1/config/fw_mini_dual_ackermann.yaml` | `collision_threshold` | `0.40`m；原值为0.08m |

距离指点到`base_link`下矩形车身外轮廓的水平最短距离，不是到雷达光学中心或车体中心的距离。四个角按欧氏距离计算。当前车身长0.495m、宽0.360m，轮廓由感知配置的`self_min/self_max`定义；85×55cm新车尚未切入此入口。

过滤只应用于`/neupan/obstacle_cloud → /scan → NeuPAN`：车身内及外侧20cm以内的点不会进入规划器；20cm外的点保留，低于40cm停车门限时停车。`/livox/lidar_local`仍保留这些近点，定位输入不额外裁成20cm盲区。`sensor_min_range: 0.05`继续表示雷达光学中心的无效近点筛选，不能用它代替这项车身净距过滤。

**20cm内的真实物体也会被排除，进入此区的物体无法再通过这路点云触发停车。** 40cm门限针对所有方向的保留点，两侧墙距车身不足40cm同样会触发。以当前0.36m车宽计算，居中通过走廊通常需约1.16m以上净宽。停车距离由当前TF、车身模型与DUNE估计共同决定，不能视为已标定的物理刹停距离；此次过滤未修正现场此前观察到的安装姿态偏差。

过滤诊断新增`obstacle_near_rejected`和`obstacle_min_clearance`，规划诊断新增`collision_threshold`，可只读核对：

```bash
source ~/neupan_omni_hardware_build/activate.bash
rostopic echo -n 1 /neupan/livox_filter_diagnostics
rostopic echo -n 1 /neupan_diagnostics
```

参数在节点启动时读取。更新源码后需重新编译并重启流程；重启后的桥接仍默认禁用，故障解除不会自行恢复使能。历史0.08m门限下的走廊/急弯通过率不作为本次0.40m设置的验收结果。

无真实雷达、CAN或底盘的合成输入验证入口：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028/neupan_cpp_ros1
python3 test/near_obstacle_transport_test.py \
  --workspace "$HOME/neupan_omni_hardware_ws" \
  --output "$HOME/neupan_hardware_results/near_guard_$(date +%Y%m%d_%H%M%S)"
```

测试自行建立私有ROS master，仅模拟Livox点和静止位姿，验证定位近点保留、20cm边界排除、20cm外保留及40cm停车指令。它不启动硬件驱动或桥接，也不调用任何运动使能服务。

本次隔离距离用例8/8通过，恰好40cm的输入触发零速停车；原工控机项目部署后，真实雷达仅感知采样10秒，点云与扫描各100帧、约10Hz，20cm内的避障点已排除。记录及实采范围见[本次验证报告](neupan_cpp_ros1/test/results/near_filter_stop40_20261125/README.md)。实采未启动底盘或桥接，测试节点已关闭。

## 4. 定位、反馈与目标检查

其他终端加载：

```bash
source ~/neupan_omni_hardware_build/activate.bash
rosrun tf tf_echo map base_link
rostopic echo -n 1 /ctrl_fb
rostopic echo -n 1 /io_fb
rostopic echo -n 1 /fw_mini/diagnostics
```

确认控制档反馈为6、X前Y左、物理急停未触发，并核对RViz车头与实体车头。桥接要求反馈和IO均持续更新、档位匹配且未被手柄接管；使能时要求车辆停稳。

RViz的2D Nav Goal发布`/neupan_goal`。本实机入口没有新加全局A*；可接外部`/initial_path`，或用短目标测试局部规划。车头沿当前局部目标方向前进，大角度换向时停车后转动车身，不横移、不倒车。

规划器允许实际反馈在速度边界附近有0.003m/s、0.02rad/s量化容差；只在内部模型边界裁剪，`/fw_mini/measured_cmd_vel`和CSV保留原始反馈。超过容差的无效反馈不会作为有效执行状态使用，超时停车。

## 5. 使能与原地转向

现场核对完成、设置短目标后，由操作者调用：

```bash
rosservice call /fw_mini_bridge/enable "data: true"
```

这条命令可能使车运动。`/fw_mini/applied_cmd_vel`是限幅后发送的命令，`/fw_mini/measured_cmd_vel`才是底盘报告的实际速度，不要混为一谈。

如果出现`await_rotation_clearance`，表示需要原地转向，但现有前向雷达不能证明车尾扫掠空间安全。保持车停稳、在现场确认完整车体周围空闲后，才调用：

```bash
rosservice call /fw_mini_bridge/allow_rotation "data: true"
```

这是延续V1.1原地转向许可条件的实机接口，不会从“前方无障碍”自动推导后方安全。许可最长20秒，开始平移、反馈异常、禁用或急停后撤销；旋转中失去许可会停车并禁用桥接。下一次需要原地转向时重新在现场检查。不能在脚本中永久发布true来绕过条件。

随时停止：

```bash
rosservice call /fw_mini_bridge/enable "data: false"
rosservice call /fw_mini_bridge/allow_rotation "data: false"
```

故障解除不会自动恢复运动。手柄接管、反馈/指令超时、档位不匹配、急停和重复控制发布者检查仍保留。

## 6. 数据与验证范围

每次运行保存在`~/neupan_hardware_results/startup_年月日_时分秒_PID/`，含启动日志、参数/TF/权重快照、run.json、bag，以及bridge子目录中的commands.csv和桥接诊断。记录新增`/fw_mini/rotation_clearance`，原始实际反馈和发送命令分别保留。

不连接真实底盘的测试入口：

```bash
python3 -m unittest discover -s script/test -p 'test_*.py'
cd neupan_cpp_ros1
python3 -m unittest discover -s test -p 'test_*.py'
python3 test/fw_mini_dual_hardware_test.py \
  --output "$HOME/neupan_hardware_results/dual_transport_$(date +%Y%m%d_%H%M%S)"
```

最后一项使用临时私有ROS master、模拟TF/扫描与底盘消息，加载真实默认hardware.launch但不启动CAN驱动。验证6档序列化、角速度单位、默认禁用、实际反馈接入、规划/桥接一致限速、原地转向许可及断流停车。接口测试不等于真实轮组时延、摩擦、转向响应或实车绕障验收。

此前双阿克曼30项核心/ROS1虚拟底盘结果与耗时对照见[2026-11-23工控机报告](neupan_cpp_ros1/test/results/dual_ackermann_ipc_20261123/README.md)。本次切换的构建、接口测试和部署校验见[实机接口切换记录](neupan_cpp_ros1/test/results/dual_hardware_20261124/README.md)。
