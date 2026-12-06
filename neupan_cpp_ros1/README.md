# NeuPAN ROS1：FW-mini运动模型与接口

**2026-12-06：6档双阿克曼实机绕障已基本通过。** 当前发布状态、参数快照、已知的近距感知/零速停滞及完整入口以[项目README](../README.md)为准。按本次要求保留20 cm近点移除及其余现有参数，取消近点移除和14 cm验收/24 cm优先方案暂未实施。以下带日期的旧配置与验收描述为历史记录。

2026-12-03新增[建图、全局A*及局部导航](../FW_MINI_GLOBAL_NAVIGATION_CN.md)：`script/start_fw_mini_navigation.sh` 接入FAST-LIO注册点云和真实OccupancyGrid，使用 `fw_mini_dual_ackermann_navigation.yaml`。原双阿克曼仿真和无全局硬件入口保留。

当前实际核心位于 `core/`，硬件入口参数为 [FW-4WS-SMOOTH-NAV-V1](config/fw_mini_dual_ackermann.yaml)、6档双阿克曼。当前6档桥接在 `scripts/fw_mini_hardware_bridge.py`，原 `fw_mini_bridge.py` 保留为diff历史兼容。

2026-11-25设置：`config/fw_mini_perception.yaml`的`obstacle_min_clearance: 0.20`仅从避障点云移除距车身外轮廓20cm以内的点；定位分支保留近点。当前双阿克曼配置的`collision_threshold: 0.40`为40cm停车阈值。20cm内真实物体也会被排除；原TF姿态误差仍须单独校准。[完整说明与隔离验证入口](../FW_MINI_HARDWARE_CN.md#32-20cm近点移除与40cm停车2026-11-25)。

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

默认硬件入口为 `roslaunch neupan_cpp_ros1 fw_mini_hardware.launch`（档位6），一键入口为项目根目录的 `bash script/start_fw_mini.sh`，全局导航使用 `bash script/start_fw_mini_navigation.sh`。当前规划器和桥接共用0.18 m/s前进上限；车体vy=0，w从rad/s转为原厂deg/s，MPC读取 `/fw_mini/measured_cmd_vel` 的实际反馈。桥接默认禁用；原厂驱动启动仍会使能电机。原地转向使用 `/fw_mini_bridge/allow_rotation` 的现场空间检查许可，详见[硬件流程](../FW_MINI_HARDWARE_CN.md)。

继续做纯仿真：

```bash
roslaunch neupan_cpp_ros1 sim_complete.launch
bash tools/validate_light_turn.sh core
```

这两个入口只控制虚拟机器人。核心/ROS1仿真结果仍保留在 `test/results/`；本次实机接口测试证据在 [hardware_interface_20261028](test/results/hardware_interface_20261028/README.md)。

双阿克曼使用独立入口，同样不启动真实底盘：

```bash
bash tools/validate_dual_continuous.sh
# 在ROS1 Noetic环境打开可交互的虚拟车：
roslaunch neupan_cpp_ros1 sim_dual_ackermann.launch
```

2026-11-26起，该仿真launch默认选择 [fw_mini_dual_ackermann_smooth.yaml](config/fw_mini_dual_ackermann_smooth.yaml)，100°以内优先连续转弯，超过100°保留停车掉头。配置、最后两条工控机轨迹的本地复测和对照图见[连续转弯说明](DUAL_ACKERMANN_SMOOTH_CN.md)。历史仿真可显式传入 `config_file:="$(rospack find neupan_cpp_ros1)/config/fw_mini_dual_ackermann.yaml"`；实车配置使用独立文件。

2026-11-23历史验证：本机运行无ROS的C++核心，i5工控机完成实际Noetic节点与虚拟底盘的无界面闭环，独立构建位于 `~/neupan_dual_ackermann_build_20261123`。该轮未启动真实底盘或打开RViz窗口；后续实机进展见本页顶部与项目README。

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

## Go2 与 Livox MID360

Go2 使用 [go2_diff.yaml](config/go2_diff.yaml) 和 [go2.bin](models/go2.bin)。权重从留形科技 NeuPAN 的 `0fd78fd6232356bd80ec61db7737f2232077765d` 提交导出，机身轮廓为 0.70 × 0.35 m。初始限速为 0.10 m/s 和 0.40 rad/s，规划器和 SDK2 桥接共同读取这份配置。 [原始模型](https://github.com/ManifoldTechLtd/NeuPAN/blob/0fd78fd6232356bd80ec61db7737f2232077765d/example/dune_train/model/go2/model_5000.pth)

工控机需安装 Unitree SDK2 和 ROS1 的 `costmap_2d`。加载下方两个工作区环境后，可在 Noetic 硬件工作区用 `catkin_make --pkg neupan_cpp_ros1 -DNEUPAN_BUILD_GO2_BRIDGE=ON -DNEUPAN_BUILD_LIVOX_FILTER=ON` 构建。每个运行终端加载环境后，再分别启动感知和导航。

```bash
source ~/neupan_omni_hardware_build/activate.bash
source ~/work/ws_livox/devel/setup.bash --extend
roslaunch neupan_cpp_ros1 go2_perception.launch
# 另一个终端，加载相同环境
roslaunch neupan_cpp_ros1 go2_hardware.launch
roslaunch neupan_cpp_ros1 go2_rviz.launch
```

工控机的 Go2 网口 `enxec1ac300a648` 使用 `192.168.123.99/24`，雷达网口 `enxec1ac300a670` 使用 `192.168.1.5/24`。现场雷达 `192.168.1.125` 的发现应答报告类型 9，使用 [go2_mid360.json](config/go2_mid360.json) 中的 MID360 配置。SDK2 可通过 `dds_address` 指定本地地址。将该参数留空时按 `network_interface` 选网口。 [Unitree 网络说明](https://github.com/unitreerobotics/unitree_ros2#connect-to-unitree-robot) · [Livox 设备类型](https://github.com/Livox-SDK/Livox-SDK2/blob/master/include/livox_lidar_def.h#L57)

Go2 的感知入口复用 6003 上的 Livox 预处理、FAST-LIO2 和扫描投影配置。预处理保留雷达 0.05 m 以外、地面参考原点 8 m 以内的有效点，并过滤车体点。预处理结果 `/livox/lidar_local` 连同 `/livox/imu` 供 FAST-LIO2 定位。障碍物分支剔除地面点并发布 `/neupan/obstacle_cloud`，其中离地 0.03–1.00 m 的点投影成 `/scan`。 [点云参数](config/fw_mini_perception.yaml)

在水平地面以站立姿态启动 FAST-LIO2，使初始 `map` 与地面对齐。安装 TF 按 Go2 支架的 13° 安装位姿和 FAST-LIO2 中的雷达 IMU 外参合成。`go2_slam_ground` 在机身中心 `base_link` 正下方，默认高度差为 0.32 m。实际启动姿态的机身离地高度有差异时，通过 `base_height:=<米>` 指定。 [Unitree 安装矩阵存档](https://github.com/mamdaliof/Unitree-GO2-Quadruped-Robot-for-autonomus-navigation-and-SLAM/blob/master/Go2_Documentation/archive/Software_Interface_Services/SLAM_and_Navigation_Services_Interface.md) · [Unitree Go2 状态示例](https://github.com/unitreerobotics/unitree_ros2#3-examples)

导航启动后，`costmap_2d` 把 `/scan` 更新到 `map` 坐标系下的滚动栅格。A* 接收 `/neupan_goal`，在已观测的空闲区域内按 Go2 外接圆和停车阈值膨胀障碍，将路线发到 `/initial_path`。NeuPAN 跟踪这条路线并使用实时扫描做局部避障。路线被挡时 A* 会重新搜索。目标所在区域未知、无可通行路线或全局路径超时时，NeuPAN 输出零速。 [栅格参数](config/go2_global_costmap.yaml)

桥接启动时禁用运动，`/go2_bridge/state_ready` 显示 SDK2 状态是否更新。收到有效扫描、位姿、规划指令和 Go2 状态后，可在现场确认 Go2 处于可行走姿态，再调用 `rosservice call /go2_bridge/enable "data: true"`。关闭运动调用同一服务并传 `data: false`。SDK2 状态或速度指令超时、规划器急停时，桥接会发出停止请求并禁用运动。

使用 `dry_run:=true` 可以在 ROS 内检查 `/go2_bridge/sent_cmd_vel`，此模式用模拟 SDK2 状态。正常硬件模式的 `sent_cmd_vel` 表示 SDK2 已接受的目标速度。

### Go2 RViz 与终端发目标

在工控机图形桌面另开终端，加载同一个 Noetic 环境并接到导航使用的 ROS master。

```bash
source ~/neupan_omni_hardware_build/activate.bash
roslaunch neupan_cpp_ros1 go2_rviz.launch
```

等 RViz 出现机身、扫描和 **Navigation costmap** 后，用 **2D Nav Goal** 在已观测的空闲区域点选目标。绿线显示 A* 生成的全局参考路径，橙线显示 NeuPAN 局部预测。初次从图形终端启动导航时，可在 `go2_hardware.launch` 后加 `use_rviz:=true` 同时打开视图。

普通 SSH 终端需要图形显示转发才能在本机打开 RViz。只使用终端时，可以先用 `rosrun tf tf_echo map base_link` 查看当前位姿，再向 `/neupan_goal` 发布 `PoseStamped`。以下是地图坐标示例，执行前填入现场选定的目标。

```bash
rostopic pub -1 /neupan_goal geometry_msgs/PoseStamped \
  '{header: {frame_id: map}, pose: {position: {x: 0.8, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}'
```

两种发目标方式都使用默认导航模式 `keyboard_control:=false`。桥接禁用时可以先查看规划轨迹。现场使能步骤见上文。

### Go2 键盘扫图

工控机使用 Noetic 的 `teleop_twist_keyboard` 包。先结束导航模式的 `go2_hardware.launch`，再在一个终端启动键盘模式，感知可独立运行。

```bash
source ~/neupan_omni_hardware_build/activate.bash
roslaunch neupan_cpp_ros1 go2_hardware.launch keyboard_control:=true
```

在另一个带键盘输入的终端运行以下命令。

```bash
source /opt/ros/noetic/setup.bash
rosrun teleop_twist_keyboard teleop_twist_keyboard.py \
  cmd_vel:=/go2/keyboard_cmd_vel _speed:=0.10 _turn:=0.35 \
  _repeat_rate:=15.0 _key_timeout:=0.40
```

键盘输入支持前后、横移和转向，平移合速度受 Go2 配置中的 0.10 m/s 限制。桥接仍默认禁用。现场确认 `/go2_bridge/state_ready` 为 `true`，在键盘终端按 `k` 归零，再按前文使能桥接。松键超时后键盘发送零速度，键盘节点退出或 SDK2 状态超时会使桥接停车并禁用运动。
