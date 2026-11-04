# FW-mini V2 全向接口：完整硬件启动流程

适用：现有Ubuntu20.04/ROS Noetic工控机、MID360S、`~/work/ws_livox` 的FAST-LIO2、外置PEAK PCAN-USB `can2`、现有 `~/work/mvp_ws/src/FW-mini-ros`。这些硬件、网络、驱动和标定设置沿用此前配置。

本次改用 `fw_mini_hardware_bridge.py` 接收车体系X/Y速度；旧 `fw_mini_bridge.py` 只保留diff归档兼容。默认规划文件为冻结的 **FW-OMNI-LIGHT-TURN-V2**，首次桥接合成速度上限0.05 m/s。桥接启动不自动使能运动。

## 1. 更新与编译

把更新压缩包及SHA256文件复制到工控机 `~/work`，新开终端：

```bash
cd ~/work
sha256sum -c neupan_fw_mini_hardware_update_20261028.tar.gz.sha256
tar -xzf neupan_fw_mini_hardware_update_20261028.tar.gz
cd ~/work/neupan_fw_mini_hardware_update_20261028
sha256sum -c MANIFEST.sha256
cd neupan_cpp_ros1
NEUPAN_DRIVER_WS="$HOME/work/mvp_ws" bash tools/build_hardware.sh
source ~/neupan_omni_hardware_build/activate.bash
readlink -f "$(rospack find neupan_cpp_ros1)"
python3 -c 'from yhs_can_msgs.msg import ctrl_cmd, ctrl_fb, io_fb; print("FW messages OK")'
```

同名解压目录已经存在时先改名保留，避免覆盖混合。使用Git源码时只需把 `cd` 换成这次更新的 `neupan_cpp_ros1` 目录。新的构建/工作空间为 `~/neupan_omni_hardware_build`、`~/neupan_omni_hardware_ws`，旧仿真空间保留。

`build_hardware.sh` 将现有底盘工作空间作为ROS1下层环境，解决之前能看到话题却无法加载 `yhs_can_msgs` 的问题。依赖沿用 `~/.local/neupan-noetic` 或 `/usr/local`；更新包也包含固定版本依赖源码。不升级Eigen/PCL、FAST-LIO或Livox SDK。若下层 `devel/setup.bash` 不存在，应先在原工作空间编译 `yhs_can_msgs/yhs_can_control`；本车之前已通过CAN反馈检查时通常可直接使用。

以后每个NeuPAN/底盘检查终端都执行：

```bash
source ~/neupan_omni_hardware_build/activate.bash
```

先做不连接硬件的消息测试，可运行：

```bash
cd "$(rospack find neupan_cpp_ros1)"
python3 -m unittest discover -s test -p 'test_*.py'
python3 test/fw_mini_omni_hardware_test.py \
  --output "$HOME/neupan_hardware_results/transport_$(date +%Y%m%d_%H%M%S)"
```

该测试自行创建私有ROS master和话题，只模拟底盘反馈，不启动真实驱动。不要用测试里的数值7替代实车档位核对。

## 2. CAN与ROS master

本车已确认底盘线连接在PEAK上，当前是 `can2`；Innodisk的 `can0/can1` 不使用。重新插拔后先检查映射：

```bash
ip -br link
ls -l /sys/class/net/can2/device/driver
```

应是 `peak_usb`。在底盘驱动未运行时按顺序配置：

```bash
sudo ip link set can2 down
sudo ip link set can2 type can bitrate 500000
sudo ip link set can2 up
ip -details -statistics link show can2
timeout 5s candump can2
```

应能收到 `18C4D1EF` 等反馈。沿用500 kbit/s；不再对Innodisk接口运行PEAK位时序命令。此前的完整排查已放入 [归档](docs/archive/20261028/README.md)。

**终端0：** 同一master已运行则沿用，否则：

```bash
source /opt/ros/noetic/setup.bash
roscore
```

本流程不加载ROS2或仿真 `/clock`。确认 `rosparam get /use_sim_time` 为false或该参数未设置。

## 3. MID360S与FAST-LIO2

现有雷达配置的接收IP为192.168.1.125、雷达IP为192.168.1.188；已经通信正常则不改网络文件。**终端1：**

```bash
source /opt/ros/noetic/setup.bash
source ~/work/ws_livox/devel/setup.bash
roslaunch livox_ros_driver2 msg_MID360s.launch \
  xfer_format:=1 multi_topic:=0 publish_freq:=10.0
```

`/livox/lidar` 必须为 `livox_ros_driver2/CustomMsg`，`/livox/imu` 为 `sensor_msgs/Imu`。不要用PointCloud2输出格式替换这份FAST-LIO所需的CustomMsg。

**终端2：** 静止初始化，启动现有配置：

```bash
source /opt/ros/noetic/setup.bash
source ~/work/ws_livox/devel/setup.bash
roslaunch fast_lio mapping_mid360.launch rviz:=false
```

包名为 `fast_lio`。这里关闭其自带RViz，后面使用硬件专用显示，算法参数不变。检查终端执行：

```bash
rostopic hz /cloud_registered_body
rostopic echo -n 1 /cloud_registered_body/header
rosrun tf tf_echo camera_init body
```

点云应持续更新、frame为body；动态TF由FAST-LIO发布。首次局部控制不需要预先扫描完整PCD地图。当前流程是在线里程计/建图，不会自动加载旧 `scans.pcd` 重定位；现有保存设置正常退出可能覆盖该文件，需要旧地图时先备份。

## 4. 原安装TF与二维扫描

**终端3：** 若原来的两条静态TF已在运行就继续使用，不重复启动；否则：

```bash
source ~/neupan_omni_hardware_build/activate.bash
roslaunch neupan_cpp_ros1 fw_mini_tf.launch
```

该文件原样保留此前1000点IMU修正后使用的两组数值：

```text
body → base_link:
  t = [0.193265, -0.017885, -0.288024]
  q = [0.00831536, -0.64253640, 0.00831536, 0.76616492]
map → camera_init:
  t = [0.25, 0.023, 0.24]
  q = [-0.00831536, 0.64253640, -0.00831536, 0.76616492]
```

这是沿用现有安装外参，不是本次重新标定；平移仍包含此前的安装位置估算。FAST-LIO的雷达—IMU内外参不改。保持 `base_link` X前、Y左、Z上；body的X仍可能朝地，不需要把原始body轴强行改成车前。

**终端4：**

```bash
source ~/neupan_omni_hardware_build/activate.bash
roslaunch neupan_cpp_ros1 livox_scan.launch \
  cloud_topic:=/cloud_registered_body target_frame:=base_link \
  min_height:=0.10 max_height:=1.00
```

先转到地面对齐的base_link，再按高度裁剪并投影到LaserScan；高度单位为相对base_link的m。沿用0.5～5m扫描范围及FAST-LIO的0.5m盲区设置，不把被过滤的近处点当成“没有障碍”。

检查：

```bash
rostopic echo -n 1 /scan/header
rostopic hz /scan
rosrun tf tf_echo map base_link
```

`/scan` 为LaserScan、frame为base_link；map→base_link持续更新。地面应与map的XY平面对应。若这里失败，先停在感知检查阶段，不通过另加零TF掩盖断开的坐标树。

## 5. 启动现有底盘驱动，读取真实横移档位

**终端5：** 遥控器先保持遥控控制、摇杆回中。注意原驱动启动就会按原配置发送四驱动/四转向电机使能，不是只读接收节点。

```bash
source ~/neupan_omni_hardware_build/activate.bash
roslaunch neupan_cpp_ros1 fw_mini_driver.launch can_interface:=can2
```

这个薄启动文件加载原厂YAML，显式选择已经使用的can2并保持 `tfUsed=false`，不修改原厂参数文件。不要再同时启动第二份 `yhs_can_control.launch`。

本轮只运行这一个运动控制入口，不同时运行旧bridge、自由轮控或其他控制脚本。

在检查终端执行：

```bash
source ~/neupan_omni_hardware_build/activate.bash
rostopic hz /ctrl_fb
rostopic echo -n 1 /motor_fb
rostopic echo -n 1 /io_fb
```

此前本机 `/ctrl_fb` 约77Hz，当前应持续有反馈。将手柄切到已经验证的模式3横移、保持小车静止，再读取：

```bash
cd "$(rospack find neupan_cpp_ros1)"
python3 tools/read_fw_gear.py
```

它只订阅20个反馈，不发送命令，输出稳定的 `ctrl_fb_gear`。**当前尚未核定是7还是8。** 随驱动的V1.1.2手册PDF第13页写08；旧README的P/R/N/D表也与该全向驱动不一致。因此下一节必须填刚读到的值，不能根据“遥控模式3”猜档号。若读数跳变或不是预期横移模式，先核对控制模式。

## 6. 先启动全向桥接，保持禁用并核对方向

**终端6：** 把下面 `实测横移档号` 换成上一步的整数，再执行；这是占位符，不能原样运行：

```text
source ~/neupan_omni_hardware_build/activate.bash
roslaunch neupan_cpp_ros1 fw_mini_hardware.launch \
  ctrl_gear:=实测横移档号 speed_limit:=0.05 \
  start_planner:=false command_topic:=/fw_mini/test_cmd
```

启动应显示 `omni bridge DISABLED`。没有 `ctrl_gear` 会拒绝启动。此时下发为零速，但仍带所选档位；驱动的电机使能状态与桥接的运动许可是两件事。

| 输入/输出 | 本次约定 |
|---|---|
| `/neupan_cmd_vel` | ROS节点已转为车体系 `vx,vy`，`wz=0` |
| `/ctrl_cmd` | `ctrl_cmd_x_linear=vx`、`ctrl_cmd_y_linear=vy`，m/s；`ctrl_cmd_z_angular=0` |
| 原驱动CAN编码 | X/Y各乘1000；角速度deg/s乘100；ID仍为0x18C4D1D0 |
| `/fw_mini/applied_cmd_vel` | 桥接限幅后的**命令**，供规划首步锚定；不是实测速度 |
| `/fw_mini/measured_cmd_vel` | 底盘报告的车体速度，反馈角速度从deg/s转为rad/s |
| `/fw_mini/diagnostics` | 禁用原因、档位反馈、配置、速度上限及日志位置 |

本次按现有驱动和其配套PDF的X/Y速度协议适配，不把Y项换成侧偏角。如果实测固件与这份驱动的协议不同，应停止运动验证，不能靠调比例凑出方向。

### 6.1 先做短脉冲，确认X/Y语义

摇杆回中，SWA切指令控制，确认 `io_fb_joypad_ctrl=false`、急停释放，反馈档位与所选值一致。在开阔处执行下列命令会**显式使能并短距离移动**，结束后发零并禁用：

```bash
source ~/neupan_omni_hardware_build/activate.bash
cd "$(rospack find neupan_cpp_ros1)"
python3 tools/probe_fw_translation.py --vx 0.03 --seconds 1
python3 tools/probe_fw_translation.py --vy 0.03 --seconds 2
```

逐次观察后再测试负X/负Y或斜向；不要连写成无人观察的连续动作。工具仅允许合成速度≤0.03m/s、持续≤2s，拒绝向规划器输入话题发脉冲，也拒绝同时存在其他测试命令发布者。方向按0.8rad/s渐变，首帧不一定就是纯横移；重点核对逐步稳定后的正负方向、wz=0和轮组响应。脉冲结束桥接自动禁用，若出现非预期车身旋转或Y项表现为侧偏角，停止本轮接口验证。

### 6.2 切换为C++规划控制

保持禁用，Ctrl+C结束终端6的桥接测试，再使用同一实测档号启动规划器与硬件RViz：

```text
roslaunch neupan_cpp_ros1 fw_mini_hardware.launch \
  ctrl_gear:=实测横移档号 speed_limit:=0.05 use_rviz:=true
```

新进程仍默认禁用，命令源回到 `/neupan_cmd_vel`。随后按第7节设目标、记录和使能。

## 7. 设置短目标、记录、切指令控制与使能

硬件RViz固定框架为map，**2D Nav Goal** 已绑定单数 `/neupan_goal`。先在无障碍开阔处设置短距离目标（如车前约0.5m），检查车体矩形、扫描、参考路径和预测轨迹。

此硬件入口没有仿真地图的A*：单点目标生成直线初始参考，再由NeuPAN局部优化。复杂绕障、长走廊拓扑或循迹可从外部发布 `/initial_path` (`nav_msgs/Path`，frame=map)。FAST-LIO点云本身不会自动成为全局栅格地图，不能把RViz仿真的A*当成已经接上实车。

确认只存在本桥接一个命令发布者：

```bash
rostopic info /ctrl_cmd
rostopic echo -n 1 /fw_mini/applied_cmd_vel
rostopic echo -n 1 /fw_mini/diagnostics
```

**终端7：先开始记录。** 桥接CSV自动写到 `~/neupan_hardware_results/bridge_时间/`；额外记录感知、TF、实际反馈和规划诊断：

```bash
source ~/neupan_omni_hardware_build/activate.bash
mkdir -p ~/neupan_hardware_results
rosbag record --lz4 \
  -O "$HOME/neupan_hardware_results/fw_v2_$(date +%Y%m%d_%H%M%S).bag" \
  /tf /tf_static /scan /Odometry /initial_path /neupan_goal \
  /neupan_cmd_vel /neupan_diagnostics /neupan_arrive \
  /ctrl_cmd /ctrl_fb /io_fb /motor_fb \
  /fw_mini/applied_cmd_vel /fw_mini/measured_cmd_vel /fw_mini/diagnostics
```

不默认录原始三维点云，避免明显增加工控机磁盘和CPU负担。摇杆回中，将SWA切到此前手册的指令控制位置，确认 `/io_fb` 的 `io_fb_joypad_ctrl=false`、`io_fb_estop=false`，反馈档位与所选值一致。

在检查终端调用：

```bash
rosservice call /fw_mini_bridge/enable "data: true"
```

返回成功后还需收到使能后的新指令才会运动。若返回 `manual_control_active`、`gear_mismatch`、`chassis_feedback_stale_or_invalid`、`io_feedback_stale`、`multiple_command_publishers` 或 `emergency active`，按该原因处理，不关闭反馈检查绕过它。

首轮依次验证前后、左右、斜移、到达停车；观察实测X/Y正负、轮组是否及时转向、车身yaw及FAST-LIO位姿是否符合实际。默认0.05m/s是合成速度上限；不要求急角恒速，也不能将指令变化率当成实测加速度。

## 8. 停车、故障与下一轮

正常中止先禁用：

```bash
rosservice call /fw_mini_bridge/enable "data: false"
```

确认反馈速度回到零，再按需切回遥控或结束进程。异常情况使用实体急停；软件急停可由下式发出，但不能代替底盘物理急停：

```bash
rostopic pub -1 /neupan_emergency_stop std_msgs/Bool "data: true"
```

指令超过0.3s未更新、底盘/IO反馈超过0.3s未更新、手柄接管、档位不一致、急停或非法Twist均会发送零并锁定禁用，恢复消息不自动恢复运动。解除根因及急停后重新检查并显式使能；`false`急停消息不自动使能。底盘原有0.3s独立watchdog继续保留，用于桥接进程退出等情况。

日志包含 `planner.yaml`、`run.json`、`commands.csv`：记录所选档位、V2参数散列、首次限速、指令/反馈新鲜度、X/Y命令、实测速度、正常变化率和故障零速覆盖。实际轮角、电机响应、滑移及停止距离需要实车数据确认。

完成低速接口验证后，禁用并退出终端6，用同一实测档号和 `speed_limit:=0.18` 重启，仍默认禁用；重新设目标并记录后使能。这样恢复V2的0.18m/s输出上限，不修改其YAML。不要在尚未确认档位、X/Y语义或轮组响应时直接跳到此步。

## 9. 本次保留与新增

雷达IP、MID360S/FAST-LIO参数、0.5m盲区、高度筛选、两条静态TF、PEAK can2/500k、底盘电机使能配置、DUNE权重均保留。新增的是全向命令桥、反馈健康检查、限速、专用RViz和构建/启动入口。硬件配置散列与隔离测试证据保存在 `neupan_cpp_ros1/test/results/hardware_interface_20261028/`。

旧diff硬件流程及所有历史报告见 [归档索引](docs/archive/20261028/README.md)，不要按归档中的gear6/diff示例执行本轮全向测试。
