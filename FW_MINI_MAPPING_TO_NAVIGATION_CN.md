# FW-mini：从扫图到全局规划、局部避障和实车导航

适用版本：**2026-12-05，6档双阿克曼，FW-4WS-SMOOTH-NAV-V1，新增地图保存/加载与手动起点**。控制参数依据[改动记录](CHANGES_20261126_20261204.md)；本页同时描述其后的地图持久化更新。旧说明中的 0.30 m/s、1.20/2.00 rad/s 或 0.05 m/s 首次限速，不作为本流程的当前默认值。

支持两种方式：**本次扫图后直接导航**，或**保存二维/三维地图 → 退出/关机 → 下次加载地图 → RViz手动标注起始位置和车头方向 → 导航**。两种方式都保持桥接默认禁用，选好有效路线后再手动使能。

## 1. 当前目录、参数与数据流

### 1.1 使用哪份工程

| 内容 | 路径 |
|---|---|
| 本地开发源码 | `/home/xiapilang/work/mvp_ws/src/neupan_cpp` |
| 当前工控机工程 | `/home/xxz/work/neupan_fw_mini_hardware_update_20261028` |
| 工控机雷达、FAST-LIO工作空间 | `/home/xxz/work/ws_livox` |
| 工控机底盘驱动工作空间 | `/home/xxz/work/mvp_ws` |
| 工控机当前统一环境入口 | `~/neupan_omni_hardware_build/activate.bash` |
| 本次完整导航入口 | `script/start_fw_mini_navigation.sh` |

环境目录保留了历史名称 `omni`，**当前运行的是6档双阿克曼**。2026-12-05已完成工控机部署，统一入口 `~/neupan_omni_hardware_build/activate.bash` 现在加载 `~/neupan_saved_map_build_20261205/activate.bash`；日常入口命令不变。其他尚未更新的机器按第11.2节构建，不能直接使用10月旧包或12月4日旧环境。部署备份和真实雷达验收见[工控机部署报告](IPC_SAVED_MAP_DEPLOYMENT_20261205_CN.md)。

**保留工控机现场TF文件。** 工控机 `neupan_cpp_ros1/launch/fw_mini_tf.launch` 使用11月26日的约30°安装标定；本地同名文件仍是旧安装版本。部署时不要用本地TF覆盖它。建图模式保留原静态TF；加载模式保留 `body → base_link` 安装标定，停止发布原固定 `map → camera_init`，改由手动起点节点计算并发布这条变换。

### 1.2 当前生效的主要参数

| 项目 | 当前值/文件 |
|---|---|
| 完整导航局部配置 | `neupan_cpp_ros1/config/fw_mini_dual_ackermann_navigation.yaml` |
| 无全局的直接目标配置 | `neupan_cpp_ros1/config/fw_mini_dual_ackermann.yaml` |
| 两份配置的关系 | 除文件头注释外相同，均为 `FW-4WS-SMOOTH-NAV-V1` |
| 参考线速度 | **0.15 m/s** |
| 最大线速度 / 角速度 | **0.18 m/s / 0.40 rad/s** |
| 最大线加速度 / 角加速度 | **0.20 m/s² / 0.60 rad/s²** |
| 轮速上限 | 0.30 m/s；转弯还受曲率与轮速联动约束 |
| 连续转弯 | `continuous_turns: true`、`curvature_reference: true` |
| 转弯/重新定向阈值 | `heading_enter`、`corner_angle` 均为100°，较小转弯优先滚动通过 |
| 车身矩形 | 长0.495 m、宽0.360 m；没有切换到另一次训练的85×55 cm新车 |
| 停车阈值 | **车身到保留障碍点的估计净距0.40 m** |
| 避障近点移除 | 车身矩形外20 cm以内的点被排除，仅影响避障分支 |
| 局部控制 / 桥接频率 | 10 Hz / 50 Hz |
| 到达配置 | 距离阈值0.10 m，并保留末端索引判定；见第8节的短路径限制 |
| 全局栅格 | 30×30 m、分辨率0.05 m、2 Hz更新 |
| 全局车身净距 | 至少0.45 m，另有栅格离散化的保守裕量 |
| 二维地图保存目录 | 默认 `~/neupan_maps/2d`，可用 `--map-2d-dir` 指定 |
| 三维地图保存目录 | 默认 `~/neupan_maps/3d`，可用 `--map-3d-dir` 指定 |
| 三维导出 | 已注册的 `map` 系XYZ点云，4 cm体素去重、点数不限、磁盘缓存；不套用二维高度切片 |
| 手动起点 | RViz `2D Pose Estimate` → `/initialpose`，位置x/y与车头yaw |

`--speed-limit` 同时限制规划器与桥接的前进速度；当前一键脚本默认0.18，接受范围为 `0 < 值 <= 0.18`。它不调整角速度。最大值是上限，参考速度、避障、曲率和加减速约束会使实际速度低于上限。

### 1.3 各模块负责什么

```text
MID360S原始点云 /livox/lidar + IMU /livox/imu
    ↓ 现场TF、自车过滤、8 m范围裁剪
    ├─ /livox/lidar_local → FAST-LIO2 → /cloud_registered + 动态TF
    │                                      ↓
    │                              fastlio_grid_map.py
    │                                      ↓
    │                              /fw_mini/global_map
    │                                      ↓
    │   RViz /neupan_goal → fw_mini_global_planner.py（双阿克曼A*）
    │                                      ↓ /initial_path
    └─ 地面剔除、20 cm近点移除 → /neupan/obstacle_cloud → /scan
                                           ↓
                             C++ NeuPAN：DUNE / NRMP / PAN
                                           ↓ /neupan_cmd_vel
                             fw_mini_bridge（默认禁用）
                                           ↓ /ctrl_cmd，档位6
                             yhs_can_control → PEAK → FW-mini

/ctrl_fb → /fw_mini/measured_cmd_vel → 实测运动/停稳与故障检查
```

全局规划复用双阿克曼仿真的 `grid_astar.py`、`dual_ackermann_global.py`：8邻域A*、净距代价、简化和平滑，必要时采用朝向栅格备用搜索。实机障碍来自实际栅格地图；局部规划和紧急停车读取实时 `/scan`。

建图和同会话导航不用先生成PCD文件；跨会话导航使用保存的二维YAML加载配对的二维与三维地图。加载节点提供地图发布和手动坐标对齐，不需要另启 `map_server`，也不会把旧地图写入FAST-LIO内部。

## 2. 启动前检查

以下命令均在**工控机**执行。打开未加载ROS2的终端，底盘和雷达上电，车辆先保持静止。

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028

# 只打印即将执行的流程，不启动节点。
bash script/start_fw_mini_navigation.sh --dry-run --no-rviz

# 只检查文件、ROS1消息/包、PEAK接口和环境，不配置CAN或启动节点。
bash script/start_fw_mini_navigation.sh --check-only --no-rviz
```

检查应通过，并指向当前工程的 `neupan_cpp_ros1`。若CAN尚未启动，`DOWN/STOPPED` 可以是正常开机状态；正式启动时脚本会设置500000 bit/s，可能要求输入sudo密码。`--check-only` 不代表雷达已有有效数据或底盘已经收到CAN反馈，这些在正式启动时继续验证。

需要排查接口时使用：

```bash
ip -br link
ls -l /sys/class/net/can*/device/driver
ip -4 addr show enp3s0
ping -c 3 192.168.1.124
```

- PEAK接口以 `device/driver` 指向 `peak_usb` 为准，可能是can0，也可能是can2；一键入口自动识别，不固定编号。
- 当前雷达IP为 `192.168.1.124`，工控机雷达网口为 `enp3s0`、`192.168.1.125/24`。实际换过设备时先核对，不仅检查ping。
- 雷达网络JSON位于 `~/work/ws_livox/src/livox_ros_driver2/config/MID360s_config.json`。
- 已有旧一键脚本、规划器或桥接时，先在其原终端正常Ctrl+C退出。不要叠加启动两套 `/ctrl_cmd` 或 `/initial_path` 发布者。

## 3. 一次启动完整栈，先不使能运动

在工控机图形桌面的**终端A**执行：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028
bash script/start_fw_mini_navigation.sh --rviz --speed-limit 0.18
```

SSH无图形界面时改用 `--no-rviz`。也可显式设置两个保存目录：

```bash
bash script/start_fw_mini_navigation.sh --rviz --speed-limit 0.18 \
  --map-2d-dir "$HOME/neupan_maps/2d" \
  --map-3d-dir "$HOME/neupan_maps/3d"
```

这两种建图命令均会在调用保存服务时导出二维和三维地图，**不需要 `--save-pcd`**。脚本自动加载ROS1、雷达、底盘及当前NeuPAN环境，依次启动/检查：

1. ROS master和本次rosbag记录。
2. MID360S点云与IMU、现场静态TF。
3. 8 m点云过滤，分别产生定位和避障输入。
4. FAST-LIO2及 `map → base_link` 动态位姿。
5. `/scan`、二维全局地图与双阿克曼A*。
6. PEAK CAN、原厂底盘驱动及真实底盘/IO反馈。
7. C++ NeuPAN与硬件桥接，桥接保持 **DISABLED**。

原厂驱动按原配置使能驱动和转向电机；桥接禁用表示尚不允许导航命令驱动车辆。脚本不自动下发目标、不自动调用 `enable` 或 `allow_rotation`。

启动完成后保持终端A运行。尚未选目标时，可能提示 `waiting for a valid global path`，这是全局导航入口在等待有效路线。

另开**终端B**，之后所有ROS检查/服务命令都在这个已加载环境的终端执行：

```bash
source ~/neupan_omni_hardware_build/activate.bash
readlink -f "$(rospack find neupan_cpp_ros1)"
python3 -c 'from yhs_can_msgs.msg import ctrl_cmd, ctrl_fb, io_fb; print("FW-mini messages OK")'
```

解析后的包路径应为：

```text
/home/xxz/work/neupan_fw_mini_hardware_update_20261028/neupan_cpp_ros1
```

## 4. 静止检查位姿、近障碍与RViz显示

### 4.1 检查数据与底盘状态

```bash
rostopic echo -n 1 /fw_mini/bridge_enabled
rostopic echo -n 1 /ctrl_fb
rostopic echo -n 1 /io_fb
rostopic info /ctrl_cmd

rosrun tf tf_echo map base_link
```

`tf_echo` 持续显示，观察后Ctrl+C退出即可，**不是**停止终端A。确认：

- `bridge_enabled` 为 `False`；`/ctrl_cmd` 只有 `/fw_mini_bridge` 一个发布者。
- 静止车辆的位姿不持续跳变，`base_link` 的X轴指向实体车头、Y轴指向左侧。
- 准备导航时 `/ctrl_fb` 的档位应为6；物理急停、手柄接管状态由实际反馈核对。

需要检查频率时，每条运行几秒后Ctrl+C，再运行下一条：

```bash
rostopic hz /livox/imu
rostopic hz /cloud_registered
rostopic hz /scan
rostopic hz /fw_mini/global_map
```

点云与扫描通常约10 Hz，全局栅格目标2 Hz；IMU通常约200 Hz，以实际输出为准。RViz右下角的10 fps是显示刷新率，不等于FAST-LIO只处理10帧总数据。

### 4.2 RViz中看什么

当前配置文件为 `neupan_cpp_ros1/rviz/fw_mini_hardware.rviz`：

| 显示项 | 数据 | 核对内容 |
|---|---|---|
| Fixed Frame | `map` | 全局显示坐标系 |
| FW-mini body axes / footprint | `base_link`、`/robot_marker`、`/neupan/footprint` | 当前车的位置、车头与外轮廓 |
| Local obstacle cloud (8 m) | `/neupan/obstacle_cloud` | 过滤后的实时障碍 |
| Obstacle scan | `/scan` | 规划器实际使用的二维障碍 |
| FAST-LIO observed global map | `/fw_mini/global_map` | 本次观测或加载的栅格、障碍与未知区域 |
| Saved 3D map | `/fw_mini/saved_map_cloud` | 加载模式下显示已保存三维地图 |
| Global A-star path | `/initial_path` | 全局路线，选目标后才有 |
| Reference path / NeuPAN prediction | `/neupan_initial_path`、`/neupan_plan` | 局部参考与预测轨迹 |

默认Views的 `Target Frame` 为 `map`，便于加载后先看地图并标注起点。定位完成后找不到车时，可改为 `base_link`，X/Y设为0并调整Scale；不要通过修改安装TF把车移回中心。判断能否通行主要看二维地图和 `/scan`，不能仅凭三维点云看起来完整。

在车辆保持静止的情况下，用已有障碍检查 `/scan` 是否确实包含其位置。当前20 cm近点移除意味着**距车身外轮廓20 cm以内的真实物体也会被排除**，不能靠继续逼近物体来验证停车。

## 5. 用手柄扫图，保持同一FAST-LIO会话

完整栈已经运行，此阶段**不调用导航使能**。桥接保持禁用，使用现场已验证的手柄手动驾驶方式缓慢巡视需要导航的区域。

1. 先让车辆静止完成FAST-LIO初始化，确认地图和位姿正常，再开始扫图。
2. 手动缓慢前进、转弯，从不同位置覆盖走廊、房间、转角和目标区域；前向雷达看不到的区域不能凭空生成自由空间。
3. RViz中同时观察位姿轨迹和栅格，避免在大幅漂移、墙壁重影时继续把地图用于导航。
4. 尽量清除场内临时物体并避免把人员反复扫入路线。当前全局地图会保留已占据格，物体移走不会自动清除其旧占据位置。
5. 回到准备开始导航的位置，停车、摇杆回中，退出手柄接管，恢复现场已验证的ROS控制条件；检查反馈档位6、`io_fb_joypad_ctrl: False`。

手柄接管期间桥接不能使能是正常行为。软件的桥接 `enable` 与遥控器的模式/驻车操作是不同层级，不能用 `enable=true` 代替实体底盘退出手动驻车。

检查建图结果：

```bash
rostopic echo -n 1 /fw_mini/map_diagnostics
rostopic echo -n 1 /fw_mini/global_map/info
```

地图诊断应出现 `mapping`，并能看到 `ground_plane`、占据/自由栅格计数等信息。当前地图从 `/cloud_registered` 按时间戳和TF转入 `map`，拟合地面后保留离地0.03～1.00 m的障碍返回。地面拟合尚未成功时会等待，不能把未发布地图理解为“全部空闲”。

这张图为30×30 m，中心在地图初始化时的车辆附近；观测范围单帧最多8 m，需要移动补齐。未知区域与地图外均不可通行。**不要求整个30×30 m都扫满，但起点、终点及连接区域必须已观测且有足够净距。**

### 5.1 一条服务命令，同时保存二维和三维地图

在地图节点仍运行时执行：

```bash
rosservice call /fastlio_grid_map/save_map "{}"
```

应返回 `success: True` 和二维YAML的实际路径。默认目录分别为：

```text
~/neupan_maps/
├── 2d/
│   ├── map_时间_编号.pgm
│   ├── map_时间_编号.yaml
│   └── map_时间_编号_session.json
└── 3d/
    └── map_时间_编号.pcd
```

YAML关联配对元数据，元数据关联三维PCD、地面/车体高度和文件校验值；两类地图在同一保存请求中快照、分目录写出。YAML最后写入，避免磁盘写入失败却报告已经保存了一套完整地图。每次使用新文件名，不覆盖旧地图。

保存前先停车并保持桥接禁用。保存不停止地图节点，后续仍可同会话导航；继续扫图后可再次保存。记录服务返回的**完整YAML路径**，下次用它加载整套地图。

搬运地图时把配对的2d/3d目录一起搬走并保留相对位置；只复制PGM/YAML，遗漏PCD或元数据时会拒绝加载。以前版本仅有二维地图且没有配对信息的文件，需要用本版重新扫图/导出，不能自动猜测它与旧 `scans.pcd` 的坐标关系。

### 5.2 三维保存的范围和可选原始PCD

上述配对PCD来自 `/cloud_registered`，已经变换到保存地图的 `map` 坐标系。它保留地面、较低物体和较高返回，不使用二维地图的0.03～1.00 m高度切片；按8 m输入范围和地图XY边界积累，按4 cm体素去重后持续写入三维目录下的 `.cache/*.sqlite`，不设置三维点数上限。保存时创建一致快照并分块导出PCD，避免把整张地图同时复制到内存。诊断中的 `pcd_point_limit: none` 表示新版本已生效。缓存不会因正常退出而删除；最终可加载的地图仍以保存服务返回的配对YAML、PGM、session JSON和PCD为准。磁盘实际写入失败会明确报错，不会把缺点的结果当作完整地图。

旧 `--save-pcd` 选项仍保留，但它另外启用FAST-LIO自己的全量点云缓存，正常退出时写入原源码的：

```text
~/work/ws_livox/src/FAST_LIO/PCD/scans.pcd
```

这个旧文件的路径与FAST-LIO编译源码有关，且可能是 `camera_init` 系，**不是本次加载入口所使用的配对PCD**。它不替代 `save_map`；日常保存/加载不必启用，以免重复缓存和覆盖旧 `scans.pcd`。

### 5.3 当场继续导航，或退出后重启加载

当场继续导航：不退出终端A，直接进入第6节，不需要再次标注起点。

退出后再次导航：先确认保存服务成功，再正常结束终端A。下次启动时指定刚保存的YAML，例如：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028
bash script/start_fw_mini_navigation.sh --rviz --speed-limit 0.18 \
  --map-file "$HOME/neupan_maps/2d/替换为实际保存的文件名.yaml"
```

该命令会启动新的FAST-LIO局部里程计，加载配对的二维栅格和三维PCD；不重新积累全局地图，不覆盖旧地图。加载后先不选目标，按以下步骤手动初始化：

1. 小车保持静止，桥接保持禁用；RViz `Fixed Frame` 和Views的 `Target Frame` 均用 `map`。
2. 找到小车在已保存地图中的真实位置，选择工具栏 **`2D Pose Estimate`**。
3. 在该位置按住左键拖动箭头，箭头指向实体车头方向后松开。发布话题为 `/initialpose`。
4. 节点使用该x/y/yaw与当前 `camera_init → base_link` 计算新的 `map → camera_init`。安装倾角和平移仍来自现场标定，不修改TF文件。
5. 等待约0.8 s让旧扫描/路径过期，再核对车身轮廓、实时扫描与已保存墙壁是否重合；不重合则保持禁用并重新标注。

检查：

```bash
rostopic echo -n 1 /fw_mini/localization_diagnostics
rostopic echo -n 1 /fw_mini/localization_ready
rosrun tf tf_echo map base_link
```

应出现 `localized_manual`、`data: True`，位置和车头方向与现场一致后再按第6节选目标。标注前全局路径保持无效、局部输出为零，不自动使能。

如果已经使能、正在运动或定位数据失效时重标起点，系统会停止并拒绝这次初始化；先停稳、禁用桥接，再重新标注。重新标注或定位失效会取消旧目标，不能自动恢复旧路线。FAST-LIO断流/原点跳变后，即使数据恢复也需要重新标注。

**这是手动初始位姿对齐，不是AMCL、ICP或自动回环重定位。** 系统不会从墙壁中自动纠正标注误差，之后也仍受FAST-LIO累计漂移影响；若需要长期自动纠偏，应另外引入匹配定位。

如果只是试感知，可以单独选择：

```bash
bash script/start_fw_mini_navigation.sh --perception-only --rviz
```

这个组合会运行感知、地图和全局路径预览，不启动CAN底盘、局部规划器或桥接。也可加 `--map-file` 预览已保存地图并检查手动起点。一次只运行一个一键监督进程；退出建图预览后，可通过上面的加载命令进入正式导航。

加载模式不会发布建图时的固定 `map → camera_init`。若旧发布者仍在运行，一键入口会拒绝叠加；先正常退出旧流程再重新启动。不要手动补一个恒等变换，也不要同时另启 `map_server` 发布相同地图话题。

## 6. RViz选择目标，先确认全局路线

车辆停稳、手柄退出接管后，桥接仍保持禁用。加载模式还须先完成第5.3节手动起点。先只选择一段约1～2 m、已观测且净距足够的路线。

1. RViz的 `Fixed Frame` 保持 `map`。
2. 使用工具栏 `2D Nav Goal`，在已扫出的自由区域点选目标。
3. 该工具的Topic应为 **`/neupan_goal`**。这是话题名，不是需要安装的RViz插件，也不是 `/neupan_goals`。
4. 等待 `Global A-star path` 出现，确认路线绕开障碍、没有穿未知区域，车头起步方向合理。

只读检查：

```bash
rostopic echo -n 1 /fw_mini/global_diagnostics
rostopic echo -n 1 /initial_path/header
rostopic info /initial_path
rostopic echo -n 1 /neupan_diagnostics
rostopic echo -n 1 /neupan_emergency_stop
```

全局诊断应为 `path_valid: True`、`path_points` 至少2，路径frame为 `map`；发布者应是 `/fw_mini_global_planner`。局部规划器配置的 `external_path_timeout` 为1.2 s，只接收有效全局路径，不再用直接目标绕过A*。

全局节点当前使用目标**位置x/y**，不把鼠标拖出的终点箭头方向当作必须满足的终点姿态。车辆沿路线调整车头，不能据此宣称已经实现任意终点朝向停靠。

没有路线时先检查目标是否位于未知/障碍格、是否太靠墙，以及从当前车头出发能否连接。全局净距至少0.45 m，局部停车阈值0.40 m；地图上看似有一条细缝，不等于当前车身和净距要求能通过。

路径规划中会先使旧路径失效，局部节点可能发布软件停车；等**新路径有效、软件停车为False、车辆停稳**后再使能。不要先使能，再反复选未知目标。

## 7. 检查底盘条件并使能导航

使能前再次核对：

```bash
rostopic echo -n 1 /ctrl_fb
rostopic echo -n 1 /io_fb
rostopic echo -n 1 /fw_mini/diagnostics
rosparam get /neupan_node/config_file
rosparam get /neupan_node/external_path_timeout
rosparam get /fw_mini_bridge/speed_limit
```

应使用导航YAML，路径超时1.2 s，桥接速度上限0.18；底盘反馈持续更新、档位6、物理急停未触发、未被手柄接管，车辆已停稳且现场可以行驶。

确认后执行，这条命令**会允许车辆开始导航**：

```bash
rosservice call /fw_mini_bridge/enable "data: true"
```

返回 `success: True` 后观察：

```bash
rostopic echo /fw_mini/applied_cmd_vel
# 观察后Ctrl+C，再看真实底盘速度：
rostopic echo /fw_mini/measured_cmd_vel
```

- `/neupan_cmd_vel`：局部规划器请求。
- `/fw_mini/applied_cmd_vel`：桥接限幅后实际发出的速度命令。
- `/fw_mini/measured_cmd_vel`：由 `/ctrl_fb` 转换的真实底盘反馈；角速度已从度/秒转为弧度/秒。
- `/ctrl_cmd`：原厂消息，档位6、X为前进m/s、Y为0、Z为度/秒。

当前执行反馈修复把命令历史与真实运动分开：短暂负速/小幅超调按有界瞬态处理，原始反馈仍记录，不再直接用它覆盖QP的命令jerk边界。持续反向、持续超速、失联等仍停车。`success: True` 只说明桥接允许执行，不等于底盘已经退出手动驻车或实际轮组已经运动，应结合发送命令、真实反馈和TF一起判断。

### 7.1 大角度重新定向和掉头

100°以内优先采用连续滚动转弯；需要更大角度重新定向时，保留制动、停稳、原地转向和恢复前进的阶段。实际是否进入该阶段还与当前车头和路径连接有关。

若诊断出现 `await_rotation_clearance`：

1. 确认车已停稳。
2. 现场检查车尾和完整车体旋转扫掠范围；前向雷达和全局地图不能替代这一步。
3. 桥接应处于已使能且健康的等待状态，然后调用：

```bash
rosservice call /fw_mini_bridge/allow_rotation "data: true"
```

许可最长20秒；平移、禁用、故障或超时会撤销。不要循环自动续期。当前角速度上限0.40 rad/s，接近180°的转向连同加减速可能超过一次许可时间；若超时停车，先重新检查并停稳，再按诊断恢复。不能把历史测试中的1.06 rad/s当作当前配置的转速。

## 8. 到达、下一目标、暂停和结束

到达检查：

```bash
rostopic echo -n 1 /neupan_arrive
rostopic echo -n 1 /fw_mini/measured_cmd_vel
```

应看到到达标志、命令归零、真实速度降为零，并用RViz/TF核对实际终点。

更新记录保留了一个尚未修正的现象：**原地转向后只剩约0.10 m的极短路径时，可能因末端索引和转向时base_link平移而提前判定到达**。首次整体验证不要用这种极短尾段来验收掉头角度或精准停靠；`arrive=True` 不能单独证明达到了设定位置/朝向精度。

需要取消或换目标时，先禁用，再取消当前全局目标：

```bash
rosservice call /fw_mini_bridge/enable "data: false"
rosservice call /fw_mini_bridge/allow_rotation "data: false"
rosservice call /fw_mini_global_planner/cancel "{}"
```

取消后旧路径失效，等待路径/软件停车提示是预期状态。下一次按第6～7节重新选目标、等待路线有效、确认停稳后手动使能；故障解除或重新出现路径都不会自动恢复桥接。

只暂停但保留目标时，单独调用 `enable=false` 即可。恢复前检查当前路线仍符合现场条件。

结束本次实验时，先禁用并取消目标，必要时先调用第5节地图保存服务，然后在**终端A按Ctrl+C**。脚本先禁用本次桥接，再关闭本次创建的节点并结束bag记录；复用的已有节点保持运行。使用PCD保存时等待FAST-LIO正常退出和写文件完成。

## 9. 记录在哪里，怎样核对这次真的跑了哪套参数

每次一键启动创建一个新目录：

```text
~/neupan_hardware_results/startup_年月日_时分秒_PID/
├── run.json                         # 全局模式、源码/环境、限速、启动/复用节点等
├── planner.yaml                     # 本次实际加载的局部配置快照
├── fw_mini_tf.launch                # 本次工控机现场TF快照
├── perception.yaml                  # 感知配置快照
├── fw_mini.bin                      # 本次DUNE模型
├── fw_mini_global_map.yaml           # 地图配置快照
├── fw_mini_global_planner.yaml       # 全局规划配置快照
├── fw_mini.bag                      # 默认录制，Ctrl+C正常结束后完整关闭
├── bridge/bridge_时间/commands.csv   # 发送命令、真实反馈、限幅与故障原因
└── 各模块启动日志
```

记录路径以终端A输出的本次目录为准，分析时优先用其中的 `planner.yaml` 和 `run.json`，不要只看后来又修改过的源YAML。`run.json` 中应有 `global_navigation: true`、`gear: 6`、`speed_limit: 0.18`。

地图另存在 `--map-2d-dir` / `--map-3d-dir` 指定的持久目录；`run.json` 记录两个目录、加载模式和所选YAML路径。

默认bag记录TF、扫描、路径、规划/桥接诊断、命令、底盘反馈、`/initialpose` 和定位状态等；**没有把原始Livox点云和IMU全部录入**。配对3D PCD由保存服务生成，不等于原始传感器rosbag；若需原始数据回放应另行录制。

本次验收至少记录：目标与到达位置、实际轨迹、最小障碍净距、规划平均/P95耗时、QP失败次数、实际速度及停车原因。区分规划命令和底盘反馈，避免把桥接发出了速度当作车已经完成运动。

## 10. 常见提示对应的检查方法

| 现象/提示 | 检查与处理 |
|---|---|
| 启动即报 `speed_limit ... <= planner maximum` | 新YAML最大线速0.18。使用当前一键入口；单独launch必须显式传0.18，见第11节。不要只把桥接上限改高。 |
| `Cannot load message class ... ctrl_cmd` | 当前终端未加载含底盘消息的环境。重新加载统一activate，并运行第3节Python导入检查。 |
| 雷达能ping通但等待点云超时 | 核对网络JSON中的设备/主机IP及 `/livox/lidar`、`/livox/imu`，不是只查ping。 |
| CAN绑定错误或无反馈 | 核对真正的 `peak_usb` 接口与500000 bit/s、底盘电源和接线；编号会变。 |
| 点云有、二维地图没有 | 看 `/fw_mini/map_diagnostics`；检查注册点云、TF时间戳、地面拟合。不要把所有未知格改成可通行。 |
| 加载地图后看不到车、无法规划 | 先用 `2D Pose Estimate` 标注位置和车头，检查 `/fw_mini/localization_ready`。 |
| 加载报配对文件/校验失败 | 确认二维YAML、PGM、session JSON与三维PCD来自同次保存，目录相对关系未变；旧版二维地图需重新导出。 |
| 加载时已有 `map → camera_init` | 先关闭旧建图/静态TF发布者，再启动加载模式；不要叠加第二份TF。 |
| 标注起点被拒绝 | 检查车辆停稳、桥接禁用、当前FAST-LIO数据有效，重新标注。 |
| 目标附近看起来空旷但A*无路 | 查看未知格、起步连接、0.45 m全局净距、地图边界和已积累的临时障碍。 |
| `waiting for a valid global path` | 还没选目标、正在重新规划、取消了目标，或路径失效；先看全局诊断。 |
| `emergency active`，使能失败 | 读 `/neupan_emergency_stop`、`/neupan_diagnostics`、`/fw_mini/diagnostics`、`/io_fb`，解除真实原因后再手动使能。 |
| `await_rotation_clearance` | 需要停稳并确认完整旋转空间后，按第7.1节授权。 |
| `stalled` / `may be blocked` | 是停滞提示，不是已经识别出前方障碍；一起看路线、motion_phase、发送/实测速度、桥接状态和QP状态。 |
| `min_distance` 接近/小于0.40并停车 | 当前所有方向的保留障碍都可触发，包括侧墙；以诊断为准，不只看正前方。 |
| 扫描/位姿/反馈超时后停车 | 恢复数据更新，确认新路径有效和车辆停稳后再手动使能，不关闭超时检测。 |
| 车尾方向不可走 | 当前只前进；后方目标需要调整车头后前进，不切到负线速倒车。 |

40 cm是基于当前TF、车身几何和DUNE的净距估计门限，不等同于已经测定的物理刹停距离。20 cm内近点移除也没有在本次流程中取消。

## 11. 分节点调试与重新编译

### 11.1 单独启动硬件规划/桥接时显式传参

**不与第3节一键流程同时执行。** 仅在已有正确感知、TF、全局地图/A*及唯一底盘驱动，且尚无NeuPAN/桥接时使用：

```bash
source ~/neupan_omni_hardware_build/activate.bash
roslaunch neupan_cpp_ros1 fw_mini_hardware.launch \
  config_file:="$(rospack find neupan_cpp_ros1)/config/fw_mini_dual_ackermann_navigation.yaml" \
  ctrl_gear:=6 speed_limit:=0.18 \
  external_path_timeout:=1.2 \
  map_frame:=map base_frame:=base_link
```

当前 `fw_mini_hardware.launch` 的裸launch默认 `speed_limit` 仍为0.30，与新YAML的0.18不匹配；上面的显式参数解决入口匹配问题。**本次文档没有修改launch默认数字。** 一键脚本已经传入0.18，因此推荐日常使用一键入口。

单独的 `fw_mini_global.launch` 只负责地图和A*，没有雷达、FAST-LIO、CAN或局部控制器；单独的 `neupan_cpp_ros1.launch` 也不是完整导航栈。原 `start_fw_mini.sh` 不加 `--global-navigation` 时没有全局A*，即使YAML参数相同，流程也与本说明不同。

### 11.2 什么情况下要重启或重新编译

- 只使用已经部署的版本：不需要再次编译，按第2～3节启动。
- 修改YAML：参数在启动时读取，需要正常退出相应节点后重新启动。改地图节点/FAST-LIO参数并重启会影响当前地图会话，应重新扫图。
- 修改C++核心或节点：重新编译，再启动新进程；旧进程不会因源文件或环境文件变化自动替换。

需要重新编译当前工控机源码时，先结束实车流程，再执行：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028
NEUPAN_JOBS=1 NEUPAN_DRIVER_WS="$HOME/work/mvp_ws" \
  bash neupan_cpp_ros1/tools/build_hardware.sh
source ~/neupan_omni_hardware_build/activate.bash
readlink -f "$(rospack find neupan_cpp_ros1)"
bash script/start_fw_mini_navigation.sh --check-only --no-rviz
```

构建会编译当前包并运行其核心测试，不启动实车。保留现场TF、FAST-LIO内部外参、雷达网络配置和 `models/fw_mini.bin`；不要整包覆盖成旧标定。

## 12. 现场最短操作顺序

1. 更新/构建本版后，在工控机运行导航入口的 `--check-only`。
2. 新扫图：运行默认导航入口；复用地图：加 `--map-file` 指向保存的二维YAML。
3. 终端B加载统一环境，确认桥接禁用、TF/扫描/底盘反馈正常。
4. 新扫图：不使能导航，用手柄缓慢扫图；加载地图：停车后用 `2D Pose Estimate` 标注起点和车头。
5. 建图模式调用 `/fastlio_grid_map/save_map` 同时保存二维/三维地图；加载模式等待 `localization_ready=True`。导航时保持终端A运行。
6. RViz在已观测自由区域选目标，确认 `/initial_path` 有效、软件停车解除。
7. 调用 `/fw_mini_bridge/enable`，观察路线、发送命令与真实反馈；需要原地转向时按第7.1节另行确认。
8. 到达后核对实际位置；下一目标重新检查，结束时禁用、取消目标并在终端A Ctrl+C。

控制参数与此前现场测试依据见[改动记录](CHANGES_20261126_20261204.md)；全局算法和历史隔离验证见[全局导航说明](FW_MINI_GLOBAL_NAVIGATION_CN.md)。新保存/加载功能更改地图节点、TF运行时发布方式和启动接口，不修改当前车速/加速度、停车阈值、DUNE权重或现场安装TF文件。


### 二维黑块的现场检查（2026-12-05更新）

RViz普通地图配色中，黑色对应障碍（100），未知通常为灰色（-1），空闲为浅色（0），实际观感受透明度影响。点云可见并不表示该处已被二维建图判为空闲。当前 `ground_z: auto` 随观测重拟合地面，连续地面端点可清除误占，实际车体矩形经过位置也会清理旧黑块。墙后未知区域不会被自动填空。

若实际地面大片变黑，请检查 `/fw_mini/map_diagnostics` 中的地面平面、`ground_updated` 和 `ground_points`，并对照原始三维返回；不要直接放大障碍高度门限来隐藏低障碍。详见[保存地图说明中的黑块修复](SAVED_MAP_NAVIGATION_CN.md)。
