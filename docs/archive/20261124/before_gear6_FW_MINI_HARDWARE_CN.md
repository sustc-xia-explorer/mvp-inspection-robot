# FW-mini V2 全向接口：完整硬件启动流程

适用：现有Ubuntu20.04/ROS Noetic工控机、MID360S、`~/work/ws_livox` 的FAST-LIO2、外置PEAK PCAN-USB、现有 `~/work/mvp_ws/src/FW-mini-ros`。PEAK接口曾为 `can2`，最近为 `can0`，应按 `peak_usb` 驱动识别。网络、驱动与V2参数沿用此前配置；雷达安装姿态以现场已标定的 `fw_mini_tf.launch` 为准。本次近距离点云修正不修改任何TF平移或旋转。

本次改用 `fw_mini_hardware_bridge.py` 接收车体系X/Y速度；旧 `fw_mini_bridge.py` 只保留diff归档兼容。默认规划文件为冻结的 **FW-OMNI-LIGHT-TURN-V2**，首次桥接合成速度上限0.05 m/s。桥接启动不自动使能运动。

## 0. 一键启动当前完整流程（2026-11-21）

入口为仓库根目录的 [script/start_fw_mini.sh](script/start_fw_mini.sh)，由同目录的 `fw_mini_bringup.py` 管理进程。它沿用V2参数、安装TF、雷达网络和FAST-LIO内部外参。2026-11-21起一键导航默认关闭FAST-LIO全量PCD积累，避免随运行时间持续增大内存；点云、定位、rosbag和桥接CSV仍正常输出。

本次新增C++近距点云节点，工控机更新旧版本后需要重新编译一次。先用**这份源码**编译：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028
NEUPAN_DRIVER_WS="$HOME/work/mvp_ws" bash neupan_cpp_ros1/tools/build_hardware.sh
```

随后在未加载ROS2的工控机终端执行，不需要逐个打开前述七个终端：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028
bash script/start_fw_mini.sh
```

脚本自行加载 `/opt/ros/noetic`、`~/work/ws_livox/devel/setup.bash`、底盘工作空间及 `~/neupan_omni_hardware_build/activate.bash`。默认使用 `neupan_cpp_ros1/config/profiles/ros1/fw_mini_omni_light_turn_v2.yaml` 和 `models/fw_mini.bin`，控制档为8，桥接合成速度上限为0.05 m/s。有 `DISPLAY` 时打开硬件RViz；SSH无图形显示时保留后台ROS节点并提示日志位置。

启动顺序及检查：

1. 检查源码/编译环境路径、ROS包、消息和权重，识别唯一的 `peak_usb` CAN接口。若 `rospack` 或编译环境指向另一份 `mvp-inspection-robot/neupan_cpp_ros1`/旧解压目录，会明确报错，避免运行错版本。
2. 复用当前ROS master，或在本机启动一个；拒绝使用 `/use_sim_time=true` 的仿真master。
3. 开始录bag，启动MID360S的CustomMsg和IMU，等到持续收数。
4. 从 `neupan_cpp_ros1/launch/fw_mini_tf.launch` 读取现场现有外参，检查静态TF，只补齐缺失项；不改数值，不叠加冲突发布者。
5. 启动 `fw_mini_livox_filter.launch`：有效原始点先转入base_link，剔除8m外点与车体自身回波；定位输入保留地面，避障分支按当帧拟合剔除地面，不做体素降采样或跨帧累积。
6. 通过 `fw_mini_fastlio.launch` 启动FAST-LIO，输入 `/livox/lidar_local`、盲区0.05m，默认关闭PCD缓存；等待body点云和map→base_link动态TF。此阶段保持小车静止。
7. 将 `/neupan/obstacle_cloud` 投影到 `/scan`，高度0.03～1.00m、距离0.02～8.00m、0.5°分桶取最近点。`--perception-only` 在此阶段完成，不配置CAN，不启动底盘、桥接或规划器。
8. 完整模式将PEAK接口设为500 kbit/s并启动底盘驱动，等待 `/ctrl_fb`、`/io_fb`。已正常运行的500 kbit/s接口不会重置。
9. 完整模式启动C++ NeuPAN和全向桥接，检查桥接禁用；规划器等待 `/neupan_goal` 或 `/initial_path`。

**原厂底盘驱动启动会使能驱动/转向电机；脚本不自动使能桥接运动，不发送测试脉冲，也不设置导航目标。** 保持遥控摇杆回中；启动就绪后按第7节在现场核对并设置短目标，再由操作者手动调用使能服务。

常用选项：

```bash
# 本地电脑也可预览：不加载ROS、不启动进程、不写文件
bash script/start_fw_mini.sh --dry-run

# 工控机上只读检查：不配置CAN、不启动节点
bash script/start_fw_mini.sh --check-only

# 本次近处障碍检查：只启动感知，完全不启动CAN底盘、桥接和规划器
bash script/start_fw_mini.sh --perception-only --rviz

# 明确选用当前PEAK的can0；无图形桌面时关闭RViz
bash script/start_fw_mini.sh --can-interface can0 --no-rviz

# 确实需要保存全量三维PCD时显式开启；先保留旧scans.pcd
# 现有interval=-1会累计所有帧到内存，长时间建图需另行分段保存
bash script/start_fw_mini.sh --save-pcd

# 仅准备感知/底盘和禁用的桥接，按6.1节做独立短脉冲检查
# 此时使用 /fw_mini/test_cmd，不启动NeuPAN规划器
bash script/start_fw_mini.sh --bridge-only

# 其他目录使用显式路径；其余默认值及选项见 --help
bash script/start_fw_mini.sh --activate "$HOME/neupan_omni_hardware_build/activate.bash" \
  --livox-ws "$HOME/work/ws_livox" --driver-ws "$HOME/work/mvp_ws"
```

同机存在多块PEAK时必须用 `--can-interface` 指明接底盘的接口。已有且通过检查的雷达、FAST-LIO、静态TF、扫描转换和底盘驱动会复用；已有FAST-LIO的PCD保存模式必须与本次要求一致，否则在启动底盘前退出并要求先停止旧FAST-LIO。已有规划器、桥接或其他 `/ctrl_cmd` 命令发布者会使本次启动退出。不要同时使用第3～6节的手动命令再重复启动同名节点。

运行期间保留这个前台终端。按 **Ctrl+C** 会先请求禁用本次桥接，再依次关闭本次控制/驱动、感知、记录与自建master；启动失败或输入数据中断时也会执行清理。脚本只关闭自己启动的进程，复用的节点及CAN接口设置保留。桥接退出发送零速，停止脚本不会切断底盘电机供电。

每次运行保存到：

```text
~/neupan_hardware_results/startup_年月日_时分秒_PID/
├── startup.log              # 流程、检查及失败位置
├── run.json                 # 实际源码/环境/CAN、版本及参数和模型的SHA256
├── planner.yaml             # 本次V2配置快照
├── fw_mini.bin              # 本次模型快照
├── perception.yaml          # 近距过滤、地面、自车轮廓参数快照
├── fw_mini_tf.launch        # 当前现场TF快照；run.json记录SHA256
├── livox.log / cloud_filter.log / fastlio.log / static_tf.log / scan.log
├── driver.log / hardware.log / record.log / master.log
├── fw_mini.bag              # 默认录第7节的话题，不含原始三维点云
└── bridge/bridge_时间/      # commands.csv、run.json、planner.yaml
```

复用或未启用的组件不会生成对应进程日志；bag正常结束后从 `.bag.active` 收尾为 `.bag`。可用 `--no-record` 关闭bag记录，桥接CSV仍保存。默认每阶段等待45s，可用 `--timeout 90` 适当延长静止初始化等待。

脚本的离线测试为 `python3 -m unittest discover -s script/test -p 'test_*.py'`；私有ROS1通信测试为 `python3 script/test/transport_check.py --output /tmp/fw_bringup_check_$(date +%s)`。后者自行使用独立的127.0.0.1 master，只模拟传感器/反馈和零速话题，不启动CAN或车辆桥接。通过脚本测试只说明启动管理及接口检查正常，实车负Y蛇形/轮组响应问题仍需按后文采样验证。

2026-11-19已在工控机 `~/work/neupan_fw_mini_hardware_update_20261028` 完成完整真实启动与Ctrl+C退出测试，脚本位于该项目的 `script/`，参见 [工控机实测记录](script/IPC_TEST_20261119_CN.md)。该目录中直接执行 `bash script/start_fw_mini.sh`，不用改回本地开发目录。此次全程未使能运动。

### 0.1 近距修正前的全套启动占用记录（2026-11-21）

以下为本次8m原始点云分支加入前的历史负载，不能作为新分支的实测值。新结果见第4节。

在本工控机（8逻辑CPU、约15.3 GiB内存）用一键脚本完整启动雷达、FAST-LIO、TF、二维扫描、PEAK底盘驱动、ROS1 C++ NeuPAN、全向桥接、RViz及rosbag。桥接保持禁用，不发送实车目标，也不调用运动使能。最终配置分别测30秒待机、30秒叠加10 Hz独立C++规划计算：

| 指标 | 全套待机 | 全套＋独立规划计算 |
| --- | ---: | ---: |
| 整机CPU平均 / 1秒采样峰值 | 11.4% / 15.6% | **15.7% / 19.6%** |
| 整机最低可用内存 | 约12.1 GiB | 约12.1 GiB |
| FAST-LIO进程平均常驻内存 | 176.5 MiB | **176.6 MiB** |
| 三维点云平均单帧点数 | 约9750 | 约9750 |
| 点云 / 二维扫描频率 | 约10 Hz / 10 Hz | 约10 Hz / 10 Hz |
| 二维扫描平均 / P95接收时差 | 28.0 / 32.5 ms | 23.3 / 27.0 ms |
| 独立内核平均 / P95 / 最大规划耗时 | — | **35.8 / 38.8 / 47.3 ms** |
| 内核求解通过 / 超过100 ms次数 | — | **300/300 / 0** |

整机CPU按8逻辑CPU总量计算；进程CPU若采用100%=1核口径，不能直接与整机百分比相加。接收时差包括传输与处理，不是纯算法耗时。独立计算使用相同V2配置、固定真实位姿与实时扫描，输出只写入管道并丢弃；实车ROS规划器始终等待目标，因此这个结果是短时静止负载检查，不是实车运动导航或绕障验收。

最终保留三倍点云密度（`point_filter_num=1`，两个体素均为0.2 m），通过以下三项调整降低额外开销：

1. 一键导航默认关闭全帧PCD缓存。原先开启缓存时，FAST-LIO内存每30秒增加约134 MiB；关闭后最后30秒仅增长约0.33 MiB。在线地图、发布点云与rosbag/CSV仍保留。
2. [FAST-LIO薄启动文件](neupan_cpp_ros1/launch/fw_mini_fastlio.launch) 当时给FAST-LIO设置 `OMP_WAIT_POLICY=PASSIVE`、`GOMP_SPINCOUNT=0`，使OpenMP工作线程在等待时休眠；不减少点数或修改并行算法。
3. 启动监测器改为用 `rospy.AnyMsg` 接收雷达原始消息，只检查到达频率及 `livox_ros_driver2/CustomMsg` 类型，不逐点生成Python对象。FAST-LIO仍正常解析完整点云。叠加计算时，监测器由约0.62核降至0.05核，消息类型不匹配、超时及断流检查保留；私有ROS1通信测试已通过。

18项离线脚本测试通过。最终实测中 `/ctrl_cmd` 与底盘反馈速度全程为零，桥接从未使能。测试后已关闭本次全部节点，原3.87 GB的 `PCD/scans.pcd` 保留并核对inode、大小和修改时间未变。[汇总证据](script/test/results/full_stack_load_20261121.json) 保留各轮参数、节点占用、频率和零速检查；原始日志在工控机 `~/work/neupan_full_stack_load_20261121/`，本地在 `~/work/neupan_full_stack_load_20261121/results/`。这些短时数据不代表长时间移动建图的内存上限。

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

以上压缩包名为早期发布包示例，本次SSH已直接更新并编译现有目录；重新解压旧包会回退近距修正。同步本次代码时保留现场 `launch/fw_mini_tf.launch` 和 `config/calibration/`，不能用本地历史安装TF覆盖现场标定。使用Git源码时把 `cd` 换成实际 `neupan_cpp_ros1` 目录。构建/工作空间仍为 `~/neupan_omni_hardware_build`、`~/neupan_omni_hardware_ws`，旧仿真空间保留。

`build_hardware.sh` 使用现有底盘工作空间和 `~/work/ws_livox` 的Livox消息头文件，同时编译 `livox_local_filter_node`。仿真构建默认关闭该硬件节点；实机请使用 `build_hardware.sh`。该入口也解决能看到话题却无法加载 `yhs_can_msgs` 的问题。依赖沿用 `~/.local/neupan-noetic` 或 `/usr/local`；更新包也包含固定版本依赖源码。不升级Eigen/PCL、FAST-LIO或Livox SDK。若下层 `devel/setup.bash` 不存在，应先在原工作空间编译 `yhs_can_msgs/yhs_can_control`；本车之前已通过CAN反馈检查时通常可直接使用。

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

本车已确认底盘线连接在PEAK上，最近接口为 `can0`，此前为 `can2`；不按编号推断适配器。重新插拔后先检查映射：

```bash
ip -br link
ls -l /sys/class/net/can*/device/driver
```

应是 `peak_usb`。在底盘驱动未运行时按顺序配置：

```bash
sudo ip link set can0 down
sudo ip link set can0 type can bitrate 500000
sudo ip link set can0 up
ip -details -statistics link show can0
timeout 5s candump can0
```

应能收到 `18C4D1EF` 等反馈。沿用500 kbit/s；不再对Innodisk接口运行PEAK位时序命令。此前的完整排查已放入 [归档](docs/archive/20261028/README.md)。

**终端0：** 同一master已运行则沿用，否则：

```bash
source /opt/ros/noetic/setup.bash
roscore
```

本流程不加载ROS2或仿真 `/clock`。确认 `rosparam get /use_sim_time` 为false或该参数未设置。

## 3. MID360S、近距点云与FAST-LIO2

推荐直接使用第0节的一键启动。以下仅供拆分排查，不能和一键脚本重复启动同名节点。

现有接收IP为192.168.1.125、雷达IP为192.168.1.188；通信正常时不改网络。先启动雷达：

```bash
source /opt/ros/noetic/setup.bash
source ~/work/ws_livox/devel/setup.bash
roslaunch livox_ros_driver2 msg_MID360s.launch \
  xfer_format:=1 multi_topic:=0 publish_freq:=10.0
```

原始 `/livox/lidar` 必须为 `livox_ros_driver2/CustomMsg`，IMU为 `/livox/imu`。另开终端加载本次环境，按顺序启动下列三项，每项保持运行：

```bash
source ~/neupan_omni_hardware_build/activate.bash
source ~/work/ws_livox/devel/setup.bash
source ~/neupan_omni_hardware_build/activate.bash

# 先发布已有安装TF；不复制旧文档中的数字覆盖现场值
roslaunch neupan_cpp_ros1 fw_mini_tf.launch

# 另一终端：原始点云转换、自车剔除、8m裁剪和避障地面剔除
roslaunch neupan_cpp_ros1 fw_mini_livox_filter.launch

# 再一终端：静止初始化；使用裁剪后的CustomMsg，保留地面定位特征
roslaunch neupan_cpp_ros1 fw_mini_fastlio.launch
```

各终端均需加载同一套环境；一键脚本已负责正确组合传感器、底盘、NeuPAN的overlay，避免后source的工作空间覆盖前面的包路径。

数据分为两条：

```text
/livox/lidar（原始CustomMsg）
  → 有效性/标签检查、传感器最小0.05m、现有TF、自车剔除、base_link三维8m裁剪
    ├─ /livox/lidar_local（仍为原始雷达坐标，保留每点时间、地面）→ FAST-LIO定位
    └─ 当帧近水平地面拟合/剔除 → /neupan/obstacle_cloud（base_link）→ /scan避障
```

避障不再依赖FAST-LIO的 `/cloud_registered_body`，因此不会先经过旧0.5m盲区或定位匹配体素。局部点云保持当帧有效障碍点，不进行体素降采样或跨帧累计。标签策略仍与现有FAST-LIO一致（组0/1），未放宽为接收所有噪点。

FAST-LIO仍负责IMU融合、去畸变和在线定位/建图；其内部 `extrinsic_R=I`、`extrinsic_T=[-0.011,-0.02329,0.04412]` 不变。过滤节点核对这组内部标定后，再使用现有body→base_link做完整三维变换，没有新增TF边或改写坐标。局部避障分支直接使用原始当帧点，未做FAST-LIO去畸变；当前验证为静止感知，移动时的扫描畸变需另行验证。

`fw_mini_fastlio.launch` 仍包含官方 `mapping_mid360.launch`，在启动时覆盖输入为 `/livox/lidar_local`、盲区为0.05m、匹配检测范围为8m、PCD缓存默认false。真正的8m裁剪在前置C++节点完成；单改 `mapping/det_range` 不能替代点云裁剪。原始FAST-LIO配置文件未因本次修改而重写，直接运行旧 `roslaunch fast_lio mapping_mid360.launch` 仍可能使用0.5m盲区，不等同于当前流程。

此前已验证的密度设置继续保留：`point_filter_num=1`、`filter_size_surf=0.2`、`filter_size_map=0.2`、`dense_publish_en=true`。保留两个0.2m体素用于定位匹配，避免增加i5负载；局部避障在这两个体素之前分出，不受它们降采样影响。OpenMP继续使用 `OMP_WAIT_POLICY=PASSIVE`、`GOMP_SPINCOUNT=0`，PCD保存仅通过 `--save-pcd` 显式开启。关闭缓存不影响在线地图，默认退出不会覆盖原 `PCD/scans.pcd`。

检查实际输入与输出：

```bash
rosparam get /common/lid_topic       # /livox/lidar_local
rosparam get /preprocess/blind       # 0.05
rostopic hz /neupan/obstacle_cloud
rostopic hz /cloud_registered_body
rosrun tf tf_echo camera_init body
```

首次局部避障不要求预先扫描并保存完整PCD；当前流程是在线里程计/建图，不会自动加载旧PCD重定位。实机入口没有全局A*，需由目标/外部路径提供参考。

## 4. 保持现场TF、保留近距障碍并转换二维扫描（2026-11-21）

`base_link` 定义为车体轮廓中心在地面的投影，X前、Y左、Z上。**本次修改保持工控机原有 `fw_mini_tf.launch` 内容逐字不变。** 现场雷达已再次调整姿态，早先近水平约1°的标定记录只是历史记录，不能复制该记录或本地旧TF覆盖工控机当前标定。一键脚本从实际运行源码的launch读取并校验安装外参，TF树仍为 `map → camera_init → body → base_link`。

近距丢点原因为两个不同圆心的0.5m软件阈值：FAST-LIO从雷达光学原点剔除，旧扫描转换从base_link原点剔除；旧0.10m高度下限还会遗漏低矮物体。雷达原始能看到的点，经过这些阈值后未必进入规划器。

参数集中在 [fw_mini_perception.yaml](neupan_cpp_ros1/config/fw_mini_perception.yaml) 和 [livox_scan.launch](neupan_cpp_ros1/launch/livox_scan.launch)：

| 项目 | 本次设置 | 含义 |
| --- | --- | --- |
| 原始最小距离 | 0.05m，雷达原点 | 拒绝零返回等近原点无效数据，不是硬件探测距离保证 |
| 最远距离 | 8m，base_link三维半径 | 超出范围的点不进入局部避障或FAST-LIO输入 |
| 自车过滤 | X±0.2475、Y±0.18、Z 0.02～1.00m | 精确车身XY范围，不向外膨胀近障碍盲区；覆盖车载支架/电脑 |
| 地面拟合 | 半径3m、Z −0.12～0.12m、最大坡度10° | 仅在当帧有足够点数及面积支撑时拟合近水平平面 |
| 地面剔除厚度 | 平面上下各1.8cm | 只作用于避障分支，保留高出地面4cm的合成小障碍顶面 |
| 扫描高度 | base_link的Z 0.03～1.00m | 地面剔除后再做高度筛选，低于3cm的物体不在本轮保证范围 |
| 扫描距离 | 0.02～8m，base_link二维半径 | C++ NeuPAN接收范围同步为0.02～8m |
| 扫描角度 | 0.5°分桶 | 每个方向取最近有效点，三维点云本身不降采样 |

现场地面在当前TF下约为Z=5cm。仅把高度门限降为3cm会误把地面当障碍，因此新增受限平面拟合；不通过修改TF或平移点云把地面归零。拟合失败时保留点并给出诊断，避免因缺乏地面证据而删除障碍。该方法面向当前室内平地，不代表已验证斜坡、台阶或坑洞。

手动启动扫描转换：

```bash
source ~/neupan_omni_hardware_build/activate.bash
roslaunch neupan_cpp_ros1 livox_scan.launch \
  cloud_topic:=/neupan/obstacle_cloud target_frame:=base_link \
  min_height:=0.03 max_height:=1.00
```

RViz主点云改为 `/neupan/obstacle_cloud`，同时显示 `/scan` 和 `/neupan/footprint` 车身矩形。点云Decay Time=0.2s只改善显示连续性，规划器使用当帧数据，不将历史障碍持续叠加。未设置目标、未运行规划器时，感知模式也能显示车体位置。

只读检查：

```bash
rostopic echo -n 1 /scan/header
rostopic hz /scan
rostopic echo -n 1 /neupan/livox_filter_diagnostics
rosrun tf tf_echo map base_link
```

`/scan` 必须为base_link且持续更新。诊断记录原始点数、定位输入点数、障碍点数、近距/远距/自车/地面剔除数量及地面拟合结果。传感器原点与车头前沿不是同一点，不能把scan的range直接当作“距离车头”。

独立通信回归使用编译后的过滤节点、真实扫描转换和C++规划器，运行在私有master，不连接CAN：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028/neupan_cpp_ros1
python3 test/near_obstacle_pipeline_test.py \
  --output "$HOME/neupan_hardware_results/near_pipeline_$(date +%Y%m%d_%H%M%S)"
```

最终现场检查为20秒、点云与扫描各201帧，均约10Hz，近障碍201/201帧持续检出。车前近区域每帧118～191个障碍点、26～40个扫描角度；最近点按当前TF估算距车头约11.4～16.2cm。地面拟合全部成功，过滤＋地面节点CPU约3.3%单核、常驻内存约13.7MiB；FAST-LIO约46.5%单核。私有完整链路验证了10cm合成近障碍、地面以上4cm小物体和地面/8m/自车剔除，20项离线启动测试通过。

图表与原始口径见 [近距感知结果](neupan_cpp_ros1/test/results/near_obstacle_20261121/README.md)。本次只检查静止感知与私有master规划输入，没有启动实车底盘、桥接或运动使能；结果不等于移动绕障/新双阿克曼模型验收。

## 5. 启动现有底盘驱动，读取真实横移档位

**终端5：** 遥控器先保持遥控控制、摇杆回中。注意原驱动启动就会按原配置发送四驱动/四转向电机使能，不是只读接收节点。

```bash
source ~/neupan_omni_hardware_build/activate.bash
roslaunch neupan_cpp_ros1 fw_mini_driver.launch can_interface:=can0
```

这个薄启动文件加载原厂YAML，显式选择已经核实的PEAK接口（以上示例为can0）并保持 `tfUsed=false`，不修改原厂参数文件。不要再同时启动第二份 `yhs_can_control.launch`。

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

它只订阅20个反馈，不发送命令，输出稳定的 `ctrl_fb_gear`。**实车已确认横移档为8，X向前、Y向左。** 当前使用8，同时核对反馈档位也为8；遥控模式编号不直接等同CAN档号。若读数跳变或不是预期横移模式，先核对控制模式。

## 6. 先启动全向桥接，保持禁用并核对方向

**终端6：** 使用已核实的8档，桥接启动仍保持禁用：

```bash
source ~/neupan_omni_hardware_build/activate.bash
roslaunch neupan_cpp_ros1 fw_mini_hardware.launch \
  ctrl_gear:=8 speed_limit:=0.05 \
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
  ctrl_gear:=8 speed_limit:=0.05 use_rviz:=true
```

新进程仍默认禁用，命令源回到 `/neupan_cmd_vel`。随后按第7节设目标、记录和使能。

### 6.3 在RViz找到当前车辆位置

车辆位置由 `map → base_link` 的TF确定，与是否设置导航目标或使能运动无关。先在检查终端确认：

```bash
source ~/neupan_omni_hardware_build/activate.bash
rosrun tf tf_echo map base_link
```

`Translation` 的前两项是车辆在map中的X/Y坐标，RPY的yaw是车头方向。若报TF不连通，回到第4节核对静态TF及FAST-LIO；不要靠设置目标寻找车辆。

RViz的 `Global Options → Fixed Frame` 保持 `map`；在 `Views → Current View` 将 `Target Frame` 设为 `base_link`，X/Y视角偏移设为0，用滚轮放大，或将Scale设为120。当前硬件显示配置已默认跟随base_link，并启用 `FW-mini body axes`：原点为车体原点，红色X向前、绿色Y向左、蓝色Z向上。俯视时蓝轴可能只显示为一个点。

旧压缩包也可在RViz点击 `Add → Axes`，将 `Reference Frame` 设为 `base_link`、Length设为0.7、Radius设为0.025，立即显示车辆位置，不需要重新编译。当前还增加独立感知矩形 `/neupan/footprint`，无须规划器即可显示0.495×0.360m车身；规划器的 `/robot_marker` 继续保留。2026-11-11修正前，矩形只在规划器运行后发布，未设置目标时可能没有矩形；更新并重新编译后，只要有有效TF就会显示，TF失效后标记自动过期。

先确认轴原点和车头方向，再设置短目标；查看位置不需要使能桥接。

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
  /neupan_emergency_stop /fw_mini/bridge_enabled \
  /lf_wheel_fb /lr_wheel_fb /rf_wheel_fb /rr_wheel_fb \
  /steering_motor_current_fb /drive_motor_current_fb /error_fb \
  /fw_mini/applied_cmd_vel /fw_mini/measured_cmd_vel /fw_mini/diagnostics
```

不默认录原始三维点云，避免明显增加工控机磁盘和CPU负担。摇杆回中，将SWA切到此前手册的指令控制位置，确认 `/io_fb` 的 `io_fb_joypad_ctrl=false`、`io_fb_estop=false`，反馈档位与所选值一致。

在检查终端调用：

```bash
rosservice call /fw_mini_bridge/enable "data: true"
```

返回成功后还需收到使能后的新指令才会运动。若返回 `manual_control_active`、`gear_mismatch`、`chassis_feedback_stale_or_invalid`、`io_feedback_stale`、`multiple_command_publishers` 或 `emergency active`，按该原因处理，不关闭反馈检查绕过它。

首轮依次验证前后、左右、斜移、到达停车；观察实测X/Y正负、轮组是否及时转向、车身yaw及FAST-LIO位姿是否符合实际。默认0.05m/s是合成速度上限；不要求急角恒速，也不能将指令变化率当成实测加速度。

### 7.1 空走廊中的低速告警如何判断

旧版 `stalled for 3.0 s ... path may be blocked` 只是根据规划器命令的合成速度不超过0.02m/s、尚未到达且持续超过3s触发，不代表已经判断走廊被障碍物堵住；也没有根据实际位移判定车辆卡住。2026-11-11起提示改为 `low planner command ... check planner diagnostics and actuator feedback`，同时在诊断中给出告警门限，控制逻辑和V2参数不变。

保持当前运行状态，用只读命令核对：

```bash
source ~/neupan_omni_hardware_build/activate.bash
rostopic echo -n 1 /neupan_diagnostics
rostopic echo -n 1 /fw_mini/diagnostics
```

- 桥接 `enabled=false`：先读桥接的原因，例如默认禁用、手柄接管、档位不匹配、急停或反馈过期。禁用桥接仍会回传零执行命令，使V2下一周期的首步变化量限制为0.2m/s²×至多0.1s，即至多约0.02m/s，因此空场景也可能触发低速告警；不能仅凭该告警认定有障碍。
- `solved=false` 或 `consecutive_unsolved` 持续增加：检查求解器状态，当前输出可能是制动命令。有参考路径线不等于优化器已求得可执行动作。
- `emergency_stop=true` 且 `min_distance` 低于0.08m：检查规划器实际接收的二维障碍点及坐标投影，不直接调小碰撞阈值。
- 桥接已使能、求解正常且未触发近障停车，仍长期低速时，再结合参考路径和扫描数据分析局部优化停滞。

桥接的 `message=emergency_stop` 也可能是历史急停留下的禁用原因：规划器启动时等待TF、扫描或路径会发送软件停车，后续条件恢复不会自动恢复桥接使能。旧版可只读检查 `rostopic echo -n 1 /neupan_emergency_stop` 和 `rostopic echo -n 1 /io_fb/io_fb_estop`；两者都为false才表示这两路当前没有急停。新版桥接诊断额外列出 `emergency_active`、`software_estop`、`chassis_estop` 和 `feedback_problem`，区分当前输入与历史禁用原因。解除根因后仍按第7节显式使能，不通过手动发布false覆盖规划器的停车信号。

`cmd_v/cmd_vy` 是车体坐标速度，负Y表示向车身右侧。如果目标本应在实体车头正前方，先确认 `base_link` 红色X轴指向实体车头；世界坐标的正X不一定是车前。驱动X前/Y左验证通过，不能替代TF朝向核对。

RViz中的三维 `/cloud_registered` 显示清楚，不代表二维 `/scan` 一定正确。可暂时只显示 `Local obstacle cloud (8m)`、`Obstacle scan`、车体和参考路径，查看车前是否有投影后的扫描点；必要时核对 `rosparam get /neupan_cloud_to_scan` 与 `rosrun tf tf_echo map base_link`。本流程只读检查，不会使能运动。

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

### 8.1 固定车身朝向下蛇形横移或舵机反复调整

先禁用桥接暂停运动，保留本次 `~/neupan_hardware_results/bridge_时间/` 中的 `commands.csv`、`run.json`、`planner.yaml` 及已录制的bag。手动禁用会把当前状态原因改为 `operator_disable`，此前自动停车的原因仍在CSV的状态变更记录中，不应仅用手动停车后的单帧诊断推断此前故障。

本车已确认8为横移档、X前/Y左；车身朝向固定不代表轮组转角固定。向右横移对应负Y，前后蛇形要检查X补偿是否反复变号。需比较规划目标、桥接命令、底盘速度反馈与FAST-LIO位姿；单帧 `tracking` 只能说明该时刻控制链放行。桥接一直发配置的8档，不会在终点自动改发1档；是否真正进入驻车档，以故障发生时 `ctrl_fb_gear=1` 为准。

可在不运行ROS、无需连接CAN的情况下分析已经保存的日志：

```bash
cd "$(rospack find neupan_cpp_ros1)"
python3 tools/analyze_hardware_run.py \
  "$HOME/neupan_hardware_results/bridge_20261111_213013" \
  --output "$HOME/neupan_hardware_results/motion_analysis.json"
```

把示例目录换成本次问题对应的记录。工具仅用Python3标准库，单独复制到工控机也能执行；`--latest "$HOME/neupan_hardware_results"` 可选择最新记录，但应确认没有选到重启后未运动的空记录。报告保留禁用/档位变更、正负Y请求各自的命令与反馈误差、X/Y变号、近零速度量化和末段速度统计，不把速度向量反向直接认定为轮组转角跳变。

当前仿真是理想全向运动学，没有转向电机延迟、轮胎低速死区或底盘转角解算。首次接口的0.05m/s下游限速与原V2的0.15m/s参考速度也不同；必须结合日志检查执行失配，不能把仿真通过当作实车已稳定。终点既有距离门限，也有路径索引门限，进入0.1m范围不一定立即报告到达。出现方向相关蛇形时，不先通过放宽碰撞阈值或反复使能来试探。

### 8.2 核对低速影响：先做固定方向，再回接NeuPAN

原V2参考速度为0.15m/s，最大速度为0.18m/s；0.05m/s是桥接额外的合成速度上限。它不会同步改写规划器的参考速度和预测速度边界。DUNE权重描述几何距离，不规定底盘最低可用速度；改变控制速度不需要因此重训DUNE。低速可能放大转向对齐时间、摩擦死区及横向修正相对角度，但相同0.05m/s限速下正Y较正常、负Y严重失配，也提示需要核对方向相关执行问题，不能单靠提高限速下结论。

先禁用并结束当前 `fw_mini_hardware.launch`，保留CAN驱动及感知记录。再仅启动桥接，输入改为专用测试话题：

```bash
source ~/neupan_omni_hardware_build/activate.bash
roslaunch neupan_cpp_ros1 fw_mini_hardware.launch \
  ctrl_gear:=8 speed_limit:=0.05 \
  start_planner:=false command_topic:=/fw_mini/test_cmd
```

这时不要点RViz目标。固定方向测试不经过NeuPAN规划器。另开终端按第7节记录bag，尤其保留 `/ctrl_cmd`、`/ctrl_fb`、四轮轮速、`/steering_motor_current_fb`、`/error_fb`、TF与`/Odometry`。实测反馈不等于独立位姿测量，需同时观察实际车辆和FAST-LIO。

新版测试工具增加了 `--settle` 和显式 `--max-test-speed`。默认0.03m/s及原来的短脉冲限制保留；在当前0.8rad/s方向变化率下，从前向转为纯横移可接近2s，所以正式速度比较使用3s稳定等待，再观察2s。**等待期间已经在发送运动命令**，每次总共发送5s目标速度，之后发零并禁用；不是静止等待轮组对齐。

工具可单独放在 `~/work/neupan_speed_check_20261111/` 使用，先逐次比较左右0.03m/s，每次观察并确认结束，再执行下一条：

```bash
python3 ~/work/neupan_speed_check_20261111/probe_fw_translation.py \
  --vy 0.03 --settle 3 --seconds 2
```

```bash
python3 ~/work/neupan_speed_check_20261111/probe_fw_translation.py \
  --vy -0.03 --settle 3 --seconds 2
```

无持续追转、异常方向或故障时，再对照正负0.05m/s：保持同一桥接限速，把 `--vy` 换成 `0.05` 或 `-0.05`，并增加 `--max-test-speed 0.05`。每条命令独立使能并自动禁用；不要写成无人观察的自动往复循环。工具默认上限没有悄悄提高，旧版工具不支持这两个新参数。

若固定命令下仍出现负Y舵机反复追转或反馈长期为零，应结束本轮，检查转向执行/故障并向厂商确认8档最低稳定横移速度与正反向转向策略。若只表现为低速跟随较差且无追转、过流等异常，在现场确认允许的条件下，才考虑0.08、0.10m/s的短时对照；桥接需重启为 `speed_limit:=0.10`，工具需显式指定 `--max-test-speed 0.10`。本工具最高允许0.10m/s，不把原V2的0.18m/s作为当前故障状态下的起始测试值。

结果判读：固定左右指令都稳定、仅NeuPAN闭环蛇形，优先检查定位/参考和规划-执行闭环；固定负Y仍显著异常，优先核对底盘执行及反馈；同方向随速度增加明显改善才支持低速死区假设，但仍需与转向角/故障记录核对。也可用手柄在相近实际速度下作辅助对照，不能把手柄档位当成精确速度标定。

回接NeuPAN时，应使用独立硬件测试配置，使参考速度不超过桥接可执行速度，并同步规划器最大速度；例如0.05m/s执行上限对应参考0.04m/s、规划最大0.05m/s，而不是只在最后裁掉速度。冻结V2保留作对照，终点索引门限及到达行为另行验证，不能据此宣布实车已稳定。

## 9. 本次保留与新增

雷达IP、内部雷达—IMU外参、两条现场静态TF、PEAK的500k波特率、底盘电机使能配置、DUNE权重与V2规划YAML保留。本次新增原始点云近距过滤、8m裁剪、仅避障分支地面剔除及 `--perception-only`；旧0.5m盲区和扫描高度下限已由第3～4节设置取代。全向桥接和反馈健康检查沿用此前版本。历史硬件接口证据在 `neupan_cpp_ros1/test/results/hardware_interface_20261028/`，本次近距证据在 `neupan_cpp_ros1/test/results/near_obstacle_20261121/`。

旧diff硬件流程及所有历史报告见 [归档索引](docs/archive/20261028/README.md)，不要按归档中的gear6/diff示例执行本轮全向测试。
