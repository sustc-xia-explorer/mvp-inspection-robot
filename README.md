# FW-mini 室内导航 · NeuPAN C++

面向四轮转向移动机器人的 ROS 1 导航系统。项目将 NeuPAN 局部规划器部署在工控机 CPU 上，新增 **双阿克曼（Dual Ackermann）运动模型**，用同一套车体几何约束连接全局选路、局部避障和底盘反馈。

**FW-mini 2861 R64 室内导航与避障实车验证已通过。** 采用 6 档双阿克曼四轮转向，在实车上验证了静态绕障、行人横穿、对向避让和到达停车。[实车配置](neupan_cpp_ros1/config/fw_mini_2861_field.yaml) · [直接避障](script/start_fw_mini_2861_direct.sh) · [预建图导航](script/start_fw_mini_2861_map.sh)

## 实车演示

以下为早期实车测试录像。可查阅 [V7 室内配置](neupan_cpp_ros1/config/profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v7.yaml)。

<table>
  <tr>
    <th align="center">静态绕障 · 办公椅与箱体</th>
    <th align="center">动态避障 · 行人横穿</th>
  </tr>
  <tr>
    <td align="center"><a href="docs/media/fw-mini-static.mp4"><img src="docs/media/fw-mini-static.gif" alt="FW-mini 沿办公椅和箱体侧方通行" width="256"></a></td>
    <td align="center"><a href="docs/media/fw-mini-dynamic.mp4"><img src="docs/media/fw-mini-dynamic.gif" alt="行人横穿时 FW-mini 调整行驶方向，随后继续前进" width="256"></a></td>
  </tr>
  <tr>
    <td align="center"><a href="docs/media/fw-mini-static.mp4">▶ 播放静态合辑 · 01:00</a></td>
    <td align="center"><a href="docs/media/fw-mini-dynamic.mp4">▶ 播放行人避让 · 00:47</a></td>
  </tr>
</table>

动图为 2.5 倍速预览。点击画面查看原速、无声的实车视频，也可下载 [静态合辑](https://github.com/sustc-xia-explorer/mvp-inspection-robot/raw/refs/heads/main/docs/media/fw-mini-static.mp4) 或 [动态演示](https://github.com/sustc-xia-explorer/mvp-inspection-robot/raw/refs/heads/main/docs/media/fw-mini-dynamic.mp4)。

## 项目亮点

- **C++17 规划核心。** Eigen 执行 DUNE 网络推理，PAN 交替更新障碍约束和预测轨迹，NRMP 通过 OSQP 求解控制量。仓库提供 [FW-mini 权重](neupan_cpp_ros1/models/fw_mini.bin)，规划运行时无需 PyTorch 或 CVXPY。[核心入口](neupan_cpp_ros1/core/include/neupan/neupan_planner.hpp)
- **双阿克曼四轮转向。** 前后轴对称反向转向。规划器同时约束前进方向、滚动曲率和轮速，普通弯道连续转弯。当前禁用原地旋转。需要大角度重定向时，查找前进转弯路径，无可用路径则停车等待。[优化约束](neupan_cpp_ros1/core/src/nrmp.cpp) · [底盘接口](neupan_cpp_ros1/scripts/dual_ackermann_hardware.py)
- **从激光点到避障动作。** 系统按扫描时间匹配 TF，在地图坐标系确认障碍点并根据连续观测估计运动。对横穿目标预测短期占用，对持续挡路目标搜索绕行路径，通道清空后重新接回参考路线。[运动预测](neupan_cpp_ros1/core/src/dynamic_prediction.cpp) · [局部选路](neupan_cpp_ros1/core/src/local_avoidance.cpp)

### 工控机上的规划耗时

在 Intel Core i5-1135G7 上离线回放同一组 1,440 帧输入。下表给出每帧所有 PAN 迭代的累计均值，单位为毫秒。

| 实现 | DUNE | NRMP | 整帧均值 | 整帧 P99 |
|---|---:|---:|---:|---:|
| NeuPAN Python | 13.09 | 32.04 | 47.84 | 58.08 |
| C++ 同模型，开启 FTZ | 2.09 | 7.80 | 9.92 | 56.94 |
| C++ 双阿克曼 F04 | 2.28 | 4.74 | **7.19** | **31.15** |

FTZ 将极小的非正规浮点数归零。F04 同时改变了运动模型和优化配置，整帧均值加速约 **6.66 倍**。这是 2026-12-21 的[离线对照](neupan_cpp_ros1/test/compare_neupan/run.py)，不含传感器和底盘延迟。表中 F04 为早期对照版本。当前实车使用 2861 R64。

## 快速开始

推荐使用 Ubuntu 20.04、ROS 1 Noetic 和 CMake 3.18–3.x。只编译 C++ 核心时可以省去 ROS。克隆后在仓库根目录运行后续命令。

```bash
git clone --depth 1 https://github.com/sustc-xia-explorer/mvp-inspection-robot.git
cd mvp-inspection-robot
sudo apt install build-essential cmake libeigen3-dev libyaml-cpp-dev libgtest-dev \
  python3-numpy python3-scipy python3-yaml
```

<details>
<summary><b>首次安装求解器依赖</b> · 已安装 OSQP 1.x 和 OsqpEigen 时可跳过</summary>

[构建脚本](neupan_cpp_ros1/tools/build_ipc.sh)会在本机编译 [OSQP](https://github.com/osqp/osqp)、[QDLDL](https://github.com/osqp/qdldl) 和 [OsqpEigen](https://github.com/gbionics/osqp-eigen)。在独立目录准备以下版本即可。

```bash
mkdir -p deps
git clone --depth 1 -b v1.0.0 https://github.com/osqp/osqp.git deps/osqp
git clone --depth 1 -b v0.1.8 https://github.com/osqp/qdldl.git deps/qdldl
git clone --depth 1 -b v0.11.2 https://github.com/gbionics/osqp-eigen.git deps/osqp-eigen
```

若使用自行安装的求解器，在构建前将 `NEUPAN_INSTALL_PREFIX` 指向包含 `lib/cmake/osqp` 和 `lib/cmake/OsqpEigen` 的安装前缀。系统 CMake 版本过低时可通过 `NEUPAN_CMAKE` 指定可执行文件。

</details>

### 1. 编译 C++ 核心

```bash
bash neupan_cpp_ros1/tools/build_ipc.sh core
```

此命令构建核心库和测试程序，随后运行 CTest。主工程使用 [neupan_cpp_ros1/core](neupan_cpp_ros1/core)，根目录的 `libneupan` 保留上游独立库。

### 2861 高速避障与急停后脱困 · 离线仿真

[2861 仿真工程](neupan_cpp_ros1/sim/2861)独立编译，沿用 [2861 原始参数](neupan_cpp_ros1/sim/2861/2861.yaml)。参考速度为 0.725 m/s，上限为 0.82 m/s，预测 15 步，每步 0.15 s。控制周期为 100 ms，仿真底盘的加速、减速和转向响应延迟分别为 70、50 和 140 ms。此入口不连接实车，实车默认配置保持不变。

[方向脱困判断](neupan_cpp_ros1/sim/2861/include/neupan/held_departure.hpp)仅在近障保护已触发且车已停稳后介入。连续三帧检查通过后，车辆可沿规划器给出的方向以最高 0.18 m/s 起步。每帧重新检查。仿真配置在 10 cm 触发，常规解除要求连续三帧净距至少 14 cm。手动急停和底盘故障不适用该逻辑。

对落在车身两侧、未检测到运动的点，当前净距和核心保护距离均至少为 8 cm 时，允许短暂的净距回落。响应延迟、0.6 秒起步圆弧及 1.2 秒预测轨迹的回落上限分别为 1、4、5 mm。按各段已经达到的最大净距计算回落，预测末端须恢复且比起点多出至少 1 mm。8 cm 是这项容差的适用下限，原有停车阈值不变。车头和车尾端面以外的点、运动点、拟合轮廓和遮挡轨迹仍执行严格检查。

<details>
<summary><b>编译、复现与已知限制</b></summary>

在仓库根目录执行，使用上面的求解器依赖。无需启动 ROS。

```bash
s=neupan_cpp_ros1/sim/2861
b=build/2861
cmake -S "$s" -B "$b" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="${NEUPAN_INSTALL_PREFIX:-$HOME/.local/neupan-noetic};${NEUPAN_OMNI_BUILD_ROOT:-$HOME/neupan_omni_build}/deps_install" \
  -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -mtune=native -ffp-contract=off"
cmake --build "$b" -j 2
(cd "$b" && ctest --output-on-failure)
python3 "$s/run.py" --demo
```

使用 `python3 "$s/run.py" --case B_reversal_v200_s42` 单测折返脱困，使用 `python3 "$s/run.py"` 串行运行全部 9 个候选场景。[运行脚本](neupan_cpp_ros1/sim/2861/run.py)将结果写入 `build/2861/results/`，只要有一项未通过严格评分就返回非零退出码。

2026-12-26 本机复测中，11 项单元测试通过。9 个候选场景均到达，零碰撞，8 项通过原严格评分。6 个演示场景覆盖横穿、会车、交错绕杆、连续门洞、集市和广场，途中均无停车，最小净距为 30.64 cm。

**已知限制**　折返场景 `B_reversal_v200_s42` 触发了 18 帧方向脱困许可，16.2 s 到达。制动阶段最小净距仅 3.81 cm，低于 10 cm 评分阈值。路径清空后恢复用时 4.2 s，超过 4 s 目标。以上结果仅覆盖本次 9 个场景。

</details>

### 2. 在 RViz 查看动态避障

在装有 ROS 1 Noetic 的图形桌面执行。此入口使用独立 ROS master、虚拟传感器和仿真底盘。

```bash
source /opt/ros/noetic/setup.bash
sudo apt install ros-noetic-rviz ros-noetic-pointcloud-to-laserscan ros-noetic-costmap-2d
bash neupan_cpp_ros1/tools/build_ipc.sh all
source "$HOME/neupan_omni_build/activate.bash"
rospack find neupan_cpp_ros1
bash script/start_dynamic_avoidance.sh crossing --indoor-v7
```

检查 `rospack find` 的输出是否指向本次检出的 `neupan_cpp_ros1`。默认自动下发目标，观察参考路径、确认点、动态预测和车体足迹。换用 `opposing`、`reversal` 或 `occlusion` 可查看对向、折返或遮挡场景。添加 `--manual` 可在 RViz 用 **2D Nav Goal** 选终点，添加 `--headless` 可关闭图形界面。

### 3. 接入 FW-mini 实车

实车链路使用 Livox Mid-360S 建图定位，栅格地图上的 [A* 规划器](neupan_cpp_ros1/scripts/dual_ackermann_global.py)生成参考路线，NeuPAN 输出车体速度，桥接节点回传实测速度。以下外部仓库只在接入对应设备时需要。

| 仓库 | 用途与接口 |
|---|---|
| [Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2) 和 [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) | 雷达驱动。使用含 `msg_MID360s.launch` 的 ROS 1 版本，发布 `livox_ros_driver2/CustomMsg` 和 IMU |
| [FAST_LIO](https://github.com/hku-mars/FAST_LIO) | 激光惯性里程计。使用匹配 Driver2 消息类型的 ROS 1 构建，保留 `fast_lio/launch/mapping_mid360.launch` |
| [FW-mini-ros](https://github.com/YUHESEN-Robot/FW-mini-ros) | 底盘 CAN 驱动，提供 `yhs_can_msgs` 和 `yhs_can_control` |

#### 2861 实机入口

[一键启动脚本](script/start_fw_mini_2861.sh)在独立环境中运行 [2861 实车配置](neupan_cpp_ros1/config/fw_mini_2861_field.yaml)，原有低速入口仍采用 0.18 m/s 上限。2861 的参考速度为 **0.725 m/s**，指令上限为 **0.82 m/s**，规划频率设为 10 Hz。下例用 `--speed-limit 0.12` 同时限制规划和桥接指令。实测轮速可能短时高于指令。

2027 年 1 月 1 日在 i5 工控机上完成 FW-mini 室内实车测试。采用 2861 FIELD-2-R64 配置，行驶内轮转角上限为 64°。实测覆盖直达模式下的选点导航、绕障和停稳到达。

在部署目录下选择一个入口。两种模式都使用 FAST-LIO、360° 雷达与双超声波融合，以及同一个 2861 后端。仅使用 `--check-only` 检查环境，使用 `--preview --rviz` 查看感知。`--hardware` 会给电机上电，可能产生转向动作。仅在现场监护、急停可用、轮周和路径净空时启动。首次使用串口或 CAN 可能需要 sudo。

**免预建图，直接避障**　[直达脚本](script/start_fw_mini_2861_direct.sh)使用 FAST-LIO 实时位姿。手动使能后在 RViz 用 **2D Nav Goal** 选一个前方短目标。NeuPAN 沿起点到目标的直线做局部避障。此模式不运行全局栅格和 A*，遇到隔墙或死路时可能无法到达。取消目标可调用 `rosservice call /neupan_node/cancel`。禁用桥接后须重新选目标。

```bash
./script/start_fw_mini_2861_direct.sh --check-only
./script/start_fw_mini_2861_direct.sh --hardware --rviz --speed-limit 0.12
```

**预建图，按地图导航**　[地图脚本](script/start_fw_mini_2861_map.sh)的建图模式不启动底盘。扫完后保持建图终端运行，在另一个终端保存。确认保存成功再按 Ctrl+C 关闭建图。下次默认加载上次用 `--save` 保存并校验过的地图。已有配对地图时可以跳过建图，在启动命令后加 `--map-file /绝对路径/地图.yaml`。缺失或损坏的地图会阻止启动。

```bash
# 终端一
./script/start_fw_mini_2861_map.sh --build --rviz
# 终端二
./script/start_fw_mini_2861_map.sh --save
# 退出建图后运行
./script/start_fw_mini_2861_map.sh --hardware --rviz --speed-limit 0.12
```

二维栅格和三维点云默认分别保存在 `~/neupan_maps/2d`、`~/neupan_maps/3d`。车静止时先用 RViz **2D Pose Estimate** 标出车位和车头方向，确认实时点云与地图重合。定位就绪、手动使能后再用 **2D Nav Goal** 选目标，由双阿克曼 A* 选路。定位失效会禁用桥接，重新定位后需重新使能和选目标。首次标注依赖人工对齐。

**使能与停车**　桥接默认禁用。待定位、扫描和 6 档反馈正常，现场操作员在另一个终端执行 `source build/ros2861/activate.bash`，再通过 `/fw_mini_bridge/enable` 手动使能。两种模式均保留[方向脱困](neupan_cpp_ros1/sim/2861/include/neupan/held_departure.hpp)和独立急停。退出前先禁用桥接，再按 Ctrl+C。原 `./script/start_fw_mini_2861.sh --hardware --rviz --speed-limit 0.12` 仍可边建图边全局规划。

**实车 FIELD-2**　近障停车统一由 C++ 核心判定，触发净距 12 cm，常规解除要求连续三帧净距至少 16 cm。[实车路线管理](neupan_cpp_ros1/scripts/fw_mini_field.py)取消了额外的前向扫掠停车、近点保留与接近限速。14 cm 和 19 cm 仅用于检查当前绕行路线和筛选新路线。核心停车后的起步限速、终点停稳检查和故障联锁继续生效。可在 `/neupan_diagnostics` 查看 `proximity_departure_reason`、`proximity_departure_frames`、`proximity_dip_m` 和 `proximity_departure`。

**到达与错过目标**　规划使用 FAST-LIO 提供的地图位姿和扫描时刻的 TF，轮速用于运动反馈与停稳判定。进入 10 cm 到达圈且路径进度满足要求后，需零指令和连续三帧停稳才发布 `/neupan_arrive=true`。若穿过终点后持续远离，`/neupan_diagnostics` 显示 `goal_missed_hold`。直达模式只在停稳且可向前接近时重新规划一次。若目标在身后且不可前向抵达，车辆保持停车，需重新选目标。

**直达模式重新选路**　离开局部绕行路线 24 cm 或检测到该路线受阻，连续三帧后重新评估候选。1.6 s 内位移不足 6 cm 时也会检查另一侧。切换保留目标，间隔至少 1.2 s，仍要求多帧障碍证据、转弯曲率和净距达标。预建图路线继续由全局规划器管理。可在 `/neupan_diagnostics` 查看 `detour_count`、`detour_reason`、`detour_offset_m` 和 `route_deviation_m`。

**角速度反馈**　在 6 档反馈正常、桥接禁用且车静止时，雷达 IMU 采集约 1 秒的零偏。规划器按 `body → base_link` 的实测旋转将三轴陀螺仪投影到车身竖轴。线速度和底盘安全联锁仍使用原始底盘反馈。未校准、时间戳异常或 IMU 超过 50 ms 未更新时，角速度回退到底盘通道。可在 `/neupan_diagnostics` 查看 `yaw_source`、`yaw_can_rad_s`、`yaw_used_rad_s` 和 `yaw_fallback`。2861 启动时会在 rosbag 中记录 `/livox/imu`。

<details>
<summary><b>部署同版运行环境和验证接口</b></summary>

[ROS 适配器](neupan_cpp_ros1/scripts/fw_mini_2861.py)按配置选择独立的实车后端或保留的仿真基线，两者共用 DUNE 模型。激光量程为 0.05–10 m，360° 扫描融合双超声波。指令通过 6 档桥接，保留超时、反馈、手柄、急停与近障保护，禁用原地旋转。

在参考构建机上按上文构建当前 2861 实车后端。打包时还需保留原 644 项基线的可执行文件。下例从基线提交单独编译，已有原版时可将 `--backend` 指向原文件。打包工具校验两份可执行文件和库文件，编译器、编译参数、依赖版本或平台不同可能导致校验失败。仓库不分发二进制库或现场数据。

```bash
base=$(mktemp -d)
git archive c7a6b6f neupan_cpp_ros1 | tar -x -C "$base"
cmake -S "$base/neupan_cpp_ros1/sim/2861" -B "$base/build" -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_PREFIX_PATH="$HOME/.local/neupan-noetic" \
  -DCMAKE_CXX_FLAGS_RELEASE="-O3 -DNDEBUG -mtune=native -ffp-contract=off"
cmake --build "$base/build" --target neupan_ros1_sim_backend -j 2
python3 script/bundle_fw_mini_2861.py \
  --backend "$base/build/neupan_ros1_sim_backend" \
  --field-backend build/2861/neupan_ros1_sim_backend \
  --ros-root /path/to/ros1-python310/usr --out runtime
```

将该 `runtime/` 目录放在工控机仓库根目录，保留执行权限。部署使用 Noetic、已构建的底盘和雷达工作空间，以及上文的 C++ 依赖。导航节点使用私有 Python 3.10.12、NumPy 1.21.5、SciPy 1.8.0 和 PyYAML 5.4.1。ROS 基础工具和硬件驱动保留系统环境。

```bash
./script/prepare_fw_mini_2861.sh
./script/start_fw_mini_2861.sh --check-only
source build/ros2861/activate.bash
./script/python_2861.sh neupan_cpp_ros1/test/check_2861_interface.py
./script/python_2861.sh neupan_cpp_ros1/test/check_2861_interface.py --mode direct
./script/python_2861.sh neupan_cpp_ros1/test/check_2861_interface.py --mode saved
# 8 组侧障脱困和 2 组必须停车的闭环测试，只在当前目录写入轨迹
root=$PWD
mkdir -p build/2861/side
(cd build/2861/side && "$root/runtime/py310/run-python" "$root/neupan_cpp_ros1/test/replay_fw_mini_field.py" --side-departure)
```

接口测试独立启动回环 ROS master，使用合成反馈和隔离的模拟接收端，不启动底盘驱动。回退时先关闭 2861，再在新终端使用原低速入口。

</details>

<details>
<summary><b>实车适配与只读检查</b></summary>

- 实车工作空间对应的 [FAST_LIO 基线](https://github.com/hku-mars/FAST_LIO/tree/7cc4175de6f8ba2edf34bab02a42195b141027e9)默认依赖旧版 `livox_ros_driver`。需要将其 `CMakeLists.txt`、`package.xml`、`src/laserMapping.cpp` 和 `src/preprocess.{h,cpp}` 中的依赖、头文件、消息命名空间统一改为 `livox_ros_driver2`，再编译。获取 FAST_LIO 时需包含子模块。
- 底盘和雷达工作空间的默认编译路径分别为 `~/work/mvp_ws` 和 `~/work/ws_livox`。路径不同时，构建脚本读取 `NEUPAN_DRIVER_WS`、`NEUPAN_LIVOX_WS`，启动脚本接受 `--driver-ws`、`--livox-ws`。
- 核对[雷达安装 TF](neupan_cpp_ros1/launch/fw_mini_tf.launch)、[点云过滤参数](neupan_cpp_ros1/config/fw_mini_perception.yaml)和底盘 6 档反馈。更改车体尺寸时，需同步修改规划器足迹、轴距、轮距与自车过滤范围，并重新训练、导出匹配车体的 DUNE 权重。

```bash
bash neupan_cpp_ros1/tools/build_hardware.sh
source "$HOME/neupan_omni_hardware_build/activate.bash"
bash script/start_fw_mini_navigation.sh --indoor-v7 --dry-run
bash script/start_fw_mini_navigation.sh --indoor-v7 --check-only --no-rviz
```

`--dry-run` 仅打印启动计划，`--check-only` 只读检查 ROS 包、设备和 CAN。需要单独检查雷达和定位时，使用 `bash script/start_fw_mini.sh --perception-only --rviz`。

实际启动原厂驱动会给电机上电，需在现场完成急停与轮周净空检查。保持桥接禁用，直至操作员确认可以运动。近场低矮障碍仍可能漏检，原地旋转已禁用。

</details>

## 项目来源

本项目基于 [NeuPAN](https://github.com/hanruihua/NeuPAN) 和 [zhangkaiyuan007/neupan_cpp](https://github.com/zhangkaiyuan007/neupan_cpp) 开发，面向 FW-mini 扩展了双阿克曼运动模型、ROS 1 接口与室内动态避障。代码按 [GPL-3.0](LICENSE) 发布。
