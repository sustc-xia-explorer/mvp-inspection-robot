# FW-mini 室内导航 · NeuPAN C++

面向四轮转向移动机器人的 ROS 1 导航系统。项目将 NeuPAN 局部规划器部署在工控机 CPU 上，新增 **双阿克曼（Dual Ackermann）运动模型**，用同一套车体几何约束连接全局选路、局部避障和底盘反馈。

**已在 FW-mini 实车上验证低速导航、静态绕障和行人避让。** 实车使用 6 档四轮转向模式。[V7 室内配置](neupan_cpp_ros1/config/profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v7.yaml)的参考速度为 0.15 m/s，速度上限为 0.18 m/s。

## 实车演示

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
- **双阿克曼四轮转向。** 前后轴对称反向转向。规划器同时约束前进方向、滚动曲率和轮速，普通弯道连续转弯。需要大角度重定向时，先根据实测反馈确认停车，再等待独立的旋转净空许可。[优化约束](neupan_cpp_ros1/core/src/nrmp.cpp) · [底盘接口](neupan_cpp_ros1/scripts/dual_ackermann_hardware.py)
- **从激光点到避障动作。** 系统按扫描时间匹配 TF，在地图坐标系确认障碍点并根据连续观测估计运动。对横穿目标预测短期占用，对持续挡路目标搜索绕行路径，通道清空后重新接回参考路线。[运动预测](neupan_cpp_ros1/core/src/dynamic_prediction.cpp) · [局部选路](neupan_cpp_ros1/core/src/local_avoidance.cpp)

### 工控机上的规划耗时

在 Intel Core i5-1135G7 上离线回放同一组 1,440 帧输入。下表给出每帧所有 PAN 迭代的累计均值，单位为毫秒。

| 实现 | DUNE | NRMP | 整帧均值 | 整帧 P99 |
|---|---:|---:|---:|---:|
| NeuPAN Python | 13.09 | 32.04 | 47.84 | 58.08 |
| C++ 同模型，开启 FTZ | 2.09 | 7.80 | 9.92 | 56.94 |
| C++ 双阿克曼 F04 | 2.28 | 4.74 | **7.19** | **31.15** |

FTZ 将极小的非正规浮点数归零。F04 同时改变了运动模型和优化配置，整帧均值加速约 **6.66 倍**。这是 2026-12-21 的[离线对照](neupan_cpp_ros1/test/compare_neupan/run.py)，不含传感器和底盘延迟。F04 的高速参数仅用于实验，实车验证范围为上面的低速工况。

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

实际启动原厂驱动会给电机上电，需在现场完成急停与轮周净空检查。保持桥接禁用，直至操作员确认可以运动。车尾低矮障碍可能处于雷达盲区，水平 360° 扫描不能代替旋转净空确认。

</details>

## 项目来源

本项目基于 [NeuPAN](https://github.com/hanruihua/NeuPAN) 和 [zhangkaiyuan007/neupan_cpp](https://github.com/zhangkaiyuan007/neupan_cpp) 开发，面向 FW-mini 扩展了双阿克曼运动模型、ROS 1 接口与室内动态避障。代码按 [GPL-3.0](LICENSE) 发布。
