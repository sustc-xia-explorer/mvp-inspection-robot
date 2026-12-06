# FW-mini双阿克曼工控机仿真入口（2026-11-23）

当前配置为 **FW-4WS-FRONT-V1.1**，文件 `neupan_cpp_ros1/config/fw_mini_dual_ackermann.yaml`，模型名 `robot.kinematics: dual_ackermann`。这是前进、滚动转弯、停车后原地旋转的6档四转四驱虚拟模型，未把它接入真实CAN。

## 已部署位置

- 源码：`~/work/neupan_dual_ackermann_sim_20261123/neupan_cpp_ros1`
- 独立构建：`~/neupan_dual_ackermann_build_20261123`
- 独立Noetic工作空间：`~/neupan_dual_ackermann_ws_20261123`
- 全部测试数据：`~/neupan_sim_results/dual_ackermann_ipc_20261123`
- 对照报告：上述结果目录的 `README.md`。

原实机目录 `~/work/neupan_fw_mini_hardware_update_20261028`、现场安装TF、FAST-LIO配置、fw_mini.bin及冻结的8档omni V2参数未覆盖。没有修改 `.bashrc`。本目录附带的旧TF仅属于隔离源码，不能用来覆盖现场标定。

## 已编译后直接打开虚拟车

```bash
source ~/neupan_dual_ackermann_build_20261123/activate.bash
rospack find neupan_cpp_ros1
roslaunch neupan_cpp_ros1 sim_dual_ackermann.launch \
  output:="$HOME/neupan_sim_results/dual_rviz_$(date +%Y%m%d_%H%M%S)"
```

`rospack find`返回 `~/neupan_dual_ackermann_ws_20261123/src/neupan_cpp_ros1` 是正常的，该目录为指向本次源码的符号链接。RViz的2D Nav Goal控制 `/neupan_sim/` 虚拟机器人。这个launch不会启动雷达、FAST-LIO、CAN驱动或硬件桥接。

## 重新运行无ROS核心回归

```bash
source ~/neupan_dual_ackermann_build_20261123/activate.bash
cd "$(rospack find neupan_cpp_ros1)"
result_dir="$HOME/neupan_sim_results/dual_core_$(date +%Y%m%d_%H%M%S)"
python3 test/validate_dual_ackermann.py \
  --binary "$NEUPAN_OMNI_CORE_BINARY" --output "$result_dir" --no-plots
python3 test/report_dual_ackermann.py "$result_dir" \
  --record-local-host --execution-site ipc
```

30项包含28个导航用例和2个预期保持停车的防护用例。每次使用新输出目录，防止旧结果被覆盖。该脚本使用真实C++核心，执行端为50Hz有限转向速率虚拟底盘；仿真时间和计算耗时分开记录。

## 重新运行实际ROS1节点的无界面闭环

```bash
source ~/neupan_dual_ackermann_build_20261123/activate.bash
cd "$(rospack find neupan_cpp_ros1)"
python3 test/ros1_dual_ackermann_test.py \
  --output "$HOME/neupan_sim_results/dual_ros1_$(date +%Y%m%d_%H%M%S)"
```

该测试自行启动临时端口的私有ROS master，仅创建虚拟话题，结束后清理自身进程。诊断按header时间戳去重，输出 `diagnostics.csv`、`summary.json` 和世界轨迹。

同输入计算回放：

```bash
python3 test/benchmark_shared_inputs.py --binary "$NEUPAN_OMNI_CORE_BINARY" \
  --output "$HOME/neupan_sim_results/dual_replay_$(date +%Y%m%d_%H%M%S)"
```

此回放比较diff平衡版、冻结omni V2与双阿克曼。它不积分机器人运动，只用于相同输入与计算预算的耗时对照，不能替代闭环验收。

## 需要重新编译时

```bash
cd ~/work/neupan_dual_ackermann_sim_20261123/neupan_cpp_ros1
NEUPAN_OMNI_BUILD_ROOT="$HOME/neupan_dual_ackermann_build_20261123" \
NEUPAN_OMNI_WS="$HOME/neupan_dual_ackermann_ws_20261123" \
NEUPAN_JOBS=2 bash tools/build_ipc.sh all
source ~/neupan_dual_ackermann_build_20261123/activate.bash
```

沿用工控机已有Eigen3.3.7、OSQP1.0.0、OsqpEigen0.11.2等依赖；新构建不写原硬件构建目录。先停止正在进行的性能测时，再编译，避免CPU竞争影响对照结果。

## 本轮修正

V1.1保留T10/PAN2/DUNE100/NRMP10。在ROS1双阿克曼分支对齐50Hz执行反馈与10Hz规划周期；刹停后按实际位置重新算转向航向；急弯包络新增有效刹车减速度0.10m/s²、反应时间0.30s。原V1的初次失败记录保留在结果目录，最终结果使用带 `_v11` 的目录。

前方180°扫描不足以证明车后旋转扫掠区域安全。虚拟世界使用已知静态地图的完整车体检查授予旋转许可；真实6档部署仍需相应自由空间和真实执行反馈接口。此处验证的是虚拟系统。
