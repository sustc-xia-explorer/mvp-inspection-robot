# 2026-12-02 工控机部署：FW-4WS-SMOOTH-TURN-V1

已通过SSH将11月26日修正后的双阿克曼核心、连续转弯参考、仿真全局路径和验证脚本同步到工控机，并分别编译仿真及硬件节点。仿真默认启用 `config/fw_mini_dual_ackermann_smooth.yaml`：100°以内优先连续转弯，大角度重新定向保留停车旋转及空间许可检查。

本次只运行虚拟底盘；没有启动真实CAN驱动，没有使能车辆，也没有发送真实 `/ctrl_cmd`。虚拟ROS验证使用独立的回环地址master，速度话题限定在 `/neupan_sim/`。

## 工程和编译结果

| 用途 | 工控机源码目录 | 新编译环境 |
|---|---|---|
| 仿真 | `~/work/neupan_dual_ackermann_sim_20261123/neupan_cpp_ros1` | `~/neupan_dual_smooth_build_20261202/activate.bash` |
| 硬件 | `~/work/neupan_fw_mini_hardware_update_20261028/neupan_cpp_ros1` | `~/neupan_dual_smooth_hardware_build_20261202/activate.bash` |

两套工程均在Ubuntu 20.04 / ROS Noetic上构建成功，各自的6组C++核心测试全部通过。catkin工作空间分别为 `~/neupan_dual_smooth_ws_20261202` 和 `~/neupan_dual_smooth_hardware_ws_20261202`，没有覆盖旧编译目录。

仿真与实车原来的环境入口已改为加载对应新环境：

- `~/neupan_dual_ackermann_build_20261123/activate.bash` → 新仿真环境。
- `~/neupan_omni_hardware_build/activate.bash` → 新硬件编译环境。

新C++核心已部署到两套工程，但**实车默认仍读取原 `fw_mini_dual_ackermann.yaml`，未启用新连续转弯参数**。新仿真配置也保存在实车包中，供独立仿真选择；它的0.08 m停车阈值不是本次实车默认值。原硬件启动流程、TF、感知、CAN映射、模型权重及节点接口文件均保持现场原文件，实车仍为6档、40 cm停车阈值、0.05 m/s首次前进限速。

## 启动交互仿真

在工控机图形桌面的新终端运行原命令即可：

```bash
source ~/neupan_dual_ackermann_build_20261123/activate.bash
roslaunch neupan_cpp_ros1 sim_dual_ackermann.launch \
  output:="$HOME/neupan_sim_results/dual_smooth_rviz_$(date +%Y%m%d_%H%M%S)"
```

launch默认打开RViz，通过 `2D Nav Goal` 给虚拟车选择目标。这里只启动虚拟地图、底盘和规划器。确认加载来源：

```bash
rospack find neupan_cpp_ros1
printf '%s\n' "$NEUPAN_OMNI_NODE_BINARY"
```

源码应解析到上述仿真目录，节点路径应包含 `neupan_dual_smooth_ws_20261202/devel/lib/neupan_cpp_ros1/neupan_node`。`rospack`显示工作空间中的软链接路径也是正常的。

## 工控机复测

4个核心场景使用同一新配置、同一匹配轮廓的DUNE权重；表中时间是固定步长的仿真时间。

| 场景 | 结果 | 仿真时长 | 最大路径偏差 | 原地旋转次数 | 最长非预期低速 | 平均规划耗时 |
|---|---|---:|---:|---:|---:|---:|
| 原实录第6条 | PASS | 27.4 s | 5.66 cm | 0 | 0.0 s | 18.11 ms |
| 原实录第7条 | PASS | 52.9 s | 4.20 cm | 1 | 0.2 s | 18.34 ms |
| 连续双直角 | PASS | 45.1 s | 8.69 cm | 0 | 0.0 s | 15.94 ms |
| 长走廊 | PASS | 71.5 s | 6.68 cm | 0 | 0.0 s | 16.69 ms |

4/4通过，零碰撞；导航真实轮廓最小间距为15.02 cm。第7条保留起步大角度掉头，含掉头的最长连续低速为9.7 s，不能把该时间误称为0.2 s；0.2 s仅指非掉头、非轮组对齐阶段的非预期低速。

另外运行真实Noetic C++节点与50 Hz虚拟底盘的连续双直角闭环：**PASS**，墙钟46.07 s，零碰撞、零失败求解、零原地旋转。最大路径偏差9.51 cm，满足原10 cm门限；最长非预期低速0.40 s。449个规划周期平均22.77 ms、P95 35.38 ms、最大36.35 ms，超过100 ms的周期为0。核心批次与ROS复测部分时间并行，耗时用于检查部署运行情况，不作为严格独占CPU性能对照。

这次在工控机复测4个核心场景和1个ROS场景；[32场景完整验证](test/results/dual_smooth_20261126/README.md)仍指11月26日本地结果。此次没有重复跑完整32场景，也没有验证实车执行器、转向延迟和硬件40 cm停车设置下的完整行为。

工控机完整本次日志与轨迹：

```text
~/neupan_sim_results/deploy_smooth_20261202/
  simulation_build.log
  hardware_build.log
  core_validation_verified.log
  core_key_cases_verified/summary.json
  core_key_cases_verified/run.json
  core_key_cases_verified/*.csv
  ros_validation.log
  ros_double90/summary.json
  ros_double90/diagnostics.csv
  ros_double90/world/trajectory.csv
```

最初的 `core_validation.log` 是测试脚本通过catkin软链接调用时的元数据路径错误，未运行场景；已在本地和工控机修正为解析真实路径，成功结果使用独立的 `core_key_cases_verified` 目录，失败日志保留。

本地保存的部署清单、构建日志和结果摘要位于 `~/work/neupan_dual_smooth_deploy_20261202/`；工控机文件指纹和部署材料位于 `~/work/neupan_dual_smooth_update_20261202/`。随包的11月26日报告和图表是摘要副本，完整历史CSV和候选尝试仍在本地原结果目录。

## 备份和回退

工控机覆盖前的文件和原环境入口已保存在：

```text
~/neupan_deploy_backups/dual_smooth_20261202_01/
  BACKUP_MANIFEST.json
  simulation/
  hardware/
  environments/
```

`BACKUP_MANIFEST.json`记录原文件哈希、原有文件和本次新增文件。要完整回退，需要按清单恢复两套源码中被覆盖的文件、移除该清单列出的新增文件，并恢复两个原 `activate.bash`；只恢复环境入口仍会读到已更新的Python脚本。旧构建目录和二进制均保留。
