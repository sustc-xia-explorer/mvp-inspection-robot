# 局部噪点与绕行停滞修复（2026-12-06）

> 后续：[第二轮现场采样与规划停车恢复](NEUPAN_PERSISTENT_NOISE_FIX_20261206_CN.md)补充处理持续回波、近车单点与桥接禁用锁存。本文保留第一轮验证记录。

已在本地实现并验证，**保留现有配置、TF、权重和6档接口**。本次没有连接或控制实车，也没有把直控流程改成全局导航。

对应现场记录：

- [跳动单点挡住黄色路线](NEUPAN_LOCAL_ROUTE_BLOCKED_20261206_CN.md)。
- [障碍移开后仍卡在绕行路线](NEUPAN_LOCAL_AVOIDANCE_STUCK_20261206_CN.md)。

## 1. 保留的参数

本次开始前对 `neupan_cpp_ros1/config/`、`neupan_cpp_ros1/launch/` 和 `hardware/` 内190个文件保存SHA256；完成后逐个比较，**修改数为0**。[校验结果](neupan_cpp_ros1/test/results/noise_recovery_20261206/parameters_unchanged.json)。

当前直控和导航配置中的关键数值相同：

| 项目 | 原样保留的值 |
|---|---|
| 配置入口 | `fw_mini_dual_ackermann.yaml` / `fw_mini_dual_ackermann_navigation.yaml` |
| 规划足迹 | 长0.495 m、宽0.36 m |
| 参考 / 最大线速度 | 0.15 / 0.18 m/s |
| 最大角速度 | 0.40 rad/s |
| 硬停阈值 `collision_threshold` | **0.30 m，按车体足迹边缘计算** |
| `d_max / d_min` | 0.24 / 0.14 m |
| `clearance_margin / replan_margin` | 0.08 / 0.04 m |
| `preview_distance / maximum_offset` | 5.0 / 1.6 m |
| 局部点云最大距离 | 8 m |
| 原有近点排除 | 足迹外20 cm以内的点仍按原配置排除 |

没有重新训练DUNE。`models/fw_mini.bin` 的SHA256仍为：

```text
dd98ab315040042e52ddb8405552e7e6e681ddf2088f7793b25b2de27445f2d8
```

## 2. 跳动孤立点的处理

处理分为两个阶段，定位输入仍保持原样：

1. `livox_local_filter_node` 在原来的地面、车体和近点处理之后，计算点的3D空间支持。6 cm邻域内存在另外两个不同位置的点，即标记为有空间支持；增加PointCloud2的 `support` 字段，原始XYZ、强度和点数不因这一标记改变。给FAST-LIO的CustomMsg不经过此确认处理。
2. `neupan_node` 在**scan时间戳对应的TF变换之后**进行确认。先匹配同帧点云的空间支持；空间支持不足的远处孤立点，需要最近3帧中至少2帧在相近世界位置命中。只保留两帧历史，历史时间不超过0.3 s，重复时间戳不算新观测。

正常墙面、点簇及有3D支持但投影后只剩一束的细杆可以直接使用。稳定的稀疏单点也会在再次观测后使用，**没有做“单束点一律删除”的处理**。没有同帧支持元数据的scan走二维空间支持或跨帧确认分支，适用于原来的仿真scan入口。

近车点绕过确认，立即参与DUNE和局部路线判断。即时保护带依据现有硬停阈值、速度上限以及当前测得/已发布速度的制动距离计算；例如静止时当前配置约为0.374 m，运动时保护带随刹停包络增大。它不是把0.30 m硬停阈值改大，真正的停车判据仍是原来的0.30 m。这样不会为了等待两帧确认而屏蔽近处的新障碍。

历史只用来确认**本帧确实出现的点**，不会持续输出已离开当前扫描的旧点；也不会据此修改静态地图、把盲区或无回波写成自由空间。持续稳定或成簇的反光噪声仍可能被当成障碍，不能仅凭点数区分它与真实细杆。

RViz中的原始点云和 `/scan` 保留用于诊断，因此原始跳点仍可能可见。检查 `/neupan_diagnostics` 中的 `obstacle_pending`、`obstacle_spatial_confirmed`、`obstacle_temporal_confirmed`、`obstacle_close_bypass`，以及实际送入规划的DUNE点，判断确认逻辑是否生效。

## 3. 旧绕行路线卡住的处理

### 3.1 保留原始路径，自动重接

规划器单独保存简化后的原始参考路径，局部绕行只修改当前执行路线。绕行激活后，每0.5 s重新评估原始路径上的多个前向重接点，不再把“继续修补旧黄色线”作为唯一选择。

- 当前绕行还能走时，先要求原始路径预览段本身已清楚，再经过两次间隔0.5 s的有效检查后切回，避免障碍仍在时过早回切。
- 当前绕行已被挡住时，可以直接尝试可行的重接，不必重新点击目标。
- 连接段从车辆**真实XY和yaw**开始，用连续曲率连接或前行SE(2)搜索生成。每个连接都检查足迹间隙和滚动曲率，再交给原有DUNE、NRMP及执行约束。
- 旧绕行参考有时会先触发“朝向不合适，等待转向许可”。现在允许在这一等待阶段寻找前行重接路线；实际原地旋转已经开始时不切换路线，也不自动授予旋转许可。

### 3.2 移除错误的搜索前置限制

旧代码的 `heading_error > 0.6 rad` 和 `preview < 0.8 m` 会在进入Hybrid搜索之前退出。现在它们只限制其适用的解析弓形候选，**不再阻止从实际朝向出发的前行搜索**。搜索还会比较多个重接锚点，避免被一个不可达的固定终点锁住。

现场43°的记录还需区分：旧代码检查的是**当前局部路线段**，并非原始绿色直线。单凭“车头43°减去原始路径方向”不能证明现场确实触发了0.6门限。现在增加 `local_route_heading_error`，可直接看到被检查的实际方向差。

### 3.3 修复搜索末端折线

回归测试发现，原来把最后一个搜索节点直接连接到锚点，即使只相差几厘米，也可能形成尖锐折角。现在搜索末端使用经过曲率和碰撞检查的连续连接，避免恢复路线本身触发急转/原地转向。

没有扩大5.0 m预览或1.6 m偏移配置，没有加入倒退、定时强行前进或自动旋转恢复。当前直控流程仍为参考路径加实时局部修复；原来已有的**局部**Hybrid搜索继续使用，**没有启动全局A\***。远处其他房间存在道路但超出当前局部窗口时，仍可能需要已有全局导航流程或重新指定目标。

## 4. 验证结果

[完整数据、CSV、测试XML和绘图](neupan_cpp_ros1/test/results/noise_recovery_20261206/README.md)。修复前后使用相同的当前YAML和权重。

| 验证 | 结果 |
|---|---|
| C++单元与原有数值/执行回归 | **62/62通过**，覆盖diff、omni和双阿克曼 |
| 局部避障闭环 | **16/16按预期验收：14到达，2无通路停车** |
| 闭环碰撞 / QP失败 | **0 / 0** |
| 闭环最小足迹间隙 | **0.3454 m**，高于保留的0.30 m阈值 |
| 隔离ROS验证 | **5/5通过** |
| 跳动单点ROS用例 | 20个诊断周期，局部等待0次 |
| 细杆与低矮孤立点 | 单束细杆由3D支持保留；稳定孤立低点由跨帧确认保留 |
| 近处新单点 | 立即进入保护分支，并触发原0.30 m硬停 |
| 障碍移除 | 不重新发目标，自动重接原始路径 |

两项典型修复前后对照：

| 场景 | 修复前 | 修复后 |
|---|---|---|
| 两个未入全局地图的障碍 | 停滞，距目标3.51 m；等待72周期 | 到达，终点误差7.27 cm；等待1周期（0.1 s） |
| 车头43°、横向偏移0.43 m | 原地等待81周期，无成功绕行 | 到达，终点误差7.20 cm；无等待周期 |

![相同参数下的局部恢复对照](neupan_cpp_ros1/test/results/noise_recovery_20261206/recovery_comparison.png)

图中红色虚线仅标示障碍表面外0.30 m，实际验收按矩形车体边缘计算间隙。

本机14个导航场景按周期合并：平均规划17.06 ms、P95 23.17 ms、最大60.29 ms。**这是本机结果，不是工控机实时性验收。**

验证范围：43°测试是按现场条件构造的几何场景；`field_snapshot` 使用2026-12-05记录点集的静态重建，不能代表完整真实障碍表面。2026-12-06导出的bag未包含原始3D点云和完整黄色路线，本次没有宣称逐帧重放了那次现场。ROS验证运行真实两个C++节点，二维投影由测试夹具完成，没有运行外部点云转换器二进制或任何物理驱动。

## 5. 代码位置与复测

| 文件 | 改动 |
|---|---|
| `neupan_cpp_ros1/src/spatial_support.hpp`、`src/livox_local_filter_node.cpp` | 3D空间支持标记，定位输入原样保留 |
| `neupan_cpp_ros1/core/include/neupan/obstacle_evidence.hpp`、`src/neupan_node.cpp` | scan时间TF后的点确认、近点即时保护、诊断 |
| `neupan_cpp_ros1/core/src/local_avoidance.cpp` | 多锚点搜索、原路重接、连续末端连接 |
| `neupan_cpp_ros1/core/src/neupan_planner.cpp` | 原路径保存、恢复检查和旧转向等待解锁 |
| `neupan_cpp_ros1/test/core/test_obstacle_evidence.cpp`、`test_local_avoidance.cpp` | 确认、曲率、43°姿态和无新目标恢复回归 |
| `neupan_cpp_ros1/test/obstacle_evidence_ros_test.py` | 隔离ROS感知至规划验证 |
| `neupan_cpp_ros1/test/validate_live_avoidance.py` | 16个虚拟闭环场景 |

已编译环境下运行虚拟核心闭环，不会启动硬件：

```bash
cd ~/work/mvp_ws/src/neupan_cpp/neupan_cpp_ros1
source ~/work/neupan_dual_smooth_ros_build_20261126/activate.bash
python3 test/validate_live_avoidance.py \
  --backend ~/work/neupan_dual_smooth_ros_build_20261126/core/neupan_ros1_sim_backend \
  --config config/fw_mini_dual_ackermann.yaml \
  --output "$HOME/neupan_sim_results/noise_recovery_$(date +%Y%m%d_%H%M%S)"
```

上述activate路径是本机验证环境；在工控机使用其实际编译环境和backend路径。同步源码后需按[硬件流程](FW_MINI_HARDWARE_CN.md#2-更新后编译与环境)重新编译，**同时更新 `livox_local_filter_node` 和 `neupan_node`**，只复制YAML不会获得此次修复。现场TF、感知配置和权重继续使用原文件。

新诊断可用以下只读命令查看：

```bash
rostopic echo -n 1 /neupan_diagnostics
```

重点查看 `local_avoidance_reason`、`local_avoidance_strategy`、`local_search_attempts`、`local_search_expanded`、`local_search_bounds_rejected` 和 `local_route_heading_error`。等待时会区分锚点被挡、窗口内无前行路线、节点/时间预算用尽，以及延后重试；成功时可见 `analytic_bow`、`hybrid_forward`、`original_quintic` 或 `original_hybrid`。
