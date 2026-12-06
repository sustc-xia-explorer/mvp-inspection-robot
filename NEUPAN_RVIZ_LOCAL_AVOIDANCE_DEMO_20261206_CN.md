# NEUPAN RViz 实时避障 Demo（车头前 180°）— 2026-12-06

## 1. 目标

做一个可以人工交互的 RViz demo：

1. 用 RViz 的 **2D Nav Goal** 点选终点；
2. 用 **Publish Point** 在车前方点一下，生成一个只存在于实时 scan 里的障碍物；
3. 观察绿色全局 A* 路径保持直线（静态地图里没有这个障碍物），小车靠局部规划绕过去并到达终点。

雷达按现场条件限制为**车头前方 180° 扇形**：

- `angle_min = -π/2`，`angle_max = +π/2`，`beams = 181`；
- 车后方的点不会被 scan/局部规划看到，点在那里不会触发避障。

## 2. 涉及文件

| 文件 | 作用 |
| --- | --- |
| `launch/sim_local_avoidance_demo.launch` | demo 入口，复用 `sim_complete.launch`，默认启动 RViz |
| `config/scenario_local_avoidance_demo.yaml` | 起点 `(-4,0,0)`、默认终点 `(4,0)`、前 180° 雷达、8 m 量程 |
| `config/maps/corridor_local_avoidance_demo.yaml` | 10 m × 6 m 走廊，只有四周墙进入静态地图 |
| `rviz/fw_mini_sim.rviz` | 固定坐标系 `neupan_sim/map`；工具栏带 `2D Nav Goal`、`Publish Point`（topic `/neupan_sim/clicked_point`） |
| `scripts/rviz_sim.py` | 世界仿真；点击点加入 `live_circles`，只进实时 scan / 碰撞检测，不进静态地图和全局 A* |

点击的障碍物默认为半径 **0.2 m** 的圆柱（红色 Marker，topic `/neupan_sim/live_obstacles`），
参数为 `~live_obstacle_radius`（默认 0.2）。

## 3. 运行方法

本机（xiapilang）的 ROS1 运行环境没有 `rviz`，只能 headless 验证；要看 RViz 界面需要在
装了 RViz 的机器（例如工控机）上运行。

本机 headless：

```bash
source ~/work/neupan_dual_smooth_ros_build_20261126/activate.bash
source ~/work/neupan_dual_smooth_ros_build_20261126/devel/setup.bash
roslaunch neupan_cpp_ros1 sim_local_avoidance_demo.launch use_rviz:=false
```

有 RViz 的机器（工控机已部署，直接可用）：

```bash
source /opt/ros/noetic/setup.bash
source /home/xxz/neupan_saved_map_ws_20261205/devel/setup.bash
roslaunch neupan_cpp_ros1 sim_local_avoidance_demo.launch
```

工控机上 `rviz` 已安装（`/opt/ros/noetic/bin/rviz`），但需要在有图形界面的桌面会话里启动。

## 4. RViz 操作步骤

1. 启动后小车在 `(-4, 0)`，车头朝 +x；静态地图里只有走廊墙，全局 A* 是沿 y=0 的直线。
2. 选择 **2D Nav Goal**，点在 `(4, 0)` 附近，给全局终点。
3. 选择 **Publish Point**，在小车前方至少 **2 m** 处点一下（例如 `(0, 0)` 或 `(1, 0)`）。
   红柱出现，只进入 `/neupan_sim/scan`。
4. 观察：
   - 绿色全局路径始终是直线，没有被修改；
   - 小车局部参考绕开红柱（最大横向偏移约 0.9 m），然后回到 y=0 并到达终点；
   - `/neupan_sim/diagnostics` 里 `local_avoidance_replans >= 1`、
     `local_avoidance_active=true`，运动阶段以 `forward_tracking` 为主。
5. 清除点击障碍：

```bash
rosservice call /neupan_sim/world/clear_live_obstacles "{}"
```

**注意点击距离**：如果障碍物点在离车头小于约 1.5 m 的地方，局部参考修复找不到满足
`collision_threshold 0.35 + clearance_margin 0.16` 的可行绕行（双阿克曼转弯半径和
换道距离不够），小车会停车并报 `motion_phase=local_avoidance_waiting`、
`local_avoidance_blocked=true`。这是预期的安全行为，不是 demo 故障。

## 5. 已完成的验证（本机 headless）

### 5.1 默认场景：起点 `(-4,0)`，终点 `(4,0)`，起点处点击障碍 `(0,0)`，r=0.2

| 指标 | 结果 |
| --- | --- |
| 是否到达 | 是，终点 `(3.9279, 0.0138)` |
| 最大横向偏移 | **0.9199 m** |
| `local_avoidance_replans`（运行中最大值） | **2** |
| `local_avoidance_active` 诊断帧数 | 586 |
| `local_avoidance_blocked` 诊断帧数 | 0 |
| 运动阶段 | `forward_tracking` 587，`tracking` 30 |

### 5.2 起点 `(0,0)`，终点 `(4,0)`，起点处点击障碍 `(2,0)`，r=0.2

| 指标 | 结果 |
| --- | --- |
| 是否到达 | 是，终点 `(3.9304, 0.0089)` |
| 最大横向偏移 | **0.8865 m** |
| `local_avoidance_replans`（运行中最大值） | **1** |
| `local_avoidance_active` 诊断帧数 | 300 |
| `local_avoidance_blocked` 诊断帧数 | 11（起步瞬间，随后成功重规划） |

### 5.3 反例：车已经开到 x=0.90 才点击障碍 `(2,0)`（只剩 1.1 m）

| 指标 | 结果 |
| --- | --- |
| 是否到达 | 否 |
| 停车位置 | `(1.0440, 0)` |
| `local_avoidance_replans` | 0 |
| `local_avoidance_blocked` 诊断帧数 | 731 |
| 最后运动阶段 | `local_avoidance_waiting` |

说明：不是所有点击都能绕过；距离太近时局部修复会明确判定“没有可行绕行”并停车，
不会修改全局路径，也不会硬挤过去。

## 6. 诊断字段

`/neupan_sim/diagnostics`（`st.name == "neupan"`）：

- `local_avoidance_active`：当前是否使用修复后的局部参考；
- `local_avoidance_blocked`：当前是否判定标称路径被挡住且无可行绕行；
- `local_avoidance_replans`：本次运行累计重规划次数（到点后节点 reset 会归零，
  所以要看运行过程中的最大值，而不是最后一条）；
- `motion_phase`：`forward_tracking` / `local_avoidance_waiting` 等；
- `collision_threshold`：0.35 m；
- `kinematics`：`dual_ackermann`。

## 7. 与全局地图的关系

- 点击障碍只进入 `World.live_circles`，进而进入实时 `scan`、真实碰撞检测和局部规划；
- 静态 2D 地图 / 全局 A* 完全不知道这个障碍，绿色全局路径始终保持直线；
- 所以这个 demo 验证的是“全局静态地图 + 实时 scan 局部避障”的组合，而不是重新做全局规划。

## 8. 部署与备份

### 8.1 本地

本次 180° demo 修改前的工作区备份：

- `/home/xiapilang/work/neupan_local_avoidance_demo_20261206/backup_20261206_131500/before_180_verified/`
  - 5 个 demo 文件 + 3 个 headless 驱动脚本 + `SHA256SUMS`；
- 更早的 12-05/12-06 完整备份与 360° 版本归档仍在
  `/home/xiapilang/work/neupan_local_avoidance_demo_20261206/backup_20261206_125601/`。

### 8.2 工控机

2026-12-06 13:07 已把 5 个 demo 文件部署到工控机仓库：

```
/home/xxz/work/neupan_fw_mini_hardware_update_20261028/neupan_cpp_ros1/
```

部署前备份（只备份被覆盖的 2 个已有文件；launch/scenario/map 是新增）：

```
/home/xxz/neupan_deploy_backups/rviz_demo_20261206/before/
/home/xxz/neupan_deploy_backups/rviz_demo_20261206/SHA256SUMS.before
```

工控机上的 `rviz_sim.py` 是 catkin devel relay，直接执行
`saved_map_ws_20261205/src/neupan_cpp_ros1/scripts/rviz_sim.py`（指向上述仓库），
所以只复制源文件、不需要重新构建。工控机 headless 验证结果（2026-12-06 13:09）：

| 指标 | 结果 |
| --- | --- |
| 场景 | 起点 `(-4,0)`，终点 `(4,0)`，起点处点击障碍 `(0,0)`，r=0.2 |
| 是否到达 | 是，终点 `(3.9299, -0.0030)` |
| 最大横向偏移 | 0.8942 m |
| `local_avoidance_replans`（运行中最大值） | 2 |
| `local_avoidance_active` 诊断帧数 | 587 |
| `local_avoidance_blocked` 诊断帧数 | 0 |
| 输出 | `/home/xxz/neupan_sim_results/local_avoidance_demo_20261206/` |

工控机上用 RViz 界面运行时，把 `use_rviz:=false` 去掉即可（默认就是 `true`）。
