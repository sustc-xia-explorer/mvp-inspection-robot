# FW-mini：FAST-LIO 建图、双阿克曼 A* 与 NeuPAN 整体验证

> 2026-12-05：当前完整操作、最新速度参数、扫图/保存/导航顺序及单独launch的限速匹配见[从扫图到实车导航完整流程](FW_MINI_MAPPING_TO_NAVIGATION_CN.md)。本文以下保留12月3～4日的算法与测试记录，其中0.30 m/s、1.20 rad/s等旧值不再是当前默认值。

2026-12-04：按本次要求设置参考/最大线速度0.30m/s、最大角速度1.20rad/s（约68.75°/秒），轮速约束同步设为0.30m/s，转弯仍受轮速与曲率联动限幅。线/角加速度上限仍为0.20m/s²与0.60rad/s²。参数在下一次启动生效，桥接仍默认禁用；本次速度设置不等于已修复实测速度接近零时的起转受限问题，历史低速仿真结果也不作为本次速度的实车验收。

2026-12-04修正了扫描先于TF到达几毫秒时误触发锁停的问题，保留原超时与停车保护。现场原因、修复与隔离测试见[扫描/TF同步说明](neupan_cpp_ros1/SCAN_TF_SYNC_CN.md)。

2026-12-03，新增 `FW-4WS-SMOOTH-NAV-V1`。将当前双阿克曼仿真使用的8邻域A*、净距代价、Bezier平滑、车头连续起步连接和朝向栅格备用搜索接到实机地图上。仿真和实机共用 `grid_astar.py` / `dual_ackermann_global.py`；实机不再读取仿真中的预设矩形障碍。

新入口为 `script/start_fw_mini_navigation.sh`。原 `start_fw_mini.sh` 的无全局模式仍保留；加 `--global-navigation` 与新入口等价。没有自动发送目标，也不会自动使能桥接。

## 数据流

```mermaid
flowchart LR
  L[MID360S + IMU] --> F[FAST-LIO2]
  F --> C[/cloud_registered]
  C --> M[fastlio_grid_map.py]
  M --> G[/fw_mini/global_map]
  T[map → base_link TF] --> A[双阿克曼 A*]
  G --> A
  R[RViz /neupan_goal] --> A
  A --> P[/initial_path]
  P --> N[NeuPAN C++ DUNE / NRMP / PAN]
  S[实时 /scan] --> N
  N --> B[现有6档硬件桥接]
  B --> D[FW-mini 驱动 /ctrl_cmd]
```

FAST-LIO的原安装TF、内外参、8m感知链路、CAN映射、底盘驱动及桥接协议均保留。新导航配置从已验证的连续转弯参数生成，停车阈值保留实机的 **0.40 m**。一键脚本按2026-12-04本次要求设置：参考与最大线速度 **0.30 m/s**、角速度上限 **1.20 rad/s**，轮速约束 **0.30 m/s**。

## 工控机启动

当前工程：`~/work/neupan_fw_mini_hardware_update_20261028`。2026-12-04扫描同步修复使用独立编译环境 `~/neupan_scan_sync_build_20261204/activate.bash`；原 `~/neupan_omni_hardware_build/activate.bash` 会加载它，并继续继承12月3日的全局导航依赖。正在运行的旧进程不会因更新环境文件而自动替换。

在工控机图形桌面终端运行：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028
bash script/start_fw_mini_navigation.sh --rviz
```

顺序为雷达→现场TF→原始点云过滤→FAST-LIO→实时扫描→全局地图/A*→原厂驱动→NeuPAN/桥接。原厂驱动按既有配置使能电机；运动桥接保持 `DISABLED`，需要操作者另行使能。原地重新定向仍需要原有的现场扫掠空间许可，不因为全局地图显示空闲就自动放行。

先在桥接禁用状态完成扫图，并保持该启动进程和FAST-LIO不退出。在RViz检查：

- `FAST-LIO observed global map` 显示已观测的2D栅格，灰色为未知。
- `Global A-star path` 显示A*全局路线；`Reference path` 和 `NeuPAN prediction` 显示局部参考与预测。
- 用 `2D Nav Goal` 在已观测区域选择目标；先确认全局路线，再进行原有的低速实机验证。

只启动建图和全局路径预览，不启动CAN驱动、局部规划器或桥接：

```bash
bash script/start_fw_mini_navigation.sh --perception-only --rviz
```

预览和完整模式分别运行时都会创建本次地图。退出预览再重新启动完整流程会重启其拥有的FAST-LIO并重新建图；不要把此前保存的地图直接套入新的FAST-LIO坐标原点。若准备在同一会话完成扫图和导航，直接使用上面的完整入口并保持桥接禁用来扫图。

只读检查和取消目标：

```bash
source ~/neupan_omni_hardware_build/activate.bash
rostopic echo -n 1 /fw_mini/map_diagnostics
rostopic echo -n 1 /fw_mini/global_diagnostics
rostopic echo -n 1 /initial_path/header
rosservice call /fw_mini_global_planner/cancel "{}"
```

全局诊断 `path_valid: True` 表示当前有可用路线。确认现场条件和原有底盘反馈后，仍由操作者手动执行：

```bash
rosservice call /fw_mini_bridge/enable "data: true"
```

规划失败、取消或输入失效会让局部规划器停车，并通过现有急停链路禁用桥接；故障解除不自动恢复实车运动。Ctrl+C结束本次流程并关闭其拥有的节点。

## 地图生成和保存

地图节点订阅FAST-LIO去畸变并注册后的 `sensor_msgs/PointCloud2`，按消息时间戳变换到 `map`，而不是改点云的frame名称。保留距离传感器8m以内、离地0.03～1.00m的返回，投影为5cm栅格。`ground_z: auto`在初始化时从低处、分布足够宽的点拟合近水平地面，随后固定地面平面；没有可靠地面时等待，不发布假定可通行地图。诊断给出 `ground_plane`。

现场安装TF已重调过姿态、保留过平移，两条静态变换不必互逆，不能假定base_link的Z就是真实地面。新地图用实际地面拟合独立处理高度，不改现场TF。另行量测地面高度后也可将 `ground_z` 设为地图中的数值，关闭自动拟合；`ground_expected_z`默认0m是自动拟合的搜索参考。

每个高度切片内的有效返回都可占据栅格，包括单个小障碍点。可见射线只把未知格标为空闲，不擦除已占据格，也不在车后方凭空补自由空间。全局地图使用FAST-LIO定位分支的点云，避障分支原有的20cm近点移除设置没有扩展到建图分支。

这是静态地图积累：人、临时箱子等也会留下占据格，移走后不会自动擦除。现场扫图应据此选择场景；需要重建时重新开始该地图会话。实时局部避障继续读取当前 `/scan`。

保存PGM/YAML二维地图：

```bash
rosservice call /fastlio_grid_map/save_map "{}"
```

服务返回实际YAML路径；一键入口保存在本次 `~/neupan_hardware_results/startup_*/maps/` 下，每次使用不同文件名。保存文件附带会话说明JSON。FAST-LIO默认不累积完整PCD；需要同时保存3D点云时，启动命令另加 `--save-pcd`，正常退出后按原流程保存到FAST-LIO的 `PCD/scans.pcd`。

本次支持**同一FAST-LIO会话里的建图与导航**。保存PGM/PCD不等于具备重启后的地图定位：FAST-LIO重新启动后，必须重新建图或另外接入已保存地图的重定位，再使用旧地图。此次没有引入跨会话重定位或回环优化。

## 参数与算法

| 文件 | 用途 |
|---|---|
| `neupan_cpp_ros1/config/fw_mini_dual_ackermann_navigation.yaml` | 本次局部规划配置：连续转弯、曲率参考、40cm停车 |
| `neupan_cpp_ros1/config/fw_mini_global_map.yaml` | 地图尺寸30×30m、5cm分辨率、2Hz更新、高度切片、8m范围 |
| `neupan_cpp_ros1/config/fw_mini_global_planner.yaml` | 全局A*净距、平滑、规划预算及重规划偏差 |
| `neupan_cpp_ros1/launch/fw_mini_global.launch` | 仅全局地图及A*节点，可接已有感知 |

全局车身净距至少为 `max(safety_margin, collision_threshold + stop_margin_extra)`，当前为 **0.45 m**；还包含栅格离散化的保守裕量。未知区域和地图边界均不可通行；目标落在未知、障碍或不可连接区域时不生成直线替代路径。窄走廊若不满足净距，结果会是无路，不能沿用8cm仿真阈值下的通过率。

A*通常使用外接圆膨胀、净距代价、路线简化和检查过的Bezier平滑。圆形膨胀拒绝的情况可进入同一朝向栅格备用搜索，按矩形轮廓保守检查；起步连接沿车头方向，受滚动转向角/曲率限制。不是额外替换成另一个ROS `move_base` 全局规划器，也不把这套8朝向搜索称为连续状态Hybrid A*。

路径以5Hz更新有效时间戳；相同路径只续期，不重置局部轨迹进度。局部节点设置 `external_path_timeout=1.2` 后只接收全局路径，关闭直接目标/waypoint入口；空路径、过期路径或全局节点退出都会停车。地图/位姿超时也使全局路径失效。全局图搜索预算为2s，局部控制仍为10Hz。

## 已完成的隔离验证

本地及工控机均使用独立ROS master和合成的已注册点云，运行真实地图节点、全局A*、C++ NeuPAN以及有限转向速率的4WS虚拟底盘。先模拟多视点扫图，再闭环绕过中间障碍物；局部只提供前方180°扫描。

| 指标 | 本地 | 工控机 |
|---|---:|---:|
| 完整绕障到达 | PASS | PASS |
| 行驶墙钟时间 | 44.98 s | 45.05 s |
| 碰撞 | 0 | 0 |
| 最小真实车身净距 | 68.41 cm | 68.41 cm |
| 终点误差 | 4.81 cm | 3.98 cm |
| 平均局部规划耗时 | 21.87 ms | 22.65 ms |
| 失败QP周期 | 0 | 0 |
| 地图保存 / 不可达目标停车 | PASS | PASS |
| 地图断流 / 全局节点强制退出停车 | PASS | PASS |
| 禁止直接目标绕过A* | PASS | PASS |

测试没有启动真实CAN/底盘桥接，没有发布真实 `/ctrl_cmd`。以上不是实体扫图、真实雷达盲区或实车动力学验收；虚拟底盘采用导航配置的0.15m/s参考速度；该报告形成时实机限速0.05m/s。本次实机入口改为0.30m/s与1.20rad/s后，仍需重新验证导航与实车动力学；上述历史结果不代表本次速度下的表现，不能把约45s直接当作实车运行时间。

工控机结果：`~/neupan_sim_results/global_navigation_ipc_20261203_ground_final/`，构建/验证日志：`~/work/neupan_global_navigation_update_20261203/`。代码覆盖前备份：`~/neupan_deploy_backups/global_navigation_20261203_01/`。

本地汇总、轨迹和绘图见[整体验证结果](neupan_cpp_ros1/test/results/global_navigation_20261203/README.md)。17项地图/全局单元测试、4项原双阿克曼全局测试、22项启动流程检查通过；工控机C++核心6组测试通过。

![全局地图、参考路径与虚拟底盘跟踪](neupan_cpp_ros1/test/results/global_navigation_20261203/pipeline_validation.png)

## 复测

```bash
source ~/neupan_omni_hardware_build/activate.bash
pkg="$(readlink -f "$(rospack find neupan_cpp_ros1)")"
python3 "$pkg/test/ros1_global_navigation_test.py" \
  --output "$HOME/neupan_sim_results/global_navigation_$(date +%Y%m%d_%H%M%S)"
```

该测试自行创建独立master，不接入当前实车master。源码依赖新增的 `numpy`、`scipy` 已在这台工控机核对；新机器可安装 `python3-numpy python3-scipy` 后按原 `tools/build_hardware.sh` 编译。
