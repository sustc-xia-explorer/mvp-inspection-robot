# 保存地图后重启导航：2026-12-05更新

本次实现二维/三维配对地图保存、重新加载、RViz手动起始位姿和全局/局部导航。2026-12-05已通过SSH部署到工控机，完成隔离闭环仿真以及真实雷达的静止保存/重启加载验收；未启动底盘驱动或运动桥接。统一环境入口不变，详见[部署报告](IPC_SAVED_MAP_DEPLOYMENT_20261205_CN.md)。

## 操作

首次建图：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028
bash script/start_fw_mini_navigation.sh --rviz \
  --map-2d-dir "$HOME/neupan_maps/2d" \
  --map-3d-dir "$HOME/neupan_maps/3d"
```

保持桥接禁用，用手柄扫图，停车后另开已加载环境的终端保存：

```bash
source ~/neupan_omni_hardware_build/activate.bash
rosservice call /fastlio_grid_map/save_map "{}"
```

一条命令保存二维PGM/YAML、配对session JSON和三维PCD。记录返回的YAML路径，正常退出终端A；无需等FAST-LIO退出才生成配对PCD，也不需要 `--save-pcd`。

下次启动：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028
bash script/start_fw_mini_navigation.sh --rviz \
  --map-file "$HOME/neupan_maps/2d/替换为实际保存的文件名.yaml"
```

保持停车和桥接禁用，在RViz的 **2D Pose Estimate** 中点选当前车辆中心并拖出车头方向。等待 `/fw_mini/localization_ready` 为True，核对实时扫描与旧地图重合，再选择导航终点、检查路线并手动使能。完整流程见[操作手册第5节](FW_MINI_MAPPING_TO_NAVIGATION_CN.md#5-用手柄扫图保持同一fast-lio会话)。

## 实现范围

- `fastlio_grid_map.py`：同一快照导出二维与三维地图，三维为 `map` 系XYZ，保留地面与高处返回，4 cm体素去重，三维点数不限；点云写入磁盘缓存，保存时分块导出PCD。加载也不设固定点数上限。
- `map_bundle.py`：配对元数据、原子文件写入、PGM/PCD解析、SHA256校验和完整刚体坐标对齐。移动地图时保留2d/3d的相对目录结构。
- `saved_map_navigation.py`：发布保存的二维栅格与三维点云；收到 `/initialpose` 后计算 `map_T_camera_init = map_T_base_requested * inverse(camera_init_T_base_live)`，保留保存的地面/车体高度关系。
- 加载模式只发布现场 `body → base_link` 安装TF，原静态 `map → camera_init` 不启动；由手动起点节点发布新会话的动态对齐。现场TF文件内容不变。
- 定位未完成、断流、原点跳变、定位节点退出时使全局路径无效；重新定位会取消旧目标。使能或运动状态下重新标注起点会拒绝并停车，禁止在运动中跳变坐标。
- 控制配置仍为参考0.15 m/s、最大0.18 m/s / 0.40 rad/s、加速度0.20 m/s² / 0.60 rad/s²、6档和40 cm停车；DUNE、底盘映射及感知近点过滤未改。

该方法是手动位姿初始化加FAST-LIO后续里程计，**没有自动地图匹配纠偏**。三维PCD用于保存和可视化，当前规划仍使用二维地图及实时扫描；旧PCD不会注入FAST-LIO内部地图。操作者应检查初始标注精度，长距离累计漂移也仍需考虑。

## 本地验证

纯逻辑测试：地图文件/对齐14项、地图/全局规划17项、启动流程26项（含部署时补充的退出清理回归），合计 **57/57通过**；当前ROS1工程构建通过。launch静态展开确认：建图模式仅启地图节点/A*，加载模式改启保存地图节点/A*。

隔离ROS测试先在第一套master中进行合成扫图、保存，然后关闭全部进程；第二套master加载同一地图，采用不同里程计原点和约30°倾斜的坐标系，手动初始化后由真实C++ NeuPAN控制有限转向速率虚拟底盘绕障。

| 指标 | 最终加载测试 |
|---|---:|
| 二维栅格往返一致 | PASS，未知区域保持未知 |
| 三维PCD加载 | 2438点，独立保存目录 |
| 初始化前禁止导航 | PASS |
| 绕障到达 | PASS |
| 行驶时间 | 63.10 s |
| 最小真实车身净距 | 63.12 cm |
| 终点位置误差 | 6.52 cm |
| 碰撞 / 失败QP周期 | 0 / 0 |
| 平均局部规划耗时 | 26.01 ms |
| 已使能时重标起点停车 | PASS |
| 里程计丢失停车、恢复后要求重标 | PASS |
| 定位节点退出停车 | PASS |
| 重新初始化不恢复旧目标 | PASS |
| 真实底盘/物理速度话题 | 未启动/未发布 |

![重启加载后的C++虚拟底盘绕障](neupan_cpp_ros1/test/results/saved_map_20261205/loaded_navigation.png)

上述是合成传感器和手动指定真值起点下的接口/闭环验证，不是实际地图重定位精度或实车动力学验收。初始化数值误差接近浮点零仅证明变换计算正确，不代表用户鼠标点选能达到该精度。

结果：`neupan_cpp_ros1/test/results/saved_map_20261205/ros_roundtrip_v2/`（完整保存/重启闭环）、`loaded_final/`（加入起点有效区及原点跳变检查后的最终复测）。重跑：

```bash
source ~/neupan_omni_hardware_build/activate.bash
pkg="$(readlink -f "$(rospack find neupan_cpp_ros1)")"
python3 "$pkg/test/ros1_saved_map_test.py" \
  --output "$HOME/neupan_sim_results/saved_map_$(date +%Y%m%d_%H%M%S)"
```

测试自动建立独立ROS master，不连接实车master，不运行CAN或真实桥接。

## 工控机结果

完整保存/重启闭环同样通过：零碰撞/失败QP，行驶63.09 s、最小净距63.31 cm、终点误差7.08 cm、平均局部规划26.30 ms。

真实雷达仅感知验证保存并加载了43201点PCD，二维栅格往返一致，未标起点时没有车辆位姿；通过 `/initialpose` 给入静止保存时的位姿后，TF对齐成功。过程中没有 `/ctrl_cmd`、`/cmd_vel` 或 `/neupan_cmd_vel` 发布者，CAN保持DOWN。此图仅原地验收，正式导航需遥控扫完整场地。

部署时还修复了 `Supervisor.close()` 漏清理全局launch的问题：现已关闭全局节点和其子进程，并保证未来新增的自有辅助节点也在master之前退出；正常重启不再残留这类进程。


## 2026-12-05：二维图黑块与经过轨迹残留修复

现场图 `map_20261205_171236_423069_4baef0.yaml` 的三维点云为388844点，文件保存完整；二维为空闲3527格、障碍22343格、未知334130格。当前三维点数仍在增长，问题位于二维投影。车辆当前位置的初始化地面平面与当前实采拟合相差约8 cm，超过3 cm障碍高度门限；旧逻辑永久保留命中，且只把车体内的未知格清空，造成地面误占和轨迹黑块。

修正：

- `ground_z: auto` 每次观测重拟合有充分支持的地面，优先主要地面而非少量较低噪声点；无支持时保留上一平面，不改安装TF。
- 地面端点也提供空闲空间证据，不再必须看到墙体才能标为空闲；射线仍在已占据格停止，单条高射线不清除低障碍。
- 原障碍格需要连续地面观测才能清除；同一格同时看到地面和小障碍时，障碍优先。2 Hz下通常需要约1～1.5 s连续确认。
- 将实际车体矩形覆盖处写为空闲，清理已走过位置的旧黑块；不扩大清空范围，不生成后方虚拟可通行扇区。
- 三维无点数上限、4 cm体素、8 m输入范围、底盘/运动参数和TF均不变。

实采单视野重复回放，连续确认后清除1700个旧误占格，车体占地另清除71格；这不是整张地图的修复或实车导航验收。全局地图回归23/23、地图保存加载17/17、一键启动26/26通过；隔离ROS的保存→重启加载→手动起点→导航通过，零碰撞、零失败QP。

旧图保留用于对照。代码更新需要重启建图进程才生效；新流程下重新扫描并另存一组配对地图，避免把已累计的历史误占直接用于导航。诊断中的 `ground_updated`、`ground_points`、`floor_cleared_cells`、`traversed_cleared_cells` 用于确认新逻辑工作。
