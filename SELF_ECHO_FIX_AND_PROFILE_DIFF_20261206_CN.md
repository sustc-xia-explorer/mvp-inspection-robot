# 自车回波剔除方案 & 直控版/导航版差异

日期：2026-12-06
涉及：本地 `/home/xiapilang/work/mvp_ws/src/neupan_cpp`、工控机 `/home/xxz/work/neupan_fw_mini_hardware_update_20261028`

---

## 第一部分：自车回波剔除（自车回避）

### 1.1 问题

在线建图时，2D 全局栅格地图会在车体周围/行驶轨迹上留下黑色障碍点（自车回波、车体自身点云）。旧的全局地图车体处理只排除**当前帧车身矩形 + 1 cm**，没有 20 cm 外的缓冲剔除；自车回波一旦被写成障碍格，会在 2D 图里留下黑点/黑带。

NeuPAN 的实时障碍链路（`fw_mini_perception.yaml` + `near_obstacle_filter.hpp`）早就有“当前帧自车盒 + 20 cm 剔除”，所以同样的障碍在实时 `/scan` 里被过滤掉，但在 2D 地图里没有被过滤。两边的车体处理不一致。

### 1.2 方案

把全局 2D 地图的车体处理**与 NeuPAN 对齐**：

- 使用当前帧车身矩形（0.495 × 0.36 m）；
- 在车身矩形外再留 **20 cm** 的剔除范围；
- 剔除区域采用**矩形外欧氏距离**（四角圆滑），与 NeuPAN 的 `distanceToFootprint` 完全同几何；
- 落在该区域内的点**不参与全局地图的障碍/空闲证据**（当前帧），避免自车回波写入 2D 栅格。

### 1.3 代码与配置改动

| 文件 | 改动 |
|---|---|
| `neupan_cpp_ros1/scripts/cloud_grid_mapping.py` | 新增 `body_clearance` 参数；把原来的 `self_return`（车身矩形 +1 cm）替换为 `current body rectangle + obstacle_min_clearance` 的 `distanceToFootprint` 掩码；剔除点不进入地图证据 |
| `neupan_cpp_ros1/scripts/fastlio_grid_map.py` | 读取 `~obstacle_min_clearance`（默认 0）并传给 `StaticGridMapper(body_clearance=...)` |
| `neupan_cpp_ros1/config/fw_mini_global_map.yaml` | 新增 `obstacle_min_clearance: 0.20` |
| `neupan_cpp_ros1/test/test_global_navigation.py` | 新增 `test_body_clearance_excludes_near_body_returns`：车侧 10 cm 的点被剔除，25 cm 的点仍标障碍 |

关键实现（`cloud_grid_mapping.py` 的 `integrate`）：

```python
body_x, body_y = c*dx+s*dy, -s*dx+c*dy
out_x = max(-L/2-body_x, 0, body_x-L/2)
out_y = max(-W/2-body_y, 0, body_y-W/2)
near_body = hypot(out_x, out_y) <= body_clearance + 1e-6
p, relative = p[~near_body], relative[~near_body]
```

与 NeuPAN 的 `distanceToFootprint` 一致：车身矩形内距离为 0，矩形外按欧氏距离计算，四角圆滑。

### 1.4 生效范围与注意事项

- 只影响**在线建图模式**（`fastlio_grid_map.py`）；`--map-file` 加载的保存地图是静态的，不会自动应用该剔除，也不会回溯清除旧地图里的历史黑格；
- 与 NeuPAN 一致，**车身 20 cm 内的真实障碍也会被排除**（这是和 `fw_mini_perception.yaml` 相同的取舍）；
- 修改后需要**重启建图流程**才会加载新代码；要重新扫描并保存新地图才能看到效果；
- 旧地图（如 `map_20261205_171236_...`、`map_20261205_181247_...`）里的历史黑格仍然存在，需重新建图。

### 1.5 验证与备份

- 本地和工控机测试：**24/24 通过**（含新增自车剔除用例）；
- 改动后文件哈希（本地=工控机）：
  - `scripts/cloud_grid_mapping.py`：`8a6b81ed1b6a9de7adad2414a2ce2ae5c190a00490af465430ac0c7f54becd26`
  - `scripts/fastlio_grid_map.py`：`dbfcdf0d2409d67c18a8aeb0c1f0518ed47d6502cb5c55cc10ba56c2bd7f313d`
  - `config/fw_mini_global_map.yaml`：`a8bbc22c48818dba5c26b60be0832b5335b513e7bfc2fb8909255169ef6ef07a`
  - `test/test_global_navigation.py`：`962c3c49587147a629861d99bd521267ad2be638758bc7a0b5de34c33c2ac335`
- 改动前备份：
  - 本地：`/home/xiapilang/work/neupan_selfecho_fix_20261205/neupan_cpp_local_before_selfecho_20261205_180559.tar.gz`（140 MB，sha256 `5fe19dab…`）及 `before/` 下 4 个文件 + `MANIFEST.sha256`
  - 工控机：`/home/xxz/neupan_deploy_backups/neupan_fw_mini_hardware_update_20261028_before_selfecho_20261205_180615.tar.gz`（53 MB，sha256 `5bb13eab…`）及 `selfecho_fix_20261205/before/` + 清单

### 1.6 与地面修复的关系

Codex 在 2026-12-05 先做了地面处理修复（每次观测重拟合地面、地面端点提供空闲证据、清除历史误占、车体占地清除），解决的是“固定地面平面漂移导致地面被误标障碍、黑格永久保留”。本次自车回波剔除解决的是**车身附近的自身点云被写进地图**，两者互补，互不改动对方的逻辑。

---

## 第二部分：直控版 vs 导航版

### 2.1 入口与运行时差异

| 项目 | 直控版 | 导航版 |
|---|---|---|
| 启动脚本 | `script/start_fw_mini.sh` | `script/start_fw_mini_navigation.sh`（内部 `exec start_fw_mini.sh --global-navigation`） |
| bringup profile | `PROFILE = config/fw_mini_dual_ackermann.yaml` | `NAVIGATION_PROFILE = config/fw_mini_dual_ackermann_navigation.yaml` |
| 全局规划 | **没有全局 A\***；`/neupan_goal` 直接给局部规划器生成直线初始路径 | `fw_mini_global.launch` + `fw_mini_global_planner.py`，A\* 输出 `/initial_path` 给 NeuPAN |
| `external_path_timeout` | `0.0`（直接目标/waypoints） | `1.2`（等待全局路径） |
| 地图 | 不要求全局栅格 | 在线 `fastlio_grid_map`，或 `--map-file` 加载保存地图（`saved_map_navigation`）+ `OccupancyGrid` |
| 典型用途 | 近距离直连目标、现场调试 | 全局导航、A\*、保存地图加载 + 手动起点定位 |
| 速度/加速度/转向/停车参数 | 与导航版相同 | 与直控版相同 |

`--map-file` 只能和 `--global-navigation` 一起用（bringup 会拒绝单独使用）。两边共用同一套 bringup、CAN、底盘驱动、桥接和安全检查。

### 2.2 当前配置差异（2026-12-05 对齐后）

两份 YAML 现在**功能上完全相同**，逐行 diff 只有**第一行注释**不同：

```diff
- # 2026-12-04 direct entry: navigation settings with simulation speed limits ...
+ # 2026-12-05 navigation entry: simulation speed limits ...
```

文件哈希：

- 直控：`caa593c4f1d86bd6e26df6019e66fd78831f61cc373dd37184997b44b26fbc78`
- 导航：`c7a090fd9a6d4e484005bb1b5f2755306b4523021aca384ee5afb76eb67ddb34`

（哈希不同仅因为第一行注释。）

两份文件当前共同的关键值：

| 参数 | 值 |
|---|---|
| `profile` | `FW-4WS-SMOOTH-NAV-V1` |
| `ref_speed` | 0.15 m/s |
| `robot.max_speed` | [0.18, 0.40]（前进 m/s，偏航 rad/s） |
| `robot.max_acce` | [0.20, 0.60]（m/s²，rad/s²） |
| `collision_threshold` | 0.40 m（车体轮廓停车阈值） |
| `wheel_speed_limit` | 0.30 m/s |
| `heading_enter` / `corner_angle` | 100° / 100° |
| `continuous_turns` / `curvature_reference` | true / true |
| `lookahead` | 0.45 |
| `arrive_index_threshold` | 8 |
| `adjust.q_s` / `p_u` | [4.0, 4.0, 1.0] / 1.0 |
| `adjust.d_max` / `d_min` | 0.24 / 0.14 |
| 2D 地图 `obstacle_min_clearance` | 0.20 m |

> 说明：YAML 里的 `profile` 两边都是 `FW-4WS-SMOOTH-NAV-V1`；bringup 的显示/清单标签仍按入口区分（直控显示 `FW-4WS-FRONT-V1.1`，导航显示 `FW-4WS-SMOOTH-NAV-V1`）。这是显示层的差异，不影响规划。

### 2.3 历史差异（对齐前，供理解演进）

在 2026-12-04/05 对齐之前，两份配置差异较大：

| 参数 | 旧直控版 | 导航版 |
|---|---|---|
| `heading_enter` / `corner_angle` | 30° / 35°（大角度先停再原地转） | 100° / 100°（滚动转弯） |
| `continuous_turns` / `curvature_reference` | false / 未启用 | true / true |
| `lookahead` | 0.24 | 0.45 |
| `q_s` / `p_u` | [6,6,3] / 0.7 | [4,4,1] / 1.0 |
| `d_max` / `d_min` | 0.26 / 0.16 | 0.24 / 0.14 |
| `arrive_index_threshold` | 1 | 8 |
| 速度 | 0.30 / [0.30, 1.20] / [0.20, 0.60] | 0.30 / [0.30, 1.20] / [0.20, 0.60] |

演进过程：

1. 直控版先把阈值/连续转弯/权重等方法对齐导航版，并改用仿真速度；
2. 现场人工测试效果很好，摆头（左右振荡）问题解决；
3. 随后把导航版速度参数也同步为仿真值（0.15 / 0.18 / 0.40，加速度 0.20 / 0.60）；
4. 现在两份配置只剩第一行注释不同。

详细变更记录见 `CHANGES_20261126_20261204.md`。

### 2.4 行为差异总结

- 现在**真正的差异在入口和全局规划层**，不在规划参数：
  - 直控：无全局 A\*，目标直接变成局部直线参考路径，适合近距离/调试；
  - 导航：A\* + 全局栅格地图 + `/initial_path`，支持保存地图加载和手动起点；
- 两份 YAML 参数一致，所以速度、加速度、转弯、停车等局部行为相同；
- 两者共用同一个 `d_max=0.24 < collision_threshold=0.40` 的局部避障限制（见 `LOCAL_AVOIDANCE_ROOT_CAUSE_20261205_CN.md`）；
- 导航版额外要求全局 A\* 通过起点检查：`safety_margin=0.45` + 车体半径 0.306 m，未知区域视为 blocked；直控版没有这个全局起点检查；
- 保存地图模式下全局地图是静态的，实时障碍只进局部规划器；在线建图模式下全局栅格会随 `/cloud_registered` 更新。

### 2.5 关键文件索引

| 内容 | 位置 |
|---|---|
| 直控配置 | `neupan_cpp_ros1/config/fw_mini_dual_ackermann.yaml` |
| 导航配置 | `neupan_cpp_ros1/config/fw_mini_dual_ackermann_navigation.yaml` |
| 入口选择 | `script/fw_mini_bringup.py:25-26`、`:110`、`:147` |
| 导航入口 | `script/start_fw_mini_navigation.sh` |
| 全局规划 launch | `neupan_cpp_ros1/launch/fw_mini_global.launch` |
| 2D 建图/保存地图 | `neupan_cpp_ros1/scripts/fastlio_grid_map.py`、`cloud_grid_mapping.py` |
| 保存地图加载 | `neupan_cpp_ros1/scripts/saved_map_navigation.py` |
| 自车剔除配置 | `neupan_cpp_ros1/config/fw_mini_global_map.yaml`（`obstacle_min_clearance: 0.20`） |
| 自车剔除实现 | `neupan_cpp_ros1/scripts/cloud_grid_mapping.py`（`body_clearance`、`near_body`） |
| 自车剔除测试 | `neupan_cpp_ros1/test/test_global_navigation.py`（`test_body_clearance_excludes_near_body_returns`） |
| 局部避障根因 | `LOCAL_AVOIDANCE_ROOT_CAUSE_20261205_CN.md` |

---

## 备注

- 本文档记录的是 2026-12-05/06 的最终状态；直控版与导航版当前的功能配置相同，差异主要在入口/全局规划层。
- 自车回波剔除只对**新扫描/新保存的在线地图**生效；旧地图不会自动修复。
- 所有改动前的版本都有整份 tar + 单文件备份，恢复路径见 1.5。
