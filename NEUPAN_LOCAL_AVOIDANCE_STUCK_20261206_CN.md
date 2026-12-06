# NEUPAN 局部避障“选定绕行后卡在等待”问题记录

> 后续处理：已在本地增加原始路径重接、多锚点前行搜索和旧转向等待恢复，参数未改。[修复实现和验证结果](NEUPAN_NOISE_AND_RECOVERY_FIX_20261206_CN.md)。本文按原始路径估算的0.80 rad不能直接证明当前局部路线触发了0.6门限，新诊断会给出实际检查的路线方向差。以下保留修复前记录。

- 日期：2026-12-06
- 现场：FW-mini 4WS 直控版
- 配置：`config/fw_mini_dual_ackermann.yaml`
- 现象：障碍移开后小车仍然不动；RViz 里右侧通路清晰，人判断“只要右转就能到终点”，但诊断一直是 `local_avoidance_waiting`
- 结论：**不是超时，也不是桥接/急停故障；局部避障只围绕当前 `dual_route_` 做局部修复，不会自动回到原始路径，也不会倒退。当前绕行参考仍被挡，且前向局部搜索没有找到新的可行解，所以保持等待。**

![RViz 现场：右侧通路可见，车辆仍在等待](images/local_avoidance_stuck_20261206.png)

## 1. 现场证据

### 1.1 车辆位姿与障碍

| 项目 | 数值 |
| --- | --- |
| 车辆位姿 | `x≈0.759, y≈0.426, yaw≈0.750 rad（约 43°）` |
| 原始初始路径 | `(0.189, 0.016) → (3.642, -0.150)`，几乎沿 y=0 |
| 车辆相对初始路径 | 偏左约 **0.43 m**，车头朝左前方约 43° |
| scan 最近点 | **1.22 m（+57°）** |
| scan 小于 0.51 / 0.80 / 1.20 m 的点数 | 0 / 0 / 0 |
| 规划器 `min_distance` | **0.965 m** |
| 碰撞阈值 | 0.35 m |

障碍确实已经不在近处了：最近 scan 点是 1.22 m，`min_distance` 已经到 0.965 m，远高于 0.35 m 的硬停阈值。但小车仍然不动。

### 1.2 诊断状态

`/neupan_diagnostics`：

| 字段 | 值 |
| --- | --- |
| `solved` | `true` |
| `solver_status` | `1` |
| `consecutive_unsolved` | `0` |
| `stalled` | `false` |
| `braking` | `true` |
| `emergency_stop` | `false` |
| `local_avoidance_active` | `true` |
| `local_avoidance_blocked` | **`true`** |
| `local_avoidance_replans` | **1** |
| `motion_phase` | **`local_avoidance_waiting`** |
| `scan_age_seconds` | `≈0.25` |
| `execution_feedback_interval` | `≈0.10` |

`/fw_mini/diagnostics`：

| 字段 | 值 |
| --- | --- |
| `enabled` | `True` |
| `reason` | `tracking` |
| `gear / feedback_gear` | `6 / 6` |
| `joypad_control` | `False` |
| `emergency_active` | `False` |
| `stop_override` | `False` |
| `feedback_age` | `≈0.004 s` |

`/neupan_cmd_vel` 基本为 0：

```text
linear.x  ≈ 2.2e-13
angular.z ≈ -1.9e-15
```

不是没有指令，而是规划器主动把参考速度压到了 0。

### 1.3 时间线

| 时间 | 事件 |
| --- | --- |
| 14:33:32 | 直控版启动，桥接默认 disabled |
| 14:35:28 | 最后一条 `dual Ackermann execution feedback unavailable` 警告；之后执行反馈正常 |
| 14:36 左右 | 桥接 enable，进入 tracking |
| 14:39:17 | 出现过一次硬碰撞停车：`neupan stop, min distance 0.339 below threshold 0.350` |
| 14:41:58 | 近处障碍已清除（最近 1.22 m），但仍 `local_avoidance_blocked=true`、`replans=1`、`local_avoidance_waiting` |
| 14:46 | RViz 截图：右侧通路可见，车辆仍朝左前方等待 |

14:39:17 的碰撞停车是之前障碍还在时的硬停事件，当前 `emergency_stop=False`，已经解除，不是现在保持不动的原因。

## 2. 代码行为：不是“只修正一次”，而是“只在当前路线附近修正”

### 2.1 每个控制周期都会重新评估

`core/src/neupan_planner.cpp` 中，只要满足：

- 双阿克曼；
- `local_avoidance.enabled=true`；
- `dual_phase_ == DualPhase::Drive`；

每个 `forward()` 周期都会调用一次 `proposeLocalDetour()`：

```cpp
const auto repair = proposeLocalDetour(
    state, dual_route_, dual_segment_, points,
    cfg_.length, cfg_.width, cfg_.collision_threshold,
    robot_.dual.rollingCurvature(),
    cfg_.local_avoidance, local_avoidance_side_);

if (repair.changed) {
    dual_route_ = repair.route;
    dual_segment_ = 0;
    local_avoidance_active_ = true;
    ++local_avoidance_replans_;
    pan_.reset();
    nom = dualReference(state);
} else if (repair.blocked) {
    // 参考速度清零，进入 local_avoidance_waiting
}
```

所以：

- **不是只生成一次就锁死**；
- 只要当前路线仍被挡，每个周期都会重新搜索；
- 找到新的可行解就再次替换，`local_avoidance_replans` 会继续增加；
- `replans=1` 只表示“成功替换过 1 次”，不表示“只允许替换 1 次”，也不表示“只尝试过 1 次”。

### 2.2 但搜索的输入是当前 `dual_route_`

`proposeLocalDetour()` 的路线输入是当前的 `dual_route_` 和 `dual_segment_`，不是保存的原始全局路径。候选路线都是在当前路线基础上做横向偏移：

- 从当前路线的投影点开始；
- 向前取 `preview_distance`；
- 在左右两侧构造候选；
- 找到后把 `dual_route_` 替换成新路线。

原始 `/neupan_initial_path` 仍然会发布，但一旦 `dual_route_` 被绕行路线替换过，局部避障后续就只在这条绕行路线附近继续修，不会自动切回原始路径。

### 2.3 局部搜索的约束

`core/src/local_avoidance.cpp` 里的关键约束：

| 约束 | 值/行为 |
| --- | --- |
| 预瞄距离 | `preview_distance = 5.0 m` |
| 最大横向偏移 | `maximum_offset = 1.6 m` |
| 采样间距 | `sample_spacing = 0.05 m` |
| 搜索步长 | `0.16 m` |
| 运动方向 | 只向前，不倒退 |
| 曲率 | 受双阿克曼 rolling 曲率限制 |
| 前向窗口 | 车头相对当前路线段方向偏差 `>0.6 rad` 时，直接返回 blocked，不再构造候选 |
| 候选验收 | `collision_threshold + clearance_margin = 0.35 + 0.16 = 0.51 m` |
| 回退搜索 | 0.51 m 找不到时，再按 `0.35 + 2*0.04 = 0.43 m` 搜索一次 |
| 标称路径 blocked 判定 | `0.35 → 0.39 m`，沿路径前 0.6 m 渐变 |

这里的间隙都是**矩形车体足迹（0.495 × 0.36 m）边缘到 scan 点**的距离，不是从车中心算。

### 2.4 blocked 之后做什么

如果当前路线被挡，而且候选搜索没有找到可行解：

- 把参考状态全部设成当前状态；
- 参考速度清零；
- `info.motion_phase = "local_avoidance_waiting"`；
- `info.braking = true`；
- 发布 `local_avoidance_blocked=true`。

它不会：

- 回到原始 `/neupan_initial_path` 重新比较；
- 倒退或倒车退出；
- 自动把车头转正；
- 因为人看到右边更空就选择右边。

### 2.5 本车为什么卡住

当前车辆状态：

```text
x=0.759, y=0.426, yaw=0.750 rad（43°）
原始初始路径方向约 -3°
车辆在原始路径左侧约 0.43 m
```

`local_avoidance_replans=1` 说明当前 `dual_route_` 已经被一条绕行参考替换过一次。后续搜索是在这条绕行参考附近进行的，不是从原始路径重新开始。

同时，如果按原始路径方向计算，车头偏差约为：

```text
0.750 - (-0.048) ≈ 0.80 rad > 0.6 rad
```

已经超过局部修复允许的前向搜索窗口；如果内部路线仍然是原始路径，这个门限本身就会让它直接 blocked，连候选都不会构造。

所以当前是双重限制：

1. 当前 `dual_route_` 是之前选定的绕行参考，右转回原路径不在它的候选范围内；
2. 车辆已经偏到原路径左侧 0.43 m、车头 43°，前向窗口和空间约束让它找不到新的可行解。

图上看右转能出去，但局部避障没有“全局比较左右”这一步，因此它不会自己右转。

## 3. 为什么不是超时

| 检查项 | 结果 |
| --- | --- |
| 桥接是否 enabled | `True` |
| 桥接 reason | `tracking` |
| `stop_override` | `False` |
| 规划器 `stalled` | `False` |
| 规划器 `solved` | `True` |
| `consecutive_unsolved` | `0` |
| scan 是否新鲜 | `scan_age≈0.25 s` |
| 执行反馈是否新鲜 | `execution_feedback_interval≈0.10 s` |
| 急停 | `False` |

桥接仍然在正常转发零速度指令，命令超时没有触发；规划器没有 stall，没有 solver fail，scan 和 feedback 都新鲜。`local_avoidance_waiting` 是局部避障的主动等待，不是超时状态。

## 4. 影响与性质

这是局部避障的局部极小值问题：

- 在狭窄处会安全停车，不会碰撞，也不会硬挤；
- 但即使人看到一条明显可行的路，只要它不在当前 `dual_route_` 的局部搜索窗口内，它也不会自己选；
- 它不会倒退，也不会自动回退到原始路径；
- 现场表现为“障碍已经没了，但车还停着”。

这不是控制器故障，也不是桥接故障，属于当前局部避障策略的设计边界。

## 5. 当前恢复方法

### 5.1 重新给一个 2D Nav Goal

在 RViz 里重新点一次 **2D Nav Goal**（同一个终点也可以，或者点右侧空一点的位置）：

- 会清掉旧的 `dual_route_`、`dual_segment_` 和局部避障状态；
- 从当前位姿重新生成路径；
- 右侧是空的，新路径可以允许车辆右转出去；
- 之后观察 `local_avoidance_replans` 是否增加、`motion_phase` 是否回到 `forward_tracking`。

这是最快的恢复方式。

### 5.2 如果重新给目标还不动

说明当前 43° 车头方向和左侧空间仍然不满足局部搜索条件，可以：

- 遥控接管，把车转正或退到更空的位置，再交回规划器；
- 或者 Ctrl+C 结束本次启动，重新启动直控版；
- 只有在车尾扫掠空间完全确认安全时，才考虑 `/fw_mini_bridge/allow_rotation` 做原地转向。

不要在桥接 enabled 的情况下手动推车；先 `rosservice call /fw_mini_bridge/enable "data: false"`。

## 6. 后续可选改进（尚未实现）

以下都是代码层面的改进建议，本次没有修改：

1. **保留原始路径并允许回退**：保存进入局部避障前的原始 `dual_route_`；当前绕行路线 blocked 且原路径已清空时，比较两者并回退。
2. **增加“回到原路径”的候选**：不只围绕当前绕行路线偏移，还允许在预览范围内重新汇入原始路径。
3. **blocked 超时策略**：连续 blocked 超过 N 秒、且近处 scan 已清空时，自动清掉当前绕行路线并从当前位姿重新规划。
4. **放宽/重构 0.6 rad 前向窗口**：允许一定范围内的原地转正或倒车恢复，而不是直接 blocked。
5. **暴露内部路线**：把 `dual_route_`、标称路径 clearance、候选失败原因发布到诊断或 RViz，现场更容易判断卡在哪。
6. **补充回归测试**：覆盖“绕行后障碍移走，右侧通路可见”“绕行参考 blocked，原路径已清空”等场景。

## 7. 相关文件与参数

### 7.1 配置

`config/fw_mini_dual_ackermann.yaml`：

```yaml
collision_threshold: 0.35

local_avoidance:
  enabled: true
  preview_distance: 5.0
  clearance_margin: 0.16
  replan_margin: 0.04
  maximum_offset: 1.6
  sample_spacing: 0.05
```

导航版 `config/fw_mini_dual_ackermann_navigation.yaml` 的避障参数与直控版相同，区别只在全局路径来源和 `external_path_timeout`。

### 7.2 代码

- `core/src/neupan_planner.cpp:256-272`：局部避障调用、路线替换、blocked 处理。
- `core/src/local_avoidance.cpp:193-205`：0.51 m 目标余量、0.39 m 标称触发、0.6 rad 前向窗口。
- `core/src/local_avoidance.cpp:209-257`：候选绕行构造与验收。
- `core/src/local_avoidance.cpp:259-282`：0.51 m 失败后的 0.43 m 回退搜索。
- `src/neupan_node.cpp:328-330`：执行反馈超时检查（本次不是该原因）。

### 7.3 现场日志

```text
/home/xxz/neupan_hardware_results/startup_20261206_143332_43822/
├── startup.log
├── hardware.log
├── planner.yaml
├── bridge/bridge_20261206_143342/commands.csv
└── fw_mini.bag.active
```

本次截图：

```text
images/local_avoidance_stuck_20261206.png
```

---

**一句话总结：局部避障每个周期都会重试，但它只会在当前已经选定的绕行路线附近向前修，不会自动回退原始路径、不会比较全局左右、也不会倒车；当前车头 43°、偏离原路径 0.43 m，当前绕行参考仍被挡且局部搜索无解，所以停在 `local_avoidance_waiting`。重新给 2D Nav Goal 可以清掉旧路线并重新规划。**
