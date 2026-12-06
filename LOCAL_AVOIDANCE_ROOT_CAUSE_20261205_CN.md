# 局部避障不生效根因分析：`d_max`（0.24）小于 `collision_threshold`（0.40）

日期：2026-12-05
范围：`fw_mini_dual_ackermann_navigation.yaml` / 直控版 `fw_mini_dual_ackermann.yaml`
性质：根因分析文档，**未修改任何代码或配置**。

---

## 1. 结论

NeuPAN 在实时点云里**确实看到了障碍物**，也一直在运行；它之所以“沿着全局路径一直走、到 0.40 m 才停车、完全没有横向偏离”，根因是：

> **局部规划器 NRMP 的间隙变量上限 `d_max = 0.24 m`，小于硬件停车阈值 `collision_threshold = 0.40 m`。**
>
> 局部优化器没有动力、也不被允许去保持 0.40 m 的间隙；它按全局参考路径跟踪，直到实测车体轮廓间隙跌破 0.40 m，触发硬停车。于是表现为“先停车、没机会绕”。

仿真基线 `collision_threshold = 0.08 < d_max = 0.24`，所以仿真里可以先避障再靠近；硬件把停车阈值提高到 0.40，却沿用了仿真的 `d_max = 0.24`，形成了这个不匹配。

---

## 2. 现场现象与证据

### 2.1 实时障碍确实被看到

- `/scan`（`base_link`，0.5° 分辨率）：正前方最近回波 **0.448 m**（−1.5°），0° 处 0.4498 m；
- `/neupan/obstacle_cloud`（`base_link`）：正前方 |y|≤0.18 m 内最近点 `x=0.448, y=-0.011, z=0.505 m`，共 299 个点；
- NeuPAN 诊断：`obstacle_points=413`、`min_distance≈0.425`、`collision_threshold=0.400`；
- 日志反复出现：
  ```
  [WARN] neupan stop, min distance 0.394 below threshold 0.400
  [WARN] neupan stop, min distance 0.396 below threshold 0.400
  ...
  ```
  说明停车判定在按 0.40 m 阈值工作，不是感知缺失。

### 2.2 运动过程中没有横向避障指令

- 桥接 CSV 中本次使能窗口 5.3 s：
  - `v` 最大 0.172 m/s；
  - `target_w` 仅 0～0.07 rad/s（基本是沿路径的微小航向修正）；
  - 没有任何避障横移/大转角指令。
- 全局 A\*：`path_points=134`、`path_valid=True`、`status=tracking`；路径来自**静态保存地图**，不包含这个新障碍。

### 2.3 0.40 m 的参考是“车体轮廓”，不是雷达位置

- 机器人外形是 **0.495 × 0.36 m 矩形**：`Robot::rectangle` 顶点为 `±0.2475, ±0.18`（`core/src/robot.cpp:94-104`）；
- 点云进入规划器后，`PAN::generatePointFlow` 会把障碍点变换到机器人本体的 nominal 局部坐标系（`core/src/pan.cpp:45-67`，`point_flow = R^T (obs - trans)`，`core/src/pan.cpp:63`）；
- DUNE 计算的 `distance = mu·(G·p − h)` 中，`G/h` 就是机器人矩形外形（`core/src/dune.cpp:96-102`）；`min_distance` 是**障碍点到车体轮廓的最小距离**；
- `neupan_planner.cpp:259`：
  ```cpp
  if (out.min_distance < cfg_.collision_threshold) { info.stop = true; ... }
  ```
  即：**车体轮廓间隙 < 0.40 m → 直接停车**。

换算到雷达距离（正前方）：

```text
车体轮廓间隙 = 雷达水平距离 − 车长/2 = r − 0.2475
停车条件：r − 0.2475 ≤ 0.40  ⇔  r ≤ 0.6475 m
```

实测 `r=0.448 m` 时，车体轮廓间隙 ≈ **0.200 m**，已经远低于 0.40 m，因此 NeuPAN 应该且确实在停车。

> 注：TF 修正（含雷达 30° 安装角）用于把雷达点正确变换到 `map`/车体坐标系；它改变的是点坐标，不改变“从车体轮廓量 0.40 m”这个参考。用原始 `/scan` 距离直接和 0.40 比较是不对的，正前方至少要减掉半车长 0.2475 m。

---

## 3. 代码层面的根因

### 3.1 停车判定用的是实测/估计间隙

`core/src/neupan_planner.cpp`：

```cpp
info.min_distance = out.min_distance;                 // 来自 DUNE
...
if (out.min_distance < cfg_.collision_threshold) {    // 0.40
  info.stop = true;
  return Vec2::Zero();                                // 硬停车
}
```

### 3.2 NRMP 的间隙变量被限制在 [d_min, d_max]

`core/src/nrmp.cpp`：

```cpp
// distance box: d_min <= d <= d_max
for (int t = 0; t < T_; ++t) {
  ...
  lb_(row) = p_.d_min;   // 0.14
  ub_(row) = p_.d_max;   // 0.24
  ++row;
}
```

也就是说，**局部优化器的间隙目标/约束上限只有 0.24 m**；它不会去规划并保持 0.40 m 的间隙。参考路径跟踪权重（`control_change_weight: [16.0, 8.0]`、`q_s [4,4,1]`、`p_u 1.0`）又让机器人优先贴着全局路径走，直到实测间隙跌破 0.40 m 被硬停车。

### 3.3 仿真与硬件的关键差异

| 配置 | `collision_threshold` | `adjust.d_max` | 结果 |
|---|---:|---:|---|
| 仿真 `fw_mini_dual_ackermann_smooth.yaml` | **0.08** | 0.24 | 停车阈值小于间隙上限 → 可以先避障、再靠近 |
| 硬件导航 `fw_mini_dual_ackermann_navigation.yaml` | **0.40** | 0.24 | 停车阈值大于间隙上限 → 先停车、没机会绕 |
| 硬件直控 `fw_mini_dual_ackermann.yaml` | **0.40** | 0.24 | 同上 |

配置位置：

- `config/fw_mini_dual_ackermann_navigation.yaml:12`（`collision_threshold: 0.40`）、`:66-67`（`d_max: 0.24`、`d_min: 0.14`）
- `config/fw_mini_dual_ackermann.yaml:12`、`:66-67`
- `config/fw_mini_dual_ackermann_smooth.yaml:11`（`collision_threshold: 0.08`）、`:65-66`

### 3.4 为什么“完全不偏离全局路线”

- 全局 A\* 只使用静态 `OccupancyGrid`（保存地图），实时障碍不在其中，所以全局路径不变——这是**设计如此**，不是故障；
- 局部规划器虽然看到了障碍，但它的间隙优化上限是 0.24 m，低于停车阈值 0.40 m；它没有目标去维持 0.40 m 的横向距离，于是保持参考路径跟踪，直到实测间隙 <0.40 m 直接停车；
- 因此观测到的就是：**一路沿全局路径、无横移、到 0.40 m 停车**。

---

## 4. 职责边界：全局规划 vs 局部避障

- **局部避障是 NeuPAN 的职责**，实时障碍不需要输入给全局 A\*；
- 但局部避障能绕多远，受局部优化器的间隙范围（`d_min/d_max`）、碰撞阈值、参考权重和模型能力约束；
- 全局规划只在“已知/静态地图”上给参考路径；如果障碍是长期存在且堵死路线，才需要考虑在线建图/把障碍写入全局地图，让 A\* 重规划。

本次的问题不是“全局规划没拿到障碍”，而是**局部规划器的间隙上限低于硬件停车阈值**。

---

## 5. 可选解决方向（不改代码）

### 方案 A：提高 `adjust.d_max`（首选方向）

- 例如把 `d_max` 提高到 **0.50～0.70**，并适当调整 `d_min`（如 0.20），让 NRMP 能规划/保持 ≥0.40 m 的间隙；
- 这样 NeuPAN 才有可能在到达 0.40 m 前开始横向绕行；
- **前提/风险**：DUNE 权重的 `mu` 只在训练时的距离范围内有效（`core/src/dune.cpp:27-51` 的 `checkCheckpointGeometry` 会校验 `meta.G/meta.h`；`core/src/neupan_planner.cpp:92-95` 也提示上游常用 `d_min 0.1 / d_max 1.0`）。改 `d_max` 前应先在仿真里验证；如果模型训练范围不覆盖，需要重新训练/导出 DUNE 权重。

### 方案 B：降低 `collision_threshold`（不推荐）

- 把停车阈值降到 ≤ `d_max`（例如 0.20～0.24），可以让避障先发生；
- 但会削弱硬件 40 cm 停车保护，和现有安全策略冲突，**不建议**随意改。

### 方案 C：让已知障碍进入全局地图

- 用在线建图（不加载 `--map-file`，让 `fastlio_grid_map` 从实时 `/cloud_registered` 更新全局栅格），或把障碍扫进地图后重新保存；
- 全局 A\* 会在路线层面绕开障碍，局部规划器就不需要在 0.40 m 边界内硬绕。对静态/已知障碍这是最稳妥的架构做法。

### 方案 D：重新训练/调参 DUNE/NRMP

- 如果必须同时保留 0.40 m 硬件停车 + 局部绕障，需要把局部规划器的间隙范围和模型能力训练/标定到覆盖 ≥0.40 m；
- 属于训练/标定工作，不是一次配置修改能保证的。

---

## 6. 复现与验证建议

1. 在仿真中把 `collision_threshold` 改成 0.40（保持 `d_max=0.24`），复现“沿路径走、到 0.40 停”的现象；
2. 在同一仿真中把 `d_max` 提到 0.60、`d_min` 提到 0.20，观察是否出现横向绕行；
3. 仿真通过后再验证 DUNE 权重的 `meta.G/meta.h` 与训练距离范围是否仍匹配；不匹配则先重新训练/导出权重；
4. 实车验证时保持桥接默认禁用，先看 `/neupan_plan` 是否出现横向偏移，再小速度使能。

---

## 7. 关键配置与代码索引

| 内容 | 位置 |
|---|---|
| 停车阈值 | `config/fw_mini_dual_ackermann_navigation.yaml:12`、`config/fw_mini_dual_ackermann.yaml:12` |
| 间隙上下限 | 同文件 `adjust.d_max: 0.24`、`adjust.d_min: 0.14`（`:66-67`） |
| 仿真停车阈值 | `config/fw_mini_dual_ackermann_smooth.yaml:11`（0.08） |
| 停车判定 | `core/src/neupan_planner.cpp:259` |
| NRMP 距离盒 | `core/src/nrmp.cpp:284-289` |
| DUNE 距离/min_distance | `core/src/dune.cpp:96-102` |
| 点云转到机器人局部系 | `core/src/pan.cpp:45-67` |
| 机器人矩形外形 | `core/src/robot.cpp:94-104` |
| 扫描转到 map 系 | `src/neupan_node.cpp:559` 起 |
| 0.40 m 参考说明 | `config/fw_mini_dual_ackermann*.yaml` 的 `collision_threshold` 注释 |

---

## 8. 备注

- 本文档只记录分析与建议，**没有修改任何代码或参数**；
- 现场当前为保存地图模式（`--map-file`），全局地图是静态的，实时障碍只进局部规划器；
- 局部规划器确实在运行并看到障碍：`solved=true`、`obstacle_points=413`、`/neupan_plan` 持续发布；问题是它的间隙上限（0.24 m）低于硬件停车阈值（0.40 m）。
