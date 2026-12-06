# NEUPAN 黄线绕障路线被 scan 点挡停问题记录

> 后续处理：已按现场确认的跳动单点现象完成本地点确认与路线恢复修复，参数未改。[修复实现和验证结果](NEUPAN_NOISE_AND_RECOVERY_FIX_20261206_CN.md)。以下保留修复前现场证据。

- 日期：2026-12-06
- 现场：FW-mini 4WS 直控版
- 启动会话：`startup_20261206_152134_58271`（15:21:34 启动）
- 配置：`config/fw_mini_dual_ackermann.yaml`
- 参数快照：`collision_threshold: 0.3`，`clearance_margin: 0.08`
- 现象：车停住，现场看到车轮转动；RViz 黄色 `/neupan_local_route` 看起来是一条可走的绕障路线，但车不按它前进
- 结论：**不是桥接/轮子故障，也不是转向问题。黄线是上一次提交的局部绕行路线，实时 scan 在黄线上有一个点，车体足迹到该点的间隙为 0.0 m，局部避障因此判定 blocked 并主动刹车。**

![RViz 现场：黄色为 Local avoidance route，车辆停住](images/local_route_blocked_20261206.png)

## 1. 时间线

| 时间 | 状态 |
| --- | --- |
| 15:21:34 | 直控版启动，桥接默认 disabled |
| 15:21:45 | 就绪日志：`遥控接管=True`、`反馈档=0`、`桥接保持 DISABLED` |
| 15:21:45 之后 | 桥接诊断：`emergency_stop; manual_control_active`，`joypad_control=True`，`feedback_gear=0` |
| 15:2x | 操作者解除遥控接管，桥接 enable；反馈档恢复 6 |
| 15:26:54 | 实测：桥接 `tracking`、`enabled=True`、`gear/feedback_gear=6`、`joypad=False`、`emergency=False`；规划器 `local_avoidance_waiting` |
| 15:33 | 导出本次日志和 bag；此时车辆已移动/无有效 path，仅作时间线记录 |

也就是说，15:21 启动时确实存在“手动接管 + 桥接禁用”的阶段，那段时间轮子动作不是 NeuPAN 在驱动。15:26 桥接已经恢复正常，车停住的原因变成了局部避障。

## 2. 15:26:54 的关键实时数据

桥接：

```text
message = tracking
enabled = True
gear = 6
feedback_gear = 6
joypad_control = False
emergency_active = False
software_estop = False
feedback_problem = none
rotation_clearance_known = False
```

规划器：

```text
motion_phase = local_avoidance_waiting
local_avoidance_blocked = true
local_avoidance_replans = 2
min_distance = 0.4968 m
collision_threshold = 0.30 m
braking = true
cmd_v ≈ 0.0024 m/s
cmd_w ≈ 0.0001 rad/s
heading_error ≈ 0.003 rad
robot_x ≈ 1.105
robot_y ≈ -0.535
robot_yaw ≈ -0.572 rad（约 -33°）
```

执行反馈没有 fault：

```text
execution_fault_samples = 0
execution_transient_samples = 8
```

当前四轮速度反馈：

```text
lf/rf/lr/rr wheel_fb_velocity = 0.0
```

## 3. 黄线为什么不可走

实时订阅 `/neupan_local_route` 和 `/scan`，把 scan 点变换到 map 后，按车体足迹（0.495 × 0.36 m）计算黄线沿线的 clearance：

| 项目 | 数值/位置 |
| --- | --- |
| 黄线点数 | 59 |
| 黄线起点附近 | (0.871, -0.366) |
| 黄线终点附近 | (3.533, -0.733) |
| 黄线最小间隙 | **0.000 m** |
| 最小间隙所在路线点 | **(1.761, -0.954)**，沿路线 s ≈ 1.067 m |
| 最近 scan 点 | **(2.026, -0.931)** |
| 该处 nominal 要求 | 0.30 → 0.34 m（前 0.6 m 渐变） |
| 结果 | `margin = -0.34`，`blocked=true` |

黄线在约 1 m 处穿过了 scan 点，车体足迹和该点重叠，间隙为 0。局部避障不是“有路线就走”，它每个周期都会用当前 scan 重新检查；这次检查发现黄线不可行，所以：

- 把参考速度清零；
- `braking=true`；
- `motion_phase=local_avoidance_waiting`；
- `local_avoidance_replans=2` 说明已经成功替换过两次路线，这次没有找到新的可行绕行。

车当前 `min_distance≈0.497 m`，高于 0.30 m 硬停阈值，所以不是已经碰撞，而是停在障碍前面等待。

## 4. 为什么不是“直行”

RViz 里：

- 绿色 `/neupan_initial_path` 是初始路径；
- 橙色 `/neupan_plan` 是 PAN 优化轨迹；
- 黄色 `/neupan_local_route` 是局部避障最后一次提交的 `dual_route_`，也就是绕障路线；
- 品红 `/neupan_ref_state` 是局部参考，只在规划器有有效参考时发布。

黄色线不是“安全承诺”，它只是上一次局部规划的结果。局部避障仍会每个周期用实时 scan 检查它；一旦线上出现点，就会 blocked。当前车头已经对齐参考（`heading_error≈0.003`），所以不是原地转/朝向问题；`rotation_clearance_known=False` 也不是本次原因，因为当前阶段是 `local_avoidance_waiting`，不是 `center_spin`。

## 5. 车轮转动怎么解释

- 15:21:45 启动时遥控接管为 True、反馈档为 0，桥接处于 `manual_control_active` 的 emergency 状态；这段时间轮子动作来自手动/底盘，不是 NeuPAN；
- 15:26 桥接正常后，`/neupan_cmd_vel≈0.0024`、`/ctrl_cmd` 也只有约 0.002 m/s，四轮速度反馈是 0，执行反馈 fault 为 0；
- 当前规划器是主动刹车，不是驱动轮空转。

如果现场轮子仍在明显转动，需要区分：

1. 转向轮在调整角度（4WS 转向机构动作），不是驱动轮；
2. 驱动轮/轮速反馈问题（反馈和实际不一致）；
3. 底盘还处于某个手动/测试模式。

从本次 15:26 的录包数据看，驱动轮反馈为 0，`execution_fault_samples=0`，没有出现“轮速 >0 但车体不动”的执行反馈 fault。

## 6. 这个 scan 点是什么

需要先在 RViz 里放大看 map 坐标 **`(2.026, -0.931)`** 附近的点云。可能性有三类：

1. **真实低矮障碍/墙**：黄线确实穿过障碍，路线不可走；需要清理/移动障碍，或重新给目标；
2. **单点噪声/反光**：局部避障对单点也会保守停车；需要检查 `/scan` 的来源和过滤；
3. **地面/自回波残留**：检查 `livox_scan` 的 `min_height=0.03`、`max_height=1.00` 和近距过滤。

当前 `/scan` 是车头前 180° 的 2D 扫描，`(2.026, -0.931)` 这个点在黄线的前方约 0.8–1.0 m 处；如果现场看不到物体，优先怀疑噪点或低矮/边缘点。

## 7. 参数影响

本次已经使用新参数：

```yaml
collision_threshold: 0.3
local_avoidance:
  clearance_margin: 0.08
```

有效值：

| 项目 | 数值 |
| --- | --- |
| 硬停 | 0.30 m |
| 标称路径 blocked 触发 | 0.30 + 0.04 = 0.34 m |
| 候选绕行目标 | 0.30 + 0.08 = 0.38 m |
| 回退搜索 | 0.30 + min(0.08, 0.08) = 0.38 m |

这次不是“余量差一点”：黄线到 scan 点的间隙是 **0.000 m**。继续降低 `collision_threshold`/`clearance_margin` 不能解决“路线穿过一个点”的问题，反而会让车更贴近障碍。

## 8. 恢复建议

1. 先在 RViz 放大检查 `(2.026, -0.931)` 的 scan 点：
   - 是真实障碍：清掉/移开，或换一个目标；
   - 是噪点/地面/自回波：检查感知过滤，不要直接继续跑。
2. 重新给一次 **2D Nav Goal**：会清掉旧的 `dual_route_` 和局部避障状态，从当前位姿重新规划；如果新路线仍经过同一个点，会再次 blocked。
3. 如果车已经贴近墙/角落，先把车退到更空的位置，再给目标。
4. 当前桥接已经 enabled，不需要重新 enable；也不要因为黄线看起来能走就强行继续。
5. 只有在确实需要原地转向、且车尾扫掠空间确认安全时，才使用 `/fw_mini_bridge/allow_rotation`；本次停车不是旋转许可问题。

## 9. 日志导出

本次日志已从工控机导出到本机：

```text
/home/xiapilang/work/neupan_logs_20261206/
├── startup_20261206_152134_58271/          # 完整会话文本日志
│   ├── startup.log
│   ├── hardware.log
│   ├── planner.yaml                        # 0.3 / 0.08 快照
│   ├── run.json
│   ├── livox.log / fastlio.log / driver.log / ...
│   └── bridge/bridge_20261206_152145/
│       ├── commands.csv                    # 50 Hz 命令/反馈
│       ├── planner.yaml
│       └── run.json
├── startup_20261206_152134_58271_logs.tar.gz
├── last_session_bag.active                 # 29 MB 活动 bag 拷贝，读取前先 rosbag reindex
├── route_check_1526.json                   # 15:26:54 黄线 clearance 检查快照
├── route_check_1533_no_path.json           # 15:33 车辆已移动/无 path 的快照
├── route_check.py                          # 检查脚本
└── README_export.txt                       # 导出说明
```

说明：

- 本次 bag 的录制列表不包含 `/neupan_local_route`，黄线几何证据在 `route_check_1526.json`；
- 活动 bag 拷贝读取前需要 `rosbag reindex`；
- 工控机原目录仍保留：`/home/xxz/neupan_hardware_results/startup_20261206_152134_58271`。

## 10. 相关实现和历史文档

- 新增的 `/neupan_local_route` 发布的是 planner 的 `dual_route_`，包含局部绕行；RViz 里显示为黄色 `Local avoidance route`；
- 本次只做日志导出和问题记录，没有修改代码或参数；
- 之前的局部避障卡死问题记录：
  `NEUPAN_LOCAL_AVOIDANCE_STUCK_20261206_CN.md`。

---

**一句话总结：桥接已 enabled、档位/反馈正常、手动接管已解除；车现在是被局部避障主动刹停。黄线在 map (1.761, -0.954) 附近穿过 scan 点 (2.026, -0.931)，车体足迹间隙 0.0 m，低于 0.34 m 的标称要求，所以 `blocked=true`，不是轮子或转向故障。先确认这个 scan 点是真的障碍还是噪点，再清障/重新给目标。**
