# 局部噪点与路线恢复回归（2026-12-06）

当前 `fw_mini_dual_ackermann.yaml` 原样测试，0.30 m 硬停、0.08 m 额外余量；没有新增全局 A*。本机 16/16 按预期验收：14 到达，2 因无通路保持停车。

![恢复前后轨迹](recovery_comparison.png)

| 场景 | 到达 | 验收 | 最小足迹间隙 m | 等待周期 | 平均规划 ms |
|---|---|---|---:|---:|---:|
| front_center | 是 | 通过 | 0.426 | 0 | 17.11 |
| front_left015 | 是 | 通过 | 0.478 | 0 | 17.77 |
| front_right015 | 是 | 通过 | 0.478 | 0 | 17.75 |
| side055 | 是 | 通过 | 0.383 | 0 | 17.92 |
| two_unmapped | 是 | 通过 | 0.345 | 1 | 18.63 |
| appears_while_driving | 是 | 通过 | 0.396 | 0 | 17.08 |
| disappears_while_driving | 是 | 通过 | 0.608 | 0 | 20.11 |
| empty_room | 是 | 通过 | 1.752 | 0 | 12.02 |
| narrow_clear | 是 | 通过 | 0.470 | 0 | 11.08 |
| no_feasible_detour | 否（预期停车） | 通过 | 0.470 | 81 | 15.07 |
| blocked_while_driving | 否（预期停车） | 通过 | 0.470 | 72 | 13.78 |
| existing_detour | 是 | 通过 | 0.756 | 0 | 17.63 |
| rotated45 | 是 | 通过 | 0.478 | 0 | 17.39 |
| right_angle_clear | 是 | 通过 | 0.824 | 0 | 15.23 |
| field_snapshot | 是 | 通过 | 0.364 | 0 | 19.28 |
| heading_43deg_new_obstacle | 是 | 通过 | 0.356 | 0 | 18.62 |

数据：`summary.json`；每个场景的 `after/<name>/trajectory.csv` 与 `summary.json`；修复前对照在 `before/`。62 项单元测试 XML 在 `unit_xml/`，5 项隔离 ROS 结果在 `ros_evidence/`。

绘图：`python3 plot_results.py`。完整说明见 [修复说明](../../../../NEUPAN_NOISE_AND_RECOVERY_FIX_20261206_CN.md)。

说明：`field_snapshot` 是 2026-12-05 记录点集的静态重建，其间隙只对记录点有效；43°场景依据现场姿态条件构造，并非完整重放 2026-12-06 的实车。ROS 测试启动真实两个 C++ 节点，以测试夹具完成二维投影，未启动外部点云转换器二进制、硬件驱动或桥接。规划耗时为本机结果，不能当作工控机实测。
