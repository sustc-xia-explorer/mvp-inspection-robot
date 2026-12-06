# FW-OMNI-LIGHT-TURN-V2：本次实机参数

冻结文件：[fw_mini_omni_light_turn_v2.yaml](neupan_cpp_ros1/config/profiles/ros1/fw_mini_omni_light_turn_v2.yaml)。普通默认入口 [fw_mini_omni.yaml](neupan_cpp_ros1/config/fw_mini_omni.yaml) 目前内容相同；**硬件 launch 显式读取冻结文件**，修改普通入口不会自动改变实机启动参数。

| 字段 | 本次值 | 含义 |
|---|---|---|
| `robot.kinematics` | `omni` | 固定车身朝向，二维平移 |
| `robot.length / width / wheelbase` | `0.495 / 0.360 / 0.0` | m；模型足迹原点约定，最后一项不是物理轴距 |
| `ref_speed` | `0.15` | m/s，规划参考速度 |
| `robot.max_speed` | `[0.18, 2π]` | 有符号速度上限m/s、世界行进角边界rad |
| `robot.max_acce` | `[0.2, 0.8]` | 速度变化率m/s²、行进方向变化率rad/s |
| `robot.periodic_direction` | `true` | 行进方向按2π周期重定位 |
| `receding / step_time` | `10 / 0.1` | 预测10步，规划10 Hz |
| `pan.iter_num / iter_threshold` | `2 / 0.1` | PAN计算预算与收敛门限 |
| `pan.dune_max_num / nrmp_max_num` | `100 / 10` | DUNE点数与近障碍约束预算 |
| `adjust.q_s / p_u` | `[6,6,1] / 0.7` | 跟踪代价缩放，omni不跟踪车身yaw代价 |
| `adjust.control_change_weight` | `[16,0.5]` | 速度变化、行进方向变化的二次代价 |
| `ipath.turn_rate / turn_window` | `0.4 / 0.16` | 转弯参考包络rad/s、曲率窗口m |
| `ipath.reference_acceleration` | `0.10` | 参考速度包络加速度m/s² |
| `ipath.minimum_turn_speed` | `0.035` | 拐弯参考速度下限，不保证实际速度不低于它 |
| `ipath.arrive_threshold / arrive_index_threshold` | `0.10 / 1` | 终点距离与终段索引门限，正常制动后报告到达 |
| `adjust.d_min / d_max / ro_obs` | `0.16 / 0.26 / 600` | 优化净距变量与避障松弛代价 |
| `collision_threshold` | `0.08` | DUNE估计距离的紧急阈值，不是精确实车停车距离 |

`phi`是行进方向，不是车体角速度；ROS输出为 `linear.x=vx`、`linear.y=vy`、`angular.z=0`。ROS节点已按TF从世界速度转为车体速度，桥接不再重复旋转。

## 首次实机输出上限

`fw_mini_hardware.launch` 额外设置 `speed_limit:=0.05`，限制**合成平移速度**，不是分别允许X/Y各0.05。这属于下游硬件保护，没有改动V2文件、参考速度或DUNE模型。先验证正负X/Y、斜移、停车及轮组响应；确认后可显式提高到 `speed_limit:=0.18`，桥接重启后仍默认禁用。

正常指令按0.20 m/s²及0.80 rad/s限制；禁用、急停、上游指令/底盘反馈超时等故障会立即发零并锁定禁用，CSV标为 `stop_override=true`，不能计为正常变化率超限。实际电机减速度和轮角响应要看底盘反馈及FAST-LIO，不由指令限幅保证。

## 已有验证与数据口径

| 工控机核心指标 | 原FULL | V2 |
|---|---:|---:|
| 有路场景到达/通过 | 19/19 | 19/19 |
| 平均规划耗时 | 31.64 ms | 17.04 ms |
| 最大路径偏差均值 | 1.966 cm | 2.043 cm |
| jerk RMS均值 | 0.18633 | 0.17115 |
| 最长连续低速 | 0.4 s | 0.7 s |

V2 的工控机RViz六个目标均到达，连续急弯最长低速1.28 s。相对原LIGHT V1，开发机急弯低速从3.1降至0.7 s，平均jerk增加约1.4%；FULL与LIGHT是不同基准。上游调参版对比及全部图表见 [归档工控机/上游对照](neupan_cpp_ros1/docs/archive/20261028/IPC_OMNI_COMPARISON_20261028_CN.md)，参数搜索见 [归档筛选报告](neupan_cpp_ros1/docs/archive/20261028/LIGHT_TURN_TUNING_CN.md)。

历史成套配置仍在 [config/profiles](neupan_cpp_ros1/config/profiles/README.md)，完整字段解释已归档到 [CONFIG_PROFILES_CN.md](neupan_cpp_ros1/docs/archive/20261028/CONFIG_PROFILES_CN.md)。当前模型权重仍为 `models/fw_mini.bin`，车身几何未改变，无需本次重训。

## 硬件接口参数

实车启动文件：[fw_mini_hardware.launch](neupan_cpp_ros1/launch/fw_mini_hardware.launch)。

- `ctrl_gear`：必填，实车已核实使用8；车体系X向前、Y向左。
- `map_frame / base_frame`：沿用 `map / base_link`。
- `speed_limit`：首次0.05，最大不超过所选规划文件的0.18 m/s。
- `publish_rate`：桥接50 Hz；规划器10 Hz。
- `command_timeout / feedback_timeout`：均0.3 s，使用单调时钟。
- `require_chassis_feedback / require_io_feedback`：硬件入口均为true；禁用状态下保持零速，未收到健康反馈不允许使能。

实际操作见 [完整硬件启动流程](FW_MINI_HARDWARE_CN.md)。
