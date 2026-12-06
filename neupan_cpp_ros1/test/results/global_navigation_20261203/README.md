# 2026-12-03 建图、全局A*、局部规划隔离闭环

配置 `FW-4WS-SMOOTH-NAV-V1`，使用真实ROS地图/A*节点和C++ NeuPAN，输入为合成的已注册3D点云。先从多处虚拟测量位置扫图，再返回起点，由有限转向速率4WS虚拟底盘执行局部规划器指令。没有启动实车CAN或运动桥接。不是实体FAST-LIO定位或实际雷达覆盖测试。

| 指标 | 本地 | 工控机 |
|---|---:|---:|
| 到达 | PASS | PASS |
| 行驶墙钟 | 44.98 s | 45.05 s |
| 真实轮廓最小净距 | 0.6841 m | 0.6841 m |
| 终点误差 | 0.0481 m | 0.0398 m |
| 失败QP / 碰撞 | 0 / 0 | 0 / 0 |
| 平均局部规划耗时 | 21.87 ms | 22.65 ms |
| 保存栅格地图 | PASS | PASS |
| 障碍目标拒绝并停车 | PASS | PASS |
| 3D点云断流后停车 | PASS | PASS |
| 强制结束全局节点后停车 | PASS | PASS |
| 禁止直接目标绕过A* | PASS | PASS |

本测试按导航配置的0.15m/s参考速度运行；实车一键入口保留0.05m/s限速。图表仅截取第一个绕障任务；原CSV还保留后续故障注入时的运动与停车。

![地图路径与跟踪](pipeline_validation.png)

- `local_summary.json` / `ipc_summary.json`：逐项结果，标明未启动硬件。
- `*_trajectory.csv`：50Hz虚拟执行数据，列为墙钟、X/Y/yaw、前进速度、角速度和真实轮廓净距。
- `*_global_path.json`：第一次任务实际生成的全局路径。
- 完整本地日志：`~/work/neupan_global_navigation_20261203/ros_pipeline_ground_final/`；此前失败尝试分别保存，没有覆盖。
- 完整工控机日志：`~/neupan_sim_results/global_navigation_ipc_20261203_ground_final/`；包含PGM/YAML保存地图、节点日志和参数。

17项地图/全局测试、4项历史双阿克曼全局测试、22项启动检查通过。地面拟合测试覆盖车身原点Z与实际地面不一致的情况；启动检查不强制现场两条静态TF互逆。工控机另完成6组C++核心测试与完整Noetic构建。

绘图复现：

```bash
python3 test/report_global_navigation.py
```

硬件启动和地图会话限制见[整体流程](../../../../FW_MINI_GLOBAL_NAVIGATION_CN.md)。
