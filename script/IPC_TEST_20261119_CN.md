# 一键启动脚本：2026-11-19 工控机验证

已通过SSH将脚本导入工控机 `~/work/neupan_fw_mini_hardware_update_20261028/script/`，并直接运行完整实机启动流程。此次验证包含真实MID360S、FAST-LIO、原TF、二维扫描、PEAK CAN、底盘驱动、C++ NeuPAN、禁用的全向桥接、RViz及rosbag；没有发送导航目标、测试脉冲或运动使能。

## 工控机使用命令

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028
bash script/start_fw_mini.sh
```

从工控机图形桌面的终端运行会自动打开RViz。首次配置CAN可能要求输入sudo密码。SSH没有 `DISPLAY` 时默认不开RViz；本次测试使用现有桌面：

```bash
DISPLAY=:0 XAUTHORITY=/run/user/1000/gdm/Xauthority \
  bash script/start_fw_mini.sh --rviz --timeout 60
```

静止等待初始化；就绪后仍需按硬件流程由操作者现场检查、设置短目标并手动使能。Ctrl+C关闭本次启动的节点。

## 实测结果

工控机为Ubuntu20.04 / ROS Noetic / 内核5.15.0-139-generic，实际加载的源码为上述项目的 `neupan_cpp_ros1`，保留原有已编译C++程序。参数及模型仍为 **FW-OMNI-LIGHT-TURN-V2 + fw_mini.bin**，控制档8，桥接合成速度上限0.05 m/s。

| 检查项 | 结果 |
|---|---|
| Python语法、shell语法及只读预检 | 通过 |
| 启动管理离线测试 | 13/13通过，在工控机Python3.8执行 |
| 完整启动 | 17:02:54启动，17:03:14就绪；包含sudo密码输入等待 |
| PEAK接口 | 自动识别can0，成功设置500000 bit/s，ERROR-ACTIVE |
| MID360S点云 / IMU | 9.99 / 199.63 Hz |
| FAST-LIO机体系点云 | 9.97 Hz，frame=body |
| 二维扫描 | 9.99 Hz，frame=base_link，720个角度分箱 |
| map → base_link | 连通，采样时TF年龄约0.067 s |
| 底盘反馈 / IO反馈 | 77.34 / 15.31 Hz；稳态档位8 |
| NeuPAN零速指令心跳 | 9.99 Hz，无目标时正常等待路径 |
| 桥接输出 | 49.74 Hz；唯一 `/ctrl_cmd` 发布者为 `/fw_mini_bridge` |
| 桥接使能状态 | 全程未使能；7495条CSV记录中enabled=true为0条 |
| 完整CSV的最大输出命令 | X/Y/Z均为0 |
| 稳态10秒只读采样 | 输出命令及底盘报告速度均为0 |
| 全部约151.10秒桥接记录 | 底盘报告速度最大约0.001 m/s，输出命令始终为0 |
| RViz | `/neupan_hardware_rviz`在线，硬件日志无ERROR/FATAL |
| Ctrl+C清理 | 17:05:43请求退出，17:05:49结束；本次节点无残留 |
| rosbag收尾 | indexed=true，103115条消息，约166.70秒，4731531字节 |

频率来自就绪后的10秒只读采样，CSV统计来自完整运行记录，两者时间范围不同。[只读采样](test/results/ipc_20261119/verification.json)、[完整统计](test/results/ipc_20261119/test_summary.json)、[启动日志](test/results/ipc_20261119/startup.log)、[bag索引](test/results/ipc_20261119/rosbag_info.yaml)均已保存。

本次没有目标，规划器显示 `waiting for neupan initial path` 并保持零速；旧桥接诊断显示 `emergency_stop`，与规划器等待路径时发布的停车信号一致。本次通过的是启动、数据连接、禁用状态及退出清理验证，未验证实车循迹或负Y方向的蛇形问题。

**实际反馈 `io_fb_joypad_ctrl=false`、`io_fb_joypad_online=false`，没有报告手柄接管/在线。** 这与“处于手动接管”的说法不能直接对应。此次桥接保持禁用，没有靠手柄状态来允许运动；后续运动前应在现场继续核对遥控状态，以实际反馈为准。

## 保存与恢复

工控机完整记录位于：

```text
~/neupan_hardware_results/startup_20261119_170254_189537/
```

包含bag、各组件日志、桥接CSV、V2配置/模型快照、`verification.json` 和 `test_summary.json`。本次启动的所有节点已退出；CAN保留UP、500 kbit/s，ROS master已退出。

两份原launch文件保存在 `script/backups/20261119_170104/`；部署清单为 `script/DEPLOYMENT_20261119.json`。只更新了脚本及配套launch接口：TF可按缺失情况分别启动，桥接CSV可传入统一日志目录。V2数值、DUNE模型、雷达/FAST-LIO参数、底盘驱动未修改。

FAST-LIO原配置在退出时保存PCD。测试前已备份原 `PCD/scans.pcd`，退出后已恢复原文件（7333503649字节）；测试生成的230560605字节点云另存为本次记录目录内的 `fastlio_test_scans.pcd`，没有用测试地图替换原地图。
