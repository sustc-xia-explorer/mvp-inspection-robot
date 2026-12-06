# 保存地图导航：工控机部署与验收（2026-12-05）

已部署到 `/home/xxz/work/neupan_fw_mini_hardware_update_20261028`。独立工作空间为 `~/neupan_saved_map_ws_20261205`，环境为 `~/neupan_saved_map_build_20261205/activate.bash`；原统一入口 `~/neupan_omni_hardware_build/activate.bash` 已切换加载新环境，日常启动命令不变。

## 验证结果

| 验证 | 结果 |
|---|---|
| ROS1 Release构建 | 通过，单线程编译 |
| 地图文件/对齐单元测试 | 14/14 |
| 地图/全局单元测试 | 17/17 |
| 一键启动/退出测试 | 26/26 |
| 隔离ROS保存、退出、新master加载、手动起点、C++绕障 | 通过，零碰撞、零失败QP |
| 工控机仿真规划均值 / 行驶时间 | 26.30 ms / 63.09 s |
| 仿真最小车身净距 / 终点误差 | 63.31 cm / 7.08 cm |
| 真实MID360S/FAST-LIO静止保存及重启加载 | 通过；二维栅格一致、三维43201点 |
| 加载后起点未标注 | 地图可见，车辆位姿未初始化 |
| `/initialpose`接口 | 通过；使用静止保存时的位姿完成数值对齐 |
| 退出清理及统一入口 `--check-only` | 通过，未残留本次ROS节点 |

实采初始化时TF与输入位姿的差约1.2 mm、0.00011 rad，仅是数值/静止里程计一致性检查，**不是实测全局重定位精度**。此次没有启动底盘驱动、局部控制节点或运动桥接，没有发布真实速度命令，CAN保持DOWN。实际驾驶和鼠标标注精度另行验收。

## 已保存的真实验收地图

```text
/home/xxz/neupan_maps/2d/map_20261205_163125_908374_0b019d.yaml
/home/xxz/neupan_maps/2d/map_20261205_163125_908374_0b019d.pgm
/home/xxz/neupan_maps/2d/map_20261205_163125_908374_0b019d_session.json
/home/xxz/neupan_maps/3d/map_20261205_163125_908374_0b019d.pcd
```

这只是原地验收图，不是已扫完整的导航场地图。可用以下命令安全预览，不启动CAN、底盘或运动桥接：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028
bash script/start_fw_mini_navigation.sh --perception-only --rviz \
  --map-file "$HOME/neupan_maps/2d/map_20261205_163125_908374_0b019d.yaml"
```

保持静止，RViz中用 **2D Pose Estimate** 点选车体中心并拖出车头方向；检查实时扫描与地图是否重合。正式扫图及导航按[完整流程](FW_MINI_MAPPING_TO_NAVIGATION_CN.md)执行。

## 保护、备份与记录

- 现场约30°安装TF、两份运动YAML、感知YAML、DUNE模型、真实底盘桥接/限幅/映射文件均在部署前后逐字节一致。
- 运动参数仍为参考0.15 m/s、最大0.18 m/s / 0.40 rad/s、加速度0.20 m/s² / 0.60 rad/s²、6档、40 cm停车。
- 源文件备份：`~/work/neupan_saved_map_backup_20261205_162724_439557/`。
- 环境入口及后续退出修复备份：`~/neupan_deploy_backups/saved_map_20261205_162724/`。
- 编译、验证和部署清单：`~/work/neupan_saved_map_deploy_20261205/`，最终记录为 `deployment_result.json`。
- 工控机隔离仿真：`~/neupan_sim_results/saved_map_ipc_20261205/`。
- 真实感知验证：`~/neupan_hardware_results/saved_map_deploy_check_20261205/`。
- 退出修复后再次加载/关闭复核：`~/neupan_hardware_results/saved_map_shutdown_recheck_20261205/`。

退出复核发现旧一键脚本没有把 `global` 放进清理顺序，已补上，并增加未来自有辅助节点的兜底清理及对应回归测试。残留的两个本次全局launch已按具体PID正常退出；没有全局杀进程或关闭用户的其他任务。

回退环境入口可用备份的 `activate.bash.before` 恢复；源码回退另用上述源文件备份。恢复旧环境只改变后续启动入口，不会让旧进程自动变成另一版本。


## 取消三维点数上限的更新

针对现场达到500000点后保存失败，改为无固定点数上限的磁盘体素缓存。4 cm体素、8 m输入范围、二维地图范围、安装TF和底盘运动参数保持原值。保存分块导出，加载取消原2000000点限制。地图文件测试17/17、全局测试17/17、一键启动测试26/26通过；新增回归实际保存500123点并加载2000001点。

旧场次二维图已备份到 `~/neupan_map_rescue_20261205_165543/`。按用户要求重新启动并扫图；新场次正常后可继续使用 `rosservice call /fastlio_grid_map/save_map "{}"` 同时保存二维和三维。
