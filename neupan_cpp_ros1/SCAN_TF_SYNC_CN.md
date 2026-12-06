# 2026-12-04 扫描与TF同步：前进片刻后锁停

现场只读采样确认：最近障碍约1.02m，停车阈值0.40m；求解器成功，6档CAN反馈正常。扫描同步失效反复触发软件急停；间歇恢复False时，桥接仍保持此前 `emergency_stop` 的禁用锁存，实际 `/ctrl_cmd` 为零。

本次现场启动记录为 `startup_20261204_203913_138398`，使用旧 `FW-4WS-FRONT-V1.1`、`global_navigation=false`，没有运行全局A*。最后一次使能后约3秒进入锁停；该段桥接最大前进指令0.0225m/s，反馈最大约0.026m/s，证明并非完全没有向底盘发送有效速度。

日志反复出现 `scan TF unavailable: Lookup would require extrapolation ... into the future`，扫描时间只比对应TF快约0.03～1.9ms。旧节点单次查不到精确时间TF就设置 `scan_seen_=false`，下一规划周期以 `scan is stale` 发送软件急停。桥接锁存后，即使后续TF正常、急停消息恢复False，也不会自动使能。

## 修复

- 在原ROS回调线程保存最多8帧待匹配扫描，选择仍在有效期内、精确时间TF已到达的最新帧。
- 不以最新时间的TF替代扫描时间，不修改安装TF，不改变40cm停车门限或0.05m/s实车限速。
- TF暂未到达时继续保留尚未过期的上一帧障碍物；真实扫描/TF缺失仍按原0.5s期限停车。
- 新鲜度按扫描本身的时间戳计算，不因晚处理扫描重新延长有效期。空扫描、异常未来时间戳仍会失效停车。
- 诊断增加 `scan_age_seconds` 和 `pending_scan_tf`，显示正在使用的数据年龄及待配对帧数。

原地旋转许可、硬件反馈监视及桥接故障锁存保持不变。本次没有解除急停、重启正在运行的实车节点或发送运动指令。

## 验证

`test/ros1_scan_tf_test.py` 使用独立ROS master、真实TF缓冲和合成扫描，把TF固定延迟2ms：

| 测试 | 原节点 | 修复节点 |
|---|---|---|
| 精确时间TF迟到2ms | 25/25检查周期急停，速度为零 | 25/25正常，无急停 |
| 扫描停止发布 | 停车 | 停车 |
| TF帧不可用 | 停车 | 停车 |
| 真实近障碍低于40cm | 停车 | 停车 |
| 扫描时间异常超前 | 停车 | 停车 |

本地完整“点云→地图→A*→NeuPAN→虚拟4WS”复测也通过，零碰撞，终点误差约4.55cm；断图、全局节点退出和不可达目标停车均保留。测试未连接CAN，没有实车运动验收。

工控机新工作空间编译和相同扫描同步用例通过。工控机完整链路复测：到达、零碰撞、终点误差3.92cm、平均规划19.97ms；断图、断全局路径、不可达目标和禁止直接目标绕过A*均通过。模拟前进参考速度为0.15m/s，实车启动仍限速0.05m/s。

测试摘要位于 [scan_tf_sync_20261204](test/results/scan_tf_sync_20261204/)。现场采样、启动日志和速度转移记录保存在本地 `~/work/neupan_ipc_diagnosis_20261204/`。

工控机扫描测试结果位于 `~/neupan_sim_results/scan_tf_sync_20261204/`，整链路复测位于 `~/neupan_sim_results/global_scan_sync_20261204/`。修复前源码及环境备份位于 `~/neupan_deploy_backups/scan_sync_20261204_01/`，部署记录位于 `~/work/neupan_scan_sync_update_20261204/`。

## 实车下一次启动

`~/neupan_omni_hardware_build/activate.bash` 已指向修复版 `~/neupan_scan_sync_build_20261204/activate.bash`，工作空间为 `~/neupan_scan_sync_ws_20261204`。只读启动预检通过，现场TF、感知配置、旧双阿克曼参数、导航参数及桥接代码的SHA256均与修复前相同。

当前运行的节点仍是旧进程。需要在原启动终端正常Ctrl+C结束，再启动修复后的整体流程：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028
bash script/start_fw_mini_navigation.sh --rviz
```

该入口才是 `FW-4WS-SMOOTH-NAV-V1` 的建图+全局+局部流程；不加全局标志的旧 `start_fw_mini.sh` 仍会运行旧参数和直接目标入口。桥接默认禁用，由现场操作者选择并检查有效目标后手动使能。

部署后末次只读回查：真实桥接仍禁用，软件急停True、物理急停False，6档指令及实际速度反馈均为零。真实节点PID138776仍加载12月3日的旧二进制；下一次roslaunch已确认只解析到12月4日修复版二进制。本次未替现场重启或使能车辆。
