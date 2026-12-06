# 持续噪点与规划停车恢复：本地验证

日期：2026-12-06。详见[修复说明](../../../../NEUPAN_PERSISTENT_NOISE_FIX_20261206_CN.md)。

本目录包含本地测试结果及工控机只读采样副本。没有启动真实CAN、使能底盘或部署本轮代码。三个ROS测试均使用独立的localhost ROS master；底盘反馈、扫描和位姿为模拟输入。

| 检查 | 结果与证据 |
|---|---|
| C++回归 | 67项通过，10个测试程序；`unit_xml/`、`final_ctest.log` |
| 原硬件约束/分析Python回归 | 18项通过；`hardware_tests.log` |
| 新增规划停车保护Python回归 | 6项通过；`test/test_proximity_stop_guard.py` |
| 一键启动脚本 | 26项通过；`startup_tests.log` |
| 真实C++感知节点与规划节点 | 6个场景通过；`ros_quality/summary.json` |
| 新节点缺少桥接能力心跳 | 保留原急停方式，7个场景通过；`ros_legacy_release/summary.json` |
| 真实规划节点与Python桥接 | 3次近距注入立即零速，清除后恢复；人工禁用不自动使能，近距停车撤销原地旋转许可，反馈丢失仍锁停；`ros_proximity_final/summary.json` |
| 配置、权重和安装TF | `config_unchanged.json` |

感知测试中的点云到LaserScan投影由测试夹具按现有launch参数实现，未声称覆盖外部`pointcloud_to_laserscan`二进制。三次停车/恢复是模拟反馈下的接口验证，不是实车避障通过率。

现场采样为`live_diagnostics.json`、`route_point_with_tags.json`和`stop_transitions.json`。这些数据用于识别已运行版本、点的证据与禁用原因；截图没有提供点的世界坐标，不能把采到的同类孤立点断言为截图中的同一个点。

已验证持续低可信标签不会因反复出现被升级为障碍；稳定正常单点和真实细杆仍保留。对始终被可靠确认、始终位于停车阈值以内的返回，车辆仍持续停车。本轮没有证明可自动辨认全部高可信反射噪声。
