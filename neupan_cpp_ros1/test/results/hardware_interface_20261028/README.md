# 全向硬件接口的离线测试（2026-10-28）

这是开发机的接口测试，不是工控机或实车运动验收。程序在独立ROS1 master/私有命名空间中，使用原厂消息定义生成的Python绑定，只发布模拟底盘消息，未启动CAN驱动。

- unit_tests.txt：26项Python测试通过，包含XY映射、合成速度上限、极坐标变化率、超时锁止、反馈/控制模式检查。
- ros_transport_summary.json：真实ROS1序列化、默认禁用、使能后新指令、XY速度、控制/IO反馈断流、急停、手柄接管、档位不匹配和低速脉冲工具通过。
- commands.csv / run.json / planner.yaml：隔离测试原始记录；数值7只用于消息测试，不代表已确认实车档位。
- UNCHANGED_HARDWARE_SHA256.json：雷达、FAST-LIO、原厂驱动设置/代码、V2配置、DUNE权重的检查散列，本次均未修改。

本次测试上限0.05m/s，正常指令速度/方向变化率不超过0.2m/s²和0.8rad/s。故障停车/禁用为stop_override，单独记录。
