# FW-mini 20cm近点移除与40cm停车验证

日期：2026-11-25。实现与工控机原项目已更新；未进行真实车辆运动测试。

## 本次行为

- `config/fw_mini_perception.yaml`：`obstacle_min_clearance: 0.20`，按当前0.495×0.360m矩形轮廓计算水平最短距离，移除车身内及边界外20cm以内的避障点。角部按欧氏距离计算。
- 过滤作用于避障分支，`/livox/lidar_local`定位输入保留这些点；雷达光学中心的`0.05m`有效点下限仍保持原值。
- `config/fw_mini_dual_ackermann.yaml`：`collision_threshold: 0.40`，替换原0.08m停车门限。此值是当前TF与DUNE车身净距估计的门限，不是实测物理刹停距离。
- 20cm内真实物体同样不再参与这路避障；所有方向的保留点都参与40cm停车检查，两侧墙也可能触发。

## 隔离验证

几何单元测试验证前后左右、四角、20cm边界、边界外保留、关闭过滤及非法参数。启动脚本20项测试通过。工控机以GCC 9/ROS Noetic编译实际C++过滤与规划节点，使用私有ROS master、合成Livox点和固定车辆位姿完成下表。

| 输入点距车身 | 避障分支移除 | 软件停车 | DUNE净距估计 |
| --- | --- | --- | --- |
| 10cm | 是 | 否 | 最近保留点约2m |
| 20cm | 是 | 否 | 最近保留点约2m |
| 21cm | 否 | 是，零速 | 0.209719m |
| 35cm | 否 | 是，零速 | 0.349661m |
| 39cm | 否 | 是，零速 | 0.389654m |
| 40cm | 否 | 是，零速 | 0.399635m |
| 41cm | 否 | 否 | 0.409617m |
| 45cm | 否 | 否 | 0.449546m |

8/8通过。每个用例都确认定位分支保留两个原始测试点，未启动Livox UDP驱动、CAN驱动或运动桥接，未调用使能服务。[原始结果](transport_boundary/summary.json)。这不是实际行驶通过率或制动性能测试。

## 部署后的真实雷达检查

使用原一键脚本的`--perception-only --no-rviz --no-record`入口，实际运行部署到`~/neupan_omni_hardware_ws`中的新二进制；未启动底盘、桥接或规划器。私有ROS master与现场主master分离。

| 指标 | 10秒采样结果 |
| --- | --- |
| `/livox/lidar_local` | 100帧，9.98Hz，15148～15802点/帧 |
| `/neupan/obstacle_cloud` | 100帧，10.01Hz |
| `/scan` | 100帧，10.00Hz |
| 避障点云距轮廓的最小水平距离 | 0.2000246m；所有采样帧均未保留20cm内点 |
| 扫描高度范围内最近保留点距轮廓 | 约0.602m，基于当前安装TF |
| 示例帧的额外近点剔除 | 160点；定位分支保留这些点 |

原安装TF、FAST-LIO配置、雷达网络和DUNE权重校验值均未变。现场TF此前存在姿态匹配疑问，地面拟合仍报告不可用；本次没有用过滤结果替代姿态标定，也没有修改TF。[实采结果](live_validation.json)。

正式源码位于`~/work/neupan_fw_mini_hardware_update_20261028/neupan_cpp_ros1`，继续使用原`~/neupan_omni_hardware_build/activate.bash`。本次已替换其对应工作空间的两个C++二进制，无须改用隔离编译环境。旧文件及二进制备份位于`~/neupan_hardware_results/near_filter_stop40_20261125/active_before/`。[部署清单](deployment.json)。验证结束后，本次创建的感知节点全部关闭；未使能车辆运动。
