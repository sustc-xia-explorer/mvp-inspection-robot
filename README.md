# FW-mini NeuPAN ROS1：V2 实机接口与启动

当前规划参数为 **FW-OMNI-LIGHT-TURN-V2**，底盘按保持车身朝向的全向平移接入。主要操作说明只保留三份：

| 文档 | 用途 |
|---|---|
| [本 README](README.md) | 当前入口与范围 |
| [V2 参数说明](FW_OMNI_LIGHT_TURN_V2_CN.md) | 参数位置、单位、仿真结果和首次实机限速 |
| [完整硬件启动流程](FW_MINI_HARDWARE_CN.md) | 编译、雷达、FAST-LIO、原 TF、CAN、桥接、目标、使能、记录和停车 |

历史 diff、安装排查、仿真与上游对照报告已移入 [文档归档](docs/archive/20261028/README.md)。结果数据仍保留在 `neupan_cpp_ros1/test/results/`，原始 Markdown 另有压缩快照，未删除历史记录。

## 本次接口

```text
MID360S → FAST-LIO2 → 原有 map/camera_init/body/base_link TF
                    → /cloud_registered_body → /scan
TF + /scan + 目标/外部路径 → C++ NeuPAN V2
    → /neupan_cmd_vel（车体系 vx、vy，wz=0）
    → 全向硬件桥接（默认禁用，首次输出上限0.05 m/s）
    → /ctrl_cmd → 现有 yhs_can_control → PEAK can2 → FW-mini
```

ROS1 驱动、雷达网络、FAST-LIO 内外参、安装 TF 和 DUNE 权重沿用原配置。本次新增 `fw_mini_hardware_bridge.py`、硬件启动入口和记录/保护逻辑；没有修改底盘固件或重训模型。仿真 C++ 核心保持原样。

**横移档位尚待读取。** 随驱动附带的手册写08，此前讨论提到7。启动参数 `ctrl_gear` 保持必填；先在已验证的遥控横移模式下读取 `/ctrl_fb`，再传入实测值。不会把遥控模式3当成CAN档位3，也不会默认猜7或8。

## 当前完成的验证

V2 已有工控机仿真：19/19 有路场景通过，另三张保守网格无路；RViz 6/6 目标到达，零碰撞，核心/RViz最长低速分别0.7/1.28 s。历史数据与算法对照见 [归档报告](neupan_cpp_ros1/docs/archive/20261028/IPC_OMNI_COMPARISON_20261028_CN.md)。

新硬件接口已做纯逻辑测试和独立 ROS1 master/模拟底盘消息测试，检查横纵速度映射、限幅、指令/反馈超时、手柄接管、急停与档位不匹配。**这不是实车运动验收**；真实横移档号、轮角响应和传感器共同运行效果按硬件流程验证。

从更新包进入：

```bash
cd ~/work/neupan_fw_mini_hardware_update_20261028/neupan_cpp_ros1
bash tools/build_hardware.sh
source ~/neupan_omni_hardware_build/activate.bash
```

其余终端与运动步骤请按 [硬件流程](FW_MINI_HARDWARE_CN.md) 执行。桥接的首次0.05 m/s输出上限单独配置，未改动已验证的V2规划YAML。
