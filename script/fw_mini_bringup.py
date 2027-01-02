#!/usr/bin/env python3
"""FW-mini / MID360S / FAST-LIO / NeuPAN Noetic bringup, Python 3.8+."""
from __future__ import annotations

import argparse
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import threading
import time
from urllib.parse import urlparse
import xmlrpc.client
import xml.etree.ElementTree as ET


PROFILE = "config/fw_mini_dual_ackermann.yaml"
NAVIGATION_PROFILE = "config/fw_mini_dual_ackermann_navigation.yaml"
V11_F04_PROFILE = "config/profiles/ros1/fw_mini_v11_f04_interface.yaml"
INDOOR_V7_PROFILE = "config/profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v7.yaml"
CONTROL_GEAR = 6
FRAME_EDGES = (("body", "base_link"), ("map", "camera_init"))
BAG_TOPICS = """/tf /tf_static /scan /Odometry /initial_path /neupan_goal
/neupan_cmd_vel /neupan_diagnostics /neupan_arrive /ctrl_cmd /ctrl_fb /io_fb
/motor_fb /neupan_emergency_stop /fw_mini/bridge_enabled /lf_wheel_fb
/lr_wheel_fb /rf_wheel_fb /rr_wheel_fb /steering_motor_current_fb
/drive_motor_current_fb /error_fb /fw_mini/applied_cmd_vel
/fw_mini/measured_cmd_vel /fw_mini/diagnostics /fw_mini/test_cmd
/neupan/livox_filter_diagnostics /fw_mini/rotation_clearance
/neupan_local_route /neupan/confirmed_obstacles /neupan/pending_obstacles
/neupan_proximity_stop /fw_mini/proximity_guard_alive
/neupan/dynamic_prediction /neupan_plan
/fw_mini/global_map /fw_mini/global_diagnostics /fw_mini/map_diagnostics
/initialpose /fw_mini/localization_ready /fw_mini/localization_diagnostics""".split()


class BringupError(RuntimeError):
    pass


def load_installation_transforms(package_root):
    """Use the launch file as the sole source of the installed calibration."""
    path = Path(package_root) / "launch/fw_mini_tf.launch"
    result = {}
    try:
        for node in ET.parse(path).getroot().findall("node"):
            if node.get("type") != "static_transform_publisher":
                continue
            args = node.get("args", "").split()
            if len(args) != 9:
                raise ValueError("static TF must contain xyz qx qy qz qw parent child")
            edge = tuple(args[-2:])
            values = tuple(map(float, args[:7]))
            if edge in result or not all(math.isfinite(v) for v in values):
                raise ValueError("duplicate TF edge or non-finite calibration")
            if abs(sum(v*v for v in values[3:]) - 1.0) > 1e-4:
                raise ValueError("calibration quaternion must have unit length")
            result[edge] = (values[:3], values[3:])
        if set(result) != set(FRAME_EDGES):
            raise ValueError("expected body->base_link and map->camera_init")
    except (OSError, ET.ParseError, ValueError) as exc:
        raise BringupError("安装TF配置无效 %s：%s" % (path, exc))
    return result


STATIC_TF = load_installation_transforms(Path(__file__).resolve().parent.parent / "neupan_cpp_ros1")


def arguments(argv=None):
    home = Path.home()
    # Versioned IPC installs keep their activation script with this release.
    local_setup = Path(__file__).resolve().parents[1] / "build/activate.bash"
    default_setup = local_setup if local_setup.is_file() else home / "neupan_omni_hardware_build/activate.bash"
    parser = argparse.ArgumentParser(
        description="一键启动 FW-mini 实机6档双阿克曼。默认禁用运动，Ctrl+C 关闭本次启动的节点。",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter)
    parser.add_argument("--dry-run", action="store_true", help="只打印流程，不加载环境、不运行命令、不写文件")
    parser.add_argument("--check-only", action="store_true", help="加载环境后只读检查文件、ROS包、CAN；不启动节点")
    parser.add_argument("--bridge-only", action="store_true", help="启动感知与底盘桥接，使用 /fw_mini/test_cmd，不启动规划器")
    perception = parser.add_mutually_exclusive_group()
    perception.add_argument("--fusion", action="store_true", default=True,
                            help="默认启用 360° 雷达、位姿历史与双超声波融合")
    perception.add_argument("--lidar-only", dest="fusion", action="store_false",
                            help="显式关闭融合，仅使用雷达，供独立排查")
    parser.add_argument("--perception-only", action="store_true", help="只启动传感器、TF、FAST-LIO、默认融合、扫描、障碍点确认和可选RViz，不启动底盘/桥接/规划器")
    navigation = parser.add_mutually_exclusive_group()
    navigation.add_argument("--global-navigation", action="store_true", help="启用FAST-LIO栅格地图和双阿克曼A*；局部规划仅接受有效全局路径")
    navigation.add_argument("--direct-goal", action="store_true", help="2861 用实时位姿和 RViz 目标直接生成参考线")
    mapping = parser.add_mutually_exclusive_group()
    mapping.add_argument("--build-map", action="store_true", help="2861 只建图，不启动底盘")
    mapping.add_argument("--saved-map", action="store_true", help="2861 必须加载已保存的地图")
    profiles = parser.add_mutually_exclusive_group()
    profiles.add_argument("--aligned-2861", action="store_true",
                          help="2861 专用运行环境，驱动会上电，运动默认禁用")
    profiles.add_argument("--v11-f04", action="store_true",
                          help="采用 V11 F04 接口测试版，保留 V7 低速和底盘约束，未验证实车行驶")
    profiles.add_argument("--indoor-v7", action="store_true",
                        help="为全局规划、局部规划和底盘桥接选择室内 V7 参数，保留原启动默认值")
    parser.add_argument("--map-file", type=Path, help="加载本版save_map导出的二维YAML及配对三维PCD；RViz手动标注起点后才能导航")
    parser.add_argument("--map-2d-dir", type=Path, default=home / "neupan_maps/2d", help="建图模式保存二维PGM/YAML及配对元数据的目录")
    parser.add_argument("--map-3d-dir", type=Path, default=home / "neupan_maps/3d", help="建图模式保存配对三维PCD的目录")
    parser.add_argument("--can-interface", default="auto", help="auto 按 peak_usb 驱动选择，或显式指定 can0/can2")
    parser.add_argument("--speed-limit", type=float, default=None, help="前进速度上限，m/s；默认按当前0.18m/s配置，规划器与桥接共用，不修改源YAML")
    display = parser.add_mutually_exclusive_group()
    display.add_argument("--rviz", dest="rviz", action="store_true", help="打开硬件 RViz，需要 DISPLAY")
    display.add_argument("--no-rviz", dest="rviz", action="store_false", help="不打开 RViz")
    parser.set_defaults(rviz=None)
    parser.add_argument("--no-record", action="store_true", help="不录 rosbag；桥接 CSV 仍记录")
    parser.add_argument("--save-pcd", action="store_true", help="显式开启FAST-LIO全量PCD积累；默认导航不积累PCD，rosbag/CSV照常记录")
    parser.add_argument("--activate", type=Path, default=default_setup,
                        help="本次实机版本编译生成的环境")
    parser.add_argument("--livox-ws", type=Path, default=home / "work/ws_livox", help="现有雷达/FAST-LIO工作空间")
    parser.add_argument("--driver-ws", type=Path, default=home / "work/mvp_ws", help="现有底盘工作空间")
    parser.add_argument("--package-root", type=Path,
                        default=Path(__file__).resolve().parent.parent / "neupan_cpp_ros1",
                        help="本次 neupan_cpp_ros1 源码；必须与 rospack/编译环境一致")
    parser.add_argument("--log-root", type=Path, default=home / "neupan_hardware_results", help="本次日志、配置快照与bag目录")
    parser.add_argument("--timeout", type=float, default=45.0, help="每一阶段等待数据的最长秒数，使用墙钟")
    opts = parser.parse_args(argv)
    if opts.perception_only and opts.bridge_only:
        parser.error("--perception-only 与 --bridge-only 不可同时使用")
    if opts.global_navigation and opts.bridge_only:
        parser.error("--global-navigation 与 --bridge-only 不可同时使用")
    if opts.direct_goal and not opts.aligned_2861:
        parser.error("--direct-goal 仅用于 2861")
    if (opts.saved_map or opts.build_map) and not (opts.aligned_2861 and opts.global_navigation):
        parser.error("2861 地图入口需要 --global-navigation 和 --aligned-2861")
    if opts.build_map and (opts.map_file or not opts.perception_only):
        parser.error("建图时必须使用只读感知模式，不能同时加载地图")
    if opts.saved_map and not opts.map_file:
        from save_fw_mini_2861_map import selection_file
        try:
            selected = selection_file().read_text(encoding="utf-8").rstrip("\n")
        except OSError:
            parser.error("未选择地图，请先用 --build 和 --save 建图，或指定 --map-file 地图.yaml")
        if not Path(selected).is_absolute():
            parser.error("已保存的地图路径无效，请指定 --map-file 地图.yaml")
        opts.map_file = Path(selected)
    if opts.map_file and not opts.global_navigation:
        parser.error("--map-file 请通过 start_fw_mini_navigation.sh 或 --global-navigation 使用")
    opts.profile = NAVIGATION_PROFILE if opts.global_navigation else PROFILE
    if opts.indoor_v7:
        opts.profile = INDOOR_V7_PROFILE
    elif opts.v11_f04:
        opts.profile = V11_F04_PROFILE
    if opts.aligned_2861:
        if not (opts.global_navigation or opts.direct_goal) or opts.bridge_only or not opts.fusion:
            parser.error("2861 要求指定导航方式、启用融合感知和原厂反馈")
        if opts.speed_limit is None:
            opts.speed_limit = .82
        if not 0. < opts.speed_limit <= .82:
            parser.error("2861 速度上限必须大于 0 且不超过 0.82 m/s")
        opts.profile = "config/fw_mini_2861_field.yaml"
    elif opts.speed_limit is None:
        opts.speed_limit = .18
    elif not math.isfinite(opts.speed_limit) or not 0 < opts.speed_limit <= 0.18:
        parser.error("--speed-limit 必须大于0且不超过双阿克曼的0.18 m/s")
    if not math.isfinite(opts.timeout) or not 1 <= opts.timeout <= 300:
        parser.error("--timeout 必须在1～300秒之间")
    for name in ("activate", "livox_ws", "driver_ws", "package_root", "log_root", "map_2d_dir", "map_3d_dir"):
        setattr(opts, name, getattr(opts, name).expanduser().resolve())
    if opts.map_file:
        opts.map_file = opts.map_file.expanduser().resolve()
    if opts.rviz is None:
        opts.rviz = bool(os.environ.get("DISPLAY"))
    return opts


def commands(opts, session, interface="<自动识别的PEAK接口>"):
    pkg = opts.package_root
    fusion_view = opts.fusion and not (opts.aligned_2861 and opts.global_navigation)
    plan = {
        "livox": ["roslaunch", "livox_ros_driver2", "msg_MID360s.launch",
                  "xfer_format:=1", "multi_topic:=0", "publish_freq:=10.0"],
        "fastlio": ["roslaunch", "neupan_cpp_ros1", "fw_mini_fastlio.launch",
                    "save_pcd:=" + str(opts.save_pcd).lower()],
        "static_tf": ["roslaunch", "neupan_cpp_ros1", "fw_mini_tf.launch"],
        "cloud_filter": ["roslaunch", "neupan_cpp_ros1", "fw_mini_livox_filter.launch"],
        "rviz": ["rosrun", "rviz", "rviz", "-d", str(pkg / ("rviz/fw_mini_fusion.rviz" if fusion_view
                                                    else "rviz/fw_mini_hardware.rviz")), "__name:=neupan_perception_rviz"],
        "fusion": ["roslaunch", "neupan_cpp_ros1", "fw_mini_fusion.launch"],
        "scan": ["roslaunch", "neupan_cpp_ros1", "livox_scan.launch",
                 ("cloud_topic:=/neupan/fused_cloud" if opts.fusion else "cloud_topic:=/neupan/obstacle_cloud"),
                 "target_frame:=base_link",
                 "min_height:=0.03", "max_height:=1.00"],
        "confirmation": ["roslaunch", "neupan_cpp_ros1", "fw_mini_confirmation.launch",
                         "config_file:=" + str(pkg / opts.profile),
                         "speed_limit:=" + str(opts.speed_limit),
                         "fixed_frame:=" + ("camera_init" if opts.map_file else "map")],
        "global": ["roslaunch", "neupan_cpp_ros1", "fw_mini_global.launch",
                   "config_file:=" + str(pkg / opts.profile),
                   "map_output:=" + str(opts.map_2d_dir),
                   "map_3d_output:=" + str(opts.map_3d_dir),
                   "map_file:=" + (str(opts.map_file) if opts.map_file else "")],
        "driver": ["roslaunch", "neupan_cpp_ros1", "fw_mini_driver.launch",
                   "can_interface:=" + (interface or "unused")],
        "hardware": ["roslaunch", "neupan_cpp_ros1", "fw_mini_hardware.launch",
                     "ctrl_gear:=" + str(CONTROL_GEAR), "speed_limit:=" + str(opts.speed_limit),
                     "config_file:=" + str(pkg / opts.profile),
                     "external_path_timeout:=" + ("1.2" if opts.global_navigation else "0.0"),
                     "dune_checkpoint:=" + str(pkg / "models/fw_mini.bin"),
                     "map_frame:=map", "base_frame:=base_link",
                     "start_planner:=" + str(not opts.bridge_only).lower(),
                     "command_topic:=" + ("/fw_mini/test_cmd" if opts.bridge_only else "/neupan_cmd_vel"),
                     "bridge_output:=" + str(session / "bridge"),
                     "use_rviz:=" + str(opts.rviz).lower()],
        "record": ["rosbag", "record", "--lz4", "-O", str(session / "fw_mini.bag")] + BAG_TOPICS +
                  (["/neupan/fused_cloud", "/neupan/ultrasonic_diagnostics", "/neupan/fusion_diagnostics"]
                   if opts.fusion else []),
    }
    if opts.aligned_2861:
        prefix = str(opts.package_root.parent / "script/python_2861.sh")
        plan["record"].append("/livox/imu")
        for key in ("fusion", "global", "hardware"):
            plan[key].append("python_prefix:=" + prefix)
        plan["hardware"].append("aligned_2861:=true")
        if opts.direct_goal:
            plan["hardware"].append("direct_goal:=true")
        if opts.map_file:
            plan["global"].append("localization_interlock:=true")
            plan["hardware"].append("require_localization:=true")
    return plan


def show_plan(opts):
    print("FW-mini 一键启动计划（只读预览，不执行）")
    print("源码：", opts.package_root)
    print("环境：", opts.activate)
    print("加载 %s，双阿克曼档6，X前进/w转向/vy=0，前进上限 %.3f m/s" %
          (opts.profile, opts.speed_limit))
    print("环境加载顺序：Noetic → ws_livox → mvp_ws → 本次 activate.bash")
    sequence="ROS master → 记录 → MID360S → 安装TF → 10m原始点云过滤 → FAST-LIO → /scan"
    if opts.fusion:
        sequence = sequence.replace(" → /scan", " → 双超声波与雷达融合 → /scan")
    if opts.global_navigation:
        sequence += " → " + ("加载二维/三维地图、手动起点对齐/双阿克曼A*" if opts.map_file else "全局栅格地图/双阿克曼A*")
    elif opts.direct_goal and not opts.perception_only:
        print("直接避障使用实时位姿与 RViz 目标，跳过栅格地图和 A*。")
    print("顺序："+sequence+(("" if opts.aligned_2861 else " → 障碍点确认")+(" → RViz" if opts.rviz else "")
                            if opts.perception_only else " → PEAK CAN → 底盘 → NeuPAN/桥接"))
    print("CAN：感知模式不使用。" if opts.perception_only else "CAN：按 peak_usb 驱动识别，500000 bit/s；正常的已运行接口不重置。")
    print("FAST-LIO全量PCD积累：%s；rosbag/CSV按各自选项记录。" % ("开启" if opts.save_pcd else "关闭（导航默认）"))
    if opts.global_navigation:
        print("加载地图：%s；不发布原静态map→camera_init，等待/initialpose。" % opts.map_file if opts.map_file else
              "配对地图保存：二维 %s；三维 %s；调用save_map同时导出。" % (opts.map_2d_dir, opts.map_3d_dir))
    print("感知模式不启动底盘、桥接或规划器。" if opts.perception_only else "底盘驱动会按原厂配置使能电机；桥接始终从禁用状态启动。")
    for name, cmd in commands(opts, opts.log_root / "startup_<时间>", opts.can_interface).items():
        if name == "fusion" and not opts.fusion:
            continue
        if name == "confirmation" and (not opts.perception_only or opts.aligned_2861):
            continue
        if name == "global" and not opts.global_navigation:
            continue
        if opts.perception_only and name in ("driver","hardware"):
            continue
        if name=="rviz" and (not opts.perception_only or not opts.rviz):
            continue
        if name == "record" and opts.no_record:
            continue
        if name == "static_tf" and opts.map_file:
            cmd = cmd + ["publish_map_to_camera_init:=false"]
        print("[%s] %s" % (name, shlex.join(cmd)))
    if opts.map_file:
        print("[TF规则] static_tf只发布body→base_link；map→camera_init由手动起点节点发布。")
    print("已有且通过检查的感知/驱动会复用；已有规划器/桥接或其他 /ctrl_cmd 发布者会使本次启动退出。")
    print("不设置导航目标、不调用运动使能；Ctrl+C 禁用本次桥接并关闭本次启动的进程。")


def load_environment(opts, setups=None):
    if os.environ.get("ROS_VERSION") not in (None, "", "1"):
        raise BringupError("当前终端加载了ROS2，请在未加载ROS2的新终端执行本脚本。")
    if setups is None:
        setups = [Path("/opt/ros/noetic/setup.bash"), opts.livox_ws / "devel/setup.bash",
                  opts.driver_ws / "devel/setup.bash", opts.activate]
    for path in setups:
        if not path.is_file():
            raise BringupError("缺少环境文件：%s；先编译该工作空间/本次 tools/build_hardware.sh。" % path)
    # Catkin setup can replace earlier overlays. Keep both sensor and chassis paths.
    # Capture in memory only; never print or save the process environment.
    script = r'''
set -e
for setup in "$@"; do
  keys=(PATH ROS_PACKAGE_PATH CMAKE_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH)
  old=()
  for key in "${keys[@]}"; do old+=("${!key-}"); done
  source "$setup" >/dev/null
  for i in "${!keys[@]}"; do
    key="${keys[$i]}"
    if [[ -n "${old[$i]}" ]]; then export "$key=${!key-}${!key:+:}${old[$i]}"; fi
  done
done
env -0
'''
    env = os.environ.copy()
    env.pop("BASH_ENV", None)
    result = subprocess.run(["bash", "--noprofile", "--norc", "-c", script, "fw-mini-env"] +
                            list(map(str, setups)), env=env, stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE, timeout=30)
    if result.returncode:
        raise BringupError("ROS环境加载失败：" + result.stderr.decode(errors="replace")[-2000:])
    loaded = dict(item.decode().split("=", 1) for item in result.stdout.split(b"\0") if item)
    if loaded.get("ROS_VERSION") != "1" or loaded.get("ROS_DISTRO") != "noetic":
        raise BringupError("加载后的环境不是 ROS1 Noetic，请核对工作空间的下层环境。")
    for key in ("PATH", "ROS_PACKAGE_PATH", "CMAKE_PREFIX_PATH", "PYTHONPATH", "LD_LIBRARY_PATH"):
        loaded[key] = ":".join(dict.fromkeys(p for p in loaded.get(key, "").split(":") if p))
    return loaded


def run_capture(cmd):
    try:
        result = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=10)
    except (OSError, subprocess.TimeoutExpired) as exc:
        raise BringupError("命令无法完成 %s：%s" % (shlex.join(cmd), exc))
    if result.returncode:
        raise BringupError("命令失败 %s：%s" % (shlex.join(cmd), result.stderr.strip()[-1200:]))
    return result.stdout.strip()


def preflight(opts):
    for name in ("roslaunch", "roscore", "rospack", "rosservice", "ip") + (() if opts.no_record else ("rosbag",)):
        if not shutil.which(name):
            raise BringupError("缺少命令：" + name)
    packages = ["neupan_cpp_ros1", "yhs_can_control", "yhs_can_msgs", "livox_ros_driver2",
                "fast_lio", "tf2_ros", "pointcloud_to_laserscan"] + (["rviz"] if opts.rviz else [])
    found = {p: Path(run_capture(["rospack", "find", p])).resolve() for p in packages}
    if found["neupan_cpp_ros1"] != opts.package_root:
        raise BringupError("版本路径不一致：脚本使用 %s，rospack却指向 %s。请用这份源码重新运行 tools/build_hardware.sh，"
                           "或显式 --package-root 指向需要运行的已编译版本。" %
                           (opts.package_root, found["neupan_cpp_ros1"]))
    built_pkg = os.environ.get("NEUPAN_OMNI_PACKAGE_ROOT")
    if built_pkg and Path(built_pkg).resolve() != opts.package_root:
        raise BringupError("activate.bash 绑定了另一份源码：%s；请为本次源码重新编译。" % built_pkg)
    required = [opts.package_root / opts.profile, opts.package_root / "models/fw_mini.bin"]
    if opts.perception_only:
        required.append(opts.package_root / "launch/fw_mini_confirmation.launch")
    if opts.fusion:
        from scipy.spatial import cKDTree  # noqa: F401
        required += [opts.package_root / f for f in (
            "launch/fw_mini_fusion.launch", "launch/fw_mini_ultrasonic.launch",
            "config/fw_mini_fusion.yaml", "config/fw_mini_ultrasonic.yaml",
            "scripts/fw_mini_fusion.py", "scripts/fw_mini_ultrasonic_cloud.py")]
    if opts.global_navigation:
        import scipy.ndimage  # noqa: F401
        required += [opts.package_root / "launch/fw_mini_global.launch",
                     opts.package_root / "config/fw_mini_global_map.yaml",
                     opts.package_root / "config/fw_mini_global_planner.yaml"]
        if opts.map_file:
            sys.path.insert(0, str(opts.package_root / "scripts"))
            from map_bundle import load_bundle
            try:
                bundle = load_bundle(opts.map_file)
                if bundle['metadata']['frame'] != 'map':
                    raise ValueError("保存地图的frame必须为map")
            except (OSError, ValueError, KeyError, TypeError) as exc:
                raise BringupError("加载二维/三维地图检查失败：" + str(exc))
    required += [opts.package_root / "launch" / p for p in (
        "fw_mini_tf.launch", "fw_mini_fastlio.launch", "fw_mini_livox_filter.launch", "livox_scan.launch", "fw_mini_driver.launch", "fw_mini_hardware.launch")]
    for path in required:
        if not path.is_file():
            raise BringupError("缺少本次启动文件：" + str(path))
    from roslib.packages import find_node
    if not find_node("neupan_cpp_ros1", "livox_local_filter_node"):
        raise BringupError("缺少近距点云节点；先用本次 tools/build_hardware.sh 重新编译。")
    if opts.perception_only and not find_node("neupan_cpp_ros1", "neupan_confirmation_node"):
        raise BringupError("缺少只读障碍点确认节点，请用 tools/build_hardware.sh 重新编译。")
    if not opts.bridge_only and not opts.perception_only:
        binary = os.environ.get("NEUPAN_OMNI_NODE_BINARY", "")
        if not binary or not Path(binary).is_file() or not os.access(binary, os.X_OK):
            raise BringupError("本次环境中没有已编译的 neupan_node；先运行 tools/build_hardware.sh。")
    import yaml
    model = yaml.safe_load((opts.package_root / opts.profile).read_text())
    opts.profile_name = model.get("profile", opts.profile)
    if model.get("robot", {}).get("kinematics") != "dual_ackermann":
        raise BringupError("默认配置不是dual_ackermann，拒绝用于当前6档底盘。")
    from yhs_can_msgs.msg import ctrl_cmd, ctrl_fb, io_fb  # noqa: F401
    from livox_ros_driver2.msg import CustomMsg  # noqa: F401
    import tf2_ros  # noqa: F401
    if opts.rviz and not os.environ.get("DISPLAY"):
        raise BringupError("打开RViz需要图形桌面的DISPLAY；SSH终端可加 --no-rviz。")
    if opts.aligned_2861:
        from fw_mini_2861 import verify_installation
        try:
            verify_installation(opts.package_root, opts.package_root / opts.profile,
                                opts.package_root / "models/fw_mini.bin")
        except Exception as exc:
            raise BringupError("2861 私有环境校验失败，未启动驱动 " + str(exc)) from exc
    return found


def peak_interface(requested="auto", sys_net=Path("/sys/class/net")):
    candidates = []
    for path in sorted(sys_net.iterdir()):
        try:
            if (path / "type").read_text().strip() == "280" and (path / "device/driver").resolve().name == "peak_usb":
                candidates.append(path.name)
        except OSError:
            continue
    if requested != "auto":
        if requested not in candidates:
            raise BringupError("%s 不是 peak_usb 的 SocketCAN 接口；已识别PEAK接口：%s" %
                               (requested, ", ".join(candidates) or "无"))
        return requested
    if len(candidates) != 1:
        raise BringupError("需要唯一PEAK接口，目前为 %s；多块PEAK时请用 --can-interface 显式选择。" %
                           (", ".join(candidates) or "无，请检查USB连接/peak_usb驱动"))
    return candidates[0]


def can_state(interface):
    data = json.loads(run_capture(["ip", "-json", "-details", "link", "show", "dev", interface]))[0]
    info = data.get("linkinfo", {})
    if info.get("info_kind") != "can":
        raise BringupError(interface + " 不支持原生CAN位时序设置，请核对peak_usb映射。")
    details = info.get("info_data", {})
    return {"up": "UP" in data.get("flags", []),
            "bitrate": details.get("bittiming", {}).get("bitrate"),
            "state": details.get("state", details.get("can_state", "UNKNOWN"))}


def configure_can(interface, driver_running, say):
    state = can_state(interface)
    if state["up"] and state["state"] in ("BUS-OFF", "ERROR-PASSIVE"):
        raise BringupError("%s CAN状态为%s，请先检查底盘供电、接线和终端电阻。" % (interface, state["state"]))
    if state["up"] and state["bitrate"] == 500000:
        say("复用 %s：500000 bit/s，%s（不重置接口）" % (interface, state["state"]))
        return
    if driver_running:
        raise BringupError("已有底盘驱动，但CAN未处于500000 bit/s的UP状态；请先停止该驱动再配置。")
    say("配置 %s 为500000 bit/s；sudo可能需要输入工控机密码。" % interface)
    prefix = [] if os.geteuid() == 0 else ["sudo"]
    for tail in (["down"], ["type", "can", "bitrate", "500000"], ["up"]):
        subprocess.run(prefix + ["ip", "link", "set", "dev", interface] + tail, check=True)
    state = can_state(interface)
    if not state["up"] or state["bitrate"] != 500000:
        raise BringupError("CAN配置后检查失败：" + str(state))


class TimeoutTransport(xmlrpc.client.Transport):
    def make_connection(self, host):
        connection = super().make_connection(host)
        connection.timeout = 2
        return connection


def rpc(uri):
    return xmlrpc.client.ServerProxy(uri, transport=TimeoutTransport(), allow_none=True)


def master_alive(uri):
    try:
        return rpc(uri).getPid("/fw_mini_bringup_probe")[0] == 1
    except (OSError, xmlrpc.client.Error):
        return False


def master_port(uri):
    parsed = urlparse(uri)
    local = {"localhost", "127.0.0.1", "::1", socket.gethostname(), socket.getfqdn()}
    try:
        local.update(socket.gethostbyname_ex(socket.gethostname())[2])
    except OSError:
        pass
    if parsed.scheme != "http" or parsed.hostname not in local:
        raise BringupError("ROS_MASTER_URI=%s 无法连接；不会为远程地址另启本机master，请核对环境。" % uri)
    return parsed.port or 11311


def process_info(pid):
    """ppid, process group, start ticks; comm may itself contain spaces/parentheses."""
    try:
        fields = Path("/proc/%d/stat" % pid).read_text().rsplit(")", 1)[1].split()
        return int(fields[1]), int(fields[2]), int(fields[19])
    except (OSError, ValueError, IndexError):
        return None


def is_descendant(pid, ancestor):
    seen = set()
    while pid > 1 and pid not in seen:
        if pid == ancestor:
            return True
        seen.add(pid)
        info = process_info(pid)
        if info is None:
            return False
        pid = info[0]
    return False


def descendant_groups(pid):
    """roslaunch gives nodes separate sessions; remember those owned groups too."""
    groups, pending, seen = {}, [pid], set()
    while pending:
        current = pending.pop()
        if current in seen:
            continue
        seen.add(current)
        info = process_info(current)
        if info and info[1] == current and current != os.getpgrp():
            groups[current] = info[2]
        for path in Path("/proc/%d/task" % current).glob("*/children"):
            try:
                pending.extend(map(int, path.read_text().split()))
            except OSError:
                pass
    return groups


class Supervisor:
    def __init__(self, session):
        self.session = session
        self.children = {}
        self.streams = []
        self.reused = []
        self.groups = {}
        self.last_process_scan = 0.0
        self.journal = (session / "startup.log").open("a", buffering=1)

    def say(self, line):
        line = "[%s] %s" % (time.strftime("%H:%M:%S"), line)
        print(line, flush=True)
        self.journal.write(line + "\n")

    def start(self, name, cmd):
        self.say("启动 %s：%s" % (name, shlex.join(cmd)))
        stream = (self.session / (name + ".log")).open("w")
        self.streams.append(stream)
        proc = subprocess.Popen(cmd, stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
        self.children[name] = proc
        self.groups[name] = descendant_groups(proc.pid)

    def reuse(self, name):
        self.reused.append(name)
        self.say("复用已运行的 %s；退出时保留该进程。" % name)

    def check(self):
        if time.monotonic() - self.last_process_scan > 1:
            self.last_process_scan = time.monotonic()
            for name, proc in self.children.items():
                self.groups.setdefault(name, {}).update(descendant_groups(proc.pid))
        for name, proc in self.children.items():
            if proc.poll() is not None:
                raise BringupError("%s 已退出（%s），详见 %s" %
                                   (name, proc.returncode, self.session / (name + ".log")))

    def wait(self, label, predicate, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            self.check()
            if predicate():
                self.say("检查通过：" + label)
                return
            time.sleep(0.1)
        raise BringupError("等待超时：%s（%.0fs），检查本次日志目录 %s" % (label, timeout, self.session))

    def close(self):
        # Stop control before the driver. Keep recorder/master alive to capture shutdown.
        preferred = ["hardware", "driver", "global", "rviz", "confirmation", "scan", "fusion", "fastlio", "cloud_filter", "static_tf", "livox"]
        # New mapping/localization helpers must not survive their supervisor.
        # Include future owned helpers too, always before recorder/master exit.
        order = preferred + [name for name in reversed(list(self.children))
            if name not in preferred and name not in ("record", "master")] + ["record", "master"]
        for name in order:
            proc = self.children.get(name)
            if proc is None:
                continue
            self.say("关闭本次启动的 " + name)
            tracked = self.groups.setdefault(name, {})
            tracked.update(descendant_groups(proc.pid))
            self.stop_group(proc.pid, proc)
            # Normally roslaunch has already stopped these nodes. Handle an orphan
            # only if its group identity is still the one recorded under our child.
            for pgid, started in tracked.items():
                if pgid == proc.pid:
                    continue
                info = process_info(pgid)
                if info is None or info[2] == started:
                    self.stop_group(pgid)
            proc.poll()
        for stream in self.streams:
            stream.close()
        self.journal.close()

    @staticmethod
    def stop_group(pgid, proc=None):
        if pgid == os.getpgrp():
            return
        # Signal only process groups started by this supervisor.
        for sig, seconds in ((signal.SIGINT, 12), (signal.SIGTERM, 3), (signal.SIGKILL, 1)):
            try:
                os.killpg(pgid, sig)
            except ProcessLookupError:
                break
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                if proc is not None:
                    proc.poll()
                try:
                    os.killpg(pgid, 0)
                except ProcessLookupError:
                    break
                time.sleep(0.1)
            else:
                continue
            break


class RosHealth:
    def __init__(self, installation_transforms=None):
        import rosgraph
        import rospy
        import tf2_ros
        from diagnostic_msgs.msg import DiagnosticArray
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import OccupancyGrid
        from sensor_msgs.msg import Imu, LaserScan, PointCloud2
        from std_msgs.msg import Bool
        from yhs_can_msgs.msg import ctrl_fb, io_fb
        self.rospy = rospy
        self.installation_transforms = STATIC_TF if installation_transforms is None else installation_transforms
        rospy.init_node("fw_mini_bringup", anonymous=True, disable_signals=True, argv=[sys.argv[0]])
        self.master = rosgraph.Master(rospy.get_name())
        self.master.handle = rpc(self.master.master_uri)
        self.lookup_error = rosgraph.MasterError
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer)
        self.lock = threading.Lock()
        self.samples = {}
        self.subscribers = []
        # Read the Livox receipt/type without constructing every point as a
        # Python object. FAST-LIO remains the full CustomMsg consumer.
        for topic, msg in (("/livox/lidar", rospy.AnyMsg), ("/livox/lidar_local", rospy.AnyMsg),
                           ("/neupan/obstacle_cloud", PointCloud2), ("/livox/imu", Imu),
                           ("/neupan/confirmed_obstacles", PointCloud2),
                           ("/neupan/fused_cloud", PointCloud2), ("/neupan/fusion_diagnostics", DiagnosticArray),
                           ("/cloud_registered_body", PointCloud2), ("/scan", LaserScan),
                           ("/ctrl_fb", ctrl_fb), ("/io_fb", io_fb),
                           ("/neupan_cmd_vel", Twist),
                           ("/fw_mini/bridge_enabled", Bool), ("/neupan_diagnostics", DiagnosticArray),
                           ("/fw_mini/diagnostics", DiagnosticArray),
                           ("/fw_mini/global_map", OccupancyGrid),
                           ("/fw_mini/global_diagnostics", DiagnosticArray),
                           ("/fw_mini/map_diagnostics", DiagnosticArray),
                           ("/fw_mini/localization_ready", Bool),
                           ("/fw_mini/localization_diagnostics", DiagnosticArray)):
            self.subscribers.append(rospy.Subscriber(topic, msg, self._callback, callback_args=topic, queue_size=2))

    def _callback(self, message, topic):
        if topic in ("/livox/lidar", "/livox/lidar_local"):
            connection = getattr(message, "_connection_header", None) or {}
            if connection.get("type") != "livox_ros_driver2/CustomMsg":
                return
        with self.lock:
            count = self.samples.get(topic, (None, 0.0, 0))[2] + 1
            self.samples[topic] = (message, time.monotonic(), count)

    def sample(self, topic):
        with self.lock:
            return self.samples.get(topic, (None, 0.0, 0))

    def fresh(self, topic, age=0.5, count=2, frame=None):
        msg, received, number = self.sample(topic)
        return (msg is not None and number >= count and time.monotonic() - received < age
                and (frame is None or msg.header.frame_id == frame))

    def publishers(self, topic):
        return dict(self.master.getSystemState()[0]).get(topic, [])

    def subscribed(self, node, topic):
        return node in dict(self.master.getSystemState()[1]).get(topic, [])

    def node(self, name):
        try:
            uri = self.master.lookupNode(name)
        except self.lookup_error:
            return False
        try:
            if rpc(uri).getPid(self.rospy.get_name())[0] == 1:
                return True
        except (OSError, xmlrpc.client.Error):
            pass
        raise BringupError("ROS master残留不可达节点 %s；先确认旧启动已退出再重试。" % name)

    def param(self, name, default=None):
        return self.rospy.get_param(name, default)

    def transform(self, parent, child):
        try:
            return self.buffer.lookup_transform(parent, child, self.rospy.Time(0))
        except Exception:
            return None

    def pose_fresh(self, parent, child):
        tf = self.transform(parent, child)
        if tf is None:
            return False
        age = self.rospy.Time.now().to_sec() - tf.header.stamp.to_sec()
        return -0.1 <= age < 0.5 and tf.header.stamp.to_sec() > 0

    def existing_static(self, parent, child):
        tf = self.transform(parent, child)
        if tf is None:
            return False
        translation, rotation = self.installation_transforms[parent, child]
        t, q = tf.transform.translation, tf.transform.rotation
        actual_t, actual_q = (t.x, t.y, t.z), (q.x, q.y, q.z, q.w)
        qnorm = math.sqrt(sum(x * x for x in rotation))
        expected_q = tuple(x / qnorm for x in rotation)
        error = min(max(abs(a - b) for a, b in zip(actual_q, expected_q)),
                    max(abs(a + b) for a, b in zip(actual_q, expected_q)))
        if max(abs(a - b) for a, b in zip(actual_t, translation)) > 1e-4 or error > 1e-4:
            raise BringupError("已有 %s → %s TF 与原安装外参不一致，拒绝叠加第二份TF。" % (parent, child))
        return True

    def disable_owned_bridge(self, launcher_pid, say):
        try:
            uri = self.master.lookupNode("/fw_mini_bridge")
            code, _, pid = rpc(uri).getPid(self.rospy.get_name())
            if code != 1 or not is_descendant(pid, launcher_pid):
                return
            result = subprocess.run(["rosservice", "call", "/fw_mini_bridge/enable", "data: false"],
                                    stdout=subprocess.PIPE, stderr=subprocess.PIPE, text=True, timeout=3)
            say("本次桥接已请求禁用。" if result.returncode == 0 else "禁用服务未完成，继续关闭本次控制进程。")
        except (Exception, KeyboardInterrupt):
            say("禁用服务不可达，继续关闭本次控制进程；桥接退出发送零速。")


def no_other_control(health, opts):
    if opts.direct_goal and (health.publishers("/initial_path") or health.node("/fw_mini_global_planner")
                             or health.node("/fw_mini_saved_map") or health.node("/fastlio_grid_map")):
        raise BringupError("请先退出已有的建图、定位或全局选路入口，再启动直接避障。")
    if opts.aligned_2861 and opts.map_file and health.publishers("/fw_mini/localization_ready"):
        raise BringupError("手动定位状态已有发布者，请先关闭旧地图入口。")
    if not opts.perception_only and not opts.bridge_only and (
            health.node("/neupan_confirmation") or health.publishers("/neupan/confirmed_obstacles")):
        raise BringupError("已有障碍点确认发布者，请先关闭独立确认窗口，避免与导航重复发布。")
    for name in ("/fw_mini_bridge", "/neupan_node"):
        if health.node(name):
            raise BringupError("已有 %s；请先退出旧规划/桥接启动，避免两个控制入口。" % name)
    topic = "/fw_mini/test_cmd" if opts.bridge_only else "/neupan_cmd_vel"
    for name in ("/ctrl_cmd", topic):
        if health.publishers(name):
            raise BringupError("%s 已有命令发布者 %s；本次不覆盖正在运行的控制。" % (name, health.publishers(name)))


def component(manager, health, plan, name, node, topic):
    if health.node(node) or health.publishers(topic):
        if len(health.publishers(topic)) > 1:
            raise BringupError(topic + " 有多个发布者，先清理重复启动。")
        manager.reuse(name)
    else:
        manager.start(name, plan[name])


def bringup(opts, manager, health, interface):
    plan = commands(opts, manager.session, interface)
    transforms = getattr(health, "installation_transforms", STATIC_TF)
    pose_frame = "camera_init" if opts.map_file else "map"
    if opts.map_file:
        if health.node("/fw_mini_map_to_camera_init") or health.transform("map", "camera_init") is not None:
            raise BringupError("加载地图时已有map→camera_init；先退出旧TF/建图入口，不能叠加手动定位TF。")
        transforms = {edge: value for edge, value in transforms.items() if edge == ("body", "base_link")}
    if health.param("/use_sim_time", False):
        raise BringupError("当前master使用 /use_sim_time=true；请停止仿真并使用实机master。")
    no_other_control(health, opts)
    if not opts.no_record:
        manager.start("record", plan["record"])
    component(manager, health, plan, "livox", "/livox_lidar_publisher2", "/livox/lidar")
    manager.wait("MID360S CustomMsg 与 IMU 持续更新", lambda:
                 health.fresh("/livox/lidar", age=1) and health.fresh("/livox/imu"), opts.timeout)
    missing = {edge: not health.existing_static(*edge) for edge in transforms}
    if any(missing.values()):
        for edge, name in ((('body', 'base_link'), "/fw_mini_body_to_base"),
                           (('map', 'camera_init'), "/fw_mini_map_to_camera_init")):
            if missing.get(edge, False) and health.node(name):
                raise BringupError(name + " 已存在但TF不可用，请检查其日志。")
        cmd = plan["static_tf"] + [
            "publish_body_to_base:=" + str(missing["body", "base_link"]).lower(),
            "publish_map_to_camera_init:=" + str(missing.get(("map", "camera_init"), False)).lower()]
        manager.start("static_tf", cmd)
    else:
        manager.reuse("static_tf")
    manager.wait("现有两条安装TF可用、数值不变", lambda:
                 all(health.existing_static(*edge) for edge in transforms), opts.timeout)
    component(manager, health, plan, "cloud_filter", "/neupan_livox_filter", "/neupan/obstacle_cloud")
    manager.wait("10m局部原始点云及FAST-LIO输入持续更新", lambda:
                 health.fresh("/neupan/obstacle_cloud", frame="base_link") and
                 health.fresh("/livox/lidar_local", age=1), opts.timeout)
    if "cloud_filter" in manager.reused:
        import yaml
        expected = yaml.safe_load((opts.package_root / "config/fw_mini_perception.yaml").read_text())
        for key,value in expected.items():
            if health.param("/neupan_livox_filter/"+key) != value:
                raise BringupError("已运行近距过滤的 %s 与本次配置不同；参数在启动时读取，请先退出旧过滤节点。" % key)
    component(manager, health, plan, "fastlio", "/laserMapping", "/cloud_registered_body")
    manager.wait("FAST-LIO 点云与 %s → base_link 动态TF" % pose_frame, lambda:
                 health.fresh("/cloud_registered_body", frame="body") and
                 health.pose_fresh(pose_frame, "base_link"), opts.timeout)
    if "fastlio" in manager.reused:
        if health.param("/pcd_save/pcd_save_en") is not opts.save_pcd:
            raise BringupError("已运行FAST-LIO的PCD保存开关与本次要求不同；参数只在启动时读取，请先停止旧FAST-LIO再重启。")
        if (health.param("/common/lid_topic") != "/livox/lidar_local" or
                health.param("/preprocess/blind") != .05 or health.param("/mapping/det_range") != 10.):
            raise BringupError("已运行FAST-LIO仍使用旧输入或量程，请停止后按新流程启动。")
    if opts.fusion:
        if opts.aligned_2861 and (health.publishers("/neupan/ultrasonic_diagnostics") or
                                  health.publishers("/neupan/fused_cloud") or health.publishers("/scan")):
            raise BringupError("2861 需要独占的融合感知入口，请先关闭已有的感知进程。")
        if health.publishers("/neupan/ultrasonic_diagnostics"):
            plan["fusion"].append("receiver:=false")
        component(manager, health, plan, "fusion", "/fw_mini_fusion", "/neupan/fused_cloud")
        def fusion_ready():
            msg = health.sample("/neupan/fusion_diagnostics")[0]
            return (health.fresh("/neupan/fused_cloud", frame="base_link") and
                    health.fresh("/neupan/fusion_diagnostics") and msg is not None and msg.status and
                    msg.status[0].level == 0 and not health.param("/fw_mini_fusion/stationary_view", True))
        manager.wait("360°雷达、双超声波与按帧定位 TF 就绪", fusion_ready, opts.timeout)
    component(manager, health, plan, "scan", "/neupan_cloud_to_scan", "/scan")
    # Lazy pointcloud_to_laserscan needs a /scan subscriber; RosHealth supplies it.
    manager.wait("/scan 持续更新，frame=base_link", lambda: health.fresh("/scan", frame="base_link"), opts.timeout)
    if "scan" in manager.reused:
        source = "/neupan/fused_cloud" if opts.fusion else "/neupan/obstacle_cloud"
        if not health.subscribed("/neupan_cloud_to_scan", source):
            raise BringupError("已运行扫描节点未订阅本次选择的 " + source)
        for key, expected in (("target_frame", "base_link"), ("min_height", .03), ("max_height", 1.), ("range_min", .05), ("range_max", 10.)):
            if health.param("/neupan_cloud_to_scan/" + key) != expected:
                raise BringupError("已运行扫描转换的 %s 与本次设置不同，请先退出旧转换节点。" % key)
    if opts.global_navigation:
        if (health.node("/fastlio_grid_map") or health.node("/fw_mini_global_planner") or
                health.node("/fw_mini_saved_map") or health.publishers("/fw_mini/global_map")):
            raise BringupError("已有全局地图或A*节点；先停止旧全局入口，避免两个地图或路径发布者。")
        if health.publishers("/initial_path"):
            raise BringupError("/initial_path 已有发布者，不能再启动全局A*。")
        manager.start("global", plan["global"])
        manager.wait("FAST-LIO全局栅格地图更新", lambda:
                     health.fresh("/fw_mini/global_map", age=2), opts.timeout)
        manager.wait("双阿克曼全局A*在线", lambda:
                     health.fresh("/fw_mini/global_diagnostics", age=2, count=1), opts.timeout)
        if opts.map_file:
            manager.wait("保存地图与手动定位节点在线（等待RViz标注起点）", lambda:
                         health.fresh("/fw_mini/localization_diagnostics", age=2, count=1), opts.timeout)
            manager.say("已加载二维和三维地图；先用RViz 2D Pose Estimate标注位置与车头方向，再选目标。")
        else:
            manager.say("save_map同时保存二维到 %s、三维到 %s。" % (opts.map_2d_dir, opts.map_3d_dir))
    if opts.perception_only and opts.aligned_2861:
        if opts.rviz:
            manager.start("rviz", plan["rviz"])
        manager.say("2861 感知预览已就绪。未配置 CAN，未启动底盘、运动桥接或局部规划器。")
        if opts.build_map:
            manager.say("完成扫描后保持本窗口运行，另开终端执行 ./script/start_fw_mini_2861_map.sh --save")
        return
    if opts.perception_only:
        if health.node("/neupan_confirmation") or health.publishers("/neupan/confirmed_obstacles"):
            if (health.publishers("/neupan/confirmed_obstacles") != ["/neupan_confirmation"] or
                    health.param("/neupan_confirmation/map_frame") != pose_frame or
                    health.param("/neupan_confirmation/config_file") != str(opts.package_root / opts.profile) or
                    health.param("/neupan_confirmation/forward_speed_limit") != opts.speed_limit):
                raise BringupError("已有确认节点与本次感知参数不一致，请先退出旧查看器。")
        component(manager, health, plan, "confirmation", "/neupan_confirmation", "/neupan/confirmed_obstacles")
        manager.wait("障碍点确认结果持续更新", lambda:
                     health.fresh("/neupan/confirmed_obstacles", frame=pose_frame), opts.timeout)
        if opts.rviz:
            manager.start("rviz",plan["rviz"])
        sensor = "雷达与双超声波融合" if opts.fusion else "单雷达"
        manager.say(f"{sensor}感知就绪。红色为确认点，黄色为待确认点。未启动底盘、规划器或桥接。")
        manager.say("日志："+str(manager.session))
        return
    driver_running = health.node("/yhs_can_control_node") or bool(health.publishers("/ctrl_fb"))
    if driver_running:
        if health.param("/yhs_can_control/if_name") != interface or health.param("/yhs_can_control/tfUsed") is not False:
            raise BringupError("已有底盘驱动的if_name/tfUsed与本次不一致，请先退出旧驱动。")
    configure_can(interface, driver_running, manager.say)
    manager.say("底盘驱动使用原厂电机使能配置；当前桥接尚未启动，遥控摇杆保持回中。")
    component(manager, health, plan, "driver", "/yhs_can_control_node", "/ctrl_fb")
    manager.wait("/ctrl_fb 和 /io_fb 持续反馈", lambda:
                 health.fresh("/ctrl_fb", age=0.3) and health.fresh("/io_fb", age=0.3), opts.timeout)
    # Recheck after slow sensor initialization; do not replace a controller started meanwhile.
    no_other_control(health, opts)
    manager.start("hardware", plan["hardware"])
    manager.wait("桥接服务可用且默认 disabled", lambda:
                 health.node("/fw_mini_bridge") and health.sample("/fw_mini/bridge_enabled")[0] is not None and
                 not health.sample("/fw_mini/bridge_enabled")[0].data and
                 "/fw_mini_bridge/enable" in dict(health.master.getSystemState()[2]), opts.timeout)
    manager.wait("6档双阿克曼桥接诊断更新", lambda: health.fresh("/fw_mini/diagnostics", age=2, count=1), opts.timeout)
    if not opts.bridge_only:
        # Planner diagnostics are published only after a reference path exists.
        # Its zero command heartbeat is available while waiting for the operator's goal.
        manager.wait("C++ NeuPAN 在线并等待目标", lambda:
                     health.node("/neupan_node") and health.fresh("/neupan_cmd_vel"), opts.timeout)
    publishers = health.publishers("/ctrl_cmd")
    if publishers != ["/fw_mini_bridge"]:
        raise BringupError("/ctrl_cmd 发布者异常：" + str(publishers))
    ctrl, io = health.sample("/ctrl_fb")[0], health.sample("/io_fb")[0]
    manager.say("就绪：%s，CAN=%s，控制档6，反馈档=%s，上限=%.3f m/s。" %
                (getattr(opts, "profile_name", opts.profile),
                 interface, ctrl.ctrl_fb_gear, opts.speed_limit))
    manager.say("6档采用真实 ctrl_fb 执行反馈。原地转向已禁用，大角度转向需要可滚动路径。")
    manager.say("反馈：遥控接管=%s，物理急停=%s；桥接保持 DISABLED。" % (io.io_fb_joypad_ctrl, io.io_fb_estop))
    manager.say("日志/配置/bag：" + str(manager.session))
    manager.say("现场检查后另开终端 source %s；使能由操作者手动调用 /fw_mini_bridge/enable。" % opts.activate)
    manager.say("%s；Ctrl+C 请求禁用并关闭本次进程。" %
                ("短脉冲检查入口为 /fw_mini/test_cmd" if opts.bridge_only else
                 "RViz目标→已观测地图A*→/initial_path→NeuPAN；未观测或不可达目标停车" if opts.global_navigation else
                 "在RViz用 2D Nav Goal 设置短目标（/neupan_goal）；本入口没有全局A*"))


def fusion_fault(msg):
    if not msg or not msg.status:
        return "未收到融合诊断"
    status = msg.status[0]
    values = {v.key: v.value for v in status.values}
    fields = ("pose_valid", "front", "rear", "echo_age_s", "front_raw", "rear_raw")
    return "融合感知异常 " + status.message + " " + " ".join(
        key + "=" + values.get(key, "missing") for key in fields)


def monitor(manager, health, opts):
    interference = False
    while True:
        manager.check()
        topics=["/scan","/cloud_registered_body","/neupan/obstacle_cloud","/livox/lidar_local"]
        if opts.perception_only and not opts.aligned_2861:
            topics.append("/neupan/confirmed_obstacles")
        if opts.fusion:
            topics += ["/neupan/fused_cloud","/neupan/fusion_diagnostics"]
            msg = health.sample("/neupan/fusion_diagnostics")[0]
            if (not opts.perception_only or opts.aligned_2861) and (not msg or not msg.status or msg.status[0].level != 0):
                # Only the 2861 bridge watches both diagnostic streams at source rate.
                # Keep RViz and recording alive while that interlock blocks motion.
                if not (opts.aligned_2861 and msg and len(msg.status) == 1 and
                        msg.status[0].level == 1 and msg.status[0].name == "FW-mini fusion" and
                        msg.status[0].message == "A22 interference" and
                        (opts.perception_only or health.param("/fw_mini_bridge/require_fusion", False))):
                    raise BringupError(fusion_fault(msg))
                if not interference:
                    manager.say(fusion_fault(msg) + "。超声波同频干扰，保持界面和记录，禁止运动。")
                interference = True
            elif interference:
                manager.say("超声波干扰已解除。保持禁用，现场检查后需手动使能。" if not opts.perception_only
                            else "超声波干扰已解除。")
                interference = False
        if opts.global_navigation:
            topics += ["/fw_mini/global_map", "/fw_mini/global_diagnostics"]
        if not opts.perception_only:
            topics += ["/ctrl_fb","/io_fb"]
        for topic in topics:
            if not health.fresh(topic, age=2):
                raise BringupError("运行中数据中断超过2秒：%s，结束本次启动。" % topic)
        pose_frame = "camera_init" if opts.map_file else "map"
        if not health.pose_fresh(pose_frame, "base_link"):
            # Give one extra sample before declaring a pipeline failure.
            time.sleep(0.2)
            if not health.pose_fresh(pose_frame, "base_link"):
                raise BringupError("运行中 %s → base_link 位姿超时，结束本次启动。" % pose_frame)
        if opts.perception_only:
            time.sleep(.5)
            continue
        if not health.node("/fw_mini_bridge") or not health.fresh("/fw_mini/diagnostics", age=3, count=1):
            raise BringupError("桥接退出或诊断中断，结束本次启动。")
        if not opts.bridge_only and (not health.node("/neupan_node") or not health.fresh("/neupan_cmd_vel", age=2)):
            raise BringupError("规划器退出或指令心跳中断，结束本次启动。")
        time.sleep(0.5)


def main(argv=None):
    opts = arguments(argv)
    if opts.dry_run:
        show_plan(opts)
        return 0
    manager, health, lock_file = None, None, None
    try:
        marker = str(Path(__file__).resolve())
        if os.environ.get("_FW_MINI_STARTUP_ENV") != marker:
            env = load_environment(opts)
            env["_FW_MINI_STARTUP_ENV"] = marker
            # Re-exec so Python and the dynamic loader see ROS PYTHONPATH/LD_LIBRARY_PATH.
            interpreter = (str(Path(marker).parent / "python_2861.sh")
                           if opts.aligned_2861 else sys.executable)
            os.execve(interpreter, [interpreter, marker] + list(sys.argv[1:] if argv is None else argv), env)
        packages = preflight(opts)
        if opts.aligned_2861 and opts.map_file:
            print("已校验预建地图", opts.map_file, flush=True)
        interface = None if opts.perception_only else peak_interface(opts.can_interface)
        state = None if opts.perception_only else can_state(interface)
        uri = os.environ.get("ROS_MASTER_URI", "http://localhost:11311")
        if opts.check_only:
            print("当前规划参数", opts.profile_name)
            print("文件、ROS1消息与包检查通过；源码：", packages["neupan_cpp_ros1"])
            print("PEAK：%s，当前状态 %s；master=%s，reachable=%s" % (interface, state, uri, master_alive(uri)))
            print("仅检查完成；未配置CAN、未启动节点、未使能运动。")
            return 0
        cache = Path.home() / ".cache/neupan"
        cache.mkdir(parents=True, exist_ok=True)
        lock_file = (cache / "fw_mini_bringup.lock").open("a")
        try:
            fcntl.flock(lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise BringupError("另一个一键启动脚本仍在运行，请先结束该启动。")
        session = opts.log_root / (time.strftime("startup_%Y%m%d_%H%M%S") + "_" + str(os.getpid()))
        session.mkdir(parents=True, exist_ok=False)
        manager = Supervisor(session)
        manager.say("源码：%s；环境：%s；底盘档6，前进速度上限 %.3f m/s。" %
                    (opts.package_root, opts.activate, opts.speed_limit))
        manager.say("感知模式不配置CAN、不启动底盘/桥接/规划器。" if opts.perception_only else
                    "底盘驱动会使能电机；桥接默认禁用，保持小车静止完成FAST-LIO初始化。")
        for file, dest in ((opts.package_root / opts.profile, "planner.yaml"),
                           (opts.package_root / "models/fw_mini.bin", "fw_mini.bin"),
                           (opts.package_root / "config/fw_mini_perception.yaml", "perception.yaml"),
                           (opts.package_root / "launch/fw_mini_tf.launch", "fw_mini_tf.launch")):
            shutil.copy2(str(file), str(session / dest))
        if opts.global_navigation:
            for name in ("fw_mini_global_map.yaml", "fw_mini_global_planner.yaml"):
                shutil.copy2(str(opts.package_root / "config" / name), str(session / name))
        manifest = dict(profile=opts.profile_name,
                        global_navigation=opts.global_navigation,
                        gear=CONTROL_GEAR, speed_limit=opts.speed_limit,
                        package_root=str(opts.package_root), activate=str(opts.activate),
                        livox_ws=str(opts.livox_ws), driver_ws=str(opts.driver_ws),
                        can_interface=interface, can_bitrate=500000, ros_master_uri=uri,
                        bridge_only=opts.bridge_only, rviz=opts.rviz, recording=not opts.no_record,
                        pcd_saving=opts.save_pcd,
                        perception_only=opts.perception_only,
                        map_mode="loaded_manual" if opts.map_file else "mapping" if opts.global_navigation else "direct",
                        loaded_map_file=str(opts.map_file) if opts.map_file else None,
                        map_2d_directory=str(opts.map_2d_dir), map_3d_directory=str(opts.map_3d_dir),
                        perception_sha256=hashlib.sha256((session / "perception.yaml").read_bytes()).hexdigest(),
                        installation_tf_sha256=hashlib.sha256((session / "fw_mini_tf.launch").read_bytes()).hexdigest(),
                        planner_sha256=hashlib.sha256((session / "planner.yaml").read_bytes()).hexdigest(),
                        model_sha256=hashlib.sha256((session / "fw_mini.bin").read_bytes()).hexdigest())
        (session / "run.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n")
        def stop_requested(signum, frame):
            raise KeyboardInterrupt
        signal.signal(signal.SIGINT, stop_requested)
        signal.signal(signal.SIGTERM, stop_requested)
        if not master_alive(uri):
            manager.start("master", ["roscore", "-p", str(master_port(uri))])
            manager.wait("ROS master", lambda: master_alive(uri), 15)
        else:
            manager.reuse("master")
        health = RosHealth(load_installation_transforms(opts.package_root))
        bringup(opts, manager, health, interface)
        manifest.update(started=list(manager.children), reused=manager.reused, ready=True)
        (session / "run.json").write_text(json.dumps(manifest, ensure_ascii=False, indent=2) + "\n")
        monitor(manager, health, opts)
    except KeyboardInterrupt:
        if manager:
            manager.say("收到停止请求。")
        return 130
    except Exception as exc:
        if manager:
            manager.say("启动/运行失败：" + str(exc))
        else:
            print("启动失败：" + str(exc), file=sys.stderr)
        return 1
    finally:
        if manager:
            signal.signal(signal.SIGINT, signal.SIG_IGN)
            signal.signal(signal.SIGTERM, signal.SIG_IGN)
            if health and "hardware" in manager.children:
                health.disable_owned_bridge(manager.children["hardware"].pid, manager.say)
            manager.close()
            print("本次进程已关闭；日志保留于 %s。复用的节点未关闭，CAN接口保持当前设置。" % manager.session)
        if lock_file:
            lock_file.close()


if __name__ == "__main__":
    raise SystemExit(main())
