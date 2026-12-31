#!/usr/bin/env python3
"""Select a map only after its paired files have been written and validated."""
import os
from pathlib import Path
import tempfile


def selection_file():
    return Path.home() / ".local/state/neupan/fw_mini_2861_map"


def select_map(saved):
    from map_bundle import load_bundle
    path = Path(saved).resolve(strict=True)
    if load_bundle(path)["metadata"]["frame"] != "map":
        raise ValueError("地图坐标系必须为 map")
    target = selection_file()
    target.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=target.parent) as folder:
        tmp = Path(folder) / "selection"
        tmp.write_text(str(path) + "\n", encoding="utf-8")
        os.replace(tmp, target)
    return path


def main():
    import rosgraph
    import rospy
    from std_srvs.srv import Trigger
    service = "/fastlio_grid_map/save_map"
    if not rosgraph.is_master_online():
        raise RuntimeError("未连接到建图使用的 ROS master")
    rospy.init_node("fw_mini_save_map", anonymous=True)
    rospy.wait_for_service(service, timeout=5.)
    result = rospy.ServiceProxy(service, Trigger)()
    if not result.success:
        raise RuntimeError(result.message)
    print("下次预建图导航将使用", select_map(result.message))


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        raise SystemExit("保存或校验失败，保留原地图选择。请确认 --build 仍在运行。{}".format(exc))
