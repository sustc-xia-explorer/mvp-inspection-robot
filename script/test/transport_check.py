#!/usr/bin/env python3
"""Exercise startup health checks against a private loopback ROS1 master.

Only simulated sensor/feedback messages and zero Twist are published. No CAN,
vendor driver, motion bridge, or vehicle controller is started.
"""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import fw_mini_bringup as b


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    uri = "http://127.0.0.1:" + str(port)
    os.environ.update(ROS_MASTER_URI=uri, ROS_IP="127.0.0.1", ROS_HOSTNAME="127.0.0.1")
    stream = (args.output / "master.log").open("w")
    core = subprocess.Popen(["rosmaster", "--core", "-p", str(port)],
                            stdout=stream, stderr=subprocess.STDOUT, start_new_session=True)
    rospy = None
    try:
        deadline = time.monotonic() + 10
        while not b.master_alive(uri):
            if core.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("private master did not start")
            time.sleep(.05)
        import rospy
        import tf2_ros
        from geometry_msgs.msg import TransformStamped, Twist
        from livox_ros_driver2.msg import CustomMsg
        from sensor_msgs.msg import Imu, LaserScan, PointCloud2
        from yhs_can_msgs.msg import ctrl_fb, io_fb
        health = b.RosHealth()
        assert health.node(rospy.get_name())
        assert not health.node("/a_missing_test_node")
        assert not health.existing_static("body", "base_link")
        assert not health.pose_fresh("camera_init", "body")
        assert not health.fresh("/scan")
        pubs = {topic: rospy.Publisher(topic, kind, queue_size=2) for topic, kind in (
            ("/livox/lidar", CustomMsg), ("/livox/imu", Imu),
            ("/livox/lidar_local", CustomMsg), ("/neupan/obstacle_cloud", PointCloud2),
            ("/cloud_registered_body", PointCloud2), ("/scan", LaserScan),
            ("/ctrl_fb", ctrl_fb), ("/io_fb", io_fb), ("/neupan_cmd_vel", Twist))}
        static = tf2_ros.StaticTransformBroadcaster()
        moving = tf2_ros.TransformBroadcaster()
        transforms = []
        for (parent, child), (t, q) in b.STATIC_TF.items():
            transform = TransformStamped()
            transform.header.stamp = rospy.Time.now()
            transform.header.frame_id, transform.child_frame_id = parent, child
            transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = t
            transform.transform.rotation.x, transform.transform.rotation.y, transform.transform.rotation.z, transform.transform.rotation.w = q
            transforms.append(transform)
        static.sendTransform(transforms)
        deadline = time.monotonic() + 8
        while time.monotonic() < deadline:
            stamp = rospy.Time.now()
            lidar, imu, cloud, local, scan = CustomMsg(), Imu(), PointCloud2(), PointCloud2(), LaserScan()
            for msg, frame in ((lidar, "livox_frame"), (imu, "livox_frame"), (cloud, "body"), (local, "base_link"), (scan, "base_link")):
                msg.header.stamp, msg.header.frame_id = stamp, frame
            cloud.height, cloud.width = 1, 1
            scan.angle_min, scan.angle_max, scan.angle_increment = -3.14, 3.14, .01
            scan.range_min, scan.range_max, scan.ranges = .02, 8., [float("inf")] * 629
            ctrl, io = ctrl_fb(), io_fb()
            ctrl.ctrl_fb_gear = 6
            for topic, msg in (("/livox/lidar", lidar), ("/livox/imu", imu),
                               ("/livox/lidar_local", lidar), ("/neupan/obstacle_cloud", local),
                               ("/cloud_registered_body", cloud), ("/scan", scan),
                               ("/ctrl_fb", ctrl), ("/io_fb", io), ("/neupan_cmd_vel", Twist())):
                pubs[topic].publish(msg)
            tf = TransformStamped()
            tf.header.stamp, tf.header.frame_id, tf.child_frame_id = stamp, "camera_init", "body"
            tf.transform.rotation.w = 1.
            moving.sendTransform(tf)
            if all(health.fresh(topic) for topic in pubs) and all(health.existing_static(*edge) for edge in b.STATIC_TF) and health.pose_fresh("map", "base_link"):
                break
            time.sleep(.05)
        else:
            raise AssertionError("sensor/feedback/TF health checks failed")
        assert health.publishers("/scan") == [rospy.get_name()]
        assert health.fresh("/scan", frame="base_link")
        assert health.fresh("/livox/lidar_local")
        assert health.fresh("/neupan/obstacle_cloud", frame="base_link")
        assert not health.fresh("/scan", frame="body")
        assert health.fresh("/neupan_cmd_vel")
        assert not health.fresh("/neupan_diagnostics", count=1)
        # Wrong existing calibration must be rejected rather than overwritten.
        original = b.STATIC_TF["body", "base_link"]
        try:
            b.STATIC_TF["body", "base_link"] = ((9., 0., 0.), original[1])
            try:
                health.existing_static("body", "base_link")
                raise AssertionError("wrong calibration was accepted")
            except b.BringupError:
                pass
        finally:
            b.STATIC_TF["body", "base_link"] = original
        time.sleep(.7)
        assert not health.fresh("/scan")
        assert not health.pose_fresh("map", "base_link")
        result = dict(passed=True, private_master=uri, node_lookup=True, topic_transport=True,
                      static_tf_checked=True, dynamic_tf_checked=True, stale_data_rejected=True,
                      wrong_calibration_rejected=True, goal_not_required=True,
                      can_driver_started=False, vehicle_bridge_started=False)
        (args.output / "summary.json").write_text(json.dumps(result, indent=2) + "\n")
        print("PASS: private ROS1 node/topic/TF readiness, calibration conflict and stale-data rejection; no CAN/motion")
        return 0
    finally:
        if rospy is not None:
            rospy.signal_shutdown("private startup test complete")
        if core.poll() is None:
            os.killpg(core.pid, signal.SIGINT)
            try:
                core.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(core.pid, signal.SIGKILL)
                core.wait(timeout=3)
        stream.close()


if __name__ == "__main__":
    raise SystemExit(main())
