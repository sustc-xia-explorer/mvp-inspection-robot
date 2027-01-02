#!/usr/bin/env python3
"""Isolated hardware-interface test. Never launch the vendor driver or publish /ctrl_cmd."""
import argparse
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
import xmlrpc.client


def run(mode):
    root = Path(__file__).resolve().parents[2]
    with tempfile.TemporaryDirectory(prefix="fw2861-check-") as d:
        with socket.socket() as sock:
            sock.bind(("127.0.0.1", 0))
            port = sock.getsockname()[1]
        os.environ.pop("ROS_HOSTNAME", None)
        uri = "http://127.0.0.1:%s" % port
        os.environ.update(ROS_MASTER_URI=uri, ROS_IP="127.0.0.1", ROS_HOME=d,
                          ROS_LOG_DIR=d+"/log")
        processes = []
        log = Path(d)/"run.log"

        def spawn(args):
            with log.open("ab") as stream:
                proc = subprocess.Popen(args, start_new_session=True, stdout=stream, stderr=stream)
            processes.append(proc)
            return proc

        try:
            master = spawn(["roscore", "-p", str(port)])
            for _ in range(90):
                if master.poll() is not None:
                    raise RuntimeError("isolated master exited")
                try:
                    _, _, pid = xmlrpc.client.ServerProxy(uri).getPid("/check2861")
                    if int(Path(f"/proc/{pid}/stat").read_text().split()[3]) != master.pid:
                        raise RuntimeError("unexpected master process")
                    break
                except OSError:
                    time.sleep(.1)
            else:
                raise RuntimeError("master startup timeout")
            if mode == "saved":
                import numpy as np
                from map_bundle import save_bundle
                saved = save_bundle(np.zeros((120, 160), dtype=np.int8), .05, [-2., -3., 0.],
                    [[1., 2., .8], [3., 1., .3]], dict(frame="map", ground_plane=[0., 0., 0.],
                    base_ground_offset=0., base_level_rotation=np.eye(3).tolist()),
                    Path(d)/"2d", Path(d)/"3d")
                spawn(["roslaunch", "neupan_cpp_ros1", "fw_mini_global.launch",
                       "localization_interlock:=true", "map_file:="+str(saved),
                       "python_prefix:="+str(root/"script/python_2861.sh"),
                       "config_file:="+str(root/"neupan_cpp_ros1/config/fw_mini_2861_field.yaml")])
            spawn(["roslaunch", "neupan_cpp_ros1", "fw_mini_hardware.launch",
                   "direct_goal:="+str(mode == "direct").lower(),
                   "require_localization:="+str(mode == "saved").lower(),
                   "aligned_2861:=true", "python_prefix:="+str(root/"script/python_2861.sh"),
                   "config_file:="+str(root/"neupan_cpp_ros1/config/fw_mini_2861_field.yaml"),
                   "speed_limit:=0.82", "bridge_output:="+d, "driver_command_topic:=/test2861/sink",
                   "command_topic:=/test2861/request", "scan_topic:=/test2861/scan",
                   "ctrl_feedback_topic:=/test2861/ctrl", "io_feedback_topic:=/test2861/io"])
            verify(processes, mode)
        except Exception:
            print(log.read_text(errors="replace")[-3600:])
            raise
        finally:
            for p in reversed(processes):
                if p.poll() is None:
                    os.killpg(p.pid, signal.SIGINT)
                    try:
                        p.wait(timeout=9)
                    except subprocess.TimeoutExpired:
                        os.killpg(p.pid, signal.SIGKILL)
                        p.wait()


def verify(processes, mode):
    import rospy
    import rosgraph
    from geometry_msgs.msg import TransformStamped, PoseStamped, PoseWithCovarianceStamped, Twist
    from sensor_msgs.msg import Imu, LaserScan
    from nav_msgs.msg import Path as Route
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from tf2_msgs.msg import TFMessage
    from std_msgs.msg import Bool
    from std_srvs.srv import SetBool, Trigger
    from yhs_can_msgs.msg import ctrl_fb, io_fb, ctrl_cmd

    rospy.init_node("check_2861", disable_signals=True)
    graph = rosgraph.Master(rospy.get_name())
    latest = {}
    def remember(msg, key):
        latest[key] = msg
    subs = [rospy.Subscriber(topic, typ, remember, key, queue_size=1)
            for key, topic, typ in (("enabled", "/fw_mini/bridge_enabled", Bool),
                                    ("request", "/test2861/request", Twist),
                                    ("sink", "/test2861/sink", ctrl_cmd),
                                    ("held", "/neupan_proximity_stop", Bool),
                                    ("ref", "/initial_path", Route),
                                    ("localized", "/fw_mini/localization_ready", Bool),
                                    ("global", "/fw_mini/global_diagnostics", DiagnosticArray),
                                    ("diag", "/neupan_diagnostics", DiagnosticArray),
                                    ("plan", "/neupan_plan", Route))]
    to_ctrl = rospy.Publisher("/test2861/ctrl", ctrl_fb, queue_size=1)
    to_io = rospy.Publisher("/test2861/io", io_fb, queue_size=1)
    to_tf = rospy.Publisher("/tf", TFMessage, queue_size=1)
    to_scan = rospy.Publisher("/test2861/scan", LaserScan, queue_size=1)
    to_sonar = rospy.Publisher("/neupan/ultrasonic_diagnostics", DiagnosticArray, queue_size=1)
    to_fusion = rospy.Publisher("/neupan/fusion_diagnostics", DiagnosticArray, queue_size=1)
    if mode == "path":
        to_route = rospy.Publisher("/initial_path", Route, queue_size=1)
    else:
        to_goal = rospy.Publisher("/neupan_goal", PoseStamped, queue_size=1)
    if mode == "saved":
        to_initial = rospy.Publisher("/initialpose", PoseWithCovarianceStamped, queue_size=1)
        to_estop = rospy.Publisher("/neupan_emergency_stop", Bool, queue_size=1, latch=True)
    path = Route()
    path.header.frame_id = "map"
    for i in range(101):
        p = PoseStamped()
        p.header.frame_id = "map"
        p.pose.position.x = i*.03
        p.pose.orientation.w = 1.
        path.poses.append(p)
    tf = TransformStamped()
    tf.header.frame_id, tf.child_frame_id = "map", "base_link"
    if mode == "saved":
        tf.header.frame_id = "camera_init"
    tf.transform.rotation.w = 1.
    if mode == "direct":
        # Isolated identity mounting. The real tilt is covered by GyroTest.
        tf.child_frame_id = "body"
        mount = TransformStamped()
        mount.header.frame_id, mount.child_frame_id = "body", "base_link"
        mount.transform.rotation.w = 1.
        to_imu = rospy.Publisher("/livox/imu", Imu, queue_size=16)
        imu = Imu()
        imu.header.frame_id = "livox_frame"
        imu.linear_acceleration.z = 1.
        imu.angular_velocity.z = .004
    scan = LaserScan()
    scan.header.frame_id = "base_link"
    scan.angle_min, scan.angle_max = -math.pi, math.pi
    scan.angle_increment = math.pi/360.
    scan.range_min, scan.range_max = .05, 10.
    scan.ranges = [5.]*720
    fb = ctrl_fb(ctrl_fb_gear=6)
    def pump(seconds, sensors=True, feedback=True, interference=False, fusion=True, gyro=True):
        end = time.monotonic()+seconds
        i = 0
        while time.monotonic()<end:
            if any(p.poll() is not None for p in processes):
                raise RuntimeError("test stack exited")
            tf.header.stamp = rospy.Time.now()
            if mode == "direct":
                mount.header.stamp = tf.header.stamp
                to_tf.publish(TFMessage([tf,mount]))
                if gyro:
                    for n in (3,2,1,0):
                        imu.header.stamp = tf.header.stamp-rospy.Duration(.005*n)
                        to_imu.publish(imu)
            else:
                to_tf.publish(TFMessage([tf]))
            if feedback:
                to_ctrl.publish(fb)
                to_io.publish(io_fb())
            if i%5 == 0:
                for publisher, name in ((to_sonar, "FW-mini ultrasonic"), (to_fusion, "FW-mini fusion")):
                    if publisher is to_fusion and not fusion:
                        continue
                    diag = DiagnosticArray()
                    diag.header.stamp, diag.header.frame_id = tf.header.stamp, "base_link"
                    lost = interference and publisher is to_sonar
                    fields = dict(front_state='outside_window', front_raw='998',
                                  rear_state='invalid', rear_raw='65534') if lost else {}
                    diag.status = [DiagnosticStatus(name=name, level=int(lost),
                                                   message="invalid echo" if lost else "tracking",
                                                   values=[KeyValue(k,v) for k,v in fields.items()])]
                    publisher.publish(diag)
                if mode == "path":
                    path.header.stamp = tf.header.stamp
                    to_route.publish(path)
                if sensors:
                    scan.header.stamp = tf.header.stamp
                    if mode == "saved":
                        scan.header.stamp -= rospy.Duration(.13)
                    to_scan.publish(scan)
            time.sleep(.02)
            i += 1

    for _ in range(60):
        pump(.2)
        if set(latest) >= {"enabled","sink","request","diag","held"}:
            break
    assert not latest["enabled"].data and latest["sink"].ctrl_cmd_x_linear == 0
    pubs, sinks, _ = map(dict, graph.getSystemState())
    if ("/ctrl_cmd" in pubs or "/ctrl_cmd" in sinks or
            pubs.get("/test2861/sink") != ["/fw_mini_bridge"] or
            sinks.get("/test2861/sink") != [rospy.get_name()] or
            rospy.get_param("/fw_mini_bridge/command_topic_resolved") != "/test2861/request"):
        raise RuntimeError("test isolation failed")
    pump(.7)
    enable = rospy.ServiceProxy("/fw_mini_bridge/enable", SetBool)
    if mode == "saved":
        assert set(latest) >= {"localized", "global"} and not latest["localized"].data
        assert pubs.get("/neupan_emergency_stop") == [rospy.get_name()]
        assert "localization_not_ready" in enable(True).message
        initial = PoseWithCovarianceStamped()
        initial.header.frame_id = "map"
        initial.pose.pose.orientation.w = 1.
        def align():
            initial.header.stamp = rospy.Time.now()
            to_initial.publish(initial)
            pump(1.4)
            assert latest["localized"].data and not latest["enabled"].data
        to_estop.publish(Bool(True))
        align()
        assert not enable(True).success
        to_estop.publish(Bool(False))
        pump(.3)
        print("PASS saved map requires manual pose, alignment preserves independent emergency stop")
    if mode == "direct":
        assert "/fw_mini/global_map" not in pubs and "/initial_path" not in [
            k for k, nodes in sinks.items() if "/neupan_node" in nodes]
        assert pubs.get("/initial_path") == ["/neupan_node"]
    pump(.85, interference=True)
    assert not enable(True).success
    assert latest["sink"].ctrl_cmd_x_linear == 0
    pump(.55)
    assert not latest["enabled"].data
    reply = enable(True)
    assert reply.success, reply.message
    def goal(age=0.):
        target = path.poses[-1]
        target.header.stamp = rospy.Time.now()-rospy.Duration(age)
        to_goal.publish(target)
    if mode != "path":
        pump(.55)
        assert latest["sink"].ctrl_cmd_x_linear == 0
        if mode == "direct":
            goal(5.)
            pump(.4)
            assert latest["held"].data and not latest["ref"].poses
        goal()
    pump(1.8)
    def status():
        return latest["diag"].status[0].message
    assert latest["enabled"].data and latest["sink"].ctrl_cmd_x_linear > 0, (
        status(), latest["global"].status[0].message if "global" in latest else mode)
    if mode == "direct":
        assert len(latest["ref"].poses) == 2
        def yaw_fields():
            return {p.key:p.value for p in latest["diag"].status[0].values}
        imu.angular_velocity.z = -.086
        pump(.45)
        values = yaw_fields()
        assert values.get("yaw_source") == "livox_imu", (status(),values)
        assert abs(float(values["yaw_used_rad_s"])+.09) < .001
        assert float(values["yaw_can_rad_s"]) == 0.
        pump(.45,gyro=False)
        values = yaw_fields()
        assert values.get("yaw_source") == "chassis" and values.get("yaw_fallback") == "stale_imu", values
        imu.angular_velocity.z = .004
        pump(.5)
        assert yaw_fields().get("yaw_source") == "livox_imu"
        print("PASS projected gyro for chassis dropout, stale IMU fallback and recovery")
    if mode == "saved":
        assert len(latest["ref"].poses) > 2
        print("PASS saved paired 2D/3D map, manual alignment, A* and 2861")
    assert len(latest["plan"].poses) >= 15 and not latest["held"].data
    print("PASS isolated bridge disabled by default, synthetic feedback, 2861 planning and forward command to mock sink")
    scan.ranges[355:365] = [.29]*10
    # Front gap 4.25 cm, rear gap 8 cm. The vehicle is stopped in the feedback.
    scan.ranges[:4] = scan.ranges[-4:] = [.3275]*4
    pump(.85)
    assert latest["held"].data and latest["sink"].ctrl_cmd_x_linear == 0, status()
    scan.ranges[355:365] = [5.]*10
    pump(1.35)
    assert status() == "proximity_separating" and not latest["held"].data, status()
    assert 0 < latest["request"].linear.x <= .18001
    assert 0 < latest["sink"].ctrl_cmd_x_linear <= .18001
    print("PASS rear gap 8 cm, directional departure through bridge at %.3f m/s" %
          latest["sink"].ctrl_cmd_x_linear)
    scan.ranges[355:365] = [.29]*10
    pump(.65)
    assert latest["held"].data and latest["sink"].ctrl_cmd_x_linear == 0, status()
    print("PASS new front obstacle revokes departure")
    scan.ranges = [5.]*720
    pump(1.3)
    assert not latest["held"].data and latest["sink"].ctrl_cmd_x_linear > 0, status()
    print("PASS obstacle hold and fresh-scan recovery")
    pump(.25, interference=True)
    assert latest["enabled"].data and latest["sink"].ctrl_cmd_x_linear > 0, status()
    assert latest["ref"].poses
    pump(.35)
    assert latest["enabled"].data and latest["sink"].ctrl_cmd_x_linear > 0, status()
    assert latest["ref"].poses
    print("PASS short A22 interference preserves the moving command and active goal")
    pump(1.15, interference=True)
    assert not latest["enabled"].data and latest["sink"].ctrl_cmd_x_linear == 0
    assert not enable(True).success
    pump(.55)
    assert not latest["enabled"].data and latest["sink"].ctrl_cmd_x_linear == 0
    assert enable(True).success
    pump(.5)
    if mode == "direct":
        assert latest["sink"].ctrl_cmd_x_linear == 0 and not latest["ref"].poses
        goal()
        pump(.65)
    assert latest["sink"].ctrl_cmd_x_linear > 0
    print("PASS sustained interference times out, healthy packets alone never restart motion")
    if mode == "direct":
        assert rospy.ServiceProxy("/neupan_node/cancel", Trigger)().success
        pump(.5)
        assert not latest["ref"].poses and latest["held"].data and latest["sink"].ctrl_cmd_x_linear == 0
        goal()
        pump(.7)
        assert latest["sink"].ctrl_cmd_x_linear > 0
        assert enable(False).success
        pump(.45)
        assert enable(True).success
        pump(.45)
        assert latest["enabled"].data and not latest["ref"].poses and latest["sink"].ctrl_cmd_x_linear == 0
        goal()
        pump(.7)
        assert latest["sink"].ctrl_cmd_x_linear > 0
        print("PASS direct goal, no grid, stale goal rejection, cancellation and no restart on re-enable")
    if mode == "saved":
        tf.transform.translation.x = .6
        pump(1.)
        assert not latest["localized"].data and not latest["enabled"].data
        assert latest["sink"].ctrl_cmd_x_linear == 0
        align()
        assert enable(True).success
        pump(.5)
        assert latest["sink"].ctrl_cmd_x_linear == 0
        goal()
        pump(1.4)
        assert latest["sink"].ctrl_cmd_x_linear > 0
        print("PASS localization jump disarms, recovery requires new pose, enable and goal")
    pump(.7, sensors=False)
    assert latest["sink"].ctrl_cmd_x_linear == 0 and latest["held"].data, status()
    pump(.7, feedback=False)
    assert not latest["enabled"].data and latest["sink"].ctrl_cmd_x_linear == 0, status()
    print("PASS missing scan stops, missing feedback disarms, no real control topic")
    pump(.6)
    assert enable(True).success
    pump(.8, fusion=False)
    assert not latest["enabled"].data and not enable(True).success
    print("PASS missing fusion diagnostics disarm with chassis and lidar still live")
    rospy.signal_shutdown("done")


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--mode", choices=("path", "direct", "saved"), default="path")
    run(parser.parse_args().mode)
