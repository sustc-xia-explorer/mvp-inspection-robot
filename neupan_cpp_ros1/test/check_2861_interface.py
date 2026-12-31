#!/usr/bin/env python3
"""Isolated hardware-interface test. Never launch the vendor driver or publish /ctrl_cmd."""
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import tempfile
import time
import xmlrpc.client


def run():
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
            spawn(["roslaunch", "neupan_cpp_ros1", "fw_mini_hardware.launch",
                   "aligned_2861:=true", "python_prefix:="+str(root/"script/python_2861.sh"),
                   "config_file:="+str(root/"neupan_cpp_ros1/sim/2861/2861.yaml"),
                   "speed_limit:=0.82", "bridge_output:="+d, "driver_command_topic:=/test2861/sink",
                   "command_topic:=/test2861/request", "scan_topic:=/test2861/scan",
                   "ctrl_feedback_topic:=/test2861/ctrl", "io_feedback_topic:=/test2861/io"])
            verify(processes)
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


def verify(processes):
    import rospy
    import rosgraph
    from geometry_msgs.msg import TransformStamped, PoseStamped, Twist
    from sensor_msgs.msg import LaserScan
    from nav_msgs.msg import Path as Route
    from diagnostic_msgs.msg import DiagnosticArray
    from tf2_msgs.msg import TFMessage
    from std_msgs.msg import Bool
    from std_srvs.srv import SetBool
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
                                    ("diag", "/neupan_diagnostics", DiagnosticArray),
                                    ("plan", "/neupan_plan", Route))]
    to_ctrl = rospy.Publisher("/test2861/ctrl", ctrl_fb, queue_size=1)
    to_io = rospy.Publisher("/test2861/io", io_fb, queue_size=1)
    to_tf = rospy.Publisher("/tf", TFMessage, queue_size=1)
    to_scan = rospy.Publisher("/test2861/scan", LaserScan, queue_size=1)
    to_route = rospy.Publisher("/initial_path", Route, queue_size=1)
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
    tf.transform.rotation.w = 1.
    scan = LaserScan()
    scan.header.frame_id = "base_link"
    scan.angle_min, scan.angle_max = -math.pi, math.pi
    scan.angle_increment = math.pi/360.
    scan.range_min, scan.range_max = .05, 10.
    scan.ranges = [5.]*720
    fb = ctrl_fb(ctrl_fb_gear=6)
    def pump(seconds, sensors=True, feedback=True):
        end = time.monotonic()+seconds
        i = 0
        while time.monotonic()<end:
            if any(p.poll() is not None for p in processes):
                raise RuntimeError("test stack exited")
            tf.header.stamp = rospy.Time.now()
            to_tf.publish(TFMessage([tf]))
            if feedback:
                to_ctrl.publish(fb)
                to_io.publish(io_fb())
            if i%5 == 0:
                path.header.stamp = tf.header.stamp
                to_route.publish(path)
                if sensors:
                    scan.header.stamp = tf.header.stamp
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
    pump(.35)
    enable = rospy.ServiceProxy("/fw_mini_bridge/enable", SetBool)
    reply = enable(True)
    assert reply.success, reply.message
    pump(1.2)
    def status():
        return latest["diag"].status[0].message
    assert latest["enabled"].data and latest["sink"].ctrl_cmd_x_linear > 0, status()
    assert len(latest["plan"].poses) >= 15 and not latest["held"].data
    print("PASS isolated bridge disabled by default, synthetic feedback, 2861 planning and forward command to mock sink")
    scan.ranges[355:365] = [.29]*10
    pump(.85)
    assert latest["held"].data and latest["sink"].ctrl_cmd_x_linear == 0, status()
    scan.ranges = [5.]*720
    pump(1.3)
    assert not latest["held"].data and latest["sink"].ctrl_cmd_x_linear > 0, status()
    print("PASS obstacle hold and fresh-scan recovery")
    pump(.7, sensors=False)
    assert latest["sink"].ctrl_cmd_x_linear == 0 and latest["held"].data, status()
    pump(.7, feedback=False)
    assert not latest["enabled"].data and latest["sink"].ctrl_cmd_x_linear == 0, status()
    print("PASS missing scan stops, missing feedback disarms, no real control topic")
    rospy.signal_shutdown("done")


if __name__ == "__main__":
    run()
