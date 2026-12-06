#!/usr/bin/env python3
"""Private ROS1 test: display the localized robot before scans or goals exist."""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import xmlrpc.client


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--node', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    root = Path(__file__).resolve().parents[1]
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    os.environ.update(ROS_MASTER_URI='http://127.0.0.1:' + str(port),
                      ROS_HOSTNAME='127.0.0.1', ROS_IP='127.0.0.1')
    log = (args.output / 'transport.log').open('w')
    master = subprocess.Popen(['rosmaster', '--core', '-p', str(port)],
                              stdout=log, stderr=log, start_new_session=True)
    node = None
    try:
        deadline = time.monotonic() + 10
        while True:
            try:
                xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']).getPid('/pose_marker_test')
                break
            except OSError:
                if time.monotonic() > deadline:
                    raise RuntimeError('Private ROS master did not start')
                time.sleep(.05)
        import rospy
        import tf2_ros
        from geometry_msgs.msg import TransformStamped, Twist
        from sensor_msgs.msg import LaserScan
        from visualization_msgs.msg import Marker
        rospy.init_node('pose_marker_test', anonymous=True, disable_signals=True)
        ns = '/pose_marker_test_' + str(os.getpid())
        frame_map, frame_base = ns[1:] + '/map', ns[1:] + '/base_link'
        markers, commands = [], []
        subscribers = [
            rospy.Subscriber(ns + '/robot_marker', Marker,
                             lambda m: markers.append((time.monotonic(), m)), queue_size=30),
            rospy.Subscriber(ns + '/neupan_cmd_vel', Twist, commands.append, queue_size=30)]
        scan_pub = rospy.Publisher(ns + '/scan', LaserScan, queue_size=1)
        broadcaster = tf2_ros.TransformBroadcaster()
        names = ['scan', 'initial_path', 'neupan_goal', 'neupan_waypoints',
                 'robot_marker', 'neupan_cmd_vel', 'neupan_emergency_stop', 'neupan_arrive',
                 'neupan_plan', 'neupan_ref_state', 'neupan_initial_path',
                 'neupan_diagnostics', 'dune_point_markers', 'nrmp_point_markers']
        command = [str(args.node.resolve()), '__name:=planner', '__ns:=' + ns,
                   '_config_file:=' + str(root / 'config/profiles/ros1/fw_mini_omni_light_turn_v2.yaml'),
                   '_dune_checkpoint:=' + str(root / 'models/fw_mini.bin'),
                   '_map_frame:=' + frame_map, '_base_frame:=' + frame_base,
                   '_lidar_frame:=' + frame_base, '_marker_z:=0.1']
        command.extend('/' + name + ':=' + ns + '/' + name for name in names)
        node = subprocess.Popen(command, stdout=log, stderr=log, start_new_session=True)

        def advance(seconds, pose=None, scans=False):
            deadline = time.monotonic() + seconds
            while time.monotonic() < deadline:
                if node.poll() is not None:
                    raise RuntimeError('Planner exited; inspect transport.log')
                if pose is not None:
                    transform = TransformStamped()
                    transform.header.stamp = rospy.Time.now()
                    transform.header.frame_id, transform.child_frame_id = frame_map, frame_base
                    transform.transform.translation.x, transform.transform.translation.y = pose[:2]
                    transform.transform.rotation.z = math.sin(pose[2] / 2)
                    transform.transform.rotation.w = math.cos(pose[2] / 2)
                    broadcaster.sendTransform(transform)
                if scans:
                    scan = LaserScan()
                    scan.header.stamp, scan.header.frame_id = rospy.Time.now(), frame_base
                    scan.angle_min, scan.angle_max = -math.pi, math.pi
                    scan.angle_increment = 2 * math.pi / 359
                    scan.range_min, scan.range_max = .1, 5.
                    scan.ranges = [float('inf')] * 360
                    scan_pub.publish(scan)
                time.sleep(.02)

        def check_pose(pose):
            assert markers, 'No robot marker was published'
            marker = markers[-1][1]
            assert marker.header.frame_id == frame_map
            assert abs(marker.pose.position.x - pose[0]) < 1e-6
            assert abs(marker.pose.position.y - pose[1]) < 1e-6
            assert abs(marker.pose.orientation.z - math.sin(pose[2] / 2)) < 1e-6
            assert abs(marker.scale.x - .495) < 1e-6 and abs(marker.scale.y - .360) < 1e-6
            assert marker.lifetime.to_sec() == .5

        advance(.5)
        assert not markers, 'Unknown TF must not create a fake robot position'
        advance(1.5, (2., -1., .5))
        check_pose((2., -1., .5))  # No scan, no path, no goal.
        before = len(markers)
        advance(1.5, (-1., 3., -.4), scans=True)
        check_pose((-1., 3., -.4))  # Valid scan, still no path or goal.
        assert len(markers) > before
        advance(1.5, scans=True)
        assert time.monotonic() - markers[-1][0] > .5, 'Stale TF kept refreshing the marker'
        assert commands and all(max(abs(m.linear.x), abs(m.linear.y), abs(m.angular.z)) < 1e-9
                                for m in commands), 'Display checks must keep the robot stopped'
        result = dict(passed=True,markers=len(markers),zero_commands=len(commands),
                      visible_without_scan=True,visible_without_goal=True,
                      correct_pose_and_footprint=True,stale_pose_marker_expiry_seconds=.5,
                      note='Synthetic TF/scan on a private ROS master; no chassis driver.')
        (args.output / 'summary.json').write_text(json.dumps(result, indent=2) + '\n')
        print(json.dumps(result, indent=2))
        for subscriber in subscribers:
            subscriber.unregister()
    finally:
        for child in (node, master):
            if child is not None and child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGKILL)
                    child.wait()
        log.close()


if __name__ == '__main__':
    main()
