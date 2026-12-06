#!/usr/bin/env python3
"""Private-master synthetic Livox -> filter -> scan -> planner stop test.

No Livox UDP driver, chassis driver, motion bridge, or enable service is started.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import threading
import time
import xmlrpc.client


def stop(child):
    if child.poll() is not None:
        return
    os.killpg(child.pid, signal.SIGINT)
    try:
        child.wait(timeout=8)
    except subprocess.TimeoutExpired:
        os.killpg(child.pid, signal.SIGTERM)
        child.wait(timeout=5)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', required=True, type=Path)
    parser.add_argument('--workspace', required=True, type=Path,
                        help='Built ROS1 workspace containing the two C++ executables')
    args = parser.parse_args()
    out = args.output.expanduser().resolve()
    out.mkdir(parents=True, exist_ok=False)
    root = Path(__file__).resolve().parents[1]
    binaries = args.workspace.expanduser().resolve() / 'devel/lib/neupan_cpp_ros1'
    for name in ('livox_local_filter_node', 'neupan_node'):
        if not (binaries / name).is_file():
            raise RuntimeError('Missing built executable: ' + str(binaries / name))
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    uri = 'http://127.0.0.1:' + str(port)
    os.environ.update(ROS_MASTER_URI=uri, ROS_IP='127.0.0.1', ROS_HOSTNAME='127.0.0.1',
                      ROS_LOG_DIR=str(out / 'roslogs'))
    children = []
    log = (out / 'transport.log').open('w')
    report = dict(passed=False, private_master=uri, hardware_started=False,
                  bridge_started=False, robot_pose_fixed=True, cases=[])
    try:
        def launch(command):
            child = subprocess.Popen(command, stdout=log, stderr=log, start_new_session=True)
            children.append(child)
            return child

        launch(['roscore', '-p', str(port)])
        master = xmlrpc.client.ServerProxy(uri)
        for _ in range(100):
            try:
                if master.getPid('/near_obstacle_test')[0] == 1:
                    break
            except OSError:
                pass
            time.sleep(.1)
        else:
            raise RuntimeError('Private ROS master startup timed out')
        import rospy
        import tf2_ros
        import yaml
        from diagnostic_msgs.msg import DiagnosticArray
        from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, TwistStamped
        from livox_ros_driver2.msg import CustomMsg, CustomPoint
        from sensor_msgs.msg import LaserScan, PointCloud2
        from std_msgs.msg import Bool

        rospy.init_node('near_obstacle_transport_test', anonymous=True, disable_signals=True)
        cfg = yaml.safe_load((root / 'config/fw_mini_perception.yaml').read_text())
        planner_cfg = yaml.safe_load((root / 'config/fw_mini_dual_ackermann.yaml').read_text())
        assert cfg['obstacle_min_clearance'] == .2
        assert planner_cfg['collision_threshold'] == .4
        rospy.set_param('/neupan_livox_filter', cfg)
        for key, value in dict(config_file=str(root / 'config/fw_mini_dual_ackermann.yaml'),
                               dune_checkpoint=str(root / 'models/fw_mini.bin'),
                               map_frame='map', base_frame='base_link', lidar_frame='base_link',
                               forward_speed_limit=.05, applied_cmd_topic='/test/measured',
                               control_rate=10., scan_timeout=.5).items():
            rospy.set_param('/neupan_node/' + key, value)
        broadcaster = tf2_ros.StaticTransformBroadcaster()
        transforms = []
        for parent, child in (('map', 'base_link'), ('base_link', 'body')):
            transform = TransformStamped()
            transform.header.stamp = rospy.Time.now()
            transform.header.frame_id = parent
            transform.child_frame_id = child
            transform.transform.rotation.w = 1.
            transforms.append(transform)
        broadcaster.sendTransform(transforms)

        lock = threading.Lock()
        history = {}

        def receive(message, topic):
            with lock:
                history.setdefault(topic, []).append((time.monotonic(), message))

        subscriptions = [rospy.Subscriber(topic, typ, receive, callback_args=topic, queue_size=50)
                         for topic, typ in (
                             ('/livox/lidar_local', CustomMsg),
                             ('/neupan/obstacle_cloud', PointCloud2), ('/scan', LaserScan),
                             ('/neupan/livox_filter_diagnostics', DiagnosticArray),
                             ('/neupan_diagnostics', DiagnosticArray),
                             ('/neupan_emergency_stop', Bool), ('/neupan_cmd_vel', Twist))]
        raw = rospy.Publisher('/test/livox_raw', CustomMsg, queue_size=1)
        goal = rospy.Publisher('/neupan_goal', PoseStamped, queue_size=1, latch=True)
        measured = rospy.Publisher('/test/measured', TwistStamped, queue_size=1)
        launch([str(binaries / 'livox_local_filter_node'), '__name:=neupan_livox_filter',
                'raw:=/test/livox_raw', 'filtered:=/livox/lidar_local',
                'cloud:=/neupan/obstacle_cloud', 'diagnostics:=/neupan/livox_filter_diagnostics'])
        launch(['roslaunch', str(root / 'launch/livox_scan.launch'),
                'cloud_topic:=/neupan/obstacle_cloud', 'target_frame:=base_link',
                'min_height:=0.03', 'max_height:=1.00'])
        launch([str(binaries / 'neupan_node'), '__name:=neupan_node'])
        rotation = cfg['lidar_to_body_rotation']
        translation = cfg['lidar_to_body_translation']
        front = cfg['self_max'][0]

        def pump(seconds, clearance):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                assert all(child.poll() is None for child in children), 'A test process exited'
                feedback = TwistStamped()
                feedback.header.stamp = rospy.Time.now()
                feedback.header.frame_id = 'base_link'
                measured.publish(feedback)
                message = CustomMsg()
                message.header.stamp = rospy.Time.now()
                message.header.frame_id = 'livox_frame'
                message.timebase = message.header.stamp.to_nsec()
                # One test return and one distant return; all are outside the self box.
                for x, y, z in ((front + clearance, 0., .45), (front + 2., .15, .45)):
                    point = CustomPoint()
                    body = [x - translation[0], y - translation[1], z - translation[2]]
                    # Inverse of the calibrated orthonormal LiDAR -> body rotation.
                    point.x, point.y, point.z = [sum(rotation[3*j+i] * body[j] for j in range(3))
                                                for i in range(3)]
                    point.tag = 0x10
                    point.reflectivity = 80
                    message.points.append(point)
                message.point_num = len(message.points)
                raw.publish(message)
                time.sleep(.05)

        pump(1.5, .6)
        target = PoseStamped()
        target.header.frame_id = 'map'
        target.pose.position.x = 2.
        target.pose.orientation.w = 1.
        goal.publish(target)
        pump(1., .6)
        for clearance, excluded, expected_stop in ((.1, True, False), (.2, True, False),
                                                   (.21, False, True), (.35, False, True),
                                                   (.39, False, True), (.4, False, True), (.41, False, False),
                                                   (.45, False, False)):
            started = time.monotonic()
            pump(1.4, clearance)
            with lock:
                recent = {topic: [msg for received, msg in messages if received > started + .5]
                          for topic, messages in history.items()}
            for topic in ('/livox/lidar_local', '/neupan/obstacle_cloud', '/scan',
                          '/neupan/livox_filter_diagnostics', '/neupan_diagnostics',
                          '/neupan_emergency_stop', '/neupan_cmd_vel'):
                assert recent.get(topic), 'Missing recent data: ' + topic
            values = {kv.key: kv.value for kv in recent['/neupan_diagnostics'][-1].status[0].values}
            filter_values = {kv.key: kv.value for kv in
                             recent['/neupan/livox_filter_diagnostics'][-1].status[0].values}
            clouds = recent['/neupan/obstacle_cloud'][-5:]
            assert all(m.width * m.height == (1 if excluded else 2) for m in clouds), 'Wrong obstacle mask'
            assert all(m.point_num == 2 for m in recent['/livox/lidar_local'][-5:]), 'Localization input lost points'
            stops = [m.data for m in recent['/neupan_emergency_stop'][-5:]]
            assert all(value == expected_stop for value in stops), 'Unexpected emergency stop: ' + str(values)
            assert abs(float(values['collision_threshold']) - .4) < 1e-9
            if expected_stop:
                assert all(abs(m.linear.x) < 1e-7 and abs(m.angular.z) < 1e-7
                           for m in recent['/neupan_cmd_vel'][-5:]), 'Stop must emit zero command'
            report['cases'].append(dict(clearance_m=clearance, excluded=excluded,
                                        emergency_stop=expected_stop,
                                        estimated_distance_m=float(values['min_distance']),
                                        command_v=float(values['cmd_v']),
                                        removed_points=int(filter_values['obstacle_near_rejected']),
                                        localization_points_retained=True))
        state = master.getSystemState('/near_obstacle_test')[2]
        nodes = {node for group in state for topic, entries in group for node in entries}
        assert '/yhs_can_control_node' not in nodes and '/fw_mini_bridge' not in nodes
        report.update(passed=True, obstacle_min_clearance_m=.2, collision_threshold_m=.4)
    except BaseException as exc:
        report['error'] = str(exc)
        raise
    finally:
        for child in reversed(children):
            stop(child)
        log.close()
        (out / 'summary.json').write_text(json.dumps(report, ensure_ascii=False, indent=2) + '\n')
        print(json.dumps(report, ensure_ascii=False, indent=2))


if __name__ == '__main__':
    main()
