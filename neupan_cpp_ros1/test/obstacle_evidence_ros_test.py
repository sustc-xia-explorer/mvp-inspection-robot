#!/usr/bin/env python3
"""Isolated ROS master: synthetic Livox -> 3D support -> scan -> real C++ node.

The vehicle pose stays fixed. No chassis driver, bridge, enable service or
physical sensor driver is started. Output Twist messages are only inspected.
The test fixture projects the cloud with livox_scan.launch's height/range/bin
settings; it does not require or claim to test the external converter binary.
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


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--node', type=Path, required=True)
    parser.add_argument('--filter', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--missing-proximity-bridge',action='store_true',
                        help='Verify fail-safe legacy stop when an updated bridge is absent')
    args = parser.parse_args()
    package = Path(__file__).resolve().parents[1]
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    uri = f'http://127.0.0.1:{port}'
    os.environ.update(ROS_MASTER_URI=uri, ROS_IP='127.0.0.1', ROS_HOSTNAME='127.0.0.1',
                      ROS_LOG_DIR=str(out/'roslogs'))
    children, handles = [], []
    result = dict(passed=False, private_master=uri, hardware_started=False, cases=[])
    try:
        def launch(name, command):
            log = (out/(name+'.log')).open('w')
            handles.append(log)
            child = subprocess.Popen(command, stdout=log, stderr=log, start_new_session=True)
            children.append(child)

        launch('master', ['roscore', '-p', str(port)])
        master = xmlrpc.client.ServerProxy(uri)
        for _ in range(150):
            try:
                if master.getPid('/evidence_test')[0] == 1:
                    break
            except OSError:
                pass
            time.sleep(.1)
        else:
            raise RuntimeError('Private master did not start')
        import rospy
        import tf2_ros
        import yaml
        from diagnostic_msgs.msg import DiagnosticArray
        from geometry_msgs.msg import PoseStamped, TransformStamped, Twist
        from livox_ros_driver2.msg import CustomMsg, CustomPoint
        from sensor_msgs.msg import LaserScan, PointCloud2
        import sensor_msgs.point_cloud2 as pc2

        rospy.init_node('evidence_test', anonymous=True, disable_signals=True)
        cfg = yaml.safe_load((package/'config/fw_mini_perception.yaml').read_text())
        planner = yaml.safe_load((package/'config/fw_mini_dual_ackermann.yaml').read_text())
        rospy.set_param('/evidence_filter', cfg)
        broadcaster = tf2_ros.StaticTransformBroadcaster()
        transforms = []
        for parent, child in (('map', 'base_link'), ('base_link', 'body')):
            t = TransformStamped()
            t.header.stamp = rospy.Time.now()
            t.header.frame_id, t.child_frame_id = parent, child
            t.transform.rotation.w = 1.
            transforms.append(t)
        broadcaster.sendTransform(transforms)
        lock = threading.RLock()
        history, clouds, scans, lio_tags = [], [], [], []

        def diagnostics(message):
            for status in message.status:
                if status.name == 'neupan':
                    with lock:
                        history.append(dict(stamp=message.header.stamp.to_sec(), message=status.message,
                                            **{v.key: v.value for v in status.values}))

        def cloud_callback(message):
            points = list(pc2.read_points(message, field_names=['x', 'y', 'z', 'support']))
            supported = sum(row[3] > .5 for row in points)
            with lock:
                clouds.append(dict(stamp=message.header.stamp.to_sec(), supported=supported,
                                   total=message.width*message.height))
            scan = LaserScan()
            scan.header = message.header
            scan.angle_min, scan.angle_max = -math.pi, math.pi
            scan.angle_increment, scan.scan_time = math.pi/360, .1
            scan.range_min, scan.range_max = .02, 8.
            scan.ranges = [math.inf]*720
            for x, y, z, _ in points:
                r = math.hypot(x, y)
                if not .03 <= z <= 1. or not .02 <= r <= 8.:
                    continue
                b = int(math.floor((math.atan2(y, x)+math.pi)/(math.pi/360)))
                if 0 <= b < 720:
                    scan.ranges[b] = min(scan.ranges[b], r)
            scan_pub.publish(scan)

        def scan_callback(message):
            with lock:
                scans.append(message.header.stamp.to_sec())

        subscriptions = [rospy.Subscriber('/neupan_diagnostics', DiagnosticArray, diagnostics, queue_size=50),
                         rospy.Subscriber('/neupan/obstacle_cloud', PointCloud2, cloud_callback, queue_size=10),
                         rospy.Subscriber('/scan', LaserScan, scan_callback, queue_size=10)]
        subscriptions.append(rospy.Subscriber('/evidence/lio',CustomMsg,
            lambda m:lio_tags.append([p.tag for p in m.points]),queue_size=2))
        raw = rospy.Publisher('/evidence/raw', CustomMsg, queue_size=1)
        scan_pub = rospy.Publisher('/scan', LaserScan, queue_size=1)
        goal = rospy.Publisher('/neupan_goal', PoseStamped, queue_size=1, latch=True)
        launch('filter', [str(args.filter.resolve()), '__name:=evidence_filter',
                          'raw:=/evidence/raw', 'filtered:=/evidence/lio',
                          'cloud:=/neupan/obstacle_cloud', 'diagnostics:=/evidence/filter_diagnostics'])
        node_command=[str(args.node.resolve()), '__name:=evidence_planner',
                        '_config_file:='+str(package/'config/fw_mini_dual_ackermann.yaml'),
                        '_dune_checkpoint:='+str(package/'models/fw_mini.bin'),
                        '_map_frame:=map', '_base_frame:=base_link', '_lidar_frame:=base_link']
        if args.missing_proximity_bridge:
            node_command+=['_proximity_stop_topic:=/test/proximity_stop',
                           '_proximity_capability_topic:=/test/absent_bridge_capability']
        launch('node',node_command)
        rotation, translation = cfg['lidar_to_body_rotation'], cfg['lidar_to_body_translation']
        # Persistent distant walls supply background returns without blocking
        # the original y=0 route. A vertical pole collapses to one scan beam.
        walls = [(x*.1, y, z) for x in range(0, 45) for y in (-2., 2.)
                 for z in (.30, .32, .34)]
        frame = 0

        def pump(seconds, obstacle):
            nonlocal frame
            begin = rospy.Time.now().to_sec()
            deadline = time.monotonic()+seconds
            while time.monotonic() < deadline:
                assert all(c.poll() is None for c in children), 'A child process exited'
                m = CustomMsg()
                m.header.stamp = rospy.Time.now()
                m.header.frame_id = 'livox_frame'
                m.timebase = m.header.stamp.to_nsec()
                for return_point in walls+obstacle(frame):
                    x,y,z=return_point[:3]
                    p = CustomPoint()
                    base = [x-translation[0], y-translation[1], z-translation[2]]
                    p.x, p.y, p.z = [sum(rotation[3*j+i]*base[j] for j in range(3)) for i in range(3)]
                    p.tag, p.reflectivity = return_point[3] if len(return_point)>3 else 0x10, 80
                    m.points.append(p)
                m.point_num = len(m.points)
                raw.publish(m)
                frame += 1
                time.sleep(.1)
            with lock:
                return [v for v in history if v['stamp'] >= begin]

        def set_goal():
            m = PoseStamped()
            m.header.frame_id = 'map'
            m.header.stamp = rospy.Time.now()
            m.pose.position.x = 3.5
            m.pose.orientation.w = 1.
            goal.publish(m)

        def record(name, passed, **values):
            result['cases'].append(dict(name=name, passed=bool(passed), **values))
            if not passed:
                raise AssertionError(name)

        pump(2., lambda _: [])
        set_goal()
        background = pump(.6, lambda _: [])
        background_spatial = max(int(v['obstacle_spatial_confirmed']) for v in background)
        noise = pump(2.2, lambda f: [(1.1, (-.2, 0., .2)[f % 3], .45)])
        noise = noise[2:]
        record('jumping_single_return', bool(noise) and
               all(v['local_avoidance_blocked'] == 'false' for v in noise) and
               any(int(v['obstacle_pending']) > 0 for v in noise) and
               any(float(v['cmd_v']) > .05 for v in noise),
               samples=len(noise), wait_cycles=sum(v['local_avoidance_blocked'] == 'true' for v in noise))
        set_goal()
        pole = pump(1.4, lambda _: [(1.3, 0., z) for z in (.30, .32, .34)])
        record('supported_single_scan_beam_pole', bool(pole) and
               max(int(v['obstacle_spatial_confirmed']) for v in pole) > background_spatial and
               any(int(v['local_avoidance_replans']) > 0 for v in pole),
               spatial_confirmed=max(int(v['obstacle_spatial_confirmed']) for v in pole),
               pole_supported_beams=max(int(v['obstacle_spatial_confirmed']) for v in pole)-background_spatial)
        removed = pump(1.7, lambda _: [])
        record('removed_obstacle_rejoins_without_new_goal', bool(removed) and
               any(v['local_avoidance_reason'] == 'rejoined_original' for v in removed) and
               removed[-1]['local_avoidance_active'] == 'false',
               strategies=sorted(set(v['local_avoidance_strategy'] for v in removed)))
        set_goal()
        sparse = pump(1., lambda _: [(1.4, 0., .04)])
        record('stable_isolated_low_obstacle', bool(sparse) and
               any(int(v['obstacle_temporal_confirmed']) > 0 for v in sparse),
               temporal_confirmed=max(int(v['obstacle_temporal_confirmed']) for v in sparse))
        set_goal()
        close_x = planner['robot']['length']/2+planner['collision_threshold']-.01
        unreliable=pump(.9,lambda _:[(close_x,0.,.45,0x02)])
        record('repeated_sensor_low_confidence_not_promoted_by_persistence',bool(unreliable) and
               all(v['emergency_stop']=='false' for v in unreliable[2:]) and
               any(0x02 in tags for tags in lio_tags[-5:]),
               localization_keeps_original_tag=True)
        set_goal()
        close = pump(.8, lambda _: [(close_x, 0., .45)])
        record('single_close_return_stops', bool(close) and
               any(v['emergency_stop'] == 'true' and abs(float(v['cmd_v'])) < 1e-9
                   and int(v['obstacle_close_bypass']) > 0 for v in close),
               hard_stop_cycles=sum(v['emergency_stop'] == 'true' for v in close))
        if args.missing_proximity_bridge:
            record('missing_updated_bridge_preserves_legacy_emergency',
                   all(v['proximity_bridge_ready']=='false' for v in close) and
                   any(v['emergency_stop']=='true' for v in close))
        result['passed'] = True
        result['diagnostic_samples'] = len(history)
        result['cloud_samples'] = len(clouds)
        result['scan_samples'] = len(scans)
    finally:
        for child in reversed(children):
            if child.poll() is None:
                os.killpg(child.pid, signal.SIGINT)
                try:
                    child.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    os.killpg(child.pid, signal.SIGTERM)
                    child.wait(timeout=5)
        for handle in handles:
            handle.close()
        if 'history' in locals():
            (out/'diagnostics.json').write_text(json.dumps(history, indent=2)+'\n')
        (out/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2))
    return 0 if result['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
