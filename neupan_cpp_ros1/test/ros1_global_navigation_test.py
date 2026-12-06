#!/usr/bin/env python3
"""Private ROS master: synthetic registered clouds -> map -> A* -> C++ -> 4WS.

The mapping survey uses scripted virtual poses; navigation uses a finite-rate
4WS plant driven exclusively by the actual C++ node's output. No CAN/bridge.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import threading
import time
import xmlrpc.client

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from rviz_sim import World
from planar_kinematics import PlanarPlant
from ros1_dual_ackermann_test import stop_owned


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--timeout', type=float, default=160.)
    args = parser.parse_args()
    out = args.output.expanduser().resolve()
    out.mkdir(parents=True, exist_ok=False)
    cfg = yaml.safe_load((ROOT/'config/fw_mini_dual_ackermann_navigation.yaml').read_text())
    fixture = dict(world=dict(width=10., height=8.), obstacles=[
        dict(shape=dict(type='rectangle', length=.60, width=1.60), pose=dict(x=0., y=0., yaw=0.))])
    # World has implicit boundary clearance, but its sensor needs explicit walls.
    for x, y, length, width in [(0., -3.95, 10., .1), (0., 3.95, 10., .1),
                                (-4.95, 0., .1, 8.), (4.95, 0., .1, 8.)]:
        fixture['obstacles'].append(dict(shape=dict(type='rectangle', length=length, width=width),
                                         pose=dict(x=x, y=y, yaw=0.)))
    (out/'world.yaml').write_text(yaml.safe_dump(fixture))
    scenario = dict(map_file='world.yaml', initial_pose=[-2.5, 0., 0.], default_goal=[2.5, 0.],
        resolution=.05, safety_margin=.45,
        sensor=dict(offset=[.225, 0., 0.], beams=721, range_min=.05, range_max=8.,
                    angle_min=-math.pi, angle_max=math.pi))
    (out/'scenario.yaml').write_text(yaml.safe_dump(scenario))
    world = World(out/'scenario.yaml', ROOT/'config/fw_mini_dual_ackermann_navigation.yaml')
    plant = PlanarPlant(world.robot)
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    os.environ.update(ROS_MASTER_URI='http://127.0.0.1:'+str(port), ROS_IP='127.0.0.1', ROS_LOG_DIR=str(out/'roslogs'))
    os.environ.pop('ROS_HOSTNAME', None)
    processes, handles, running = {}, [], [True]
    metrics = dict(hardware_started=False, synthetic_sensor=True, passed=False)
    try:
        def start(name, cmd):
            h = (out/(name+'.log')).open('w')
            handles.append(h)
            p = subprocess.Popen(cmd, stdout=h, stderr=subprocess.STDOUT, start_new_session=True)
            processes[name] = p
            return p

        start('master', ['roscore', '-p', str(port)])
        server = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
        for _ in range(100):
            try:
                if server.getPid('/global_regression')[0] == 1:
                    break
            except OSError:
                pass
            time.sleep(.1)
        else:
            raise RuntimeError('Private master did not start')
        import rospy
        import tf2_ros
        from sensor_msgs.msg import LaserScan, PointCloud2
        from sensor_msgs import point_cloud2
        from geometry_msgs.msg import PoseStamped, TransformStamped, Twist, TwistStamped
        from nav_msgs.msg import OccupancyGrid, Path as ROSPath
        from diagnostic_msgs.msg import DiagnosticArray
        from std_msgs.msg import Bool, Header
        from std_srvs.srv import Trigger

        rospy.init_node('global_navigation_regression', anonymous=True, disable_signals=True)
        frame, base, laser = 'global_test/map', 'global_test/base', 'global_test/laser'
        stamp = rospy.Time.now()
        static = tf2_ros.StaticTransformBroadcaster()
        tf = TransformStamped()
        tf.header.frame_id, tf.child_frame_id, tf.header.stamp = base, laser, stamp
        tf.transform.translation.x, tf.transform.translation.z = .225, .35
        tf.transform.rotation.w = 1.
        static.sendTransform(tf)
        dynamic = tf2_ros.TransformBroadcaster()
        cloud_pub = rospy.Publisher('/global_test/cloud', PointCloud2, queue_size=1)
        scan_pub = rospy.Publisher('/global_test/scan', LaserScan, queue_size=1)
        applied_pub = rospy.Publisher('/global_test/applied', TwistStamped, queue_size=1)
        coverage_pub = rospy.Publisher('/global_test/rotation', Bool, queue_size=1)
        goal_pub = rospy.Publisher('/global_test/goal', PoseStamped, queue_size=1)
        lock = threading.RLock()
        state = dict(pose=list(scenario['initial_pose']), command=(0., 0.), receipt=0.,
                     survey=True, arrived=False, path=None, grid=None, diagnostics=[],
                     last_cloud=0., emit_cloud=True, min_clearance=float('inf'),
                     collisions=0, trace=[], active=False, first_path=None)

        def command(msg):
            with lock:
                state.update(command=(msg.linear.x, msg.angular.z), receipt=time.monotonic())

        def path(msg):
            with lock:
                state['path'] = msg
                if msg.poses and state['first_path'] is None:
                    state['first_path'] = [[p.pose.position.x, p.pose.position.y] for p in msg.poses]

        def diagnostic(msg):
            for status in msg.status:
                if status.name == 'neupan':
                    state['diagnostics'].append({v.key: v.value for v in status.values})

        subs = [rospy.Subscriber('/global_test/cmd', Twist, command, queue_size=1),
                rospy.Subscriber('/global_test/path', ROSPath, path, queue_size=1),
                rospy.Subscriber('/global_test/grid', OccupancyGrid, lambda m: state.update(grid=m), queue_size=1),
                rospy.Subscriber('/global_test/arrive', Bool, lambda m: state.update(arrived=m.data), queue_size=1),
                rospy.Subscriber('/global_test/local_diagnostics', DiagnosticArray, diagnostic, queue_size=20)]

        def loop():
            previous = time.monotonic()
            while running[0] and not rospy.is_shutdown():
                now = time.monotonic()
                dt, previous = min(.05, max(.001, now-previous)), now
                with lock:
                    p = state['pose']
                    cmd = state['command'] if now-state['receipt'] < .3 and not state['survey'] else (0., 0.)
                    if not state['survey']:
                        v, w = plant.apply(cmd, p[2], dt, False)
                        p[0] += v*math.cos(p[2]+w*dt/2)*dt
                        p[1] += v*math.sin(p[2]+w*dt/2)*dt
                        p[2] += w*dt
                    else:
                        v, w = 0., 0.
                    p = list(p)
                    if state['active']:
                        gap = world.clearance(p)
                        state['min_clearance'] = min(state['min_clearance'], gap)
                        state['collisions'] += int(gap <= 0)
                        state['trace'].append([now, *p, v, w, gap])
                stamp = rospy.Time.now()
                tf = TransformStamped()
                tf.header.frame_id, tf.header.stamp, tf.child_frame_id = frame, stamp, base
                tf.transform.translation.x, tf.transform.translation.y = p[:2]
                tf.transform.rotation.z, tf.transform.rotation.w = math.sin(p[2]/2), math.cos(p[2]/2)
                dynamic.sendTransform(tf)
                applied = TwistStamped()
                applied.header.stamp, applied.header.frame_id = stamp, base
                applied.twist.linear.x, applied.twist.angular.z = v, w
                applied_pub.publish(applied)
                coverage_pub.publish(Bool(False))
                if now-state['last_cloud'] >= .1:
                    ranges, points = world.scan(p)
                    # Local planner sees only the front 180 degrees; the map
                    # survey has full synthetic sensor coverage at each pose.
                    msg = LaserScan()
                    msg.header.stamp, msg.header.frame_id = stamp, laser
                    msg.angle_min, msg.angle_max, msg.angle_increment = -math.pi/2, math.pi/2, math.pi/360
                    msg.range_min, msg.range_max, msg.ranges = .05, 8., ranges[180:541]
                    scan_pub.publish(msg)
                    if state['emit_cloud']:
                        header = Header(stamp=stamp, frame_id=frame)
                        floor = [(p[0]+x, p[1]+y, 0.) for x in np.linspace(-2., 2., 18)
                                 for y in np.linspace(-2., 2., 18)
                                 if world.point_clearance(p[0]+x, p[1]+y) > .05]
                        cloud_pub.publish(point_cloud2.create_cloud_xyz32(header,
                            [(x, y, .35) for x, y in points]+floor))
                    state['last_cloud'] = now
                time.sleep(.02)

        publisher = threading.Thread(target=loop, daemon=True)
        publisher.start()
        rospy.set_param('/global_test/mapper/resolution', .05)
        rospy.set_param('/global_test/mapper/width', 20.)
        rospy.set_param('/global_test/mapper/height', 16.)
        rospy.set_param('/global_test/mapper/map_frame', frame)
        rospy.set_param('/global_test/mapper/base_frame', base)
        rospy.set_param('/global_test/mapper/sensor_frame', laser)
        rospy.set_param('/global_test/mapper/output_directory', str(out/'saved_map'))
        start('mapper', [sys.executable, str(ROOT/'scripts/fastlio_grid_map.py'),
                        '__ns:=/global_test', '__name:=mapper', 'cloud:=/global_test/cloud', 'map:=/global_test/grid'])
        rospy.set_param('/global_test/global/config_file', str(ROOT/'config/fw_mini_dual_ackermann_navigation.yaml'))
        rospy.set_param('/global_test/global/map_frame', frame)
        rospy.set_param('/global_test/global/base_frame', base)
        rospy.set_param('/global_test/global/planner', dict(safety_margin=.45, clearance_weight=6.,
            preferred_clearance=.6, corner_cut=.6, path_spacing=.03, planning_timeout=3.))
        start('global', [sys.executable, str(ROOT/'scripts/fw_mini_global_planner.py'),
                        '__ns:=/global_test', '__name:=global', 'map:=/global_test/grid',
                        'initial_path:=/global_test/path', 'goal:=/global_test/goal', 'goal_compat:=/global_test/unused_goal'])
        binary = os.environ.get('NEUPAN_OMNI_NODE_BINARY', '')
        if not binary:
            from roslib.packages import find_node
            binary = find_node('neupan_cpp_ros1', 'neupan_node')[0]
        params = dict(config_file=str(ROOT/'config/fw_mini_dual_ackermann_navigation.yaml'),
            dune_checkpoint=str(ROOT/'models/fw_mini.bin'), map_frame=frame, base_frame=base,
            lidar_frame=laser, external_path_timeout=1.2, applied_cmd_topic='/global_test/applied',
            rotation_clearance_topic='/global_test/rotation', control_rate=10., scan_timeout=.5,
            pose_timeout=.5, scan_range_min=.05, scan_range_max=8., solver_fail_grace=0)
        for k, v in params.items():
            rospy.set_param('/global_test/local/'+k, v)
        start('local', [binary, '__ns:=/global_test', '__name:=local',
            '/scan:=/global_test/scan', '/initial_path:=/global_test/path',
            '/neupan_cmd_vel:=/global_test/cmd', '/neupan_arrive:=/global_test/arrive',
            '/neupan_diagnostics:=/global_test/local_diagnostics', '/neupan_goal:=/global_test/direct_goal',
            '/neupan_emergency_stop:=/global_test/emergency', '/neupan_plan:=/global_test/plan',
            '/neupan_initial_path:=/global_test/reference'])
        # Simulate a manual mapping survey, then return to the navigation start.
        for p in [[-3., -2., 0.], [-3., 2., 0.], [3., 2., math.pi], [3., -2., math.pi], scenario['initial_pose']]:
            with lock:
                state['pose'] = list(p)
            time.sleep(1.7)
        with lock:
            plant.reset()
            state.update(survey=False, active=True)
        deadline = time.monotonic()+15
        while goal_pub.get_num_connections() < 1 or state['grid'] is None:
            if time.monotonic() > deadline:
                raise RuntimeError('Map/global subscriber unavailable')
            time.sleep(.1)
        def select(x, y):
            msg = PoseStamped()
            msg.header.stamp, msg.header.frame_id = rospy.Time.now(), frame
            msg.pose.position.x, msg.pose.position.y, msg.pose.orientation.w = x, y, 1.
            goal_pub.publish(msg)

        select(*scenario['default_goal'])
        started = time.monotonic()
        while not (state['arrived'] and math.dist(state['pose'][:2], scenario['default_goal']) < .10):
            if time.monotonic()-started > args.timeout:
                raise RuntimeError('Navigation timeout: '+str(state['pose']))
            if any(p.poll() is not None for p in processes.values()):
                raise RuntimeError('A ROS child exited')
            time.sleep(.1)
        metrics.update(arrived=True, travel_seconds=time.monotonic()-started,
            collision_count=state['collisions'], min_true_clearance=state['min_clearance'],
            final_pose=state['pose'][:], goal_error=math.dist(state['pose'][:2], scenario['default_goal']))
        # Saved occupancy grid is reusable within this mapping frame/session.
        rospy.wait_for_service('/global_test/mapper/save_map', timeout=5.)
        saved = rospy.ServiceProxy('/global_test/mapper/save_map', Trigger)()
        metrics['map_save'] = dict(success=saved.success, path=saved.message)
        select(0., 0.)  # occupied obstacle, not an admissible goal
        time.sleep(2.)
        metrics['invalid_goal_stops'] = bool(state['path'] is not None and not state['path'].poses and
                                           math.hypot(*state['command']) < 1e-7)
        # Next valid forward target: kill global publisher while actually moving.
        select(3.5, .15)
        deadline = time.monotonic()+12
        while math.hypot(*state['command']) < .01 and time.monotonic() < deadline:
            time.sleep(.1)
        was_moving = math.hypot(*state['command']) >= .01
        state['emit_cloud'] = False
        time.sleep(3.)
        metrics['map_loss_stops'] = bool(was_moving and math.hypot(*state['command']) < 1e-7)
        state['emit_cloud'] = True
        deadline = time.monotonic()+10
        while math.hypot(*state['command']) < .01 and time.monotonic() < deadline:
            time.sleep(.1)
        was_moving = math.hypot(*state['command']) >= .01
        os.killpg(processes['global'].pid, signal.SIGKILL)
        processes['global'].wait(timeout=5)
        time.sleep(1.7)
        metrics['path_loss_stops'] = bool(was_moving and math.hypot(*state['command']) < 1e-7)
        system = server.getSystemState('/global_regression')[2]
        topics = system[0]
        metrics['direct_goal_bypass_disabled'] = not any(n == '/global_test/direct_goal' for n, _ in system[1])
        metrics['physical_command_topics'] = [n for n, _ in topics if n in ('/ctrl_cmd', '/cmd_vel', '/neupan_cmd_vel')]
        cycles = state['diagnostics']
        solved = [d for d in cycles if int(d.get('solver_status', '-1')) != -1]
        metrics['solver_failed_cycles'] = sum(d.get('solved') != 'true' for d in solved)
        metrics['planner_average_ms'] = float(np.mean([float(d['planner_ms']) for d in solved])) if solved else None
        metrics['passed'] = bool(metrics['arrived'] and metrics['collision_count'] == 0 and
            metrics['min_true_clearance'] >= .12 and saved.success and metrics['invalid_goal_stops'] and
            metrics['map_loss_stops'] and metrics['path_loss_stops'] and metrics['direct_goal_bypass_disabled'] and
            not metrics['physical_command_topics'] and metrics['solver_failed_cycles'] == 0)
        np.savetxt(out/'trajectory.csv', state['trace'], delimiter=',', header='wall_time,x,y,yaw,v,w,true_clearance', comments='')
        (out/'global_path.json').write_text(json.dumps(state['first_path'])+'\n')
    except Exception as exc:
        metrics['error'] = str(exc)
    finally:
        running[0] = False
        for p in reversed(list(processes.values())):
            stop_owned(p)
        for h in handles:
            h.close()
    (out/'summary.json').write_text(json.dumps(metrics, indent=2)+'\n')
    print(json.dumps(metrics, indent=2), flush=True)
    return 0 if metrics['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
