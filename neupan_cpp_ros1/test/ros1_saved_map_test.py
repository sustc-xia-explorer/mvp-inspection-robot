#!/usr/bin/env python3
"""Two separate ROS sessions: survey/save, restart/load, manual pose, C++ nav.

Private masters and synthetic sensors/4WS only. No CAN, hardware bridge or
physical command topics; never connects to the robot's master.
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
from map_bundle import load_bundle, manual_alignment, quaternion_from_matrix, yaw_rotation
from rviz_sim import World
from planar_kinematics import PlanarPlant
from ros1_dual_ackermann_test import stop_owned


def phase(args):
    out = args.output.resolve()
    out.mkdir(parents=True, exist_ok=False)
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    os.environ.update(ROS_MASTER_URI='http://127.0.0.1:'+str(port), ROS_IP='127.0.0.1',
                      ROS_LOG_DIR=str(out/'roslogs'))
    os.environ.pop('ROS_HOSTNAME', None)
    processes, handles = {}, []
    running = [True]
    result = dict(passed=False, hardware_started=False, phase=args.phase)
    try:
        def start(name, command):
            handle = (out/(name+'.log')).open('w')
            handles.append(handle)
            processes[name] = subprocess.Popen(command, stdout=handle, stderr=subprocess.STDOUT, start_new_session=True)
            return processes[name]

        start('master', ['roscore', '-p', str(port)])
        server = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
        for _ in range(120):
            try:
                if server.getPid('/saved_map_test')[0] == 1:
                    break
            except OSError:
                pass
            time.sleep(.1)
        else:
            raise RuntimeError('Private master unavailable')
        import rospy
        import tf2_ros
        from diagnostic_msgs.msg import DiagnosticArray
        from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist, TwistStamped
        from nav_msgs.msg import OccupancyGrid, Path as ROSPath
        from sensor_msgs.msg import LaserScan, PointCloud2
        from sensor_msgs import point_cloud2
        from std_msgs.msg import Header, Bool
        from std_srvs.srv import Trigger
        rospy.init_node('saved_map_test', anonymous=True, disable_signals=True)
        frame, lio, base = 'saved_test/map', 'saved_test/camera_init', 'saved_test/base'
        laser = 'saved_test/laser'
        lock = threading.RLock()
        config = yaml.safe_load((ROOT/'config/fw_mini_dual_ackermann_navigation.yaml').read_text())
        scenario = dict(map_file='world.yaml', initial_pose=[-2.5, 0., 0.], default_goal=[2.5, 0.],
                        resolution=.05, safety_margin=.45,
                        sensor=dict(offset=[0., 0., 0.], beams=721, range_min=.05, range_max=8.,
                                    angle_min=-math.pi, angle_max=math.pi))
        obstacles = [dict(shape=dict(type='rectangle', length=.60, width=1.60), pose=dict(x=0., y=0., yaw=0.))]
        for x, y, length, width in [(0., -3.95, 10., .1), (0., 3.95, 10., .1),
                                    (-4.95, 0., .1, 8.), (4.95, 0., .1, 8.)]:
            obstacles.append(dict(shape=dict(type='rectangle', length=length, width=width), pose=dict(x=x, y=y, yaw=0.)))
        (out/'world.yaml').write_text(yaml.safe_dump(dict(world=dict(width=10., height=8.), obstacles=obstacles)))
        (out/'scenario.yaml').write_text(yaml.safe_dump(scenario))
        world = World(out/'scenario.yaml', ROOT/'config/fw_mini_dual_ackermann_navigation.yaml')
        plant = PlanarPlant(world.robot)
        state = dict(pose=list(scenario['initial_pose']), enabled=False, command=(0., 0.),
                     grid=None, cloud=None, path=None, ready=False, arrived=False, emergency=True,
                     emit_tf=True, cycles=[], trace=[], min_clearance=10., collisions=0, active=False)
        dynamic = tf2_ros.TransformBroadcaster()
        static = tf2_ros.StaticTransformBroadcaster()
        mounted = TransformStamped()
        mounted.header.frame_id, mounted.child_frame_id, mounted.header.stamp = base, laser, rospy.Time.now()
        mounted.transform.translation.z, mounted.transform.rotation.w = .35, 1.
        static.sendTransform(mounted)
        buffer = tf2_ros.Buffer()
        listener = tf2_ros.TransformListener(buffer)
        scans = rospy.Publisher('/saved_test/scan', LaserScan, queue_size=1)
        clouds = rospy.Publisher('/saved_test/cloud', PointCloud2, queue_size=1)
        feedback = rospy.Publisher('/saved_test/applied', TwistStamped, queue_size=1)
        enabled = rospy.Publisher('/saved_test/enabled', Bool, queue_size=1, latch=True)
        coverage = rospy.Publisher('/saved_test/rotation', Bool, queue_size=1)
        goals = rospy.Publisher('/saved_test/goal', PoseStamped, queue_size=1)
        poses = rospy.Publisher('/saved_test/initialpose', PoseWithCovarianceStamped, queue_size=1)

        def diag(msg):
            if msg.status:
                with lock:
                    state['cycles'].append({v.key: v.value for v in msg.status[0].values})

        def stop(msg):
            with lock:
                state['emergency'] = msg.data
                if msg.data:
                    state['enabled'] = False

        def command(msg):
            with lock:
                state['command'] = (msg.linear.x, msg.angular.z)

        subs = [rospy.Subscriber('/saved_test/grid', OccupancyGrid, lambda m: state.update(grid=m), queue_size=1),
                rospy.Subscriber('/saved_test/path', ROSPath, lambda m: state.update(path=m), queue_size=1),
                rospy.Subscriber('/saved_test/ready', Bool, lambda m: state.update(ready=m.data), queue_size=1),
                rospy.Subscriber('/saved_test/saved_cloud', PointCloud2, lambda m: state.update(cloud=m), queue_size=1),
                rospy.Subscriber('/saved_test/cmd', Twist, command, queue_size=1),
                rospy.Subscriber('/saved_test/emergency', Bool, stop, queue_size=1),
                rospy.Subscriber('/saved_test/local_diagnostics', DiagnosticArray, diag, queue_size=1),
                rospy.Subscriber('/saved_test/arrive', Bool, lambda m: state.update(arrived=m.data), queue_size=1)]
        bundle = load_bundle(args.map_file) if args.map_file else None
        # A different origin and 30-degree pitched LIO frame after restart.
        cr = np.array([[math.cos(.52), 0., math.sin(.52)], [0., 1., 0.],
                       [-math.sin(.52), 0., math.cos(.52)]])
        ct = np.array([.8, -.4, .2])
        ar, at = manual_alignment(-2.5, 0., 0., cr, ct, bundle['metadata']) if bundle else (np.eye(3), np.zeros(3))

        def loop():
            previous, last_scan, last_cloud = time.monotonic(), 0., 0.
            while running[0] and not rospy.is_shutdown():
                now = time.monotonic()
                dt, previous = min(.04, now-previous), now
                with lock:
                    if args.phase == 'load':
                        action = state['command'] if state['enabled'] else (0., 0.)
                        v, w = plant.apply(action, state['pose'][2], dt, emergency=not state['enabled'])
                        state['pose'][0] += v*math.cos(state['pose'][2])*dt
                        state['pose'][1] += v*math.sin(state['pose'][2])*dt
                        state['pose'][2] += w*dt
                    else:
                        v, w = 0., 0.
                    p = state['pose'][:]
                    if state['active']:
                        gap = world.clearance(p)
                        state['min_clearance'] = min(state['min_clearance'], gap)
                        state['collisions'] += int(gap <= 0.)
                        state['trace'].append([now, *p, v, w, gap])
                stamp = rospy.Time.now()
                tf = TransformStamped()
                tf.header.frame_id, tf.child_frame_id, tf.header.stamp = (lio if bundle else frame), base, stamp
                r = ar.T@yaw_rotation(p[2]) if bundle else yaw_rotation(p[2])
                xyz = ar.T@(np.array([p[0], p[1], 0.])-at) if bundle else np.array([p[0], p[1], 0.])
                tf.transform.translation.x, tf.transform.translation.y, tf.transform.translation.z = xyz
                (tf.transform.rotation.x, tf.transform.rotation.y,
                 tf.transform.rotation.z, tf.transform.rotation.w) = quaternion_from_matrix(r)
                if state['emit_tf']:
                    dynamic.sendTransform(tf)
                applied = TwistStamped()
                applied.header.stamp, applied.header.frame_id = stamp, base
                applied.twist.linear.x, applied.twist.angular.z = v, w
                feedback.publish(applied)
                enabled.publish(Bool(state['enabled']))
                coverage.publish(Bool(False))
                if now-last_scan >= .1:
                    ranges, points = world.scan(p)
                    scan = LaserScan()
                    scan.header.stamp, scan.header.frame_id = stamp, base
                    scan.angle_min, scan.angle_max, scan.angle_increment = -math.pi/2, math.pi/2, math.pi/360
                    scan.range_min, scan.range_max, scan.ranges = .05, 8., ranges[180:541]
                    scans.publish(scan)
                    if args.phase == 'mapping':
                        floor = [(p[0]+x, p[1]+y, 0.) for x in np.linspace(-2., 2., 18)
                                 for y in np.linspace(-2., 2., 18) if world.point_clearance(p[0]+x, p[1]+y) > .05]
                        clouds.publish(point_cloud2.create_cloud_xyz32(Header(stamp=stamp, frame_id=frame),
                            [(x, y, .35) for x, y in points]+floor))
                    last_scan = now
                time.sleep(.02)

        publisher = threading.Thread(target=loop, daemon=True)
        publisher.start()

        def wait(predicate, timeout=10., label='condition'):
            until = time.monotonic()+timeout
            while time.monotonic() < until:
                if predicate():
                    return
                failed = [n for n, p in processes.items() if p.poll() is not None]
                if failed:
                    raise RuntimeError('Child exited: '+str(failed))
                time.sleep(.05)
            raise RuntimeError('Timeout waiting for '+label)

        def select(x, y):
            goal = PoseStamped()
            goal.header.frame_id, goal.header.stamp = frame, rospy.Time.now()
            goal.pose.position.x, goal.pose.position.y, goal.pose.orientation.w = x, y, 1.
            goals.publish(goal)

        def mark():
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id, msg.header.stamp = frame, rospy.Time.now()
            p = state['pose']
            msg.pose.pose.position.x, msg.pose.pose.position.y = p[:2]
            msg.pose.pose.orientation.z, msg.pose.pose.orientation.w = math.sin(p[2]/2), math.cos(p[2]/2)
            poses.publish(msg)

        if args.phase == 'mapping':
            for key, value in dict(resolution=.05, width=20., height=16., map_frame=frame,
                base_frame=base, sensor_frame=laser, output_directory=str(out/'2d'),
                output_directory_3d=str(out/'3d')).items():
                rospy.set_param('/saved_test/mapper/'+key, value)
            start('mapper', [sys.executable, str(ROOT/'scripts/fastlio_grid_map.py'), '__ns:=/saved_test',
                            '__name:=mapper', 'cloud:=/saved_test/cloud', 'map:=/saved_test/grid'])
            for p in [[-3., -2., 0.], [-3., 2., 0.], [3., 2., math.pi], [3., -2., math.pi], scenario['initial_pose']]:
                state['pose'] = p[:]
                time.sleep(1.5)
            wait(lambda: state['grid'] is not None, label='observed grid')
            rospy.wait_for_service('/saved_test/mapper/save_map', timeout=5.)
            response = rospy.ServiceProxy('/saved_test/mapper/save_map', Trigger)()
            if not response.success:
                raise RuntimeError(response.message)
            exported = load_bundle(response.message)
            result.update(map_file=response.message, pcd_file=exported['pcd'],
                          saved_points=len(exported['points']),
                          unknown_cells=int(np.sum(exported['grid'] < 0)),
                          separate_directories=Path(exported['pcd']).parent != Path(response.message).parent,
                          passed=bool(len(exported['points']) > 100 and np.any(exported['grid'] < 0)))
        else:
            for key, value in dict(map_file=str(args.map_file), map_frame=frame, lio_frame=lio, base_frame=base).items():
                rospy.set_param('/saved_test/saved/'+key, value)
            start('saved', [sys.executable, str(ROOT/'scripts/saved_map_navigation.py'), '__ns:=/saved_test',
                '__name:=saved', 'map:=/saved_test/grid', 'saved_cloud:=/saved_test/saved_cloud',
                'initialpose:=/saved_test/initialpose', 'bridge_enabled:=/saved_test/enabled',
                'localization_ready:=/saved_test/ready', 'emergency_stop:=/saved_test/emergency'])
            for key, value in dict(config_file=str(ROOT/'config/fw_mini_dual_ackermann_navigation.yaml'),
                map_frame=frame, base_frame=base, localization_ready_topic='/saved_test/ready',
                planner=dict(safety_margin=.45, clearance_weight=6., preferred_clearance=.6,
                             corner_cut=.6, path_spacing=.03, planning_timeout=3.)).items():
                rospy.set_param('/saved_test/global/'+key, value)
            start('global', [sys.executable, str(ROOT/'scripts/fw_mini_global_planner.py'), '__ns:=/saved_test',
                '__name:=global', 'map:=/saved_test/grid', 'initial_path:=/saved_test/path',
                'goal:=/saved_test/goal', 'goal_compat:=/saved_test/unused'])
            binary = os.environ.get('NEUPAN_OMNI_NODE_BINARY')
            if not binary:
                from roslib.packages import find_node
                binary = find_node('neupan_cpp_ros1', 'neupan_node')[0]
            for key, value in dict(config_file=str(ROOT/'config/fw_mini_dual_ackermann_navigation.yaml'),
                dune_checkpoint=str(ROOT/'models/fw_mini.bin'), map_frame=frame, base_frame=base, lidar_frame=base,
                external_path_timeout=1.2, applied_cmd_topic='/saved_test/applied', motion_enabled_topic='/saved_test/enabled',
                rotation_clearance_topic='/saved_test/rotation', feedback_linear_tolerance=.003,
                feedback_angular_tolerance=.02, forward_speed_limit=.18, control_rate=10.,
                scan_timeout=.5, pose_timeout=.5, scan_range_min=.05, scan_range_max=8.).items():
                rospy.set_param('/saved_test/local/'+key, value)
            start('local', [binary, '__ns:=/saved_test', '__name:=local', '/scan:=/saved_test/scan',
                '/initial_path:=/saved_test/path', '/neupan_cmd_vel:=/saved_test/cmd',
                '/neupan_arrive:=/saved_test/arrive', '/neupan_diagnostics:=/saved_test/local_diagnostics',
                '/neupan_emergency_stop:=/saved_test/emergency'])
            wait(lambda: state['grid'] is not None and state['cloud'] is not None and goals.get_num_connections(),
                 label='loaded 2D/3D publications')
            np.testing.assert_array_equal(np.array(state['grid'].data).reshape(bundle['grid'].shape), bundle['grid'])
            result['loaded_grid_matches'] = True
            result['loaded_3d_points'] = state['cloud'].width
            select(2.5, 0.)
            time.sleep(1.)
            result['pre_initialization_stops'] = bool(not state['ready'] and state['path'] is not None and
                not state['path'].poses and np.linalg.norm(state['command']) < 1e-8 and
                not buffer.can_transform(frame, base, rospy.Time(0)))
            mark()
            wait(lambda: state['ready'], label='manual initial pose')
            tf = buffer.lookup_transform(frame, base, rospy.Time(0), rospy.Duration(1.))
            result['initial_pose_error'] = math.hypot(tf.transform.translation.x+2.5, tf.transform.translation.y)
            select(2.5, 0.)
            wait(lambda: state['path'] is not None and len(state['path'].poses) > 2 and not state['emergency'],
                 label='safe global path after initialization')
            state.update(enabled=True, active=True)
            started = time.monotonic()
            wait(lambda: state['arrived'] and math.dist(state['pose'][:2], [2.5, 0.]) < .12,
                 timeout=95., label='C++ navigation arrival')
            result.update(arrived=True, travel_seconds=time.monotonic()-started,
                final_pose=state['pose'][:], goal_error=math.dist(state['pose'][:2], [2.5, 0.]),
                collision_count=state['collisions'], min_true_clearance=state['min_clearance'])
            # Initial-pose edits must never move the TF under an enabled vehicle.
            mark()
            time.sleep(1.)
            result['enabled_pose_edit_stops'] = bool(not state['enabled'] and not state['ready'] and
                state['path'] is not None and not state['path'].poses)
            time.sleep(.6)
            mark()
            wait(lambda: state['ready'], label='stationary reinitialization')
            time.sleep(.4)
            result['old_goal_not_resumed'] = bool(not state['enabled'] and state['path'] is not None and not state['path'].poses)
            select(3.5, .15)
            wait(lambda: state['path'] is not None and len(state['path'].poses) > 2 and not state['emergency'])
            state['enabled'] = True
            wait(lambda: state['command'][0] > .03, label='second movement')
            state['emit_tf'] = False
            time.sleep(1.4)
            result['odometry_loss_stops'] = bool(not state['ready'] and not state['enabled'] and np.linalg.norm(state['command']) < 1e-8)
            state['emit_tf'] = True
            time.sleep(.9)
            result['odometry_return_requires_new_pose'] = not state['ready']
            mark()
            wait(lambda: state['ready'], label='new initial pose after odometry loss')
            select(3.5, .15)
            wait(lambda: state['path'] is not None and len(state['path'].poses) > 2 and not state['emergency'])
            state['enabled'] = True
            wait(lambda: state['command'][0] > .03, label='movement before loader loss')
            os.killpg(processes['saved'].pid, signal.SIGKILL)
            processes['saved'].wait(timeout=3.)
            time.sleep(1.5)
            result['localizer_loss_stops'] = bool(not state['enabled'] and np.linalg.norm(state['command']) < 1e-8 and
                                                   state['path'] is not None and not state['path'].poses)
            solved = [d for d in state['cycles'] if int(d.get('solver_status', '-1')) != -1]
            result['qp_failed_cycles'] = sum(d.get('solved') != 'true' for d in solved)
            result['planner_mean_ms'] = float(np.mean([float(d['planner_ms']) for d in solved])) if solved else None
            checks = ['loaded_grid_matches', 'pre_initialization_stops', 'arrived', 'enabled_pose_edit_stops',
                      'old_goal_not_resumed', 'odometry_loss_stops', 'odometry_return_requires_new_pose', 'localizer_loss_stops']
            result['passed'] = bool(all(result[k] for k in checks) and result['collision_count'] == 0 and
                                    result['min_true_clearance'] > .4 and result['qp_failed_cycles'] == 0 and
                                    result['initial_pose_error'] < .01)
            np.savetxt(out/'trajectory.csv', state['trace'], delimiter=',',
                       header='wall_time,x,y,yaw,v,w,true_clearance', comments='')
        topics = server.getSystemState('/saved_map_test')[2][0]
        result['physical_command_topics'] = [n for n, _ in topics if n in ('/ctrl_cmd', '/cmd_vel', '/neupan_cmd_vel')]
        result['passed'] &= not result['physical_command_topics']
    except Exception as exc:
        result['error'] = repr(exc)
    finally:
        running[0] = False
        for process in reversed(list(processes.values())):
            stop_owned(process)
        for handle in handles:
            handle.close()
    (out/'summary.json').write_text(json.dumps(result, indent=2)+'\n')
    print(json.dumps(result, indent=2), flush=True)
    return 0 if result['passed'] else 1


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--phase', choices=['mapping', 'load'])
    parser.add_argument('--map-file', type=Path)
    args = parser.parse_args()
    if args.phase:
        return phase(args)
    out = args.output.expanduser().resolve()
    out.mkdir(parents=True, exist_ok=False)
    results = {}
    for name in ('mapping', 'load'):
        command = [sys.executable, str(Path(__file__).resolve()), '--phase', name, '--output', str(out/name)]
        if name == 'load':
            command += ['--map-file', results['mapping']['map_file']]
        with (out/(name+'_process.log')).open('w') as handle:
            completed = subprocess.run(command, stdout=handle, stderr=subprocess.STDOUT, timeout=150.)
        results[name] = json.loads((out/name/'summary.json').read_text())
        if completed.returncode:
            break
    results['passed'] = len(results) == 2 and all(x['passed'] for x in results.values())
    (out/'summary.json').write_text(json.dumps(results, indent=2)+'\n')
    print(json.dumps(results, indent=2), flush=True)
    return 0 if results['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
