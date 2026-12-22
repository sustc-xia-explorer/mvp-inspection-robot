#!/usr/bin/env python3
"""Private-master ROS acceptance run for the 2026-12-14 indoor matrix.

This is the same real chain used by test/validate_dynamic_ros.py (virtual
sensor -> PointCloud2 -> pointcloud_to_laserscan -> C++ neupan_node -> virtual
dual-ackermann chassis), extended with full-chain topic evidence, TF timestamp
checks, a per-run rosbag, and the indoor metrics analyser.
"""
import argparse
import collections
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import xmlrpc.client

import yaml

PACKAGE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(Path(__file__).resolve().parent))
from dynamic_checks import check_motion  # noqa: E402

BAG_TOPICS = [
    '/neupan_dynamic_sim/scan', '/neupan_dynamic_sim/obstacle_cloud',
    '/neupan_dynamic_sim/confirmed_obstacles', '/neupan_dynamic_sim/local_route',
    '/neupan_dynamic_sim/neupan_plan', '/neupan_dynamic_sim/neupan_ref_state',
    '/neupan_dynamic_sim/initial_path', '/neupan_dynamic_sim/neupan_initial_path',
    '/neupan_dynamic_sim/dynamic_prediction', '/neupan_dynamic_sim/dune_points',
    '/neupan_dynamic_sim/nrmp_points', '/neupan_dynamic_sim/planner_robot',
    '/neupan_dynamic_sim/vehicle', '/neupan_dynamic_sim/obstacles',
    '/neupan_dynamic_sim/live_obstacles', '/neupan_dynamic_sim/actual_path',
    '/neupan_dynamic_sim/footprint', '/neupan_dynamic_sim/avoidance_status',
    '/neupan_dynamic_sim/cmd_vel', '/neupan_dynamic_sim/applied_cmd_vel',
    '/neupan_dynamic_sim/diagnostics', '/neupan_dynamic_sim/neupan_arrive',
    '/neupan_dynamic_sim/emergency_stop', '/neupan_dynamic_sim/map',
    '/neupan_dynamic_sim/odom', '/tf', '/tf_static',
]


def stop_session(process, name='process'):
    for sig, grace in ((signal.SIGINT, 22), (signal.SIGTERM, 8), (signal.SIGKILL, 5)):
        if process.poll() is not None:
            return None
        try:
            os.killpg(process.pid, sig)
            process.wait(timeout=grace)
            return None
        except ProcessLookupError:
            return None
        except subprocess.TimeoutExpired:
            continue
    return '%s %d did not exit' % (name, process.pid)


def bag_info(path):
    import rosbag
    with rosbag.Bag(str(path), 'r') as bag:
        info = bag.get_type_and_topic_info()
        topics = {name: dict(messages=item.message_count, type=item.msg_type)
                  for name, item in info.topics.items()}
        return dict(path=str(path), size=path.stat().st_size,
                    duration_s=bag.get_end_time() - bag.get_start_time(),
                    total_messages=sum(x['messages'] for x in topics.values()),
                    topics=topics)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario', type=Path, required=True)
    parser.add_argument('--config', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--seconds', type=float, default=135.0)
    parser.add_argument('--fastlio', action='store_true', help='Use ROS1 FAST-LIO with simulated Livox messages')
    parser.add_argument('--rviz', action='store_true')
    parser.add_argument('--fixed-speed', action='store_true')
    parser.add_argument('--no-bag', action='store_true')
    parser.add_argument('--label', default='')
    args = parser.parse_args()
    stop_file = PACKAGE.parent / 'STOP_SIMULATION'
    if stop_file.exists():
        print('STOP_SIMULATION present: %s' % stop_file, file=sys.stderr)
        return 3
    if args.rviz and not os.environ.get('DISPLAY'):
        parser.error('RViz needs DISPLAY (this IPC has no Xvfb/display)')
    sys.path.insert(0,str(PACKAGE/'scripts'))
    import fw_mini_sim_sensor as mid
    scenario = yaml.safe_load(args.scenario.read_text())
    scenario['sensor']=mid.sensor_config()
    validation = scenario.get('validation', {})
    planner = yaml.safe_load(args.config.read_text())
    primary = planner.get('dynamic_avoidance', {}).get('nrmp_primary', False)
    approach_enabled = not args.fixed_speed and not primary
    args.output = args.output.resolve()
    args.output.mkdir(parents=True, exist_ok=False)
    (args.output / 'scenario_snapshot.yaml').write_text(yaml.safe_dump(scenario,sort_keys=False))
    mid.save_metadata(args.output,fastlio=args.fastlio)
    (args.output / 'config_snapshot.yaml').write_text(args.config.read_text())
    node_bin = subprocess.check_output(
        ['catkin_find', '--first-only', '--libexec', 'neupan_cpp_ros1',
         'neupan_node']).decode().strip()
    node_sha = hashlib.sha256(Path(node_bin).read_bytes()).hexdigest()
    meta = dict(label=args.label or scenario.get('replay_name', args.scenario.stem),
                scenario=str(args.scenario.resolve()), config=str(args.config.resolve()),
                config_sha256=hashlib.sha256(args.config.read_bytes()).hexdigest(),
                scenario_sha256=hashlib.sha256(args.scenario.read_bytes()).hexdigest(),
                node_binary=node_bin, node_sha256=node_sha,
                ros_version=os.environ.get('ROS_VERSION'),
                seconds=args.seconds, bag=not args.no_bag,
                started=time.strftime('%Y-%m-%dT%H:%M:%S'))
    (args.output / 'run_meta.json').write_text(json.dumps(meta, indent=2) + '\n')

    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:%d' % port
    os.environ['ROS_IP'] = '127.0.0.1'
    os.environ.pop('ROS_HOSTNAME', None)
    os.environ.pop('ROS_NAMESPACE', None)
    os.environ['ROS_HOME'] = str(args.output / 'ros_home')
    os.environ['ROS_LOG_DIR'] = str(args.output / 'ros_logs')
    import rospy
    import tf2_ros
    from diagnostic_msgs.msg import DiagnosticArray
    from nav_msgs.msg import OccupancyGrid, Path as RosPath
    from sensor_msgs.msg import PointCloud2, LaserScan
    from sensor_msgs import point_cloud2
    from std_msgs.msg import Bool
    from visualization_msgs.msg import Marker, MarkerArray
    from geometry_msgs.msg import Twist, TwistStamped, PolygonStamped

    counts = collections.Counter()
    nonempty = collections.Counter()
    max_points = collections.Counter()
    stamps = collections.defaultdict(set)
    diagnostics, plans, local_routes, forecasts, confirmed = [], [], [], [], []
    path_hashes = []
    commands, diagnostics_raw = [], []
    arrived = False
    tf_ok = tf_total = base_ok = 0
    tf_errors = []

    def counted(msg, kind):
        counts[kind] += 1
        if hasattr(msg, 'header'):
            stamps[kind].add(msg.header.stamp.to_nsec())
        if kind in ('cloud', 'confirmed'):
            if msg.width:
                nonempty[kind] += 1
                max_points[kind] = max(max_points[kind], msg.width)
                if kind == 'confirmed':
                    pts = list(point_cloud2.read_points(
                        msg, field_names=('x', 'y'), skip_nans=True))
                    if len(confirmed) < 400:
                        confirmed.append([msg.header.stamp.to_nsec(),
                                          [[round(x, 3), round(y, 3)]
                                           for x, y in pts[::max(1, len(pts) // 80)]]])
        elif kind in ('scan', 'feedback', 'cmd', 'ref_state', 'initial_path', 'plan',
                      'local_route', 'arrive', 'emergency', 'vehicle', 'obstacles',
                      'live_obstacles', 'actual_path', 'map'):
            nonempty[kind] += 1

    def route(msg, kind):
        if not msg.poses:
            return
        points = [[round(p.pose.position.x, 4), round(p.pose.position.y, 4)]
                  for p in msg.poses]
        target = plans if kind == 'plan' else local_routes
        if kind == 'plan' or not local_routes or points != local_routes[-1][1]:
            target.append([msg.header.stamp.to_nsec(), points])
        counts[kind] += 1
        nonempty[kind] += 1

    def forecast(msg):
        arrows = []
        for marker in msg.markers:
            if marker.ns == 'predicted_displacement' and len(marker.points) == 2:
                arrows.append([round(v, 4) for p in marker.points for v in (p.x, p.y)])
            if marker.ns == 'predicted_route_buffer' and marker.points:
                counts['buffers'] += 1
            if (marker.ns == 'prediction_samples' and
                    len(marker.points) == planner['receding'] + 1):
                counts['stage_forecasts'] += 1
        if msg.markers:
            forecasts.append([msg.markers[0].header.stamp.to_nsec(), arrows])
            counts['dynamic_prediction'] += 1
            nonempty['dynamic_prediction'] += 1
            if arrows:
                counts['forecast_frames'] += 1

    def markers(msg, kind):
        counts[kind] += 1
        if msg.markers:
            nonempty[kind] += 1

    def marker(msg, kind):
        counts[kind] += 1
        if msg.header.stamp.to_nsec() != 0:
            nonempty[kind] += 1

    def footprint(msg):
        counts['footprint'] += 1
        if msg.polygon.points:
            nonempty['footprint'] += 1

    def command(msg, kind):
        counts[kind] += 1
        nonempty[kind] += 1
        if kind == 'cmd':
            commands.append((msg.linear.x, msg.angular.z))

    def count_only(msg, kind):
        counts[kind] += 1
        if getattr(msg, 'poses', None):
            nonempty[kind] += 1

    def diagnostic(msg):
        for status in msg.status:
            row = dict(time=msg.header.stamp.to_sec(), message=status.message,
                       **{v.key: v.value for v in status.values})
            diagnostics_raw.append(row)

    def arrival(msg):
        nonlocal arrived
        arrived = arrived or msg.data
        counted(msg, 'arrive')

    def path(msg, kind):
        if msg.poses:
            points = [[p.pose.position.x, p.pose.position.y] for p in msg.poses]
            path_hashes.append(hashlib.sha256(json.dumps(points).encode()).hexdigest())
            nonempty[kind] += 1

    def tf_scan(msg):
        nonlocal tf_ok, tf_total, base_ok
        tf_total += 1
        stamp = msg.header.stamp
        try:
            buffer.lookup_transform('neupan_dynamic_sim/map',
                                    'neupan_dynamic_sim/laser', stamp, rospy.Duration(0.01))
            tf_ok += 1
        except Exception as exc:  # noqa: BLE001
            if len(tf_errors) < 5:
                tf_errors.append('laser: %s' % exc)
        try:
            buffer.lookup_transform('neupan_dynamic_sim/map',
                                    'neupan_dynamic_sim/base_link', stamp, rospy.Duration(0.01))
            base_ok += 1
        except Exception as exc:  # noqa: BLE001
            if len(tf_errors) < 5:
                tf_errors.append('base: %s' % exc)

    processes, streams, subs = [], [], []
    bag = None
    try:
        master_log = (args.output / 'master.log').open('w')
        streams.append(master_log)
        core = subprocess.Popen(['roscore', '-p', str(port)], stdout=master_log,
                                stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(core)
        master = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
        ready = False
        for _ in range(120):
            if core.poll() is not None:
                raise RuntimeError('Private ROS master failed; see master.log')
            try:
                if master.getPid('/indoor_validation')[0] == 1:
                    ready = True
                    break
            except OSError:
                pass
            time.sleep(0.1)
        if not ready:
            raise RuntimeError('Private ROS master timeout')
        rospy.init_node('indoor_validation', anonymous=True, disable_signals=True)
        buffer = tf2_ros.Buffer(cache_time=rospy.Duration(30.0))
        listener = tf2_ros.TransformListener(buffer)
        ns = '/neupan_dynamic_sim/'
        subs = [
            rospy.Subscriber(ns + 'diagnostics', DiagnosticArray, diagnostic, queue_size=100),
            rospy.Subscriber(ns + 'local_route', RosPath, route, callback_args='local_route', queue_size=4),
            rospy.Subscriber(ns + 'neupan_plan', RosPath, route, callback_args='plan', queue_size=4),
            rospy.Subscriber(ns + 'neupan_ref_state', RosPath,
                             lambda m: counted(m, 'ref_state'), queue_size=4),
            rospy.Subscriber(ns + 'dynamic_prediction', MarkerArray, forecast, queue_size=4),
            rospy.Subscriber(ns + 'cmd_vel', Twist, command, callback_args='cmd', queue_size=10),
            rospy.Subscriber(ns + 'applied_cmd_vel', TwistStamped,
                             lambda m: counted(m, 'feedback'), queue_size=10),
            rospy.Subscriber(ns + 'neupan_arrive', Bool, arrival, queue_size=5),
            rospy.Subscriber(ns + 'initial_path', RosPath,
                             lambda m: path(m, 'initial_path'), queue_size=5),
            rospy.Subscriber(ns + 'neupan_initial_path', RosPath,
                             lambda m: count_only(m, 'neupan_initial_path'), queue_size=5),
            rospy.Subscriber(ns + 'obstacle_cloud', PointCloud2,
                             lambda m: counted(m, 'cloud'), queue_size=3),
            rospy.Subscriber(ns + 'confirmed_obstacles', PointCloud2,
                             lambda m: counted(m, 'confirmed'), queue_size=3),
            rospy.Subscriber(ns + 'scan', LaserScan, lambda m: (counted(m, 'scan'), tf_scan(m)),
                             queue_size=5),
            rospy.Subscriber(ns + 'dune_points', MarkerArray,
                             lambda m: markers(m, 'dune_points'), queue_size=3),
            rospy.Subscriber(ns + 'nrmp_points', MarkerArray,
                             lambda m: markers(m, 'nrmp_points'), queue_size=3),
            rospy.Subscriber(ns + 'planner_robot', Marker,
                             lambda m: marker(m, 'planner_robot'), queue_size=3),
            rospy.Subscriber(ns + 'vehicle', MarkerArray,
                             lambda m: markers(m, 'vehicle'), queue_size=3),
            rospy.Subscriber(ns + 'obstacles', MarkerArray,
                             lambda m: markers(m, 'obstacles'), queue_size=3),
            rospy.Subscriber(ns + 'live_obstacles', MarkerArray,
                             lambda m: markers(m, 'live_obstacles'), queue_size=3),
            rospy.Subscriber(ns + 'footprint', PolygonStamped, footprint, queue_size=3),
            rospy.Subscriber(ns + 'avoidance_status', Marker,
                             lambda m: marker(m, 'avoidance_status'), queue_size=3),
            rospy.Subscriber(ns + 'actual_path', RosPath,
                             lambda m: counted(m, 'actual_path'), queue_size=3),
            rospy.Subscriber(ns + 'map', OccupancyGrid,
                             lambda m: counted(m, 'map'), queue_size=1),
            rospy.Subscriber(ns + 'emergency_stop', Bool,
                             lambda m: counted(m, 'emergency'), queue_size=2),
        ]
        if not args.no_bag:
            bag_log = (args.output / 'bag.log').open('w')
            streams.append(bag_log)
            bag = subprocess.Popen(['rosbag', 'record', '-q', '--lz4',
                                    '-O', str(args.output / 'run.bag')] + BAG_TOPICS +
                                   ([ns+'livox/lidar',ns+'livox/imu',ns+'lio/odometry',
                                     ns+'livox/lidar_local'] if args.fastlio else []),
                                   stdout=bag_log, stderr=subprocess.STDOUT,
                                   start_new_session=True)
            time.sleep(0.5)
            if bag.poll() is not None:
                raise RuntimeError('rosbag record failed; see bag.log')
        launch_log = (args.output / 'launch.log').open('w')
        streams.append(launch_log)
        launch = subprocess.Popen([
            'roslaunch', str(PACKAGE / 'launch/sim_dynamic_avoidance.launch'),
            'fastlio:=' + str(args.fastlio).lower(),
            'use_rviz:=' + str(args.rviz).lower(), 'auto_goal:=true',
            'scenario_file:=' + str(args.scenario.resolve()),
            'dynamic_approach_speed:=' + str(approach_enabled).lower(),
            'config_file:=' + str(args.config.resolve()),
            'output:=' + str(args.output / 'world')],
            stdout=launch_log, stderr=subprocess.STDOUT, start_new_session=True)
        processes.append(launch)
        start = time.monotonic()
        started_motion = None
        while time.monotonic() - start < args.seconds:
            if launch.poll() is not None:
                raise RuntimeError('Virtual ROS launch exited; see launch.log')
            if diagnostics_raw and started_motion is None:
                started_motion = time.monotonic()
            if started_motion and time.monotonic() - started_motion >= validation.get('seconds', args.seconds):
                break
            if arrived:
                time.sleep(0.5)
                break
            trajectory = args.output / 'world/trajectory.csv'
            if trajectory.exists():
                with trajectory.open('rb') as stream:
                    stream.seek(max(0, stream.seek(0, 2) - 2048))
                    lines = stream.read().splitlines()
                if lines and b'True' in lines[-1].split(b',')[10:11]:
                    break
            time.sleep(0.15)
        state = master.getSystemState('/indoor_validation')[2]
        publishers = [name for name, _ in state[0]]
        forbidden = {'/ctrl_cmd', '/neupan_cmd_vel', '/neupan_emergency_stop',
                     '/neupan_proximity_stop', '/cmd_vel'}
        if forbidden.intersection(publishers):
            raise RuntimeError('Unexpected vehicle publisher')
        rviz_topics = [name for name, nodes in state[1] if '/neupan_dynamic_rviz' in nodes]
        rviz_ready = all(ns + topic in rviz_topics for topic in
                         ('vehicle', 'live_obstacles', 'confirmed_obstacles',
                          'dynamic_prediction', 'initial_path', 'local_route',
                          'neupan_plan', 'actual_path'))
        final = dict(
            arrived_signal=arrived, counts=dict(counts), nonempty=dict(nonempty),
            max_points=dict(max_points), rviz_requested=args.rviz,
            rviz_verified=rviz_ready, rviz_topics=rviz_topics,
            matched_cloud_scan_timestamps=len(stamps['cloud'] & stamps['scan']),
            matched_scan_confirmed_timestamps=len(stamps['scan'] & stamps['confirmed']),
            static_path_unique_hashes=len(set(path_hashes)),
            master_uri=os.environ['ROS_MASTER_URI'],
            physical_control_publishers_absent=True,
            publisher_topics=publishers, elapsed_seconds=time.monotonic() - start,
            tf_checks=dict(scan_total=tf_total, laser_ok=tf_ok, base_ok=base_ok,
                           laser_ratio=(tf_ok / tf_total if tf_total else 0.0),
                           base_ratio=(base_ok / tf_total if tf_total else 0.0),
                           errors=tf_errors))
    finally:
        for sub in subs:
            sub.unregister()
        cleanup_errors = []
        if bag is not None:
            try:
                err = stop_session(bag, 'rosbag')
                if err:
                    cleanup_errors.append(err)
            except OSError as exc:
                cleanup_errors.append(str(exc))
        if rospy.core.is_initialized():
            rospy.signal_shutdown('private indoor test complete')
        for process in reversed(processes):
            try:
                err = stop_session(process, 'sim')
                if err:
                    cleanup_errors.append(err)
            except (OSError, RuntimeError) as exc:
                cleanup_errors.append(str(exc))
        for stream in streams:
            stream.close()
        (args.output / 'diagnostics.json').write_text(
            json.dumps(diagnostics_raw, indent=2) + '\n')
        (args.output / 'replay.json').write_text(json.dumps(
            dict(routes=local_routes, plans=plans, forecasts=forecasts,
                 confirmed=confirmed), separators=(',', ':')) + '\n')
        if cleanup_errors:
            raise RuntimeError(', '.join(cleanup_errors))
    if not (args.output / 'world/summary.json').is_file():
        raise RuntimeError('Virtual chassis shutdown did not save summary.json. Check launch.log.')
    world = json.loads((args.output / 'world/summary.json').read_text())
    start_goal = world['goals'][0]['wall_seconds'] if world['goals'] else float('inf')
    with (args.output / 'world/trajectory.csv').open() as stream:
        import csv
        samples = [(float(row['wall_seconds']) - start_goal, float(row['x']),
                    float(row['applied_v']), float(row['applied_w']))
                   for row in csv.DictReader(stream)
                   if float(row['wall_seconds']) >= start_goal]
    checks = check_motion(samples, validation, world['arrived'])
    failures = sum(row.get('solved') != 'true' and row.get('solver_status') != '-1'
                   for row in diagnostics_raw)
    velocities = planner['robot']['max_speed']
    commands_ok = bool(commands) and all(
        -1e-5 <= v <= velocities[0] + 1e-5 and abs(w) <= velocities[1] + 1e-5
        for v, w in commands)
    solved = [float(x['planner_ms']) for x in diagnostics_raw if x.get('solved') == 'true']
    scan_stamps = stamps['scan']
    scan_hz = ((len(scan_stamps) - 1) * 1e9 / (max(scan_stamps) - min(scan_stamps))
               if len(scan_stamps) > 1 else 0.0)
    tracks = max([int(row.get('dynamic_tracks', 0)) for row in diagnostics_raw] + [0])
    # NRMP has separate time stages instead of a spatial union buffer.
    forecast_evidence = 'stage_forecasts' if primary else 'buffers'
    observed = bool(counts['forecast_frames'] and counts[forecast_evidence] and tracks)
    policy_ok = not primary or (bool(diagnostics_raw) and all(
        row.get('nrmp_primary') == 'true' and row.get('approach_limited') == 'false'
        for row in diagnostics_raw))
    require_motion = planner.get('dynamic_avoidance', {}).get(
        'enabled', False) and validation.get('require_motion', True)
    run_info = json.loads((args.output / 'world/run.json').read_text())
    profile_sha = hashlib.sha256(args.config.read_bytes()).hexdigest()
    bag_data = None
    bag_ok = True
    if not args.no_bag:
        try:
            bag_data = bag_info(args.output / 'run.bag')
            required = {'/neupan_dynamic_sim/scan': 10,
                        '/neupan_dynamic_sim/obstacle_cloud': 10,
                        '/neupan_dynamic_sim/confirmed_obstacles': 10,
                        '/neupan_dynamic_sim/diagnostics': 10,
                        '/neupan_dynamic_sim/cmd_vel': 10,
                        '/neupan_dynamic_sim/applied_cmd_vel': 10,
                        '/neupan_dynamic_sim/local_route': 10,
                        '/neupan_dynamic_sim/neupan_plan': 10,
                        '/neupan_dynamic_sim/initial_path': 1,
                        '/neupan_dynamic_sim/vehicle': 10,
                        '/neupan_dynamic_sim/footprint': 10,
                        '/neupan_dynamic_sim/avoidance_status': 1,
                        '/tf': 10}
            bag_ok = all(bag_data['topics'].get(topic, {}).get('messages', 0) >= minimum
                         for topic, minimum in required.items())
            if require_motion:
                bag_ok = bag_ok and bag_data['topics'].get(
                    '/neupan_dynamic_sim/dynamic_prediction', {}).get('messages', 0) >= 1
            bag_data['required_ok'] = bag_ok
            (args.output / 'bag_info.json').write_text(
                json.dumps(bag_data, indent=2) + '\n')
        except Exception as exc:  # noqa: BLE001
            bag_ok = False
            bag_data = dict(error='%s: %s' % (type(exc).__name__, exc))
            (args.output / 'bag_info.json').write_text(
                json.dumps(bag_data, indent=2) + '\n')
    tf_checks = final['tf_checks']
    tf_ok_all = (tf_checks['scan_total'] >= 10 and tf_checks['laser_ratio'] >= 0.9
                 and tf_checks['base_ratio'] >= 0.9)
    pipeline_passed = (
        run_info['config_sha256'] == profile_sha and
        final['matched_cloud_scan_timestamps'] >= max(10, 0.9 * len(scan_stamps)) and
        scan_hz >= 0.9 * scenario['sensor']['rate'] and
        final['matched_scan_confirmed_timestamps'] >= max(10, 0.9 * len(scan_stamps)) and
        final['static_path_unique_hashes'] == 1 and len(solved) > 10 and commands_ok and
        counts['feedback'] > 10 and counts['local_route'] > 10 and counts['plan'] > 10 and
        world['pointcloud_input'] and tf_ok_all and bag_ok and
        nonempty.get('footprint', 0) >= 10 and counts.get('avoidance_status', 0) >= 1 and
        policy_ok and (not require_motion or observed) and
        (not args.rviz or rviz_ready))
    final.update(world=world, solved_diagnostic_samples=len(solved),
                 pipeline_passed=pipeline_passed, **checks,
                 profile=planner['profile'], profile_sha256=profile_sha,
                 scan_hz=scan_hz, qp_failures=failures, commands_in_bounds=commands_ok,
                 policy_ok=policy_ok, forecast_observed=observed, max_tracks=tracks,
                 approach_speed_enabled=approach_enabled,
                 approach_limited_cycles=sum(row.get('approach_limited') == 'true'
                                             for row in diagnostics_raw),
                 planner_max_ms=max(solved, default=None),
                 deadline_misses=sum(t > 1000 * planner.get('control_period', planner['step_time']) for t in solved),
                 planner_p95_ms=sorted(solved)[int(0.95 * len(solved))] if solved else None,
                 planner_mean_ms=sum(solved) / len(solved) if solved else None,
                 bag=bag_data, bag_required_ok=bag_ok, tf_checks=tf_checks,
                 node_binary=node_bin, node_sha256=node_sha,
                 avoidance_states=dict(collections.Counter(
                     row.get('avoidance_state', 'missing') for row in diagnostics_raw)),
                 stop_reasons=dict(collections.Counter(
                     row.get('stop_reason', 'missing') for row in diagnostics_raw)),
                 success=(arrived and world['collision_count'] == 0),
                 passed=(checks['motion_passed'] and checks['stopped_at_end'] and
                         arrived == world['arrived'] and world['collision_count'] == 0 and
                         failures == 0 and
                         world['min_true_clearance'] >= planner['collision_threshold'] and
                         pipeline_passed))
    (args.output / 'verification.json').write_text(
        json.dumps(final, indent=2, ensure_ascii=False) + '\n')
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    import indoor_dynamic_metrics
    metrics = None
    try:
        metrics = indoor_dynamic_metrics.analyze(args.output)
    except Exception as exc:  # noqa: BLE001
        (args.output / 'metrics_error.txt').write_text('%s: %s\n' %
                                                       (type(exc).__name__, exc))
    if metrics is not None:
        required_wait = float(validation.get('require_wait_seconds', 0.0))
        wait_ok = required_wait <= 0.0 or metrics.get('wait_max_s', 0.0) >= required_wait
        final['wait_required_s'] = required_wait
        final['wait_max_s'] = metrics.get('wait_max_s')
        final['wait_ok'] = wait_ok
        final['passed'] = bool(final['passed'] and wait_ok)
        (args.output / 'verification.json').write_text(
            json.dumps(final, indent=2, ensure_ascii=False) + '\n')
    print(json.dumps({key: final[key] for key in
                      ('arrived_signal', 'success', 'passed', 'pipeline_passed',
                       'qp_failures', 'elapsed_seconds')}, indent=2), flush=True)
    return 0 if final['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
