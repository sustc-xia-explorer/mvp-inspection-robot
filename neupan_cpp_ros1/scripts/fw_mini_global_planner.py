#!/usr/bin/env python3
"""Real-map 4WS A*: checked path heartbeats, TF goals and bounded replans."""
import copy
import math
from pathlib import Path
import sys
import threading
import time

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cloud_grid_mapping import rotation_matrix
from occupancy_grid_world import GridWorld


def remaining_path_safe(world, path, pose):
    points = np.asarray(path, dtype=float)
    i = int(np.argmin(np.linalg.norm(points-np.asarray(pose[:2]), axis=1)))
    if float(np.linalg.norm(points[i]-pose[:2])) > world.global_options.get('replan_deviation', .3):
        return False
    for j in range(max(0, i-1), len(points)):
        a, b = points[max(0, j-1)], points[min(len(points)-1, j+1)]
        yaw = math.atan2(b[1]-a[1], b[0]-a[0])
        if world.clearance([*points[j], yaw]) < world.margin:
            return False
    return True


def main():
    import rospy
    import tf2_ros
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid, Path as ROSPath
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from std_msgs.msg import Bool
    from std_srvs.srv import Trigger, TriggerResponse

    rospy.init_node('fw_mini_global_planner')
    config = yaml.safe_load(Path(rospy.get_param('~config_file')).read_text())
    options = rospy.get_param('~planner', {})
    frame, base = rospy.get_param('~map_frame', 'map'), rospy.get_param('~base_frame', 'base_link')
    map_timeout, pose_timeout = rospy.get_param('~map_timeout', 2.), rospy.get_param('~pose_timeout', .5)
    localization_topic = rospy.get_param('~localization_ready_topic', '')
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer)
    lock, wake = threading.RLock(), threading.Event()
    state = dict(map=None, revision=None, map_receipt=0., goal=None, generation=0,
                 path=None, status='waiting_for_map_and_goal', search_ms=0., backend='', alive=True,
                 localization_ready=False, localization_receipt=0.)
    pub = rospy.Publisher('initial_path', ROSPath, queue_size=1, latch=True)
    diag = rospy.Publisher('diagnostics', DiagnosticArray, queue_size=1)
    tf_errors = (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException)

    class PoseUnavailable(ValueError):
        pass

    def robot_pose():
        tf = buffer.lookup_transform(frame, base, rospy.Time(0), rospy.Duration(.03))
        age = (rospy.Time.now()-tf.header.stamp).to_sec()
        if tf.header.stamp.is_zero() or not -.1 <= age <= pose_timeout:
            raise PoseUnavailable('Robot TF is stale')
        t, q = tf.transform.translation, tf.transform.rotation
        if not all(math.isfinite(v) for v in (t.x, t.y, t.z)):
            raise PoseUnavailable('Robot TF translation is nonfinite')
        r = rotation_matrix([q.x, q.y, q.z, q.w])
        return [t.x, t.y, math.atan2(r[1, 0], r[0, 0])]

    def receive_map(msg):
        if msg.header.frame_id != frame or msg.info.width*msg.info.height != len(msg.data):
            with lock:
                state.update(map=None, path=None, status='invalid_map_frame_or_shape')
            return
        values = np.asarray(msg.data, dtype=np.int8)
        revision = (msg.info.width, msg.info.height, msg.info.resolution,
            msg.info.origin.position.x, msg.info.origin.position.y,
            msg.info.origin.orientation.z, msg.info.origin.orientation.w, hash(values.tobytes()))
        with lock:
            state.update(map=msg, revision=revision, map_receipt=time.monotonic())
        wake.set()

    def invalidate(message, clear_goal=False):
        with lock:
            state.update(path=None, status=message)
            if clear_goal:
                state['goal'] = None
                state['generation'] += 1
        empty = ROSPath()
        empty.header.frame_id, empty.header.stamp = frame, rospy.Time.now()
        pub.publish(empty)

    def localization_ok():
        with lock:
            return (not localization_topic or (state['localization_ready'] and
                    0 <= time.monotonic()-state['localization_receipt'] <= .6))

    def localization(msg):
        with lock:
            changed = state['localization_ready'] != msg.data
            state.update(localization_ready=msg.data, localization_receipt=time.monotonic())
            if not msg.data and (changed or state['goal'] is not None):
                invalidate('waiting_for_manual_initial_pose', clear_goal=True)
        wake.set()

    def goal(msg):
        try:
            if not localization_ok():
                raise ValueError('Mark the initial pose before selecting a goal')
            p = np.array([msg.pose.position.x, msg.pose.position.y, msg.pose.position.z])
            if not np.all(np.isfinite(p)) or not msg.header.frame_id:
                raise ValueError('Invalid goal')
            if msg.header.frame_id != frame:
                tf = buffer.lookup_transform(frame, msg.header.frame_id, msg.header.stamp, rospy.Duration(.1)).transform
                q, t = tf.rotation, tf.translation
                p = rotation_matrix([q.x, q.y, q.z, q.w])@p+np.array([t.x, t.y, t.z])
            with lock:
                state['generation'] += 1
                state.update(goal=(float(p[0]), float(p[1])), path=None, status='planning')
            invalidate('planning')
            wake.set()
        except (ValueError,) + tf_errors as exc:
            invalidate('invalid_goal: '+str(exc), clear_goal=True)

    def heartbeat(_):
        with lock:
            path = copy.copy(state['path'])
            grid, receipt, status = state['map'], state['map_receipt'], state['status']
            generation = state['generation']
            values = dict(profile=config.get('profile', ''), status=status,
                path_points=len(path) if path else 0, search_ms=state['search_ms'],
                backend=state['backend'], goal=state['goal'], unknown_policy='blocked',
                map_age_seconds=time.monotonic()-receipt if receipt else -1.)
        fresh = grid is not None and time.monotonic()-receipt <= map_timeout
        if not localization_ok():
            with lock:
                if state['goal'] is not None or state['path'] is not None:
                    invalidate('waiting_for_manual_initial_pose', clear_goal=True)
            fresh, status = False, 'waiting_for_manual_initial_pose'
        if fresh:
            age = (rospy.Time.now()-grid.header.stamp).to_sec()
            fresh = not grid.header.stamp.is_zero() and -.1 <= age <= map_timeout
        try:
            robot_pose()
        except (ValueError,) + tf_errors:
            fresh = False
        if not fresh:
            path = None
            if localization_ok():
                status = 'map_or_pose_stale'
        msg = ROSPath()
        msg.header.frame_id, msg.header.stamp = frame, rospy.Time.now()
        if path:
            for i, (x, y) in enumerate(path):
                a, b = path[max(0, i-1)], path[min(len(path)-1, i+1)]
                yaw = math.atan2(b[1]-a[1], b[0]-a[0])
                ps = PoseStamped()
                ps.header = msg.header
                ps.pose.position.x, ps.pose.position.y = x, y
                ps.pose.orientation.z, ps.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
                msg.poses.append(ps)
        # A newer goal/cancel may arrive while TF is being queried. Never
        # republish the old path after that request invalidated it.
        with lock:
            if generation != state['generation'] or state['path'] is None:
                msg.poses = []
                path = None
            pub.publish(msg)
        report = DiagnosticArray()
        report.header.stamp = rospy.Time.now()
        d = DiagnosticStatus(name='FW-mini global A*', level=0 if path else 1, message=status)
        values['path_valid'] = bool(path)
        values['localization_ready'] = localization_ok()
        d.values = [KeyValue(str(k), str(v)) for k, v in values.items()]
        report.status = [d]
        diag.publish(report)

    def worker():
        cached_key, cached_world, planned_generation, checked_key = None, None, -1, None
        failed_request = None
        last_check = 0.
        while not rospy.is_shutdown() and state['alive']:
            wake.wait(.25)
            wake.clear()
            with lock:
                grid, key, target, generation, path = (state[k] for k in ('map', 'revision', 'goal', 'generation', 'path'))
            if grid is None or target is None:
                continue
            if not localization_ok():
                invalidate('waiting_for_manual_initial_pose', clear_goal=True)
                continue
            if failed_request == (generation, key):
                continue
            if time.monotonic()-last_check < .5 and planned_generation == generation:
                continue
            last_check = time.monotonic()
            try:
                pose = robot_pose()
                if cached_key != key:
                    origin = grid.info.origin
                    r = rotation_matrix([origin.orientation.x, origin.orientation.y,
                                         origin.orientation.z, origin.orientation.w])
                    if abs(r[2, 0])+abs(r[2, 1]) > 1e-5:
                        raise ValueError('Grid origin must be planar')
                    cached_world = GridWorld(np.asarray(grid.data).reshape(grid.info.height, grid.info.width),
                        grid.info.resolution, (origin.position.x, origin.position.y, math.atan2(r[1, 0], r[0, 0])),
                        config, options)
                    cached_key = key
                world = cached_world
                if path and generation == planned_generation:
                    if math.dist(pose[:2], target) < config['ipath']['arrive_threshold']:
                        continue
                    if checked_key == key and math.dist(pose[:2], path[-1]) < .15:
                        continue
                    if remaining_path_safe(world, path, pose):
                        checked_key = key
                        continue
                invalidate('planning')
                started = time.monotonic()
                result = world.route(pose, target)
                if len(result) < 2:
                    raise ValueError('Global A* returned no usable path')
                with lock:
                    if generation != state['generation'] or not localization_ok():
                        wake.set()
                        continue
                    state.update(path=result, status='tracking', search_ms=(time.monotonic()-started)*1000,
                                 backend=getattr(world, 'route_backend', 'grid_astar'))
                planned_generation, checked_key = generation, key
                failed_request = None
                rospy.loginfo('Global 4WS A*: %d poses, %.1f ms, goal=(%.2f, %.2f)',
                              len(result), (time.monotonic()-started)*1000, *target)
            except (PoseUnavailable,) + tf_errors as exc:
                invalidate('pose_unavailable: '+str(exc))
                failed_request = None
                planned_generation = generation
            except ValueError as exc:
                invalidate('planning_failed: '+str(exc))
                planned_generation = generation
                failed_request = (generation, key)
                rospy.logwarn_throttle(2., 'Global 4WS A*: %s', str(exc))

    def cancel(_):
        invalidate('cancelled', clear_goal=True)
        return TriggerResponse(True, 'Global goal cancelled; external path invalidated')

    subs = [rospy.Subscriber('map', OccupancyGrid, receive_map, queue_size=1),
            rospy.Subscriber('goal', PoseStamped, goal, queue_size=1),
            rospy.Subscriber('goal_compat', PoseStamped, goal, queue_size=1)]
    if localization_topic:
        subs.append(rospy.Subscriber(localization_topic, Bool, localization, queue_size=1))
    service = rospy.Service('~cancel', Trigger, cancel)
    thread = threading.Thread(target=worker, daemon=True)
    thread.start()
    timer = rospy.Timer(rospy.Duration(.2), heartbeat)
    rospy.on_shutdown(lambda: invalidate('shutdown', clear_goal=True))
    rospy.spin()
    state['alive'] = False
    wake.set()
    thread.join(timeout=3.)


if __name__ == '__main__':
    main()
