#!/usr/bin/env python3
"""Load a paired map; RViz /initialpose aligns a fresh FAST-LIO origin.

No automatic registration, no fake odometry and no motor/enable commands.
"""
from collections import deque
import math
from pathlib import Path
import sys
import threading
import time

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from cloud_grid_mapping import rotation_matrix
from map_bundle import load_bundle, manual_alignment, quaternion_from_matrix


def main():
    import rospy
    import tf2_ros
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import PointCloud2, PointField
    from std_msgs.msg import Bool

    rospy.init_node('fw_mini_saved_map')
    bundle = load_bundle(rospy.get_param('~map_file'))
    frame, lio, base = (rospy.get_param('~'+key, default) for key, default in
                        [('map_frame', 'map'), ('lio_frame', 'camera_init'), ('base_frame', 'base_link')])
    if bundle['metadata']['frame'] != frame or len({frame, lio, base}) != 3:
        raise ValueError('Saved/live frame mismatch')
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer)
    broadcaster = tf2_ros.TransformBroadcaster()
    # Make the map frame visible to RViz before initialization without inventing
    # any map->LIO/base pose. The isolated display leaf never connects to the car.
    display_broadcaster = tf2_ros.StaticTransformBroadcaster()
    display = TransformStamped()
    display.header.frame_id, display.child_frame_id, display.header.stamp = frame, frame+'/saved_map_anchor', rospy.Time.now()
    display.transform.rotation.w = 1.
    display_broadcaster.sendTransform(display)
    lock = threading.RLock()
    history = deque()
    state = dict(alignment=None, generation=0, settle_until=0., ready=False,
                 reason='waiting_for_initial_pose', bridge_enabled=False,
                 bridge_seen=False, bridge_at=0., last_map=0., last_error='')
    grid_pub = rospy.Publisher('map', OccupancyGrid, queue_size=1, latch=True)
    cloud_pub = rospy.Publisher('saved_cloud', PointCloud2, queue_size=1, latch=True)
    ready_pub = rospy.Publisher('localization_ready', Bool, queue_size=1, latch=True)
    diag_pub = rospy.Publisher('diagnostics', DiagnosticArray, queue_size=1)
    # 2861 gates the bridge on localization_ready. Never latch or clear an
    # independent operator stop on a manual pose change. Keep the legacy path.
    emergency = (None if rospy.get_param('~localization_interlock', False) else
                 rospy.Publisher('emergency_stop', Bool, queue_size=1, latch=True))
    ready_pub.publish(Bool(False))

    grid = OccupancyGrid()
    grid.header.frame_id = frame
    grid.info.width, grid.info.height = bundle['grid'].shape[1], bundle['grid'].shape[0]
    grid.info.resolution = bundle['resolution']
    grid.info.origin.position.x, grid.info.origin.position.y = bundle['origin'][:2]
    yaw = bundle['origin'][2]
    grid.info.origin.orientation.z, grid.info.origin.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
    grid.data = bundle['grid'].ravel().tolist()
    points = np.asarray(bundle['points'], dtype='<f4')
    cloud = PointCloud2()
    cloud.header.frame_id = frame
    cloud.height, cloud.width = 1, len(points)
    cloud.fields = [PointField(name=name, offset=i*4, datatype=PointField.FLOAT32, count=1)
                    for i, name in enumerate(('x', 'y', 'z'))]
    cloud.is_bigendian, cloud.is_dense = False, True
    cloud.point_step, cloud.row_step, cloud.data = 12, 12*len(points), points.tobytes()
    cloud.header.stamp = rospy.Time.now()
    cloud_pub.publish(cloud)
    tf_errors = (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException)

    def current_pose():
        msg = buffer.lookup_transform(lio, base, rospy.Time(0), rospy.Duration(.02))
        age = (rospy.Time.now()-msg.header.stamp).to_sec()
        if msg.header.stamp.is_zero() or not -.1 <= age <= .5:
            raise ValueError('FAST-LIO odometry is stale')
        t, q = msg.transform.translation, msg.transform.rotation
        r, xyz = rotation_matrix([q.x, q.y, q.z, q.w]), np.array([t.x, t.y, t.z])
        if not np.isfinite(xyz).all():
            raise ValueError('FAST-LIO position is nonfinite')
        return r, xyz

    def suspend_navigation():
        ready_pub.publish(Bool(False))
        if emergency is not None:
            emergency.publish(Bool(True))

    def invalidate(reason):
        state.update(alignment=None, ready=False, reason=reason, last_error=reason)
        suspend_navigation()

    def bridge(msg):
        with lock:
            state.update(bridge_enabled=msg.data, bridge_seen=True, bridge_at=time.monotonic())

    def initial_pose(msg):
        try:
            p, q = msg.pose.pose.position, msg.pose.pose.orientation
            covariance = np.asarray(msg.pose.covariance, dtype=float)
            qr = rotation_matrix([q.x, q.y, q.z, q.w])
            if (msg.header.frame_id != frame or not np.isfinite([p.x, p.y, p.z]).all() or
                    not np.isfinite(covariance).all() or np.min(np.diag(covariance.reshape(6, 6))) < 0 or
                    abs(qr[2, 0])+abs(qr[2, 1]) > 1e-3):
                raise ValueError('Initial pose must be finite planar x/y/yaw in '+frame)
            age = (rospy.Time.now()-msg.header.stamp).to_sec()
            if not msg.header.stamp.is_zero() and not -.1 <= age <= 2.:
                raise ValueError('Initial pose message is stale')
            # Reject a click outside observed free space; the global planner
            # subsequently checks the full footprint and connection geometry.
            ox, oy, angle = bundle['origin']
            dx, dy = p.x-ox, p.y-oy
            c, s = math.cos(angle), math.sin(angle)
            ix = math.floor((c*dx+s*dy)/bundle['resolution'])
            iy = math.floor((-s*dx+c*dy)/bundle['resolution'])
            if (not 0 <= ix < bundle['grid'].shape[1] or not 0 <= iy < bundle['grid'].shape[0] or
                    bundle['grid'][iy, ix] != 0):
                raise ValueError('Initial pose must be inside observed free space')
            r, xyz = current_pose()
            now = time.monotonic()
            with lock:
                if state['bridge_enabled'] or (state['bridge_seen'] and now-state['bridge_at'] > .6):
                    raise ValueError('Disable the bridge before setting the initial pose')
                recent = [h for h in history if now-h[0] <= .5]
                if len(recent) < 3 or now-recent[0][0] < .25:
                    raise ValueError('Wait for stationary FAST-LIO samples before marking the pose')
                if any(np.linalg.norm(xyz-t) > .015 or
                       math.acos(np.clip((np.trace(r@rr.T)-1.)/2., -1., 1.)) > .06
                       for _, rr, t in recent):
                    raise ValueError('Vehicle must be stopped before setting the initial pose')
                if state['generation'] == 0 and buffer.can_transform(frame, lio, rospy.Time(0)):
                    raise ValueError('Existing map->camera_init TF: stop its publisher before loading a map')
                yaw = math.atan2(qr[1, 0], qr[0, 0])
                alignment = manual_alignment(p.x, p.y, yaw, r, xyz, bundle['metadata'])
                suspend_navigation()
                # Give old scans/paths time to expire across a manual TF jump.
                state.update(alignment=alignment, generation=state['generation']+1,
                             ready=False, settle_until=now+.8, reason='initial_pose_settling', last_error='')
                rospy.loginfo('Manual initial pose accepted: x=%.3f y=%.3f yaw=%.1f deg; bridge remains disabled',
                              p.x, p.y, math.degrees(yaw))
        except (ValueError,) + tf_errors as exc:
            with lock:
                invalidate(str(exc))
            rospy.logwarn('Initial pose rejected: %s', str(exc))

    def tick(_):
        now, stamp = time.monotonic(), rospy.Time.now()
        try:
            r, xyz = current_pose()
            with lock:
                if history and (np.linalg.norm(xyz-history[-1][2]) > .35 or
                    math.acos(np.clip((np.trace(r@history[-1][1].T)-1.)/2., -1., 1.)) > .6):
                    invalidate('FAST-LIO origin jumped; mark initial pose again')
                history.append((now, r, xyz))
                while history and now-history[0][0] > .6:
                    history.popleft()
                if state['alignment'] is not None:
                    rotation, translation = state['alignment']
                    transform = TransformStamped()
                    transform.header.frame_id, transform.child_frame_id, transform.header.stamp = frame, lio, stamp
                    transform.transform.translation.x, transform.transform.translation.y, transform.transform.translation.z = translation
                    q = quaternion_from_matrix(rotation)
                    (transform.transform.rotation.x, transform.transform.rotation.y,
                     transform.transform.rotation.z, transform.transform.rotation.w) = q
                    broadcaster.sendTransform(transform)
                    state['ready'] = now >= state['settle_until']
                    state['reason'] = 'localized_manual' if state['ready'] else 'initial_pose_settling'
        except (ValueError,) + tf_errors as exc:
            with lock:
                history.clear()
                if state['alignment'] is not None:
                    invalidate('FAST-LIO lost; mark initial pose again: '+str(exc))
        with lock:
            ready_pub.publish(Bool(state['ready']))
            if now-state['last_map'] >= .5:
                # A static map remains valid without newly observed map points.
                # Odometry/localization liveness is checked independently.
                grid.header.stamp = stamp
                grid_pub.publish(grid)
                state['last_map'] = now
            status = DiagnosticStatus(name='FW-mini saved map / manual localization',
                level=0 if state['ready'] else 1, message=state['reason'])
            status.values = [KeyValue(str(k), str(v)) for k, v in dict(
                localized=state['ready'], manual_initializations=state['generation'],
                map_file=bundle['yaml'], pcd_file=bundle['pcd'], saved_points=len(points),
                last_error=state['last_error'], alignment_method='manual_initialpose_no_scan_matching').items()]
            report = DiagnosticArray()
            report.header.stamp, report.status = stamp, [status]
            diag_pub.publish(report)

    subs = [rospy.Subscriber('initialpose', PoseWithCovarianceStamped, initial_pose, queue_size=1),
            rospy.Subscriber('bridge_enabled', Bool, bridge, queue_size=1)]
    timer = rospy.Timer(rospy.Duration(.1), tick)
    rospy.on_shutdown(lambda: ready_pub.publish(Bool(False)))
    rospy.loginfo('Loaded 2D %s and 3D %s; use RViz 2D Pose Estimate before selecting a goal',
                  bundle['yaml'], bundle['pcd'])
    rospy.spin()


if __name__ == '__main__':
    main()
