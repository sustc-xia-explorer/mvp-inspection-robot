#!/usr/bin/env python3
"""Accumulate FAST-LIO registered points into an observed-space global map."""
from pathlib import Path
import math
import sqlite3
import sys
import threading
import time
import uuid

import numpy as np
sys.path.insert(0, str(Path(__file__).resolve().parent))
from cloud_grid_mapping import StaticGridMapper, cloud_xyz, rotation_matrix, estimate_ground_plane
from map_bundle import VoxelCloud, save_bundle, yaw_rotation


def main():
    import rospy
    import tf2_ros
    from nav_msgs.msg import OccupancyGrid
    from sensor_msgs.msg import PointCloud2
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from std_srvs.srv import Trigger, TriggerResponse

    rospy.init_node('fastlio_grid_map')
    frame = rospy.get_param('~map_frame', 'map')
    base = rospy.get_param('~base_frame', 'base_link')
    sensor = rospy.get_param('~sensor_frame', 'body')
    buffer = tf2_ros.Buffer()
    listener = tf2_ros.TransformListener(buffer)
    lock = threading.RLock()
    pending, mapper = [None], [None]
    closing = [False]
    last_stamp = [None]
    last_base = [None]
    folder = Path(rospy.get_param('~output_directory', str(Path.home()/'neupan_maps/2d'))).expanduser()
    folder3d = Path(rospy.get_param('~output_directory_3d', str(folder/'3d'))).expanduser()
    cache_dir = Path(rospy.get_param('~pcd_cache_directory', str(folder3d/'.cache'))).expanduser()
    cache_path = cache_dir/('map_'+time.strftime('%Y%m%d_%H%M%S')+'_'+uuid.uuid4().hex[:8]+'.sqlite')
    cloud = VoxelCloud(rospy.get_param('~pcd_voxel_size', .04), cache_path=cache_path)
    rospy.loginfo('3D map: no point-count limit; disk cache: %s', cloud.path)
    save_lock = threading.Lock()
    pub = rospy.Publisher('map', OccupancyGrid, queue_size=1, latch=True)
    diag = rospy.Publisher('diagnostics', DiagnosticArray, queue_size=1)

    def receive(msg):
        with lock:
            if not closing[0]:
                pending[0] = msg

    def transform(source, stamp):
        if source == frame:
            return np.eye(3), np.zeros(3)
        tf = buffer.lookup_transform(frame, source, stamp, rospy.Duration(.10)).transform
        return rotation_matrix([tf.rotation.x, tf.rotation.y, tf.rotation.z, tf.rotation.w]), np.array(
            [tf.translation.x, tf.translation.y, tf.translation.z])

    def diagnostics(message, level, values=None):
        msg = DiagnosticArray()
        msg.header.stamp = rospy.Time.now()
        status = DiagnosticStatus(name='FAST-LIO global grid', level=level, message=message)
        status.values = [KeyValue(str(k), str(v)) for k, v in (values or {}).items()]
        msg.status = [status]
        diag.publish(msg)

    def update(_):
        with lock:
            if closing[0]:
                return
            msg, pending[0] = pending[0], None
        if msg is None:
            diagnostics('waiting_for_registered_cloud', 1)
            return
        age = (rospy.Time.now()-msg.header.stamp).to_sec()
        if msg.header.stamp.is_zero() or not -.1 <= age <= rospy.get_param('~cloud_timeout', 1.):
            diagnostics('stale_registered_cloud', 2, {'age': age})
            return
        started = time.monotonic()
        try:
            rotation, translation = transform(msg.header.frame_id, msg.header.stamp)
            rb, tb = transform(base, msg.header.stamp)
            _, ts = transform(sensor, msg.header.stamp)
            yaw = math.atan2(rb[1, 0], rb[0, 0])
            points = cloud_xyz(msg)@rotation.T+translation
            with lock:
                if closing[0]:
                    return
                if mapper[0] is None:
                    z = rospy.get_param('~ground_z', 'auto')
                    plane = estimate_ground_plane(points, ts,
                        expected_z=rospy.get_param('~ground_expected_z', 0.)) if z == 'auto' else None
                    height = plane[2] if plane is not None else float(tb[2]) if z == 'initial_base' else float(z)
                    mapper[0] = StaticGridMapper(
                        resolution=rospy.get_param('~resolution', .05),
                        width=rospy.get_param('~width', 30.), height=rospy.get_param('~height', 30.),
                        center=tb[:2], robot_length=rospy.get_param('~robot_length', .495),
                        robot_width=rospy.get_param('~robot_width', .36),
                        min_height=rospy.get_param('~min_height', .03), max_height=rospy.get_param('~max_height', 1.),
                        max_range=rospy.get_param('~max_range', 8.),
                        ground_z=height, ground_plane=plane, adaptive_ground=(z == 'auto'),
                        ground_expected_z=rospy.get_param('~ground_expected_z', 0.),
                        body_clearance=rospy.get_param('~obstacle_min_clearance', 0.))
                m = mapper[0]
                counts = m.integrate(points, ts, [tb[0], tb[1], yaw])
                finite = points[np.all(np.isfinite(points), axis=1)]
                selected = ((np.linalg.norm(finite-ts, axis=1) <= m.max_range) &
                            (finite[:, 0] >= m.origin[0]) & (finite[:, 0] < m.origin[0]+m.nx*m.resolution) &
                            (finite[:, 1] >= m.origin[1]) & (finite[:, 1] < m.origin[1]+m.ny*m.resolution))
                # Preserve floor/ceiling/low objects in 3D; the 2D height slice
                # is intentionally not reused for this registered snapshot.
                cloud.add(finite[selected])
                grid = OccupancyGrid()
                grid.header.frame_id, grid.header.stamp = frame, msg.header.stamp
                grid.info.resolution, grid.info.width, grid.info.height = m.resolution, m.nx, m.ny
                grid.info.origin.position.x, grid.info.origin.position.y = m.origin[:2]
                grid.info.origin.orientation.w = 1.
                grid.data = m.data.ravel().tolist()
                last_stamp[0] = msg.header.stamp
                last_base[0] = (rb.copy(), tb.copy())
            pub.publish(grid)
            diagnostics('mapping', 0, {**counts, 'ground_z': m.ground_z, 'ground_plane': m.ground_plane,
                        'pcd_points': cloud.point_count, 'pcd_voxel_size': cloud.voxel_size,
                        'pcd_point_limit': 'none', 'pcd_cache_path': str(cloud.path),
                        'pcd_cache_error': cloud.error,
                        'update_ms': round((time.monotonic()-started)*1000, 2)})
        except (ValueError, TypeError, sqlite3.Error, tf2_ros.LookupException,
                tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException) as exc:
            rospy.logwarn_throttle(2., 'Global grid: %s', str(exc))
            diagnostics(str(exc), 2)

    def save(_):
        snapshot = None
        try:
            with save_lock:
                with lock:
                    if closing[0]:
                        return TriggerResponse(False, 'Mapper is shutting down')
                    if mapper[0] is None or last_stamp[0] is None or last_base[0] is None:
                        return TriggerResponse(False, 'No registered map received')
                    m = mapper[0]
                    rb, tb = last_base[0]
                    yaw = math.atan2(rb[1, 0], rb[0, 0])
                    plane = list(map(float, m.ground_plane))
                    metadata = dict(frame=frame, ground_z=float(m.ground_z), ground_plane=plane,
                        stamp=last_stamp[0].to_sec(), pcd_voxel_size=cloud.voxel_size,
                        base_ground_offset=float(tb[2]-np.dot(plane[:2], tb[:2])-plane[2]),
                        base_level_rotation=(yaw_rotation(yaw).T@rb).tolist())
                    data, snapshot = m.data.copy(), cloud.snapshot()
                    resolution, origin = m.resolution, list(m.origin)
                saved = save_bundle(data, resolution, origin, snapshot, metadata, folder, folder3d)
                rospy.loginfo('Saved paired maps: %s (3D directory: %s)', saved, folder3d)
                return TriggerResponse(True, str(saved))
        except (ValueError, OSError, TypeError, sqlite3.Error) as exc:
            rospy.logerr('Map save failed: %s', str(exc))
            return TriggerResponse(False, str(exc))
        finally:
            if snapshot is not None:
                snapshot.close()

    def close():
        with save_lock, lock:
            closing[0] = True
            cloud.close()

    rospy.on_shutdown(close)

    sub = rospy.Subscriber('cloud', PointCloud2, receive, queue_size=1, buff_size=8*1024*1024)
    service = rospy.Service('~save_map', Trigger, save)
    timer = rospy.Timer(rospy.Duration(1./rospy.get_param('~update_rate', 2.)), update)
    rospy.spin()


if __name__ == '__main__':
    main()
