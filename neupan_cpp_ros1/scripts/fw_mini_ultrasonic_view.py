#!/usr/bin/env python3
"""Full-range ultrasonic inspection from FW-mini diagnostics, independent of navigation."""
import math
import time


def full_range_hits(values, half_length, height):
    """Use the receiver's converted metres even when outside the navigation window."""
    hits = {}
    for side, sign in (('front', 1), ('rear', -1)):
        if values.get(side + '_state') not in ('hit', 'outside_window'):
            continue
        try:
            distance = float(values[side + '_m'])
            channel = int(values[side + '_channel'])
        except (KeyError, ValueError, TypeError):
            continue
        if math.isfinite(distance) and distance > 0 and 1 <= channel <= 4:
            hits[side] = (sign * (half_length + distance), 0., height, distance, channel)
    return hits


def main():
    import rospy
    import tf2_ros
    from diagnostic_msgs.msg import DiagnosticArray
    from geometry_msgs.msg import Point, TransformStamped
    from sensor_msgs.msg import PointCloud2, PointField
    from sensor_msgs.point_cloud2 import create_cloud
    from std_msgs.msg import Header
    from visualization_msgs.msg import Marker, MarkerArray

    rospy.init_node('fw_mini_ultrasonic_view')
    cfg = rospy.get_param('~')
    cfg.update(rospy.get_param('/fw_mini_ultrasonic', {}))
    half = cfg['body_length_m'] / 2.
    width = cfg['body_width_m'] / 2.
    z = cfg['body_height_m']
    timeout = cfg['timeout_s']
    sides = (('rear', -1), ('front', 1))
    clouds = rospy.Publisher('~full_cloud', PointCloud2, queue_size=1)
    markers = rospy.Publisher('~markers', MarkerArray, queue_size=1)
    fields = [PointField(name, 4 * i, PointField.FLOAT32, 1)
              for i, name in enumerate(('x', 'y', 'z', 'range_m'))]
    fields.append(PointField('channel', 16, PointField.UINT32, 1))

    tf = tf2_ros.StaticTransformBroadcaster()
    mounts = []
    for side, sign in sides:
        mount = TransformStamped(header=Header(stamp=rospy.Time.now(), frame_id='base_link'),
                                 child_frame_id='fw_mini_ultrasonic_' + side)
        mount.transform.translation.x = sign * half
        mount.transform.translation.z = z
        mount.transform.rotation.w = 1. if sign == 1 else 0.
        mount.transform.rotation.z = 0. if sign == 1 else 1.
        mounts.append(mount)
    tf.sendTransform(mounts)

    peak = {}
    latest = None

    def receive(msg):
        nonlocal latest
        for status in msg.status:
            if status.name == 'FW-mini ultrasonic' and msg.header.frame_id == 'base_link':
                latest = (time.monotonic(), msg.header.stamp,
                          {kv.key: kv.value for kv in status.values})
                break

    def render(stamp, values, stale):
        header = Header(stamp=stamp, frame_id='base_link')
        hits = full_range_hits(values, half, z)
        clouds.publish(create_cloud(header, fields, list(hits.values())))
        scene = MarkerArray()

        def marker(kind, color):
            m = Marker(header=header, ns='ultrasonic_geometry', id=len(scene.markers), type=kind)
            m.pose.orientation.w = 1.
            m.color.r, m.color.g, m.color.b, m.color.a = (*color, 1.)
            m.lifetime = rospy.Duration(1.2)
            scene.markers.append(m)
            return m

        def label(x, y, text, size, color):
            m = marker(Marker.TEXT_VIEW_FACING, color)
            m.pose.position = Point(x, y, z)
            m.text = text
            m.scale.z = size

        pale, dim = (.90, .95, 1.), (.60, .73, .82)
        body = marker(Marker.LINE_STRIP, pale)
        body.scale.x = .019
        body.points = [Point(x, y, z) for x, y in
                       [(-half, -width), (half, -width), (half, width),
                        (-half, width), (-half, -width)]]
        arrow = marker(Marker.ARROW, (.16, .85, .83))
        arrow.points = [Point(-.14, 0., z), Point(.15, 0., z)]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = .027, .10, .09
        for side, sign in sides:
            x = sign * 1.65
            p = hits.get(side)
            channel = p[4] if p else cfg[side + '_channel']
            label(x, 1.2, '%s   CH%d' % (side.upper(), channel), .23, dim)
            reading = 'NO DATA' if stale else 'NO ECHO'
            if p:
                peak[side] = max(peak.get(side, 0.), p[3])
                reading = '%.3f m' % p[3]
            label(x, .72, reading, .32, pale if p else (1., .48, .35))
            record = '%.3f m' % peak[side] if side in peak else '--'
            label(x, -.75, 'Peak   ' + record, .21, dim)
        label(0., -1.48, 'Grid 0.5 m     |     Peak since viewer start', .16, dim)
        markers.publish(scene)

    sub = rospy.Subscriber('~diagnostics', DiagnosticArray, receive, queue_size=1)
    previous, published = None, 0.
    while not rospy.is_shutdown():
        sample, now = latest, time.monotonic()
        if sample is None or now - sample[0] >= timeout or (rospy.Time.now() - sample[1]).to_sec() >= timeout:
            if previous is not None or now - published >= .5:
                render(rospy.Time.now(), {}, True)
                previous, published = None, now
        elif sample is not previous:
            render(sample[1], sample[2], not sample[2].get('front_state') or
                   sample[2].get('front_state') == 'unknown')
            previous, published = sample, now
        rospy.sleep(.04)
    sub.unregister()


if __name__ == '__main__':
    main()
