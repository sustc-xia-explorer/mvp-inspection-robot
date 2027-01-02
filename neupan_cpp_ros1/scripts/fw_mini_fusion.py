#!/usr/bin/env python3
"""FW-mini LiDAR + A22 fusion. All coordinates are metres, timestamps seconds.

A frame starts with the unmodified 360 degree LiDAR cloud. Only measured
surfaces can seed the short, pose-compensated cache. An ultrasonic return
has range but no bearing. It may support a surface or add one axial sample.
"""
from collections import deque
import math
import threading

import numpy as np
from scipy.spatial import cKDTree
from scipy.spatial.transform import Rotation


LIDAR, HISTORY, ULTRASOUND, FRONT_GROUND = range(4)
FIELDS = ('x', 'y', 'z', 'intensity', 'support', 'source', 'age_s', 'channel')
IDENTITY = np.eye(4)
NO_TARGET = object()  # A22 reported no target. None still means missing/invalid.
# Match the height band in livox_scan.launch. A return below that band
# cannot replace a sonar hit since it will not survive scan projection.
SCAN_MIN_Z, SCAN_MAX_Z = .03, 1.


def transform(xyz, pose):
    return xyz @ pose[:3, :3].T + pose[:3, 3]


def to_local(xyz, pose):
    return (xyz - pose[:3, 3]) @ pose[:3, :3]


def pose_matrix(tf):
    q, p = tf.rotation, tf.translation
    matrix = np.eye(4)
    r = Rotation.from_quat([q.x, q.y, q.z, q.w])
    matrix[:3, :3] = r.as_matrix() if hasattr(r, "as_matrix") else r.as_dcm()
    matrix[:3, 3] = [p.x, p.y, p.z]
    return matrix


def match_echo(config, xyz, heights, sign, raw, direct_limit=None):
    """Use real returns first, including tall targets just beyond the near window."""
    dx = sign * xyz[:, 0] - config['body_length_m'] / 2
    width = np.interp(dx, config['probe_distance_m'], config['probe_half_width_m'])
    in_beam = (dx > 0) & (abs(xyz[:, 1]) <= width)
    limit = config['near_limit_m']
    tol = config['range_tolerance_m']
    # An off-axis echo can be slightly longer than the axial distance.
    radial = np.hypot(dx, xyz[:, 1])
    direct = (raw >= dx - tol) & (raw <= radial + tol)
    # Real low returns keep their own XYZ, including lateral displacement.
    # Missing plane -> direct matching only. Older NumPy warns on NaN comparisons.
    heights = np.where(np.isfinite(heights), heights, np.inf)
    low = (heights > 0.) & (heights <= config['low_height_m']) & (
        abs(raw - np.hypot(dx, config['body_height_m'])) <= tol)
    mid = ((heights > config['low_height_m']) & (heights <= config['mid_height_m']) &
           (raw >= dx - tol) & (raw <= dx + config['mid_max_overread_m']))
    return in_beam & ((direct & (dx <= (direct_limit or limit) + 1e-7)) |
                      ((low | mid) & (dx <= limit + 1e-7)))


class Fusion:
    def __init__(self, config):
        self.cfg = config
        self.half = np.array([config['body_length_m'], config['body_width_m']]) / 2
        self.limit = config['near_limit_m']
        self.height = config['body_height_m']
        self.front_ground = config.get('front_ground_fallback', False)
        if not isinstance(self.front_ground, bool):
            raise ValueError('front_ground_fallback must be a boolean')
        self.front_max = math.hypot(self.limit, self.height) if self.front_ground else self.limit
        # A visible tall surface at 44 cm must not also become a 30 cm low target.
        self.front_match = self.front_max + config['range_tolerance_m'] if self.front_ground else self.limit
        self.channels = [(1, config['front_channel']), (-1, config['rear_channel'])]
        self.previous = None
        # Fixed-frame x,y,z, intensity, height, last real stamp, confirmed.
        self.cache = np.empty((0, 7))
        if not (0 < config['history_s'] <= config['corroborated_history_s'] and
                0 < config['timeout_s'] and 0 < self.limit and min(self.half) > 0 and
                0 < config['match_m'] and config['body_height_m'] > 0 and
                self.channels[0][1] != self.channels[1][1]):
            raise ValueError('Invalid probe, body or history configuration')

    def nearby(self, xyz, keep_contact=False, association=False):
        gap = np.maximum(abs(xyz[:, :2]) - self.half, 0)
        d = np.hypot(gap[:, 0], gap[:, 1])
        # Self-filter only new measurements. A real retained point that the
        # footprint has just reached must remain until its original TTL.
        inside = d <= self.limit + 1e-7
        if association and self.front_ground:
            dx = xyz[:, 0] - self.half[0]
            inside |= ((dx > 0) & (dx <= self.front_match) &
                       (abs(xyz[:, 1]) <= max(self.cfg['probe_half_width_m'])))
        inside &= (xyz[:, 2] >= SCAN_MIN_Z) & (xyz[:, 2] <= SCAN_MAX_Z)
        return inside if keep_contact else inside & (d > 0)

    def surfaces(self, points, stamp, pose, ground):
        cfg = self.cfg
        # Keep a real point (highest measured return) per 3 cm XY cell.
        now = points[self.nearby(points, association=True)]
        if len(now):
            cells = np.floor(now[:, :2] / .03).astype(int)
            order = np.argsort(-now[:, 2])
            indices = np.unique(cells[order], axis=0, return_index=True)[1]
            now = now[order[indices]]
        current = np.empty((len(now), 7))
        current[:, :3] = transform(now[:, :3], pose)
        current[:, 3] = now[:, 3]
        current[:, 4] = np.nan
        if ground is not None:
            c, a, b = ground
            current[:, 4] = (now[:, 2] - c - a*now[:, 0] - b*now[:, 1]) / math.sqrt(1+a*a+b*b)
        current[:, 5] = stamp
        current[:, 6] = now[:, 4] >= .5
        old = self.cache[stamp - self.cache[:, 5] <= cfg['corroborated_history_s']]
        if len(old):
            old = old[self.nearby(to_local(old[:, :3], pose), keep_contact=True, association=True)]
        if len(old) and len(current):
            # Require a distinct nearby frame, never a previously re-published hit.
            recent = old[stamp - old[:, 5] <= cfg['history_s']]
            if len(recent):
                dist, _ = cKDTree(recent[:, :3]).query(current[:, :3])
                current[dist <= cfg['match_m'], 6] = 1
            dist, _ = cKDTree(current[:, :2]).query(old[:, :2])
            old = old[dist > cfg['match_m']]
        self.cache = np.vstack((current, old))
        return len(current)

    def unmatched_range(self, sign, raw):
        """Axial distance and source tag for one unmatched, valid A22 echo."""
        if sign > 0 and self.front_ground and self.height < raw <= self.front_max:
            # Empirical front calibration only. Never invert CH1 or a no-echo range.
            distance = math.sqrt((raw - self.height) * (raw + self.height))
            return distance, FRONT_GROUND
        if raw <= self.limit:
            return raw, ULTRASOUND
        return None

    def update(self, points, stamp, pose, echo=None, ground=None, previous_echoes=None):
        """points: Nx5 base_link. pose: fixed_T_base at stamp or None.
        echo: (time, fixed_T_base at reception, front_m, rear_m) or None.
        previous_echoes: only for 0xFFFE, keyed by side, with original time and pose.
        Ground is (z0, slope_x, slope_y). Missing data is never a free ray.
        """
        cfg = self.cfg
        if (self.previous is not None and
                (stamp <= self.previous or stamp-self.previous > cfg['corroborated_history_s'])):
            self.cache = self.cache[:0]
        self.previous = stamp
        if pose is None:
            self.cache = self.cache[:0]
        usable = pose is not None
        pose = pose if usable else IDENTITY
        n = self.surfaces(points, stamp, pose, ground)
        cache = self.cache
        idx = np.arange(len(cache))
        age = stamp - cache[:, 5]
        confirmed = cache[:, 6] > 0
        hold = (idx >= n) & confirmed & (age <= cfg['history_s'])
        aux = []
        stats = dict(lidar=len(points), front='unknown', rear='unknown', pose_valid=usable)
        if (usable and echo is not None and echo[1] is not None and
                0 <= stamp - echo[0] <= cfg['timeout_s']):
            packet_time, packet_pose, front, rear = echo
            stats['echo_age_s'] = round(stamp - packet_time, 4)
            for (sign, ch), raw, label in zip(self.channels, (front, rear), ('front', 'rear')):
                t, at_echo = packet_time, packet_pose
                if raw is None and previous_echoes and label in previous_echoes:
                    t, at_echo, raw = previous_echoes[label]
                    if at_echo is None or not (t < packet_time and 0 <= stamp-t < cfg['timeout_s']):
                        continue
                    stats[label+'_previous_age_s'] = round(stamp-t, 4)
                if raw is NO_TARGET:
                    # A fresh status only. Do not project a point or clear LiDAR history.
                    stats[label] = 'no_target'
                    continue
                if raw is None or not np.isfinite(raw) or raw <= 0:
                    continue
                stats[label+'_m'] = raw
                observed = to_local(cache[:, :3], at_echo)
                direct_limit = self.front_match if sign > 0 and raw <= self.front_max else self.limit
                matches = match_echo(cfg, observed, cache[:, 4], sign, raw, direct_limit) & confirmed
                # Do not use an old echo to extend history past a newer real hit.
                hold |= matches & (idx >= n) & (cache[:, 5] <= t)
                if np.any(matches & (idx < n)):
                    stats[label] = 'lidar'
                elif np.any(matches & hold):
                    stats[label] = 'retained'
                else:
                    hit = self.unmatched_range(sign, raw)
                    if hit is None:
                        stats[label] = 'outside_window'
                        continue
                    distance, source = hit
                    # z is the scan projection height, not a measured obstacle height.
                    xyz = np.array([[sign * (self.half[0]+distance), 0., self.height]])
                    xyz = to_local(transform(xyz, at_echo), pose)[0]
                    aux.append([*xyz, 0, 0, source, stamp-t, ch])
                    stats[label] = 'ground_projected' if source == FRONT_GROUND else 'axial'
                    stats[label+'_projected_m'] = distance
        # No re-seeding from cache points, even if supported by a new echo.
        self.cache = cache[(idx < n) | hold] if usable else cache[:0]
        # Farther front samples can disambiguate echoes but cannot enlarge the
        # published history window or re-seed themselves as measurements.
        hist = cache[hold & self.nearby(to_local(cache[:, :3], pose), keep_contact=True)]
        stats.update(retained=len(hist), axial=len(aux),
                     ground_projected=int(stats['front'] == 'ground_projected'))
        out = np.zeros((len(points)+len(hist)+len(aux), len(FIELDS)), dtype='<f4')
        out[:len(points), :5] = points
        if len(hist):
            h = out[len(points):len(points)+len(hist)]
            h[:, :3] = to_local(hist[:, :3], pose)
            h[:, 3] = hist[:, 3]
            h[:, 5] = HISTORY
            h[:, 6] = stamp-hist[:, 5]
        if aux:
            out[-len(aux):] = aux
        return out, stats


def read_cloud(msg, base_frame='base_link'):
    """Accept only calibrated XYZ and the native Livox support flag."""
    if msg.header.frame_id != base_frame or msg.header.stamp.is_zero():
        raise ValueError('missing LiDAR time or wrong frame')
    fields = {f.name: f for f in msg.fields}
    if any(k not in fields or fields[k].datatype != 7 or fields[k].count != 1
           for k in FIELDS[:5]):
        raise ValueError('expected float32 x,y,z,intensity,support')
    endian = '>f4' if msg.is_bigendian else '<f4'
    offsets = [fields[k].offset for k in FIELDS[:5]]
    if (offsets == [0, 4, 8, 12, 16] and msg.point_step == 20 and
            msg.row_step == 20 * msg.width):
        return np.frombuffer(msg.data, dtype=endian).reshape(msg.height*msg.width, 5)
    dtype = np.dtype(dict(names=FIELDS[:5], formats=[endian]*5,
                          offsets=offsets, itemsize=msg.point_step))
    a = np.ndarray((msg.height, msg.width), dtype, msg.data, strides=(msg.row_step, msg.point_step))
    return np.column_stack([a[k].ravel() for k in FIELDS[:5]])


def probe_ranges(status):
    return ranges_from_values({item.key: item.value for item in status.values})


def ranges_from_values(values):
    def value(label):
        if values.get(label+'_state') == 'no_target' and str(values.get(label+'_raw')) == '65533':
            return NO_TARGET
        if values.get(label+'_state') in ('hit', 'outside_window'):
            return float(values[label+'_m'])
        return None
    return value('front'), value('rear')


def select_echo(packets, lookup):
    """Packets are newest first, not newer than the scan, within the A22 timeout."""
    if not packets:
        return None, {}, {}
    stamp, (ranges, raw) = packets[0]
    previous = {}
    for i, side in enumerate(('front', 'rear')):
        if raw.get(side+'_raw') != '65534':
            continue
        for t, (values, codes) in packets[1:]:
            if codes.get(side+'_raw') == '65534':
                continue
            # A timeout or another invalid code breaks history for this side.
            if values[i] is not None:
                previous[side] = (t.to_sec(), lookup(t, 0.), values[i])
            break
    return (stamp.to_sec(), lookup(stamp, 0.), *ranges), raw, previous


def fusion_status(stats, raw):
    """Report interference only when the channel has no usable observation left."""
    missing = [s for s in ('front', 'rear') if stats[s] == 'unknown']
    if stats['pose_valid'] and not missing:
        return True, 'tracking'
    if (stats['pose_valid'] and 'echo_age_s' in stats and missing and
            all(raw.get(side+'_raw') == '65534' for side in missing)):
        return False, 'A22 interference'
    return False, 'missing TF or probe data'


def display_markers(header, fused, cfg):
    import rospy
    from geometry_msgs.msg import Point
    from visualization_msgs.msg import Marker, MarkerArray
    result = MarkerArray()
    def add(kind, color):
        m = Marker(header=header, ns='fw_mini_fusion', id=len(result.markers), type=kind)
        m.pose.orientation.w = 1.
        m.color.r, m.color.g, m.color.b, m.color.a = (*color, 1.)
        m.lifetime = rospy.Duration(.5)
        result.markers.append(m)
        return m

    orange, purple, lime = (1., .56, .08), (.84, .42, 1.), (.69, 1., .14)
    for source, color, size in [(HISTORY, purple, .022), (ULTRASOUND, orange, .035),
                                (FRONT_GROUND, lime, .035)]:
        m = add(Marker.POINTS, color)
        m.scale.x = m.scale.y = size
        m.points = [Point(*row) for row in fused[fused[:, 5] == source, :3]]
        if not m.points:
            m.action = Marker.DELETE
    x, y = cfg['body_length_m']/2, cfg['body_width_m']/2
    box = add(Marker.LINE_STRIP, (.83, .92, 1.))
    box.scale.x = .007
    box.points = [Point(u, v, .01) for u, v in [(-x,-y),(x,-y),(x,y),(-x,y),(-x,-y)]]
    arrow = add(Marker.ARROW, (.43, .94, .67))
    arrow.points = [Point(-x*.5, 0, .06), Point(x*.6, 0, .06)]
    arrow.scale.x, arrow.scale.y, arrow.scale.z = .016, .07, .07
    return result


def main():
    import rospy
    import tf2_ros
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from sensor_msgs.msg import PointCloud2, PointField
    from visualization_msgs.msg import MarkerArray

    rospy.init_node('fw_mini_fusion')
    cfg = rospy.get_param('~')
    base_frame = cfg.get('base_frame', 'base_link')
    fusion = Fusion(cfg)
    tf = tf2_ros.Buffer(cache_time=rospy.Duration(3))
    listener = tf2_ros.TransformListener(tf)
    lock = threading.Lock()
    echoes, planes = deque(maxlen=8), deque(maxlen=8)
    cloud = rospy.Publisher('~cloud', PointCloud2, queue_size=1)
    markers = rospy.Publisher('~markers', MarkerArray, queue_size=1)
    diagnostics = rospy.Publisher('~diagnostics', DiagnosticArray, queue_size=2)
    fields = [PointField(k, 4*i, PointField.FLOAT32, 1) for i, k in enumerate(FIELDS)]

    def lookup(stamp, wait):
        if cfg['stationary_view']:
            return IDENTITY
        try:
            result = tf.lookup_transform(cfg['fixed_frame'], base_frame,
                                         stamp, rospy.Duration(wait))
            return pose_matrix(result.transform)
        except (tf2_ros.LookupException, tf2_ros.ConnectivityException, tf2_ros.ExtrapolationException):
            return None

    def receive(msg, sonar):
        if not msg.status or msg.header.frame_id != base_frame or msg.header.stamp.is_zero():
            return
        t = msg.header.stamp
        status = msg.status[0]
        try:
            if sonar:
                if status.name != 'FW-mini ultrasonic':
                    return
                values = {item.key: item.value for item in status.values}
                raw = {key: values[key] for key in ('front_raw', 'rear_raw') if key in values}
                value = (ranges_from_values(values), raw)
            else:
                values = {item.key: item.value for item in status.values}
                value = tuple(float(values[k]) for k in
                              ('ground_z0', 'ground_slope_x', 'ground_slope_y')) if (
                    values.get('ground_fit_valid') in ('1', 'true', 'True')) else None
        except (KeyError, ValueError):
            value = ((None, None), {}) if sonar else None
        with lock:
            buf = echoes if sonar else planes
            if buf and buf[-1][0] > t:
                buf.clear()
            buf.append((t, value))

    def process(msg):
        try:
            xyzis = read_cloud(msg, base_frame)
        except (TypeError, ValueError) as exc:
            rospy.logerr_throttle(2., 'Rejected raw cloud: '+str(exc))
            return
        # Keep the sensor's nanoseconds until both TF lookups are complete.
        stamp = msg.header.stamp
        pose = lookup(stamp, .11)
        with lock:
            packets = [(t, data) for t, data in reversed(echoes)
                       if 0 <= (stamp-t).to_sec() <= cfg['timeout_s']]
            plane = next((g for t, g in reversed(planes) if 0 <= (stamp-t).to_sec() <= .55), None)
        echo, raw, previous = select_echo(packets, lookup)
        fused, stats = fusion.update(xyzis, stamp.to_sec(), pose, echo, plane, previous)
        stats.update(stationary_view=cfg['stationary_view'], ground_valid=plane is not None)
        result = PointCloud2(header=msg.header, height=1, width=len(fused), fields=fields,
                             point_step=4*len(fields), row_step=fused.nbytes,
                             data=fused.tobytes(), is_dense=msg.is_dense)
        cloud.publish(result)
        if markers.get_num_connections():
            markers.publish(display_markers(msg.header, fused, cfg))
        ok, reason = fusion_status(stats, raw)
        stats.update(raw)
        status = DiagnosticStatus(level=DiagnosticStatus.OK if ok else DiagnosticStatus.WARN,
                                  name='FW-mini fusion', hardware_id='MID360S+A22',
                                  message=reason,
                                  values=[KeyValue(k, str(v)) for k, v in stats.items()])
        diagnostics.publish(DiagnosticArray(header=msg.header, status=[status]))

    rospy.Subscriber('~ultrasonic', DiagnosticArray, receive, callback_args=True, queue_size=4)
    rospy.Subscriber('~ground', DiagnosticArray, receive, callback_args=False, queue_size=4)
    rospy.Subscriber('~lidar', PointCloud2, process, queue_size=1, buff_size=2**22)
    rospy.spin()


if __name__ == '__main__':
    main()
