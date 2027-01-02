#!/usr/bin/env python3
"""Read the FW-mini 10-byte USB stream and publish independent near-field hits.

The installed adapter multiplexes four words. Only two followed the board
tests. A hit denotes one axial projection, not an estimate of obstacle width.
"""
from contextlib import contextmanager
import fcntl
import math
import os
import select
import struct
import subprocess
import termios
import time


class Decoder:
    """Recover framing after arbitrary read boundaries, line noise or bad checksums."""

    def __init__(self):
        self.pending = bytearray()
        self.bad_checksums = 0

    def feed(self, data):
        self.pending.extend(data)
        frames = []
        while self.pending:
            pos = self.pending.find(b'\xff')
            if pos < 0:
                self.pending.clear()
                break
            del self.pending[:pos]
            if len(self.pending) < 10:
                break
            if sum(self.pending[:9]) & 0xff != self.pending[9]:
                self.bad_checksums += 1
                del self.pending[0]
                continue
            frames.append(struct.unpack_from('>4H', self.pending, 1))
            del self.pending[:10]
        return frames


@contextmanager
def receiver(path):
    """Use a free adapter only. Restore its tty settings even on ROS shutdown."""
    device = os.path.realpath(path)
    if not os.path.exists(device):
        raise FileNotFoundError(device)
    if subprocess.run(['fuser', device], capture_output=True).returncode != 1:
        raise RuntimeError('Serial device in use or inaccessible: ' + device)
    fd = os.open(device, os.O_RDONLY | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        fcntl.flock(fd, fcntl.LOCK_EX | fcntl.LOCK_NB)
        old = termios.tcgetattr(fd)
        settings = termios.tcgetattr(fd)
        settings[:6] = [termios.IGNPAR, 0, termios.CLOCAL | termios.CREAD | termios.CS8,
                        0, termios.B9600, termios.B9600]
        settings[6][termios.VTIME] = settings[6][termios.VMIN] = 0
        try:
            termios.tcsetattr(fd, termios.TCSANOW, settings)
            # The adapter may still contain a burst from the last session.
            # Discard already queued bytes without sending a device command.
            termios.tcflush(fd, termios.TCIFLUSH)
            yield fd
        finally:
            termios.tcsetattr(fd, termios.TCSANOW, old)
    finally:
        os.close(fd)


class Projection:
    """Channel assignments are one-based in the config and in the output cloud."""

    def __init__(self, config):
        self.half = float(config['body_length_m']) / 2
        self.height = float(config['body_height_m'])
        self.limit = float(config['near_limit_m'])
        self.timeout = float(config['timeout_s'])
        self.sensors = []
        for side, sign in (('front', 1), ('rear', -1)):
            channel = config[side + '_channel']
            scale = float(config[side + '_scale_m'])
            bias = float(config[side + '_bias_m'])
            if type(channel) is not int or not 1 <= channel <= 4:
                raise ValueError('Invalid ' + side + ' channel')
            if not math.isfinite(bias) or not math.isfinite(scale) or scale <= 0:
                raise ValueError('Invalid ' + side + ' calibration')
            self.sensors.append((side, channel, sign, scale, bias))
        if self.sensors[0][1] == self.sensors[1][1]:
            raise ValueError('Front and rear channels must differ')
        if not all(math.isfinite(x) and x > 0 for x in
                   (self.half, self.height, self.limit, self.timeout)):
            raise ValueError('Body dimensions, range and timeout must be positive')

    def project(self, words):
        points, values = [], {}
        for side, channel, sign, scale, bias in self.sensors:
            raw = words[channel - 1]
            distance = raw * scale + bias
            values[side + '_channel'] = channel
            values[side + '_raw'] = raw
            # DYP-A22 V1.0, section 3.1.2. A no-target report is a live
            # packet with no range. It must never produce a 65.533 m hit.
            if raw == 0xfffd:
                values[side + '_state'] = 'no_target'
                continue
            if raw == 0 or raw >= 0xfffe or not math.isfinite(distance) or distance <= 0:
                values[side + '_state'] = 'invalid'
                continue
            values[side + '_m'] = distance
            if distance > self.limit:
                values[side + '_state'] = 'outside_window'
                continue
            values[side + '_state'] = 'hit'
            points.append((sign * (self.half + distance), 0., self.height, distance, channel))
        return points, values


def samples(fd, timeout, decoder, stopped):
    """Return only newly received samples. None denotes missing data, never free space."""
    # A queued packet can arrive just after tcflush on USB adapters.
    opened = last = time.monotonic()
    while not stopped():
        ready, _, _ = select.select([fd], [], [], min(0.05, timeout))
        if ready:
            data = os.read(fd, 4096)
            if not data:
                raise OSError('Ultrasonic USB adapter disconnected')
            frames = decoder.feed(data)
            now = time.monotonic()
            if frames and now - opened >= 0.1:
                last = now
                # Multiple packets in one USB burst have no separate time stamps.
                yield frames[-1]
                continue
        if time.monotonic() - last >= timeout:
            decoder.pending.clear()
            last = time.monotonic()
            yield None


def main():
    import rospy
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from sensor_msgs.msg import PointCloud2, PointField
    from sensor_msgs.point_cloud2 import create_cloud
    from std_msgs.msg import Header

    rospy.init_node('fw_mini_ultrasonic')
    config = rospy.get_param('~')
    projection = Projection(config)
    device = config['device']
    decoder = Decoder()
    publisher = rospy.Publisher('~cloud', PointCloud2, queue_size=1)
    diagnostics = rospy.Publisher('~diagnostics', DiagnosticArray, queue_size=2)
    fields = [PointField(name, 4 * i, PointField.FLOAT32, 1)
              for i, name in enumerate(('x', 'y', 'z', 'range_m'))]
    fields.append(PointField('channel', 16, PointField.UINT32, 1))

    def publish(words, reason='timeout'):
        # The controller provides no device clock. Use packet reception time.
        header = Header(stamp=rospy.Time.now(), frame_id='base_link')
        if words is None:
            points = []
            values = {'front_state': 'unknown', 'rear_state': 'unknown'}
            level, message = DiagnosticStatus.ERROR, reason
        else:
            points, values = projection.project(words)
            invalid = 'invalid' in values.values()
            level = DiagnosticStatus.WARN if invalid else DiagnosticStatus.OK
            message = 'invalid echo' if invalid else 'receiving'
        values.update(bad_checksums=decoder.bad_checksums, points=len(points))
        status = DiagnosticStatus(level=level, name='FW-mini ultrasonic', message=message,
                                  hardware_id=device,
                                  values=[KeyValue(k, str(v)) for k, v in values.items()])
        publisher.publish(create_cloud(header, fields, points))
        diagnostics.publish(DiagnosticArray(header=header, status=[status]))

    try:
        with receiver(device) as fd:
            rospy.loginfo('Reading ultrasonic adapter %s, front CH%d, rear CH%d',
                          device, config['front_channel'], config['rear_channel'])
            for sample in samples(fd, projection.timeout, decoder, rospy.is_shutdown):
                if rospy.is_shutdown():
                    break
                publish(sample)
    except (OSError, termios.error, RuntimeError) as exc:
        if not rospy.is_shutdown():
            publish(None, 'serial error: ' + str(exc))
            rospy.logfatal('Ultrasonic receiver: %s', exc)
            raise SystemExit(1)


if __name__ == '__main__':
    main()
