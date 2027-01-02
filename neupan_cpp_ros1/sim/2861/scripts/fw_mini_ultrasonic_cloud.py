"""Virtual A22 projection only."""
import math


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
