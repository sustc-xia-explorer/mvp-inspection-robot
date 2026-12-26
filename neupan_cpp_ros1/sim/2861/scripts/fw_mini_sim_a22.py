#!/usr/bin/env python3
"""Synthetic receiver for the FW-mini A22 board. No ROS, TF or fusion decisions."""
import math

import numpy as np

from fw_mini_ultrasonic_cloud import Projection


class VirtualA22:
    """Render one range per probe. Only the packet values leave the renderer."""

    def __init__(self, spec, config):
        self.spec = spec['ultrasound']
        self.scene = spec['scene']
        self.cfg = config
        self.board = Projection(config)
        self.period = self.spec['period_s']
        self.background = self.spec['background_m']
        self.next_sample = None
        self.curves = [np.asarray(self.spec[key]).T for key in ('low_curve', 'mid_curve')]
        if (self.period <= 0 or self.background <= math.hypot(self.board.limit, self.board.height)
                or any(np.any(np.diff(d) <= 0) for d, _ in self.curves)):
            raise ValueError('Invalid virtual A22 sampling or board calibration')

    def _range(self, dx, y, h):
        # Approximate the measured horizontal footprint, including its edges.
        width = np.interp(dx, self.cfg['probe_distance_m'], self.cfg['probe_half_width_m'])
        visible = (dx > 0) & (np.abs(y) <= width+1e-9)
        if h <= 0 or not np.any(visible):
            return self.background
        ids = np.flatnonzero(visible)
        i = ids[np.argmin(dx[ids]**2+y[ids]**2)]
        d = dx[i]
        if h <= self.cfg['mid_height_m']:
            # Do not invent a closer hit below the first measured distance.
            distances, echoes = self.curves[int(h > self.cfg['low_height_m'])]
            if d < distances[0]-1e-9 or d > distances[-1]+1e-9:
                return self.background
            raw = np.interp(d, distances, echoes)
        else:
            raw = d
        return raw + self.spec['edge_overread_m'] * (y[i]/width[i])**2

    def _surfaces(self, state, walls, circles):
        c, s = math.cos(state[2]), math.sin(state[2])
        def local(x, y):
            x, y = x-state[0], y-state[1]
            return np.array([c*x+s*y, c*y-s*x])

        # Clip before discretising. Geometry stays local to this sensor model.
        limit = self.board.half+self.background
        for wall in walls:
            start = local(*wall[:2])
            delta = local(*wall[2:4])-start
            length = math.hypot(*delta)
            if not length:
                continue
            unit = delta/length
            nearest = -start @ unit
            lo, hi = max(0., nearest-limit), min(length, nearest+limit)
            if hi < lo:
                continue
            ts = np.linspace(lo, hi, 1+math.ceil((hi-lo)/.005))
            x, y = start[:, None] + unit[:, None]*ts
            yield x, y, wall[4] if len(wall)>4 else self.scene['wall_height']
        for disc in circles:
            x, y = local(*disc[:2])
            r = disc[2]
            if math.hypot(x, y) > limit+r:
                continue
            # Include both probe-facing extrema exactly, even for small discs.
            theta = np.linspace(0, 2*math.pi, 4*max(1, math.ceil(math.pi*r/.01)), endpoint=False)
            yield (x+r*np.cos(theta), y+r*np.sin(theta),
                   disc[3] if len(disc)>3 else self.scene['obstacle_height'])

    def sample(self, stamp, state, walls, circles):
        """Called at simulator ticks, with acquisition time equal to this tick."""
        if self.next_sample is not None and stamp+1e-9 < self.next_sample:
            return None
        if self.next_sample is None or stamp-self.next_sample >= self.period:
            self.next_sample = stamp
        self.next_sample += self.period
        surfaces = list(self._surfaces(state, walls, circles))
        words = [0]*4
        for _, channel, sign, scale, bias in self.board.sensors:
            echo = self.background
            for x, y, h in surfaces:
                echo = min(echo, self._range(sign*x-self.board.half, y, h))
            words[channel-1] = int(round((echo-bias)/scale))
        return self.board.project(words)[1]
