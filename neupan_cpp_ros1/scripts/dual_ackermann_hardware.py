#!/usr/bin/env python3
"""Hardware command constraints; no simulated steering or invented feedback."""
import math


class DualHardwareLimiter:
    def __init__(self, robot):
        self.robot = robot
        self.limits = robot['dual_ackermann']
        self.control = (0., 0.)
        self.mode = 'rolling'
        self.rotation_allowed = False
        axle = self.limits['axle_distance'] / 2
        track = self.limits['track_width'] / 2
        self.orbit = math.hypot(axle, track)
        tangent = math.tan(self.limits['rolling_steering_limit'])
        self.curvature = tangent / (axle + track * tangent)

    def apply(self, action, yaw, dt, emergency=False):
        if emergency:
            self.control = (0., 0.)
            return self.control
        v, w = action
        cap, angular = self.robot['max_speed']
        scale = min(1., cap / max(v, 1e-12), angular / max(abs(w), 1e-12))
        v, w = v * scale, w * scale
        wanted = 'spin' if v < .001 and abs(w) > .003 else 'rolling'
        if wanted == 'spin':
            v = 0.
            if not self.rotation_allowed:
                w = 0.
        else:
            w = max(-self.curvature * v, min(self.curvature * v, w))
        wheel = v + self.orbit * abs(w)
        scale = min(1., self.limits['wheel_speed_limit'] / max(wheel, 1e-12))
        target = (v * scale, w * scale)
        # Change between spin and rolling through an executed zero command.
        # The MPC additionally waits for real chassis feedback to be stopped.
        if wanted != self.mode:
            if max(map(abs, self.control)) > 1e-8:
                target = (0., 0.)
            else:
                self.mode = wanted
        delta = tuple(b - a for a, b in zip(self.control, target))
        fraction = min([1.] + [a * dt / abs(d) for a, d in zip(self.robot['max_acce'], delta) if abs(d) > 1e-12])
        # A common interpolation factor preserves the rolling curvature cone
        # and coupled wheel-speed bound, unlike clipping v and w separately.
        self.control = tuple(a + fraction * d for a, d in zip(self.control, delta))
        return self.control


class RotationLease:
    """An operator's stationary swept-space check, never inferred from a front scan."""
    def __init__(self, seconds=20.):
        if not math.isfinite(seconds) or not 1 <= seconds <= 60:
            raise ValueError('rotation permission duration must be in [1,60] seconds')
        self.seconds, self.until = seconds, 0.

    def grant(self, now):
        self.until = now + self.seconds

    def revoke(self):
        self.until = 0.

    def valid(self, now, enabled, healthy, velocity):
        if not enabled or not healthy or abs(velocity[0]) > .003 or abs(velocity[1]) > .003:
            self.revoke()
        return 0 < self.until and now < self.until
