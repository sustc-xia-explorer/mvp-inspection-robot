#!/usr/bin/env python3
"""Body-frame hardware limits, sharing omni math with the virtual plant."""
import copy
import math
from command_guard import fw_fields
from planar_kinematics import PlanarPlant


def driver_fields(action, gear, model):
    fw_fields((0., 0.), gear)
    if len(action) != 2 or not all(math.isfinite(v) for v in action):
        raise ValueError('invalid body command')
    if model == 'omni':
        return gear, action[0], 0., action[1]  # m/s, deg/s, m/s
    if model == 'diff':
        return fw_fields(action, gear)
    raise ValueError('unknown kinematics')


class HardwareCommandGuard:
    """Timeout/fault stops latch until an explicit enable; starts disabled."""
    def __init__(self, robot, timeout=.3, speed_limit=None):
        body = copy.deepcopy(robot)
        if speed_limit is not None:
            if not math.isfinite(speed_limit) or not 0 < speed_limit <= body['max_speed'][0]:
                raise ValueError('speed_limit must be positive and <= planner maximum')
            body['max_speed'][0] = speed_limit
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('invalid command timeout')
        self.plant = PlanarPlant(body)
        self.model, self.timeout = body['kinematics'], timeout
        self.target, self.applied = (0., 0.), (0., 0.)
        self.enabled, self.emergency = False, False
        self.receipt, self.enabled_at = None, None
        self.reason, self.stop_override = 'disabled', True
        self.plant.apply((0., 0.), 0., .02)

    def stop(self, reason):
        self.enabled, self.receipt, self.target = False, None, (0., 0.)
        self.applied = self.plant.apply((0., 0.), 0., .02, emergency=True)
        self.reason, self.stop_override = reason, True

    def set_emergency(self, active):
        self.emergency = bool(active)
        if active:self.stop('emergency_stop')

    def enable(self, active, now):
        if not active:
            self.stop('operator_disable')
            return True
        if self.emergency:return False
        if not self.enabled:
            self.enabled, self.enabled_at = True, now
            self.receipt, self.target = None, (0., 0.)
            self.reason = 'waiting_fresh_command'
        return True

    def receive(self, vx, vy, wz, now):
        if (not all(math.isfinite(v) for v in (vx, vy, wz, now)) or
                (self.model == 'omni' and abs(wz) > 1e-6) or
                (self.model == 'diff' and abs(vy) > 1e-6)):
            self.stop('invalid_command')
            return False
        if self.enabled:
            self.target = (vx, vy) if self.model == 'omni' else (vx, wz)
            self.receipt = now
        return True

    def tick(self, now, dt):
        if not math.isfinite(now) or not math.isfinite(dt) or dt <= 0 or dt > self.timeout:
            self.stop('bridge_loop_timeout')
        if self.emergency:self.stop('emergency_stop')
        if not self.enabled:return self.applied
        age = now-(self.receipt if self.receipt is not None else self.enabled_at)
        if age < 0 or age > self.timeout:
            self.stop('command_timeout')
            return self.applied
        self.stop_override = False
        self.reason = 'tracking' if self.receipt is not None else 'waiting_fresh_command'
        self.applied = self.plant.apply(self.target, 0., dt)
        return self.applied


class ChassisHealth:
    def __init__(self, timeout=.3, require_ctrl=True, require_io=True):
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError('invalid feedback timeout')
        self.timeout, self.require_ctrl, self.require_io = timeout, require_ctrl, require_io
        self.ctrl_at, self.io_at, self.gear = None, None, None
        self.velocity, self.estop = (0., 0., 0.), False
        self.joypad_control = False
        self.valid_ctrl = False

    def ctrl(self, gear, vx, vy, wz_deg, now):
        self.ctrl_at, self.gear = now, gear
        self.valid_ctrl = all(math.isfinite(v) for v in (vx, vy, wz_deg))
        if self.valid_ctrl:self.velocity = vx, vy, math.radians(wz_deg)

    def io(self, estop, now, joypad_control=False):
        self.io_at, self.estop = now, bool(estop)
        self.joypad_control = bool(joypad_control)

    def check(self, now, expected_gear):
        def fresh(stamp):return stamp is not None and 0 <= now-stamp <= self.timeout
        if self.estop:return 'chassis_estop'
        if self.joypad_control:return 'manual_control_active'
        if self.require_ctrl and (not fresh(self.ctrl_at) or not self.valid_ctrl):return 'chassis_feedback_stale_or_invalid'
        if self.require_io and not fresh(self.io_at):return 'io_feedback_stale'
        if self.require_ctrl and self.gear != expected_gear:return 'gear_mismatch'
        return ''
