"""Shared acceptance checks for the core and wall-clock ROS runs."""
import math


def check_motion(samples, validation, arrived):
    """samples contains (seconds after goal, x, measured v, measured yaw rate)."""
    expected = validation.get('expect_arrival', True)
    interval = validation.get('blocked_interval')
    # gate_x=null disables the "stay before the gate" geometric condition for
    # in-lane blocked/stay scenarios.  Legacy scenes without a gate_x key keep
    # the old standstill test including |w| < 0.02; the 2026-12-14 gated scenes
    # use the line-speed-only test because steering alignment may continue.
    has_gate = 'gate_x' in validation
    gate_x = validation.get('gate_x', 0.0)
    longest = wait = 0.
    previous = None
    stayed_before_gate = True
    for t, x, v, w in samples:
        if not all(map(math.isfinite, (t, x, v, w))):
            raise ValueError('Non-finite trajectory')
        if interval and interval[0] <= t <= interval[1]:
            if gate_x is not None:
                stayed_before_gate &= x < gate_x
            # Gated scenes: line speed only.  Legacy scenes: keep the old
            # |v| < .01 and |w| < .02 standstill definition.
            standstill = abs(v) < .01 and (has_gate or abs(w) < .02)
            if standstill:
                wait += t-previous if previous is not None else 0.
                previous = t
                longest = max(wait, longest)
            else:
                previous, wait = None, 0.
    stopped = bool(samples) and abs(samples[-1][2]) < .01 and abs(samples[-1][3]) < .02
    covered = bool(samples) and (not interval or samples[-1][0] >= interval[1]-.2)
    if not expected:
        # A failed startup, a frozen controller, or an early termination cannot
        # stand in for driving up to an obstruction and staying stopped.
        covered = covered and samples[-1][0] >= validation['seconds']-.2 and max(s[2] for s in samples) > .02
    return dict(expected_arrival=expected, stopped_at_end=stopped, gate_wait_s=longest,
                stayed_before_gate=stayed_before_gate, motion_passed=(
                    arrived == expected and (expected or stopped) and covered and stayed_before_gate
                    and longest >= validation.get('require_wait_seconds', 0.)))
