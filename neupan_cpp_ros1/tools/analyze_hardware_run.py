#!/usr/bin/env python3
"""Read an existing FW-mini commands.csv offline; never imports ROS or sends commands."""
import argparse
from collections import Counter, deque
import csv
import json
import math
from pathlib import Path


def finite(row, name):
    value = float(row[name])
    if not math.isfinite(value):
        raise ValueError('Non-finite ' + name)
    return value


def is_true(value):
    return str(value).lower() in ('true', '1')


def wrap(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def analyze(path):
    path = Path(path)
    if path.is_dir():
        path = path / 'commands.csv'
    samples = invalid = 0
    duration = feedback_duration = 0.
    squares = dict(target=0., command=0., error=0., measured_w=0.)
    peaks = dict(target=0., command=0., measured=0., measured_w=0., direction_step_degrees=0.)
    changes = dict(target_x=0, target_y=0, command_x=0, command_y=0)
    previous_sign = {}
    last_angle = last_angle_time = None
    reason_counts, feedback_gears = Counter(), Counter()
    transitions, tail = deque(maxlen=32), deque(maxlen=2500)
    previous_state = None
    first_park = None
    quantized_zero = nonzero_low_speed = direction_jumps = stale_feedback = 0
    max_loop_dt = 0.
    lateral = {name: dict(seconds=0., command_x=0., command_y=0., measured_x=0.,
                         measured_y=0., feedback_seconds=0., error_square=0.)
               for name in ('left_positive_y', 'right_negative_y', 'near_zero_y')}
    with path.open(newline='') as stream:
        reader = csv.DictReader(stream)
        required = {'wall_seconds', 'dt', 'target_x', 'target_y', 'command_x', 'command_y',
                    'enabled', 'stop_override', 'reason', 'feedback_gear', 'feedback_fresh',
                    'measured_x', 'measured_y', 'measured_w_radps'}
        if not required.issubset(reader.fieldnames or []):
            raise ValueError('Missing columns: ' + ', '.join(sorted(required - set(reader.fieldnames or []))))
        for row in reader:
            try:
                t, dt = finite(row, 'wall_seconds'), finite(row, 'dt')
                target = finite(row, 'target_x'), finite(row, 'target_y')
                command = finite(row, 'command_x'), finite(row, 'command_y')
                measured = finite(row, 'measured_x'), finite(row, 'measured_y')
                measured_w = finite(row, 'measured_w_radps')
                if dt <= 0 or None in row.values():
                    raise ValueError('Incomplete row or invalid dt')
            except (ValueError, KeyError, TypeError):
                invalid += 1
                continue
            samples += 1
            max_loop_dt = max(max_loop_dt, dt)
            reason = row['reason']
            reason_counts[reason] += 1
            gear = row['feedback_gear']
            feedback_gears[gear or 'unknown'] += 1
            enabled = is_true(row['enabled'])
            state = (enabled, reason, gear)
            if state != previous_state:
                transitions.append(dict(seconds=t, enabled=enabled, reason=reason,
                                        command_gear=row.get('gear'), feedback_gear=gear))
                previous_state = state
            if gear == '1' and first_park is None:
                first_park = dict(seconds=t, reason=reason, enabled=enabled,
                                  command_gear=row.get('gear'), feedback_gear=gear)
            active = enabled and not is_true(row['stop_override']) and dt <= .3
            if not active:
                last_angle = last_angle_time = None
                previous_sign.clear()
                continue
            duration += dt
            target_speed, speed = math.hypot(*target), math.hypot(*command)
            measured_speed = math.hypot(*measured)
            for key, value in [('target', target_speed), ('command', speed)]:
                peaks[key] = max(peaks[key], value)
            squares['target'] += target_speed**2 * dt
            squares['command'] += speed**2 * dt
            for name, value in zip(changes, (*target, *command)):
                if abs(value) >= .002:
                    sign = 1 if value > 0 else -1
                    if name in previous_sign and sign != previous_sign[name]:
                        changes[name] += 1
                    previous_sign[name] = sign
            if 0 < speed < .005:
                nonzero_low_speed += 1
            # Estimate the driver's 1 mm/s-per-axis truncation near zero.
            if speed > 0 and abs(command[0]) < .001 and abs(command[1]) < .001:
                quantized_zero += 1
            if speed >= .005:
                angle = math.atan2(command[1], command[0])
                if last_angle is not None and t - last_angle_time <= .3:
                    step = abs(math.degrees(wrap(angle - last_angle)))
                    peaks['direction_step_degrees'] = max(peaks['direction_step_degrees'], step)
                    direction_jumps += step > 30.
                last_angle, last_angle_time = angle, t
            else:
                last_angle = last_angle_time = None
            fresh = is_true(row['feedback_fresh'])
            direction = ('left_positive_y' if target[1] >= .005 else
                         'right_negative_y' if target[1] <= -.005 else 'near_zero_y')
            bucket = lateral[direction]
            bucket['seconds'] += dt
            bucket['command_x'] += command[0] * dt
            bucket['command_y'] += command[1] * dt
            if fresh:
                peaks['measured'] = max(peaks['measured'], measured_speed)
                peaks['measured_w'] = max(peaks['measured_w'], abs(measured_w))
                feedback_duration += dt
                squares['error'] += sum((command[i] - measured[i])**2 for i in (0, 1)) * dt
                squares['measured_w'] += measured_w**2 * dt
                bucket['feedback_seconds'] += dt
                bucket['measured_x'] += measured[0] * dt
                bucket['measured_y'] += measured[1] * dt
                bucket['error_square'] += sum((command[i] - measured[i])**2 for i in (0, 1)) * dt
            else:
                stale_feedback += 1
            tail.append(dict(seconds=t, target_x=target[0], target_y=target[1],
                             command_x=command[0], command_y=command[1], speed=speed,
                             measured_speed=measured_speed, measured_w=measured_w, feedback_fresh=fresh))
    if not samples:
        raise ValueError('No complete samples in ' + str(path))
    end = tail[-1]['seconds'] if tail else None
    terminal = [row for row in tail if row['seconds'] >= end - 10.] if tail else []
    run_file = path.parent / 'run.json'
    run = json.loads(run_file.read_text()) if run_file.is_file() else {}
    rms = lambda key, seconds: math.sqrt(squares[key] / seconds) if seconds else None
    lateral_report = {}
    for name, bucket in lateral.items():
        seconds, feedback = bucket['seconds'], bucket['feedback_seconds']
        lateral_report[name] = dict(active_seconds=seconds, fresh_feedback_seconds=feedback,
            mean_command_x_mps=bucket['command_x']/seconds if seconds else None,
            mean_command_y_mps=bucket['command_y']/seconds if seconds else None,
            mean_reported_x_mps=bucket['measured_x']/feedback if feedback else None,
            mean_reported_y_mps=bucket['measured_y']/feedback if feedback else None,
            command_vs_reported_rms_mps=math.sqrt(bucket['error_square']/feedback) if feedback else None)
    return dict(csv=str(path.resolve()),samples=samples,invalid_or_partial_rows=invalid,
                config=run,active_seconds=duration,max_loop_dt_seconds=max_loop_dt,
                active_peak=peaks,active_target_rms_mps=rms('target', duration),
                active_command_rms_mps=rms('command', duration),
                active_fresh_feedback_seconds=feedback_duration,
                command_vs_reported_velocity_rms_mps=rms('error', feedback_duration),
                reported_yaw_rate_rms_radps=rms('measured_w', feedback_duration),
                active_feedback_not_healthy_samples=stale_feedback,
                sign_changes_over_2mmps=changes,
                by_requested_lateral_direction=lateral_report,
                cartesian_direction_steps_over_30deg=direction_jumps,
                nonzero_commands_below_5mmps_samples=nonzero_low_speed,
                estimated_can_zero_despite_nonzero_command_samples=quantized_zero,
                feedback_gears=dict(feedback_gears),first_park_feedback=first_park,
                reason_counts=dict(reason_counts),last_state_transitions=list(transitions),
                last_10_active_seconds=dict(samples=len(terminal),
                    peak_speed_mps=max((r['speed'] for r in terminal), default=None),
                    minimum_speed_mps=min((r['speed'] for r in terminal), default=None),
                    peak_abs_lateral_command_mps=max((abs(r['command_y']) for r in terminal), default=None)),
                notes=['Reported velocity is chassis ctrl_fb, not independent ground truth.',
                       'A Cartesian direction reversal is not a measured steering-angle jump.',
                       'The last active window need not coincide with arrival; goal/TF need a rosbag.',
                       'This offline report does not establish the physical cause or enable motion.'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('path', type=Path, help='commands.csv or its bridge run directory')
    parser.add_argument('--latest', action='store_true', help='Select newest bridge_*/commands.csv below path')
    parser.add_argument('--output', type=Path, help='Also save this JSON report')
    args = parser.parse_args()
    path = args.path.expanduser()
    if args.latest:
        files = list(path.glob('bridge_*/commands.csv'))
        if not files:
            parser.error('No bridge_*/commands.csv found below ' + str(path))
        path = max(files, key=lambda f: f.stat().st_mtime_ns)
    try:
        report = analyze(path)
    except (OSError, ValueError) as ex:
        parser.exit(1, str(ex) + '\n')
    text = json.dumps(report, ensure_ascii=False, indent=2, allow_nan=False) + '\n'
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text)
    print(text, end='')


if __name__ == '__main__':
    main()
