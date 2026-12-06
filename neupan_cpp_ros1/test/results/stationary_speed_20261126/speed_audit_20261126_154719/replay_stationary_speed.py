#!/usr/bin/env python3
"""Replay a stationary scan/goal capture in the C++ core, without ROS or CAN.

Diagnostic cases bypass the collision-stop OUTPUT using the recorded raw QP
action. They do not change or disable the live robot's emergency-stop logic.
"""
import argparse
import copy
import csv
import json
import math
from pathlib import Path
import select
import subprocess

import yaml

PHASES = {0: 'forward_tracking', 1: 'brake_before_turn', 2: 'center_spin',
          3: 'brake_after_turn', 4: 'await_rotation_clearance'}


class Backend:
    def __init__(self, binary, config, model, path, log):
        self.proc = subprocess.Popen([str(binary), str(config), str(model)],
                                     stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                     stderr=log, text=True, bufsize=1)
        request = 'PATH {}\n'.format(len(path))
        for i, (x, y) in enumerate(path):
            a, b = (path[i], path[i+1]) if i+1 < len(path) else (path[i-1], path[i])
            request += '{} {} {}\n'.format(x, y, math.atan2(b[1]-a[1], b[0]-a[0]))
        assert self.call(request) == 'READY'

    def call(self, command):
        self.proc.stdin.write(command)
        self.proc.stdin.flush()
        if not select.select([self.proc.stdout], [], [], 15)[0]:
            raise RuntimeError('Core replay timed out')
        line = self.proc.stdout.readline().strip()
        if not line:
            raise RuntimeError('Core exited during replay')
        return line

    def step(self, state, points, applied, coverage):
        assert self.call('COVERAGE {}\n'.format(int(coverage))) == 'ACK'
        assert self.call('APPLIED {} {}\n'.format(*applied)) == 'ACK'
        line = 'STEP {} {} {} {}\n'.format(*state, len(points))
        line += ''.join('{} {}\n'.format(x, y) for x, y in points)
        v = list(map(float, self.call(line).split()))
        if len(v) != 15:
            raise RuntimeError('Expected dual Ackermann 15-field backend')
        return dict(v=v[0], w=v[1], solved=bool(v[2]), stop=bool(v[3]),
                    arrive=bool(v[4]), distance=v[5], planner_ms=v[6],
                    raw_v=v[7], raw_w=v[8], braking=bool(v[9]),
                    phase=PHASES[int(v[10])], heading_error=v[11],
                    coverage=bool(v[12]), solver_status=int(v[13]))

    def close(self):
        self.proc.stdin.close()
        try:
            self.proc.wait(timeout=3)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            self.proc.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('snapshot', 'config', 'model', 'binary', 'output'):
        parser.add_argument('--' + name, type=Path, required=True)
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=False)
    snapshot = json.loads(args.snapshot.read_text())
    source = yaml.safe_load(args.config.read_text())
    state = snapshot['state']
    bearing = math.atan2(snapshot['goal'][1]-state[1], snapshot['goal'][0]-state[0])
    cases = [
        ('snapshot_protected', False, False, False, False, False, 30),
        ('snapshot_stop_bypass_parked', True, False, True, False, False, 30),
        ('snapshot_rate_relaxed_parked', True, True, True, False, False, 30),
        ('snapshot_already_facing_goal', True, True, True, True, False, 30),
        ('virtual_turn_then_drive_no_obstacles', True, True, True, False, True, 280),
    ]
    results = []
    with (args.output / 'replay.csv').open('w', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=['case', 'tick', 'x', 'y', 'yaw',
                               'selected_v', 'selected_w', 'v', 'w', 'raw_v', 'raw_w',
                               'solved', 'stop', 'arrive', 'distance', 'planner_ms',
                               'braking', 'phase', 'heading_error', 'coverage', 'solver_status'])
        writer.writeheader()
        for name, bypass, relaxed, coverage, aligned, virtual, steps in cases:
            cfg = copy.deepcopy(source)
            if not relaxed:
                cfg['robot']['max_speed'][0] = .05
                cfg['ref_speed'] = .05
            else:
                cfg['robot']['max_acce'] = [100., 100.]
                for key in ('linear_jerk', 'angular_jerk', 'command_linear_jerk', 'command_angular_jerk'):
                    cfg['dual_ackermann'][key] = 10000.
                cfg['adjust']['control_change_weight'] = [0., 0.]
            path = args.output / (name + '.yaml')
            path.write_text(yaml.safe_dump(cfg, sort_keys=False))
            pose = list(state)
            if aligned:
                pose[2] = bearing
            points = [] if virtual else snapshot['obstacle_points']
            applied = [0., 0.]
            rows = []
            with (args.output / (name + '.log')).open('w') as log:
                backend = Backend(args.binary, path, args.model, snapshot['path'], log)
                try:
                    for tick in range(steps):
                        info = backend.step(pose, points, applied, coverage)
                        action = [info['raw_v'], info['raw_w']] if bypass else [info['v'], info['w']]
                        if info['arrive'] or (not info['solved'] and not info['braking']):
                            action = [0., 0.]
                        row = dict(case=name, tick=tick, x=pose[0], y=pose[1], yaw=pose[2],
                                   selected_v=action[0], selected_w=action[1], **info)
                        rows.append(row)
                        writer.writerow(row)
                        if virtual:
                            pose[0] += action[0]*math.cos(pose[2])*.1
                            pose[1] += action[0]*math.sin(pose[2])*.1
                            pose[2] = math.atan2(math.sin(pose[2]+action[1]*.1),
                                                math.cos(pose[2]+action[1]*.1))
                            applied = action
                        if info['arrive']:
                            break
                finally:
                    backend.close()
            result = dict(case=name, collision_output_bypassed=bypass,
                          hardware_feedback_gate_bypassed=True,
                          simulated_rotation_permission=coverage, rate_constraints_relaxed=relaxed,
                          pose_fixed=not virtual, pose_rotated_to_goal=aligned,
                          real_obstacle_snapshot=not virtual, cycles=len(rows),
                          max_v=max(r['selected_v'] for r in rows),
                          max_abs_w=max(abs(r['selected_w']) for r in rows),
                          phases=sorted(set(r['phase'] for r in rows)),
                          stop_cycles=sum(r['stop'] for r in rows),
                          solved_cycles=sum(r['solved'] for r in rows),
                          arrived=rows[-1]['arrive'], final_virtual_pose=pose)
            results.append(result)
            print(json.dumps(result, ensure_ascii=False), flush=True)
    summary = dict(hardware_connected=False, live_safety_modified=False,
                   current_goal_heading_error_degrees=math.degrees(snapshot['goal_heading_error']),
                   results=results)
    (args.output / 'summary.json').write_text(json.dumps(summary, ensure_ascii=False, indent=2) + '\n')


if __name__ == '__main__':
    main()
