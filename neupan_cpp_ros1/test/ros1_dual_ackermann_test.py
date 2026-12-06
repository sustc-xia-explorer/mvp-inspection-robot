#!/usr/bin/env python3
"""Headless ROS1 4WS integration on an isolated master. No CAN or chassis.

Uses the same virtual world and node as sim_dual_ackermann.launch, and records
each diagnostic stamp once rather than repeatedly timing the 50 Hz logger.
"""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import xmlrpc.client

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]


def trajectory_quality(output, scenario, model, continuous=False):
    path_file=output/'world/goal_001_path.json'
    trace_file=output/'world/trajectory.csv'
    if not path_file.exists() or not trace_file.exists():
        return dict(passed=False,error='Missing virtual trajectory or reference')
    path=np.array(json.loads(path_file.read_text()))[:,:2]
    aa=path[:-1];dd=np.diff(path,axis=0);den=np.sum(dd*dd,axis=1);valid=den>1e-12
    aa,dd,den=aa[valid],dd[valid],den[valid]
    rows=[r for r in csv.DictReader(trace_file.open()) if r.get('active')=='True' and r.get('acknowledged')=='True']
    errors=[];stall=longest=0.;spins=0;last_phase='';yaw=[]
    low_duration=longest_low=0.;heading_errors=[];phase_seconds={}
    for r in rows:
        xy=np.array([float(r['x']),float(r['y'])]);fraction=np.clip(np.sum((xy-aa)*dd,axis=1)/den,0.,1.)
        errors.append(float(np.linalg.norm(xy-aa-fraction[:,None]*dd,axis=1).min()))
        phase=r.get('motion_phase','');align=r.get('steering_alignment','0')=='1'
        phase_seconds[phase]=phase_seconds.get(phase,0.)+float(r['dt'])
        if phase=='center_spin' and last_phase!='center_spin':spins+=1
        last_phase=phase;yaw.append(float(r['yaw']))
        speed=abs(float(r['applied_v'])) if model=='dual_ackermann' else math.hypot(float(r['applied_vx']),float(r['applied_vy']))
        low=speed<.02 and float(r['goal_distance'])>.2 and r['arrived']!='True'
        low_duration=low_duration+float(r['dt']) if low else 0.;longest_low=max(longest_low,low_duration)
        if speed>=.02 and phase=='forward_tracking':
            i=int(np.argmin(np.linalg.norm(xy-aa-fraction[:,None]*dd,axis=1)))
            tangent=math.atan2(dd[i,1],dd[i,0])
            heading_errors.append(abs(math.degrees(math.remainder(tangent-float(r['yaw']),2*math.pi))))
        unplanned=low and not align and (phase=='forward_tracking' if model=='dual_ackermann' else True)
        stall=stall+float(r['dt']) if unplanned else 0.;longest=max(longest,stall)
    maximum=max(errors) if errors else float('inf')
    variation=float(np.sum(np.abs(np.diff(yaw))))
    fixture=scenario.get('test_reference_path',[])
    hard=model=='dual_ackermann' and len(fixture) in (3,4)
    budget=.10
    passed=maximum<=budget and longest<=1.5
    if hard:passed &= (spins==0 if continuous else spins<=len(fixture)-2)
    return dict(passed=passed,max_path_error=maximum,max_unplanned_low_speed_seconds=longest,
                spin_maneuvers=spins,yaw_total_variation=variation,
                path_error_budget_m=budget,max_low_speed_including_turn_seconds=longest_low,
                rolling_heading_error_p95_deg=float(np.percentile(heading_errors,95)) if heading_errors else 0.,
                phase_seconds=phase_seconds,
                hard_90_overshoot_m=max(0.,max(float(r['x']) for r in rows))
                    if hard and len(fixture)==3 and abs(fixture[1][0])<1e-8 and rows else None)


def stop_owned(process):
    if process is None or process.poll() is not None:
        return
    os.killpg(process.pid, signal.SIGINT)
    try:
        process.wait(timeout=12)
    except subprocess.TimeoutExpired:
        os.killpg(process.pid, signal.SIGTERM)
        try:
            process.wait(timeout=5)
        except subprocess.TimeoutExpired:
            os.killpg(process.pid, signal.SIGKILL)
            process.wait()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--config', type=Path, default=ROOT/'config/fw_mini_dual_ackermann.yaml')
    parser.add_argument('--scenario', type=Path, default=ROOT/'config/scenario_dual_ackermann.yaml')
    parser.add_argument('--timeout', type=float, default=300.)
    parser.add_argument('--allow-omni-baseline', action='store_true',
                        help='Explicitly allow the frozen omni profile for same-host comparison')
    args = parser.parse_args()
    args.output = args.output.expanduser().resolve()
    args.output.mkdir(parents=True, exist_ok=False)
    config = yaml.safe_load(args.config.read_text())
    model = config['robot']['kinematics']
    if model != 'dual_ackermann' and not (model == 'omni' and args.allow_omni_baseline):
        parser.error('This regression requires the dual_ackermann model')
    scenario = yaml.safe_load(args.scenario.read_text())
    goal = scenario['default_goal'][:2]
    with socket.socket() as sock:
        sock.bind(('127.0.0.1', 0))
        port = sock.getsockname()[1]
    os.environ['ROS_MASTER_URI'] = 'http://127.0.0.1:'+str(port)
    os.environ['ROS_IP'] = '127.0.0.1'
    os.environ.pop('ROS_HOSTNAME', None)
    os.environ['ROS_LOG_DIR'] = str(args.output/'roslogs')
    master = launch = None
    diagnostics = []
    pose = [None]
    arrived = [False]
    seen = set()
    started = time.monotonic()
    goal_sent = None
    error = None
    topics = None
    handles = []
    try:
        handles.append((args.output/'roscore.log').open('w'))
        master = subprocess.Popen(['roscore', '-p', str(port)], stdout=handles[-1],
                                  stderr=subprocess.STDOUT, start_new_session=True)
        server = xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
        for _ in range(100):
            try:
                if server.getPid('/fourws_regression')[0] == 1:
                    break
            except OSError:
                pass
            if master.poll() is not None:
                raise RuntimeError('Private ROS master exited')
            time.sleep(.1)
        else:
            raise RuntimeError('Private ROS master did not start')

        import rospy
        from diagnostic_msgs.msg import DiagnosticArray
        from geometry_msgs.msg import PoseStamped
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Bool
        rospy.init_node('fourws_ipc_regression', anonymous=True, disable_signals=True)

        def on_odom(msg):
            p = msg.pose.pose.position
            pose[0] = [p.x, p.y]

        def on_diagnostics(msg):
            stamp = (msg.header.stamp.secs, msg.header.stamp.nsecs)
            if stamp in seen:
                return
            seen.add(stamp)
            for status in msg.status:
                if status.name != 'neupan':
                    continue
                values = {v.key: v.value for v in status.values}
                if 'planner_ms' not in values:
                    continue
                diagnostics.append(dict(wall_seconds=time.monotonic()-started,
                    stamp_secs=stamp[0], stamp_nsecs=stamp[1], message=status.message,
                    phase=values.get('motion_phase', ''), solved=values.get('solved', ''),
                    solver_status=values.get('solver_status', '-1'),
                    planner_ms=float(values['planner_ms']),
                    cmd_v=float(values.get('cmd_v', '0')), cmd_vy=float(values.get('cmd_vy', '0')),
                    cmd_w=float(values.get('cmd_w', '0')),
                    min_distance=values.get('min_distance', ''),
                    command_interval=float(values.get('command_interval','0')),
                    execution_feedback_interval=float(values.get('execution_feedback_interval','0')),
                    jerk_boundary_recovery=values.get('jerk_boundary_recovery', 'false')))

        subscribers = [rospy.Subscriber('/neupan_sim/odom', Odometry, on_odom, queue_size=1),
            rospy.Subscriber('/neupan_sim/neupan_arrive', Bool,
                             lambda msg: arrived.__setitem__(0, msg.data), queue_size=1),
            rospy.Subscriber('/neupan_sim/diagnostics', DiagnosticArray, on_diagnostics, queue_size=50)]
        publisher = rospy.Publisher('/neupan_sim/goal', PoseStamped, queue_size=1)
        handles.append((args.output/'roslaunch.log').open('w'))
        launch_file = 'sim_dual_ackermann.launch' if model == 'dual_ackermann' else 'sim_complete.launch'
        launch = subprocess.Popen(['roslaunch', str(ROOT/'launch'/launch_file),
            'use_rviz:=false', 'auto_goal:=false', 'config_file:='+str(args.config.resolve()),
            'scenario_file:='+str(args.scenario.resolve()), 'output:='+str(args.output/'world')],
            stdout=handles[-1], stderr=subprocess.STDOUT, start_new_session=True)
        rospy.wait_for_message('/neupan_sim/odom', Odometry, timeout=30.)
        deadline = time.monotonic()+10
        while publisher.get_num_connections() < 1:
            if time.monotonic() > deadline:
                raise RuntimeError('Virtual goal subscriber unavailable')
            time.sleep(.1)
        message = PoseStamped()
        message.header.frame_id = 'neupan_sim/map'
        message.header.stamp = rospy.Time.now()
        message.pose.orientation.w = 1.
        message.pose.position.x, message.pose.position.y = goal
        goal_sent = time.monotonic()
        publisher.publish(message)
        next_update = goal_sent+20
        while not (arrived[0] and pose[0] is not None and math.dist(pose[0], goal) < .1):
            if launch.poll() is not None:
                raise RuntimeError('Simulation roslaunch exited')
            elapsed = time.monotonic()-goal_sent
            if elapsed > args.timeout:
                raise RuntimeError('Virtual goal timeout; pose='+str(pose[0]))
            if time.monotonic() >= next_update:
                print(json.dumps(dict(elapsed=elapsed, goal=goal, pose=pose[0])), flush=True)
                next_update += 20
            time.sleep(.05)
        travel_seconds = time.monotonic()-goal_sent
        time.sleep(.5)
        topics = server.getSystemState('/fourws_regression')[2]
        if any(name in ('/ctrl_cmd', '/cmd_vel', '/neupan_cmd_vel') for name, nodes in topics[0]):
            raise RuntimeError('Unexpected non-virtual command topic on private master')
    except Exception as exc:
        error = str(exc)
        travel_seconds = time.monotonic()-goal_sent if goal_sent is not None else None
    finally:
        stop_owned(launch)
        stop_owned(master)
        for handle in handles:
            handle.close()

    world_file = args.output/'world/summary.json'
    world = json.loads(world_file.read_text()) if world_file.exists() else {}
    goal_start = goal_sent-started if goal_sent is not None else float('inf')
    active = [r for r in diagnostics if r['wall_seconds'] >= goal_start and r['solver_status'] != '-1']
    ms = np.array([r['planner_ms'] for r in active])
    failed = sum(r['solved'].lower() != 'true' for r in active)
    quality=trajectory_quality(args.output,scenario,model,config.get('dual_ackermann',{}).get('continuous_turns',False))
    report = dict(passed=error is None and bool(world.get('arrived')) and
                  world.get('collision_count') == 0 and world.get('min_true_clearance', 0) >= .12 and failed == 0 and quality['passed'],
        error=error, kinematics=model, profile=config.get('profile','FW-4WS-FRONT-V1' if model=='dual_ackermann' else 'FW-OMNI-LIGHT-TURN-V2'),
        goal=goal, travel_wall_seconds=travel_seconds, final_pose=pose[0],
        diagnostic_cycles=len(active), solver_failed_cycles=failed,
        planner_average_ms=float(ms.mean()) if len(ms) else None,
        planner_p95_ms=float(np.percentile(ms, 95)) if len(ms) else None,
        planner_max_ms=float(ms.max()) if len(ms) else None,
        budget_100ms_misses=int((ms > 100.).sum()),
        private_ros_master=os.environ['ROS_MASTER_URI'], hardware_started=False,
        world=world, quality=quality, published_topics=topics[0] if topics else None)
    if diagnostics:
        with (args.output/'diagnostics.csv').open('w') as stream:
            writer = csv.DictWriter(stream, fieldnames=list(diagnostics[0]))
            writer.writeheader()
            writer.writerows(diagnostics)
    (args.output/'summary.json').write_text(json.dumps(report, indent=2)+'\n')
    print(json.dumps(report, indent=2), flush=True)
    return 0 if report['passed'] else 1


if __name__ == '__main__':
    raise SystemExit(main())
