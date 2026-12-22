#!/usr/bin/env python3
"""Private ROS master: real PointCloud2 projector and C++ node, virtual chassis."""
import argparse
import collections
import csv
import hashlib
import json
import os
from pathlib import Path
import signal
import socket
import sys
import subprocess
import time
import xmlrpc.client
import yaml
from dynamic_checks import check_motion


def stop_session(process):
    # roslaunch allows its children 15 s on SIGINT and another 2 s on TERM.
    # Give it time to save the world and reap all nodes before the master.
    for sig, grace in ((signal.SIGINT,22), (signal.SIGTERM,8), (signal.SIGKILL,5)):
        if process.poll() is not None:
            return
        try:
            os.killpg(process.pid,sig)
            process.wait(timeout=grace)
            return
        except ProcessLookupError:
            return
        except subprocess.TimeoutExpired:
            continue
    raise RuntimeError(f'Private ROS process {process.pid} did not exit')


def main():
    package=Path(__file__).resolve().parents[1]
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--scenario',type=Path,default=package/'config/scenario_dynamic_corridor.yaml')
    parser.add_argument('--config',type=Path,default=package/'config/fw_mini_dual_ackermann.yaml')
    parser.add_argument('--output',type=Path,required=True)
    parser.add_argument('--seconds',type=float,default=120.)
    parser.add_argument('--fastlio',action='store_true',help='Use ROS1 FAST-LIO with simulated Livox messages')
    parser.add_argument('--rviz',action='store_true',help='Start RViz and verify live topic subscriptions')
    parser.add_argument('--fixed-speed',action='store_true',help='Disable the optional ROS approach speed cap')
    parser.add_argument('--seed',type=int,help='Override random motion. Inapplicable to keyframed scenes.')
    args=parser.parse_args()
    if (package.parent/'STOP_SIMULATION').exists():parser.error('STOP_SIMULATION present')
    if args.rviz and not os.environ.get('DISPLAY'):parser.error('RViz needs DISPLAY')
    sys.path.insert(0,str(package/'scripts'))
    import fw_mini_sim_sensor as mid
    scenario=yaml.safe_load(args.scenario.read_text())
    scenario['sensor']=mid.sensor_config()
    validation=scenario.get('validation',{})
    planner=yaml.safe_load(args.config.read_text())
    args.output=args.output.resolve();args.output.mkdir(parents=True,exist_ok=False)
    mid.save_metadata(args.output,fastlio=args.fastlio)
    if args.seed is not None:
        if any('keyframes' in obj for obj in scenario['dynamic_obstacles']['objects']):
            parser.error('A scripted scenario does not use a motion seed')
        scenario['dynamic_obstacles']['seed']=args.seed
        scenario['map_file']=str((args.scenario.resolve().parent/scenario['map_file']).resolve())
        args.scenario=args.output/'scenario.yaml'
        args.scenario.write_text(yaml.safe_dump(scenario,sort_keys=False))
    (args.output/'scenario_snapshot.yaml').write_text(yaml.safe_dump(scenario,sort_keys=False))
    # No inherited ROS master or hardware control namespace can enter this test.
    with socket.socket() as s:s.bind(('127.0.0.1',0));port=s.getsockname()[1]
    os.environ['ROS_MASTER_URI']=f'http://127.0.0.1:{port}'
    os.environ['ROS_IP']='127.0.0.1';os.environ.pop('ROS_HOSTNAME',None);os.environ.pop('ROS_NAMESPACE',None)
    os.environ['ROS_HOME']=str(args.output/'ros_home')
    os.environ['ROS_LOG_DIR']=str(args.output/'ros_logs')
    import rospy
    from diagnostic_msgs.msg import DiagnosticArray
    from sensor_msgs.msg import PointCloud2,LaserScan
    from std_msgs.msg import Bool
    from nav_msgs.msg import Path as RosPath
    from visualization_msgs.msg import MarkerArray
    from geometry_msgs.msg import Twist,TwistStamped
    from sensor_msgs import point_cloud2
    counts=collections.Counter();stamps=collections.defaultdict(set);diagnostics=[];paths=[]
    local_routes=[];forecasts=[];confirmed=[];plans=[];commands=[]
    arrived=False
    def counted(msg,kind):
        counts[kind]+=1;stamps[kind].add(msg.header.stamp.to_nsec())
        if kind=='confirmed' and msg.width:
            pts=list(point_cloud2.read_points(msg,field_names=('x','y'),skip_nans=True))
            # Only the replay is sampled. The planner receives all confirmed points.
            confirmed.append([msg.header.stamp.to_nsec(),[[round(x,3),round(y,3)] for x,y in pts[::max(1,len(pts)//80)]]])
    def route(msg,kind):
        if not msg.poses:return
        points=[[round(p.pose.position.x,4),round(p.pose.position.y,4)] for p in msg.poses]
        if kind=='plan' or not local_routes or points!=local_routes[-1][1]:
            (plans if kind=='plan' else local_routes).append([msg.header.stamp.to_nsec(),points])
        counts[kind]+=1
    def forecast(msg):
        arrows=[]
        for m in msg.markers:
            if m.ns=='predicted_displacement' and len(m.points)==2:
                arrows.append([round(z,4) for p in m.points for z in (p.x,p.y)])
            if m.ns=='predicted_route_buffer' and m.points:counts['buffers']+=1
        if msg.markers:
            forecasts.append([msg.markers[0].header.stamp.to_nsec(),arrows])
            if arrows:counts['forecast_frames']+=1
    def command(msg):
        commands.append((msg.linear.x,msg.angular.z))
    def diagnostic(msg):
        for s in msg.status:
            diagnostics.append(dict(time=msg.header.stamp.to_sec(),message=s.message,
                                    **{v.key:v.value for v in s.values}))
    def arrival(msg):
        nonlocal arrived
        arrived=arrived or msg.data
    def path(msg):
        if msg.poses:
            points=[[p.pose.position.x,p.pose.position.y] for p in msg.poses]
            paths.append(hashlib.sha256(json.dumps(points).encode()).hexdigest())
    streams=[];processes=[];subs=[]
    try:
        f=(args.output/'master.log').open('w');streams.append(f)
        core=subprocess.Popen(['roscore','-p',str(port)],stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        processes.append(core)
        master=xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']);ready=False
        for _ in range(100):
            if core.poll() is not None:raise RuntimeError('Private ROS master failed; see master.log')
            try:
                if master.getPid('/dynamic_validation')[0]==1:ready=True;break
            except OSError:pass
            time.sleep(.1)
        if not ready:raise RuntimeError('Private ROS master timeout')
        rospy.init_node('dynamic_validation',anonymous=True,disable_signals=True)
        ns='/neupan_dynamic_sim/'
        subs=[rospy.Subscriber(ns+'diagnostics',DiagnosticArray,diagnostic,queue_size=100),
              rospy.Subscriber(ns+'local_route',RosPath,route,callback_args='local_route',queue_size=4),
              rospy.Subscriber(ns+'neupan_plan',RosPath,route,callback_args='plan',queue_size=4),
              rospy.Subscriber(ns+'dynamic_prediction',MarkerArray,forecast,queue_size=4),
              rospy.Subscriber(ns+'cmd_vel',Twist,command,queue_size=10),
              rospy.Subscriber(ns+'applied_cmd_vel',TwistStamped,counted,callback_args='feedback',queue_size=10),
              rospy.Subscriber(ns+'neupan_arrive',Bool,arrival,queue_size=5),
              rospy.Subscriber(ns+'initial_path',RosPath,path,queue_size=5),
              rospy.Subscriber(ns+'obstacle_cloud',PointCloud2,counted,callback_args='cloud',queue_size=3),
              rospy.Subscriber(ns+'confirmed_obstacles',PointCloud2,counted,callback_args='confirmed',queue_size=3),
              rospy.Subscriber(ns+'scan',LaserScan,counted,callback_args='scan',queue_size=5)]
        f=(args.output/'launch.log').open('w');streams.append(f)
        launch=subprocess.Popen(['roslaunch',str(package/'launch/sim_dynamic_avoidance.launch'),
            'fastlio:='+str(args.fastlio).lower(),
            'use_rviz:='+str(args.rviz).lower(),'auto_goal:=true','scenario_file:='+str(args.scenario.resolve()),
            'dynamic_approach_speed:='+str(not args.fixed_speed).lower(),
            'config_file:='+str(args.config.resolve()),'output:='+str(args.output/'world')],
            stdout=f,stderr=subprocess.STDOUT,start_new_session=True)
        processes.append(launch)
        start=time.monotonic();started_motion=None
        while time.monotonic()-start<args.seconds:
            if launch.poll() is not None:raise RuntimeError('Virtual ROS launch exited; see launch.log')
            if diagnostics and started_motion is None:started_motion=time.monotonic()
            if started_motion and time.monotonic()-started_motion>=validation.get('seconds',args.seconds):break
            if arrived:time.sleep(.5);break
            if (args.output/'world/trajectory.csv').exists():
                # A real collision is recorded, never hidden by pausing the obstacle.
                with (args.output/'world/trajectory.csv').open('rb') as f:
                    f.seek(max(0,f.seek(0,2)-2048))
                    lines=f.read().splitlines()
                if lines and b'True' in lines[-1].split(b',')[10:11]:break
            time.sleep(.15)
        state=master.getSystemState('/dynamic_validation')[2]
        publishers=[name for name,_ in state[0]]
        forbidden={'/ctrl_cmd','/neupan_cmd_vel','/neupan_emergency_stop','/neupan_proximity_stop','/cmd_vel'}
        if forbidden.intersection(publishers):raise RuntimeError('Unexpected vehicle publisher')
        rviz_topics=[name for name,nodes in state[1] if '/neupan_dynamic_rviz' in nodes]
        rviz_ready=all(ns+topic in rviz_topics for topic in ('vehicle','live_obstacles','confirmed_obstacles',
                            'dynamic_prediction','initial_path','local_route','neupan_plan','actual_path'))
        final=dict(arrived_signal=arrived,counts=dict(counts),
                   rviz_requested=args.rviz,rviz_verified=rviz_ready,rviz_topics=rviz_topics,
                   matched_cloud_scan_timestamps=len(stamps['cloud']&stamps['scan']),
                   matched_scan_confirmed_timestamps=len(stamps['scan']&stamps['confirmed']),
                   static_path_unique_hashes=len(set(paths)),
                   master_uri=os.environ['ROS_MASTER_URI'],physical_control_publishers_absent=True,
                   publisher_topics=publishers,elapsed_seconds=time.monotonic()-start)
    finally:
        for s in subs:s.unregister()
        if rospy.core.is_initialized():rospy.signal_shutdown('private virtual test complete')
        cleanup_errors=[]
        for p in reversed(processes):
            try:stop_session(p)
            except (OSError,RuntimeError) as exc:cleanup_errors.append(str(exc))
        for f in streams:f.close()
        (args.output/'diagnostics.json').write_text(json.dumps(diagnostics,indent=2)+'\n')
        (args.output/'replay.json').write_text(json.dumps(dict(routes=local_routes,plans=plans,
            forecasts=forecasts,confirmed=confirmed),separators=(',',':'))+'\n')
        if cleanup_errors:raise RuntimeError(', '.join(cleanup_errors))
    if not (args.output/'world/summary.json').is_file():
        raise RuntimeError('Virtual chassis shutdown did not save summary.json. Check launch.log.')
    world=json.loads((args.output/'world/summary.json').read_text())
    start_goal=world['goals'][0]['wall_seconds'] if world['goals'] else float('inf')
    with (args.output/'world/trajectory.csv').open() as stream:
        samples=[(float(r['wall_seconds'])-start_goal,float(r['x']),float(r['applied_v']),float(r['applied_w']))
                 for r in csv.DictReader(stream) if float(r['wall_seconds'])>=start_goal]
    checks=check_motion(samples,validation,world['arrived'])
    failures=sum(r.get('solved')!='true' and r.get('solver_status')!='-1' for r in diagnostics)
    velocities=planner['robot']['max_speed']
    commands_ok=bool(commands) and all(-1e-5<=v<=velocities[0]+1e-5 and abs(w)<=velocities[1]+1e-5
                                      for v,w in commands)
    solved=[float(x['planner_ms']) for x in diagnostics if x.get('solved')=='true']
    scan_stamps=stamps['scan']
    scan_hz=(len(scan_stamps)-1)*1e9/(max(scan_stamps)-min(scan_stamps)) if len(scan_stamps)>1 else 0.
    tracks=max([int(r.get('dynamic_tracks',0)) for r in diagnostics]+[0])
    observed=bool(counts['forecast_frames'] and counts['buffers'] and tracks)
    require_motion=planner.get('dynamic_avoidance',{}).get('enabled',False) and validation.get('require_motion',True)
    run_info=json.loads((args.output/'world/run.json').read_text())
    profile_sha=hashlib.sha256(args.config.read_bytes()).hexdigest()
    pipeline_passed=(run_info['config_sha256']==profile_sha and
                     final['matched_cloud_scan_timestamps']>=max(10,.9*len(scan_stamps)) and
                     scan_hz>=.9*scenario['sensor']['rate'] and
                     final['matched_scan_confirmed_timestamps']>=max(10,.9*len(scan_stamps))
                     and final['static_path_unique_hashes']==1 and len(solved)>10 and commands_ok
                     and counts['feedback']>10 and counts['local_route']>10 and counts['plan']>10
                     and world['pointcloud_input'] and (not require_motion or observed)
                     and (not args.rviz or rviz_ready))
    final.update(world=world,solved_diagnostic_samples=len(solved),pipeline_passed=pipeline_passed,**checks,
                 profile=planner['profile'],profile_sha256=profile_sha,scan_hz=scan_hz,
                 qp_failures=failures,commands_in_bounds=commands_ok,
                 forecast_observed=observed,max_tracks=tracks,approach_speed_enabled=not args.fixed_speed,
                 approach_limited_cycles=sum(x.get('approach_limited')=='true' for x in diagnostics),
                 planner_max_ms=max(solved,default=None),deadline_misses=sum(t>1000*planner['step_time'] for t in solved),
                 planner_p95_ms=sorted(solved)[int(.95*len(solved))] if solved else None,
                 planner_mean_ms=sum(solved)/len(solved) if solved else None,
                 passed=checks['motion_passed'] and checks['stopped_at_end'] and arrived==world['arrived']
                    and world['collision_count']==0 and failures==0 and world['min_true_clearance']>=planner['collision_threshold']
                    and pipeline_passed)
    (args.output/'verification.json').write_text(json.dumps(final,indent=2)+'\n')
    print(json.dumps(final,indent=2),flush=True)
    return 0 if final['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
