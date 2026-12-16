#!/usr/bin/env python3
"""Real ROS TF buffer regression: delayed TF must not bypass real scan loss.

Runs only on a private master with synthetic scans; no hardware bridge/CAN.
"""
import argparse
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import sys
import threading
import time
import xmlrpc.client
import yaml

ROOT = Path(__file__).resolve().parents[1]
from ros1_dual_ackermann_test import stop_owned


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path,required=True)
    p.add_argument('--binary',type=Path)
    args=p.parse_args();out=args.output.expanduser().resolve();out.mkdir(parents=True,exist_ok=False)
    with socket.socket() as sock:
        sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
    os.environ.update(ROS_MASTER_URI='http://127.0.0.1:'+str(port),ROS_IP='127.0.0.1',ROS_LOG_DIR=str(out/'roslogs'))
    os.environ.pop('ROS_HOSTNAME',None)
    config_file=ROOT/'config/fw_mini_dual_ackermann_navigation.yaml'
    config=yaml.safe_load(config_file.read_text())
    front=config['robot']['length']/2.
    stop=config['collision_threshold']
    handles=[];processes=[];running=[True];result={'hardware_started':False,'tf_lag_seconds':.002,'passed':False,
        'stop_threshold_m':stop,'near_gap_m':stop+.05,'emergency_gap_m':stop/2.}
    try:
        def start(name,cmd):
            h=(out/(name+'.log')).open('w');handles.append(h)
            process=subprocess.Popen(cmd,stdout=h,stderr=subprocess.STDOUT,start_new_session=True)
            processes.append(process);return process
        start('master',['roscore','-p',str(port)])
        master=xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
        for _ in range(100):
            try:
                if master.getPid('/tf_regression')[0]==1:break
            except OSError:pass
            time.sleep(.1)
        else:raise RuntimeError('Private ROS master unavailable')
        import rospy,tf2_ros
        from geometry_msgs.msg import TransformStamped,PoseStamped,Twist
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import Path as ROSPath
        from std_msgs.msg import Bool
        from diagnostic_msgs.msg import DiagnosticArray
        rospy.init_node('scan_tf_regression',anonymous=True,disable_signals=True)
        frame,base='tf_regression/map','tf_regression/base'
        state={'mode':'normal','samples':[],'last_diagnostic':None}
        lock=threading.Lock()
        def velocity(msg):
            with lock:state['samples'].append((time.monotonic(),'cmd',msg.linear.x,msg.angular.z))
        def emergency(msg):
            with lock:state['samples'].append((time.monotonic(),'emergency',msg.data))
        def diagnostic(msg):
            if msg.status:state['last_diagnostic']={v.key:v.value for v in msg.status[0].values}
        subs=[rospy.Subscriber('/tf_regression/cmd',Twist,velocity,queue_size=20),
              rospy.Subscriber('/tf_regression/emergency',Bool,emergency,queue_size=20),
              rospy.Subscriber('/tf_regression/diag',DiagnosticArray,diagnostic,queue_size=20)]
        scans=rospy.Publisher('/tf_regression/scan',LaserScan,queue_size=1)
        paths=rospy.Publisher('/tf_regression/path',ROSPath,queue_size=1,latch=True)
        tf_pub=tf2_ros.TransformBroadcaster()
        def publish():
            while running[0] and not rospy.is_shutdown():
                stamp=rospy.Time.now()
                tf=TransformStamped();tf.header.frame_id=frame;tf.child_frame_id=base
                tf.header.stamp=stamp-rospy.Duration(.002);tf.transform.rotation.w=1.
                tf_pub.sendTransform(tf)
                mode=state['mode']
                if mode!='no_scan':
                    scan=LaserScan();scan.header.frame_id='tf_regression/missing_frame' if mode=='missing_tf' else base
                    scan.header.stamp=stamp+rospy.Duration(2.) if mode=='future_scan' else stamp
                    scan.angle_min=-math.pi/2;scan.angle_max=math.pi/2;scan.angle_increment=math.pi/180
                    scan.range_min=.02;scan.range_max=8.;scan.ranges=[float('inf')]*181
                    if mode=='near_obstacle':scan.ranges[90]=front+result['near_gap_m']
                    if mode=='inside_stop':scan.ranges[90]=front+result['emergency_gap_m']
                    scans.publish(scan)
                time.sleep(.1)
        publisher=threading.Thread(target=publish,daemon=True);publisher.start()
        binary=args.binary
        if binary is None:
            from roslib.packages import find_node
            binary=Path(find_node('neupan_cpp_ros1','neupan_node')[0])
        params=dict(config_file=str(config_file),
                    dune_checkpoint=str(ROOT/'models/fw_mini.bin'),map_frame=frame,base_frame=base,lidar_frame=base,
                    applied_cmd_topic='',rotation_clearance_topic='',scan_timeout=.5,pose_timeout=.5,
                    control_rate=10.,scan_range_min=.02,scan_range_max=8.,solver_fail_grace=0)
        for k,v in params.items():rospy.set_param('/tf_regression/planner/'+k,v)
        start('planner',[str(binary),'__name:=planner','__ns:=/tf_regression',
            '/scan:=/tf_regression/scan','/initial_path:=/tf_regression/path',
            '/neupan_cmd_vel:=/tf_regression/cmd','/neupan_emergency_stop:=/tf_regression/emergency',
            '/neupan_diagnostics:=/tf_regression/diag'])
        path=ROSPath();path.header.frame_id=frame;path.header.stamp=rospy.Time.now()
        for x in (0.,2.):
            ps=PoseStamped();ps.header=path.header;ps.pose.position.x=x;ps.pose.orientation.w=1.;path.poses.append(ps)
        paths.publish(path)
        def phase(mode,settle,duration):
            state['mode']=mode;time.sleep(settle);start=time.monotonic();time.sleep(duration)
            with lock:rows=[r for r in state['samples'] if r[0]>=start]
            stops=[r[2] for r in rows if r[1]=='emergency'];cmd=[r for r in rows if r[1]=='cmd']
            return dict(samples=len(cmd),emergency_true=sum(stops),emergency_messages=len(stops),
                        max_abs_v=max((abs(r[2]) for r in cmd),default=0.),
                        last_v=cmd[-1][2] if cmd else None,last_w=cmd[-1][3] if cmd else None,
                        diagnostic=state['last_diagnostic'])
        result['delayed_tf']=phase('normal',1.8,2.5)
        result['scan_loss']=phase('no_scan',.75,.6)
        result['recovery']=phase('normal',1.,.8)
        result['near_obstacle']=phase('near_obstacle',.7,.6)
        result['real_obstacle']=phase('inside_stop',.7,.6)
        result['recovery_2']=phase('normal',1.,.6)
        result['tf_loss']=phase('missing_tf',.75,.6)
        result['future_scan']=phase('future_scan',.3,.5)
        result['physical_command_topics']=[n for n,_ in master.getSystemState('/tf_regression')[2][0]
                                          if n in ('/ctrl_cmd','/cmd_vel','/neupan_cmd_vel')]
        def moving(key):
            d=result[key];return d['samples']>=5 and d['emergency_messages']>=5 and d['emergency_true']==0 and d['max_abs_v']>.002
        def stopped(key):
            d=result[key];return d['samples']>=3 and d['emergency_true']>=3 and d['max_abs_v']<1e-8 and abs(d['last_w'])<1e-8
        near=result['near_obstacle']
        result['passed']=(all(moving(k) for k in ['delayed_tf','recovery','recovery_2'])
            and all(stopped(k) for k in ['scan_loss','real_obstacle','tf_loss','future_scan'])
            and near['samples']>=3 and near['emergency_messages']>=3 and near['emergency_true']==0
            and near['max_abs_v']<1e-8 and abs(near['last_w'])<1e-8
            and near['diagnostic']['local_avoidance_blocked']=='true'
            and result['real_obstacle']['diagnostic']['planner_collision_stop']=='true'
            and not result['physical_command_topics'])
    except Exception as exc:result['error']=str(exc)
    finally:
        running[0]=False
        for process in reversed(processes):stop_owned(process)
        for h in handles:h.close()
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n')
    print(json.dumps(result,indent=2),flush=True)
    return 0 if result['passed'] else 1


if __name__=='__main__':raise SystemExit(main())
