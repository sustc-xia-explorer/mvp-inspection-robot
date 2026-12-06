#!/usr/bin/env python3
"""Private-master execution-feedback regression. No CAN or physical bridge."""
import argparse
import json
import math
import os
from pathlib import Path
import socket
import subprocess
import threading
import time
import xmlrpc.client
from ros1_dual_ackermann_test import stop_owned

ROOT=Path(__file__).resolve().parents[1]

def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',required=True,type=Path);p.add_argument('--binary',type=Path)
    a=p.parse_args();out=a.output.expanduser().resolve();out.mkdir(parents=True,exist_ok=False)
    with socket.socket() as s:s.bind(('127.0.0.1',0));port=s.getsockname()[1]
    os.environ.update(ROS_MASTER_URI='http://127.0.0.1:'+str(port),ROS_IP='127.0.0.1',ROS_LOG_DIR=str(out/'roslogs'))
    os.environ.pop('ROS_HOSTNAME',None)
    processes=[];handles=[];running=[True];result={'hardware_started':False,'passed':False}
    try:
        def start(name,cmd):
            log=(out/(name+'.log')).open('w');handles.append(log)
            process=subprocess.Popen(cmd,stdout=log,stderr=subprocess.STDOUT,start_new_session=True)
            processes.append(process)
        start('master',['roscore','-p',str(port)])
        master=xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
        for _ in range(100):
            try:
                if master.getPid('/feedback_regression')[0]==1:break
            except OSError:pass
            time.sleep(.1)
        else:raise RuntimeError('Private ROS master unavailable')
        import rospy,tf2_ros
        from geometry_msgs.msg import TransformStamped,TwistStamped,Twist,PoseStamped
        from sensor_msgs.msg import LaserScan
        from nav_msgs.msg import Path as ROSPath
        from std_msgs.msg import Bool
        from diagnostic_msgs.msg import DiagnosticArray
        rospy.init_node('execution_feedback_regression',anonymous=True,disable_signals=True)
        state={'enabled':False,'mode':'normal','mode_at':time.monotonic(),'enabled_at':0.,'command':(0.,0.),'pose':[0.,0.,0.],'actual':[0.,0.],'emergency':True,'rows':[],'diagnostics':[]}
        lock=threading.RLock();frame,base='execution_test/map','execution_test/base'
        def command(msg):
            with lock:state['command']=(msg.linear.x,msg.angular.z);state['rows'].append([time.monotonic(),msg.linear.x,msg.angular.z])
        def emergency(msg):
            with lock:
                state['emergency']=msg.data
                if msg.data:state['enabled']=False
        def diagnostic(msg):
            for st in msg.status:
                if st.name=='neupan':state['diagnostics'].append({v.key:v.value for v in st.values})
        subs=[rospy.Subscriber('/execution_test/cmd',Twist,command,queue_size=100),rospy.Subscriber('/execution_test/emergency',Bool,emergency,queue_size=100),rospy.Subscriber('/execution_test/diag',DiagnosticArray,diagnostic,queue_size=100)]
        feedback=rospy.Publisher('/execution_test/measured',TwistStamped,queue_size=1)
        enable=rospy.Publisher('/execution_test/enabled',Bool,queue_size=1)
        scan=rospy.Publisher('/execution_test/scan',LaserScan,queue_size=1)
        path=rospy.Publisher('/execution_test/path',ROSPath,queue_size=1,latch=True)
        tf_pub=tf2_ros.TransformBroadcaster()
        def loop():
            previous=time.monotonic()
            while running[0] and not rospy.is_shutdown():
                now=time.monotonic();dt=min(.04,max(.001,now-previous));previous=now
                with lock:
                    target=state['command'] if state['enabled'] and now-state['enabled_at']>.4 else (0.,0.)
                    for axis,limit in enumerate((.3,.8)):
                        wanted=target[axis] if abs(target[axis])>(.015 if axis==0 else .02) else 0.
                        delta=(wanted-state['actual'][axis])*min(1.,dt/.15)
                        state['actual'][axis]+=max(-limit*dt,min(limit*dt,delta))
                    v,w=state['actual'];pose=state['pose'];pose[0]+=v*math.cos(pose[2]+w*dt/2)*dt;pose[1]+=v*math.sin(pose[2]+w*dt/2)*dt;pose[2]+=w*dt
                    mode=state['mode'];elapsed=now-state['mode_at'];raw_v,raw_w=v,w
                    if mode=='transients':
                        if elapsed% .6<.06:raw_v=-.016
                        elif .18<elapsed% .6<.22:raw_w=.09
                        if 2.5<elapsed<2.55:raw_v=.098
                    if mode=='persistent_reverse':raw_v=-.02
                    if mode=='gross_reverse':raw_v=-.12
                    stamp=rospy.Time.now();tf=TransformStamped();tf.header.frame_id=frame;tf.child_frame_id=base;tf.header.stamp=stamp+rospy.Duration(.03)
                    tf.transform.translation.x,tf.transform.translation.y=pose[:2];tf.transform.rotation.z=math.sin(pose[2]/2);tf.transform.rotation.w=math.cos(pose[2]/2);tf_pub.sendTransform(tf)
                    if mode!='enable_loss':enable.publish(Bool(state['enabled']))
                    if mode!='feedback_loss':
                        msg=TwistStamped();msg.header.frame_id=base;msg.header.stamp=stamp;msg.twist.linear.x=raw_v;msg.twist.angular.z=raw_w;feedback.publish(msg)
                    if mode!='scan_loss':
                        msg=LaserScan();msg.header.frame_id=base;msg.header.stamp=stamp;msg.angle_min=-math.pi/2;msg.angle_max=math.pi/2;msg.angle_increment=math.pi/180;msg.range_min=.02;msg.range_max=8.;msg.ranges=[float('inf')]*181;scan.publish(msg)
                time.sleep(.02)
        thread=threading.Thread(target=loop,daemon=True);thread.start()
        if a.binary:binary=str(a.binary)
        else:
            from roslib.packages import find_node
            binary=find_node('neupan_cpp_ros1','neupan_node')[0]
        params=dict(config_file=str(ROOT/'config/fw_mini_dual_ackermann.yaml'),dune_checkpoint=str(ROOT/'models/fw_mini.bin'),map_frame=frame,base_frame=base,lidar_frame=base,applied_cmd_topic='/execution_test/measured',motion_enabled_topic='/execution_test/enabled',rotation_clearance_topic='',forward_speed_limit=.08,feedback_linear_tolerance=.003,feedback_angular_tolerance=.02,control_rate=10.,scan_timeout=.5,pose_timeout=.5,scan_range_min=.02,scan_range_max=8.,solver_fail_grace=0)
        for k,v in params.items():rospy.set_param('/execution_test/planner/'+k,v)
        start('planner',[binary,'__name:=planner','__ns:=/execution_test','/scan:=/execution_test/scan','/initial_path:=/execution_test/path','/neupan_cmd_vel:=/execution_test/cmd','/neupan_emergency_stop:=/execution_test/emergency','/neupan_diagnostics:=/execution_test/diag'])
        msg=ROSPath();msg.header.frame_id=frame;msg.header.stamp=rospy.Time.now()
        for x in (0.,2.):
            ps=PoseStamped();ps.header=msg.header;ps.pose.position.x=x;ps.pose.orientation.w=1.;msg.poses.append(ps)
        path.publish(msg)
        def phase(mode,seconds,arm=False):
            with lock:
                state['mode']=mode;state['mode_at']=time.monotonic()
                if arm:state.update(enabled=True,enabled_at=time.monotonic())
            began=time.monotonic();time.sleep(seconds)
            with lock:
                rows=[r for r in state['rows'] if r[0]>=began];tail=[r for r in rows if r[0]>began+seconds-.25]
                return dict(samples=len(rows),max_v=max((r[1] for r in rows),default=0.),min_v=min((r[1] for r in rows),default=0.),tail_max=max((max(abs(r[1]),abs(r[2])) for r in tail),default=0.),enabled=state['enabled'],emergency=state['emergency'],position=state['pose'][:])
        result['disabled']=phase('normal',1.5)
        result['startup']=phase('transients',4.,True)
        result['startup_qp_failures']=sum(d.get('solved')=='false' and int(d.get('solver_status','-1'))>=0 for d in state['diagnostics'])
        result['transient_samples']=max((int(d.get('execution_transient_samples','0')) for d in state['diagnostics']),default=0)
        result['persistent_reverse']=phase('persistent_reverse',.8)
        result['no_auto_resume']=phase('normal',.8)
        phase('normal',.7,True);result['gross_reverse']=phase('gross_reverse',.35)
        phase('normal',.8);phase('normal',.7,True);result['feedback_loss']=phase('feedback_loss',.8)
        phase('normal',.8);phase('normal',.7,True);result['scan_loss']=phase('scan_loss',.9)
        phase('normal',.8);phase('normal',.7,True);result['enable_loss']=phase('enable_loss',.9)
        result['physical_command_topics']=[n for n,_ in master.getSystemState('/feedback_regression')[2][0] if n in ['/ctrl_cmd','/cmd_vel','/neupan_cmd_vel']]
        result['passed']=result['disabled']['tail_max']<1e-8 and result['startup']['max_v']>.04 and result['startup']['min_v']>=-1e-8 and result['startup_qp_failures']==0 and result['transient_samples']>0 and all(result[k]['tail_max']<1e-8 and not result[k]['enabled'] for k in ['persistent_reverse','no_auto_resume','gross_reverse','feedback_loss','scan_loss','enable_loss']) and not result['physical_command_topics']
    except Exception as exc:result['error']=str(exc)
    finally:
        running[0]=False
        for child in reversed(processes):stop_owned(child)
        for h in handles:h.close()
    (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2),flush=True)
    return 0 if result['passed'] else 1

if __name__=='__main__':raise SystemExit(main())
