#!/usr/bin/env python3
"""Default gear-6 ROS1 node/bridge transport test on a PRIVATE master.
Only mocked TF, scan and chassis feedback. Never starts any CAN driver.
"""
import argparse
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
import xmlrpc.client
import yaml


def stop(child):
    if child is None or child.poll() is not None:return
    os.killpg(child.pid,signal.SIGINT)
    try:child.wait(timeout=8)
    except subprocess.TimeoutExpired:
        os.killpg(child.pid,signal.SIGKILL);child.wait()


def main():
    parser=argparse.ArgumentParser(description=__doc__);parser.add_argument('--output',required=True,type=Path)
    parser.add_argument('--speed-limit',type=float,default=None)
    parser.add_argument('--profile',choices=['default','v11-interface','f04-sim'],default='default')
    a=parser.parse_args();out=a.output.expanduser().resolve();out.mkdir(parents=True,exist_ok=False)
    root=Path(__file__).resolve().parents[1]
    cfg=root/{'default':'config/fw_mini_dual_ackermann.yaml',
              'v11-interface':'config/profiles/ros1/fw_mini_v11_f04_interface.yaml',
              'f04-sim':'test/data/fw_mini_speed_v11_ipc_sim.yaml'}[a.profile]
    config=yaml.safe_load(cfg.read_text())
    cap=config['robot']['max_speed'][0] if a.speed_limit is None else a.speed_limit
    reference=min(config['ref_speed'],cap)
    with socket.socket() as sock:sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
    os.environ.update(ROS_MASTER_URI='http://127.0.0.1:'+str(port),ROS_IP='127.0.0.1',ROS_HOSTNAME='127.0.0.1',ROS_LOG_DIR=str(out/'roslogs'))
    log=(out/'transport.log').open('w');master=launch=None
    values=[];measured=[];sent=[];diagnostics=[];enabled=[];leases=[]
    try:
        master=subprocess.Popen(['roscore','-p',str(port)],stdout=log,stderr=log,start_new_session=True)
        server=xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI'])
        for _ in range(100):
            try:
                if server.getPid('/dual_hardware_test')[0]==1:break
            except OSError:pass
            time.sleep(.1)
        else:raise RuntimeError('private master startup timed out')
        import rospy
        import tf2_ros
        from diagnostic_msgs.msg import DiagnosticArray
        from geometry_msgs.msg import PoseStamped,TransformStamped,TwistStamped
        from sensor_msgs.msg import LaserScan
        from std_msgs.msg import Bool
        from std_srvs.srv import SetBool
        from yhs_can_msgs.msg import ctrl_cmd,ctrl_fb,io_fb
        rospy.init_node('dual_hardware_transport',anonymous=True,disable_signals=True)
        cmd_topic='/ctrl_cmd' if a.profile=='default' else '/private_test/ctrl_cmd'
        subs=[rospy.Subscriber(cmd_topic,ctrl_cmd,lambda m:values.append(m),queue_size=100),
              rospy.Subscriber('/fw_mini/measured_cmd_vel',TwistStamped,lambda m:measured.append(m),queue_size=100),
              rospy.Subscriber('/neupan_diagnostics',DiagnosticArray,lambda m:diagnostics.append(m),queue_size=100),
              rospy.Subscriber('/fw_mini/bridge_enabled',Bool,lambda m:enabled.append(m.data),queue_size=10),
              rospy.Subscriber('/fw_mini/rotation_clearance',Bool,lambda m:leases.append(m.data),queue_size=10)]
        fb=rospy.Publisher('/ctrl_fb',ctrl_fb,queue_size=1);io=rospy.Publisher('/io_fb',io_fb,queue_size=1)
        scan=rospy.Publisher('/scan',LaserScan,queue_size=1);goal=rospy.Publisher('/neupan_goal',PoseStamped,queue_size=1)
        broadcaster=tf2_ros.TransformBroadcaster();pose=[0.,0.,0.]
        # Only the default profile exercises the launch defaults.
        command=['roslaunch',str(root/'launch/fw_mini_hardware.launch'),
            'use_rviz:=false','bridge_output:='+str(out/'bridge')]
        if a.profile!='default':
            command.extend(['config_file:='+str(cfg),'driver_command_topic:='+cmd_topic])
        if a.speed_limit is not None or a.profile!='default':command.append('speed_limit:='+str(cap))
        launch=subprocess.Popen(command,stdout=log,stderr=log,start_new_session=True)
        rospy.wait_for_service('/fw_mini_bridge/enable',timeout=20)
        enable=rospy.ServiceProxy('/fw_mini_bridge/enable',SetBool)
        rospy.wait_for_service('/fw_mini_bridge/allow_rotation',timeout=10)
        rotation=rospy.ServiceProxy('/fw_mini_bridge/allow_rotation',SetBool)
        def pump(seconds,ctrl=True,io_on=True,near_return=False):
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                assert launch.poll() is None,'default hardware launch exited'
                vx=.5*values[-1].ctrl_cmd_x_linear if values else 0.
                wz=.5*math.radians(values[-1].ctrl_cmd_z_angular) if values else 0.
                pose[0]+=vx*math.cos(pose[2])*.02;pose[1]+=vx*math.sin(pose[2])*.02;pose[2]+=wz*.02
                tf=TransformStamped();tf.header.frame_id='map';tf.child_frame_id='base_link';tf.header.stamp=rospy.Time.now()
                tf.transform.translation.x,tf.transform.translation.y=pose[:2]
                tf.transform.rotation.z=math.sin(pose[2]/2);tf.transform.rotation.w=math.cos(pose[2]/2);broadcaster.sendTransform(tf)
                msg=LaserScan();msg.header.frame_id='base_link';msg.header.stamp=tf.header.stamp
                msg.angle_min=-math.pi/2;msg.angle_max=math.pi/2;msg.angle_increment=math.pi/180;msg.range_min=.02;msg.range_max=8.;msg.ranges=[float('inf')]*181
                if near_return:msg.ranges[90]=config['robot']['length']/2+config['collision_threshold']-.01
                scan.publish(msg)
                if ctrl:
                    f=ctrl_fb();f.ctrl_fb_gear=6;f.ctrl_fb_x_linear=vx;f.ctrl_fb_z_angular=math.degrees(wz);fb.publish(f);sent.append((vx,wz))
                if io_on:
                    f=io_fb();f.io_fb_estop=False;f.io_fb_joypad_ctrl=False;io.publish(f)
                time.sleep(.02)
        def set_goal(x,y):
            m=PoseStamped();m.header.frame_id='map';m.header.stamp=rospy.Time.now();m.pose.position.x=x;m.pose.position.y=y;m.pose.orientation.w=1.;goal.publish(m)
        def zero():
            assert values and max(abs(values[-1].ctrl_cmd_x_linear),abs(values[-1].ctrl_cmd_y_linear),abs(values[-1].ctrl_cmd_z_angular))<1e-7
        pump(.5);assert not enable(True).success  # no initial path, software stop is latched
        assert rospy.get_param('/fw_mini_bridge/ctrl_gear')==6
        assert rospy.get_param('/fw_mini_bridge/kinematics')=='dual_ackermann'
        assert rospy.get_param('/neupan_node/applied_cmd_topic')=='/fw_mini/measured_cmd_vel'
        if a.profile!='default':
            assert rospy.get_param('/fw_mini_bridge/profile')==config['profile']
            assert rospy.get_param('/neupan_node/config_file')==str(cfg)
        set_goal(9. if a.profile=='f04-sim' else 3.,0.);pump(1.);zero();assert not enabled[-1]
        response=enable(True);assert response.success,response.message
        pump(3.)
        assert max(m.ctrl_cmd_x_linear for m in values)>.001
        assert all(0<=m.ctrl_cmd_x_linear<=cap+1e-6 and m.ctrl_cmd_y_linear==0 and m.ctrl_cmd_gear==6 for m in values)
        assert measured and max(m.twist.linear.x for m in measured)<=cap*.5+1e-6
        assert max(m.ctrl_cmd_x_linear for m in values)>max(m.twist.linear.x for m in measured)*1.5
        latest={v.key:v.value for v in diagnostics[-1].status[0].values}
        assert latest['kinematics']=='dual_ackermann' and abs(float(latest['max_forward_speed'])-cap)<1e-8
        assert abs(float(latest['reference_speed'])-reference)<1e-8
        assert abs(rospy.get_param('/fw_mini_bridge/speed_limit')-cap)<1e-8
        assert latest['proximity_bridge_ready']=='true'
        # A repeatable single close return must stop immediately, while a
        # clear scene releases only the planning hold, never operator disable.
        for _ in range(3):
            pump(.5,near_return=True);zero();assert enabled[-1]
            held={v.key:v.value for v in diagnostics[-1].status[0].values}
            assert held['proximity_stop']=='true' and held['emergency_stop']=='false'
            pump(1.2);assert enabled[-1] and values[-1].ctrl_cmd_x_linear>.001
        assert enable(False).success;pump(.3);zero()
        set_goal(-1.,0.);pump(1.);response=enable(True);assert response.success,response.message;pump(.3);zero()
        assert not any(leases[-10:]),'rotation must not be granted by a front scan'
        assert rotation(True).success
        pump(3.)
        assert any(abs(m.ctrl_cmd_z_angular)>.5 for m in values)
        assert any(abs(m.twist.angular.z)>.003 for m in measured)
        assert all(abs(m.twist.angular.z)<=config['robot']['max_speed'][1]*.5+1e-6 for m in measured)  # mocked feedback is half the commanded yaw rate
        pump(.5,near_return=True);zero();assert enabled[-1]
        pump(.7);zero();assert not any(leases[-10:])
        assert rotation(True).success;pump(1.)
        rotation(False);pump(.4);zero();assert not enabled[-1]
        assert not rotation(True).success  # bridge must be explicitly enabled again
        response=enable(True);assert response.success,response.message;pump(.2);pump(.5,io_on=False);zero()
        assert not enable(True).success;pump(.4);zero();assert not enabled[-1]
        nodes=server.getSystemState('/dual_hardware_test')[2]
        names={n for group in nodes for topic,ns in group for n in ns}
        assert '/yhs_can_control_node' not in names and '/laserMapping' not in names
        result=dict(passed=True,profile=config.get('profile'),driver_topic=cmd_topic,
            max_test_request=max(m.ctrl_cmd_x_linear for m in values),private_master=os.environ['ROS_MASTER_URI'],hardware_started=False,
            default_gear=6,kinematics='dual_ackermann',speed_limit_mps=cap,reference_speed_mps=reference,max_yaw_radps=config['robot']['max_speed'][1],planner_cap_matches_bridge=True,
            actual_feedback_used=True,feedback_scale_in_test=.5,angular_driver_units='degrees/second',
            measured_angular_units='radians/second',lateral_zero=True,reverse_forbidden=True,
            default_disabled=True,rotation_requires_operator_lease=True,rotation_revocation_stops=True,
            feedback_loss_latched_stop=True,samples=len(values))
        result.update(proximity_stop_immediate=True,proximity_release_without_reenable=True,
                      no_auto_enable_after_operator_disable=True,repeated_proximity_events=3,
                      proximity_revokes_rotation_lease=True)
        (out/'summary.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    finally:
        stop(launch);stop(master);log.close()


if __name__=='__main__':main()
