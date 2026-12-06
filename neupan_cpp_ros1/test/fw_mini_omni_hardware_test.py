#!/usr/bin/env python3
"""Isolated ROS1 bridge test. All driver commands stay on a private master/topic."""
import argparse
import csv
import json
import math
import os
from pathlib import Path
import signal
import socket
import subprocess
import sys
import time
import xmlrpc.client


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path,required=True)
    args=parser.parse_args();args.output.mkdir(parents=True,exist_ok=False)
    root=Path(__file__).resolve().parents[1]
    with socket.socket() as sock:sock.bind(('127.0.0.1',0));port=sock.getsockname()[1]
    os.environ.update(ROS_MASTER_URI='http://127.0.0.1:'+str(port),ROS_HOSTNAME='127.0.0.1',ROS_IP='127.0.0.1')
    log=(args.output/'transport.log').open('w')
    master=subprocess.Popen(['rosmaster','--core','-p',str(port)],stdout=log,stderr=log,start_new_session=True)
    process=None
    try:
        deadline=time.monotonic()+10
        while True:
            try:
                xmlrpc.client.ServerProxy(os.environ['ROS_MASTER_URI']).getPid('/hw_selftest');break
            except OSError:
                if time.monotonic()>deadline:raise RuntimeError('private master failed')
                time.sleep(.1)
        import rospy
        from geometry_msgs.msg import Twist, TwistStamped
        from std_msgs.msg import Bool
        from std_srvs.srv import SetBool
        from yhs_can_msgs.msg import ctrl_cmd, ctrl_fb, io_fb
        rospy.init_node('fw_omni_hardware_test',anonymous=True,disable_signals=True)
        ns='/fw_omni_transport_'+str(os.getpid());values=[];measured=[]
        subscribers=[rospy.Subscriber(ns+'/driver',ctrl_cmd,lambda m:values.append(m),queue_size=100),
            rospy.Subscriber(ns+'/measured',TwistStamped,lambda m:measured.append(m),queue_size=10)]
        command=rospy.Publisher(ns+'/test_cmd',Twist,queue_size=1)
        feedback=rospy.Publisher(ns+'/feedback',ctrl_fb,queue_size=1)
        io=rospy.Publisher(ns+'/io',io_fb,queue_size=1)
        emergency=rospy.Publisher(ns+'/stop',Bool,queue_size=1,latch=True)
        process=subprocess.Popen([sys.executable,str(root/'scripts/fw_mini_hardware_bridge.py'),
            '__name:=bridge','__ns:='+ns,'_ctrl_gear:=7','_speed_limit:=0.05',
            '_config_file:='+str(root/'config/profiles/ros1/fw_mini_omni_light_turn_v2.yaml'),
            '_output:='+str(args.output),
            'cmd_vel:='+ns+'/test_cmd','ctrl_cmd:='+ns+'/driver','ctrl_fb:='+ns+'/feedback',
            'io_fb:='+ns+'/io','emergency_stop:='+ns+'/stop','applied_cmd_vel:='+ns+'/applied',
            'measured_cmd_vel:='+ns+'/measured'],stdout=log,stderr=log,start_new_session=True)
        rospy.wait_for_service(ns+'/bridge/enable',timeout=10)
        enable=rospy.ServiceProxy(ns+'/bridge/enable',SetBool)
        state=dict(estop=False,joypad=False,gear=7)
        def advance(seconds,cmd=None,ctrl=True,io_on=True):
            end=time.monotonic()+seconds
            while time.monotonic()<end:
                if process.poll() is not None:raise RuntimeError('bridge exited; inspect transport.log')
                if ctrl:
                    f=ctrl_fb();f.ctrl_fb_gear=state['gear'];f.ctrl_fb_z_angular=30.
                    if values:f.ctrl_fb_x_linear=values[-1].ctrl_cmd_x_linear;f.ctrl_fb_y_linear=values[-1].ctrl_cmd_y_linear
                    feedback.publish(f)
                if io_on:
                    f=io_fb();f.io_fb_estop=state['estop'];f.io_fb_joypad_ctrl=state['joypad'];io.publish(f)
                if cmd is not None:command.publish(cmd)
                time.sleep(.02)
        def stopped():
            assert values and max(abs(values[-1].ctrl_cmd_x_linear),abs(values[-1].ctrl_cmd_y_linear),abs(values[-1].ctrl_cmd_z_angular))<1e-7
        assert not enable(True).success  # no chassis feedback yet
        cmd=Twist();cmd.linear.x=.03;cmd.linear.y=-.04
        advance(.4,cmd);stopped()
        rogue=rospy.Publisher(ns+'/driver',ctrl_cmd,queue_size=1)
        advance(.1)
        assert not enable(True).success  # another controller owns the wire topic
        rogue.unregister();advance(.1)
        assert enable(True).success
        advance(.12);stopped()  # disabled commands were not cached
        advance(2.,cmd)
        assert abs(values[-1].ctrl_cmd_x_linear-.03)<1e-6 and abs(values[-1].ctrl_cmd_y_linear+.04)<1e-6
        assert all(m.ctrl_cmd_z_angular==0 and m.ctrl_cmd_gear==7 for m in values)
        assert all(math.hypot(m.ctrl_cmd_x_linear,m.ctrl_cmd_y_linear)<=.05+1e-7 for m in values)
        assert measured and abs(measured[-1].twist.angular.z-math.pi/6)<1e-6
        advance(.5);stopped()  # lost planner -> latched stop
        advance(.4,cmd);stopped();assert enable(True).success
        advance(.5,cmd);advance(.5,cmd,ctrl=False);stopped()
        advance(.3,cmd);stopped();assert enable(True).success
        advance(.4,cmd);state['estop']=True;advance(.15,cmd);stopped();assert not enable(True).success
        state['estop']=False;advance(.2,cmd);stopped();assert enable(True).success
        advance(.3,cmd);state['joypad']=True;advance(.15,cmd);stopped();assert not enable(True).success
        state['joypad']=False;advance(.2);state['gear']=8;advance(.15);assert not enable(True).success
        state['gear']=7;advance(.2);assert enable(True).success
        bad=Twist();bad.angular.z=.1;advance(.1,bad);stopped()
        assert enable(True).success
        advance(.5,cmd);advance(.5,cmd,io_on=False);stopped()
        advance(.2,cmd);stopped();enable(False)
        command.unregister()
        pulse=subprocess.Popen([sys.executable,str(root/'tools/probe_fw_translation.py'),
            '--vx','0.02','--vy','0.01','--seconds','0.3','--bridge',ns+'/bridge','--topic',ns+'/test_cmd'],
            stdout=log,stderr=log)
        deadline=time.monotonic()+6
        while pulse.poll() is None and time.monotonic()<deadline:advance(.04)
        if pulse.poll() is None:pulse.kill();pulse.wait();raise RuntimeError('probe did not finish')
        assert pulse.returncode==0;advance(.1);stopped()
        pulse=subprocess.Popen([sys.executable,str(root/'tools/probe_fw_translation.py'),
            '--vy','-0.05','--seconds','0.5','--settle','2.5','--max-test-speed','0.05',
            '--bridge',ns+'/bridge','--topic',ns+'/test_cmd'],stdout=log,stderr=log)
        deadline=time.monotonic()+7
        while pulse.poll() is None and time.monotonic()<deadline:advance(.04)
        if pulse.poll() is None:pulse.kill();pulse.wait();raise RuntimeError('settling probe did not finish')
        assert pulse.returncode==0;advance(.1);stopped()
        os.killpg(process.pid,signal.SIGINT);process.wait(timeout=5)
        with next(args.output.glob('bridge_*/commands.csv')).open() as stream:trace=list(csv.DictReader(stream))
        normal=[r for r in trace if r['stop_override']=='False']
        rate=max(float(r['speed_change_rate']) for r in normal)
        direction=max(float(r['direction_or_w_change_rate']) for r in normal)
        assert rate<=.2+1e-8 and direction<=.8+1e-8
        result=dict(passed=True,private_master=os.environ['ROS_MASTER_URI'],namespace=ns,samples=len(trace),
            cartesian_xy_mapping=True,omni_wz_zero=True,vector_speed_cap=.05,
            command_loss_latched_stop=True,ctrl_loss_latched_stop=True,io_loss_latched_stop=True,
            chassis_estop=True,manual_override_stop=True,gear_mismatch_rejected=True,measured_angular_units='rad/s',
            low_speed_probe=True,
            fixed_speed_settling_probe=True,
            multiple_command_publishers_rejected=True,
            max_normal_speed_rate=rate,max_normal_direction_rate=direction,
            note='Mock chassis messages only. Gear 7 is an isolated serialization test value, not a firmware recommendation.')
        (args.output/'summary.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
    finally:
        for child in [process,master]:
            if child is not None and child.poll() is None:
                os.killpg(child.pid,signal.SIGINT)
                try:child.wait(timeout=5)
                except subprocess.TimeoutExpired:os.killpg(child.pid,signal.SIGKILL);child.wait()
        log.close()


if __name__=='__main__':main()
