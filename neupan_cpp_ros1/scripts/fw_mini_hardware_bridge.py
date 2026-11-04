#!/usr/bin/env python3
"""ROS1 body Twist -> FW-mini XY control; does not issue motor-enable writes."""
import csv
import hashlib
import json
import math
from pathlib import Path
import sys
import threading
import time
import yaml
sys.path.insert(0, str(Path(__file__).resolve().parent))
from hardware_command_guard import HardwareCommandGuard, ChassisHealth, driver_fields


def main():
    import rospy
    import rosgraph
    from geometry_msgs.msg import Twist, TwistStamped
    from std_msgs.msg import Bool
    from std_srvs.srv import SetBool, SetBoolResponse
    from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
    from yhs_can_msgs.msg import ctrl_cmd, ctrl_fb, io_fb
    rospy.init_node('fw_mini_bridge')
    config_path=Path(rospy.get_param('~config_file')).expanduser()
    cfg=yaml.safe_load(config_path.read_text());model=cfg['robot']['kinematics']
    gear=rospy.get_param('~ctrl_gear')  # required, never inferred from RC mode
    driver_fields((0.,0.),gear,model)
    rospy.set_param('~command_topic_resolved',rospy.resolve_name('cmd_vel'))
    hz=float(rospy.get_param('~publish_rate',50.))
    if not math.isfinite(hz) or not 50 <= hz <= 200:raise ValueError('publish_rate must be in [50,200]')
    timeout=float(rospy.get_param('~command_timeout',.3))
    cap=float(rospy.get_param('~speed_limit',min(.05,cfg['robot']['max_speed'][0])))
    guard=HardwareCommandGuard(cfg['robot'],timeout,cap)
    health=ChassisHealth(float(rospy.get_param('~feedback_timeout',.3)),
        bool(rospy.get_param('~require_chassis_feedback',True)),bool(rospy.get_param('~require_io_feedback',True)))
    base=rospy.get_param('~base_frame','base_link');lock=threading.RLock();software_stop=False
    output=Path(rospy.get_param('~output',str(Path.home()/'neupan_hardware_results'))).expanduser()
    output=output/time.strftime('bridge_%Y%m%d_%H%M%S');output.mkdir(parents=True,exist_ok=False)
    (output/'planner.yaml').write_bytes(config_path.read_bytes())
    (output/'run.json').write_text(json.dumps(dict(kinematics=model,gear=gear,publish_rate=hz,
        config_sha256=hashlib.sha256(config_path.read_bytes()).hexdigest(),speed_limit_mps=cap,
        command_timeout=timeout,feedback_timeout=health.timeout,
        protocol='body vx m/s, body wz deg/s, body vy m/s; wz=0 for omni',
        applied_feedback='guarded command, not measured velocity',
        measured_feedback='chassis ctrl_fb, wz converted to rad/s; receipt timestamp'),indent=2)+'\n')
    stream=(output/'commands.csv').open('w',newline='');writer=csv.writer(stream)
    writer.writerow(['wall_seconds','dt','target_x','target_y','target_w','command_x','command_y','command_w',
        'control_speed','control_direction_or_w','speed_change_rate','direction_or_w_change_rate',
        'enabled','stop_override','reason','gear','driver_x_mps','driver_z_degps','driver_y_mps',
        'feedback_fresh','feedback_gear','measured_x','measured_y','measured_w_radps','chassis_estop','joypad_control',
        'ctrl_feedback_age','io_feedback_age'])
    pub=rospy.Publisher('ctrl_cmd',ctrl_cmd,queue_size=1)
    applied_pub=rospy.Publisher('applied_cmd_vel',TwistStamped,queue_size=1)
    measured_pub=rospy.Publisher('measured_cmd_vel',TwistStamped,queue_size=1)
    enabled_pub=rospy.Publisher('bridge_enabled',Bool,queue_size=1,latch=True)
    diagnostics=rospy.Publisher('diagnostics',DiagnosticArray,queue_size=1)

    def stamped(vx,vy,wz):
        msg=TwistStamped();msg.header.stamp=rospy.Time.now();msg.header.frame_id=base
        msg.twist.linear.x,msg.twist.linear.y,msg.twist.angular.z=vx,vy,wz
        return msg

    def xyz(command):return (command[0],command[1],0.) if model=='omni' else (command[0],0.,command[1])

    def command(msg):
        with lock:
            if not all(math.isfinite(v) and abs(v)<=1e-6 for v in (msg.linear.z,msg.angular.x,msg.angular.y)):
                guard.stop('invalid_unused_twist_axes')
            elif not guard.receive(msg.linear.x,msg.linear.y,msg.angular.z,time.monotonic()):
                rospy.logerr_throttle(1.,'Invalid Twist; bridge disabled. Inspect before enabling again.')

    def emergency(msg):
        nonlocal software_stop
        with lock:
            software_stop=msg.data;guard.set_emergency(software_stop or health.estop)

    def chassis(msg):
        with lock:
            health.ctrl(msg.ctrl_fb_gear,msg.ctrl_fb_x_linear,msg.ctrl_fb_y_linear,msg.ctrl_fb_z_angular,time.monotonic())
            if health.valid_ctrl:measured_pub.publish(stamped(*health.velocity))

    def io(msg):
        with lock:
            health.io(msg.io_fb_estop,time.monotonic(),msg.io_fb_joypad_ctrl)
            guard.set_emergency(software_stop or health.estop)

    def enable(req):
        with lock:
            problem=health.check(time.monotonic(),gear) if req.data else ''
            if req.data and not problem:
                try:
                    producers=dict(rosgraph.Master(rospy.get_name()).getSystemState()[0]).get(rospy.resolve_name('ctrl_cmd'),[])
                    if producers!=[rospy.get_name()]:problem='multiple_command_publishers'
                except Exception:
                    problem='cannot_check_command_publishers'
            if problem:
                guard.stop(problem)
                return SetBoolResponse(False,problem+'; expected gear='+str(gear)+', received='+str(health.gear))
            ok=guard.enable(req.data,time.monotonic())
            return SetBoolResponse(ok,guard.reason if ok else 'emergency active')

    def publish(command):
        msg=ctrl_cmd()
        msg.ctrl_cmd_gear,msg.ctrl_cmd_x_linear,msg.ctrl_cmd_z_angular,msg.ctrl_cmd_y_linear=driver_fields(command,gear,model)
        pub.publish(msg);applied_pub.publish(stamped(*xyz(command)))
        return msg

    subscribers=[rospy.Subscriber('cmd_vel',Twist,command,queue_size=1,tcp_nodelay=True),
        rospy.Subscriber('emergency_stop',Bool,emergency,queue_size=1,tcp_nodelay=True),
        rospy.Subscriber('ctrl_fb',ctrl_fb,chassis,queue_size=1,tcp_nodelay=True),
        rospy.Subscriber('io_fb',io_fb,io,queue_size=1,tcp_nodelay=True)]
    service=rospy.Service('~enable',SetBool,enable)
    rospy.loginfo('FW-mini %s bridge DISABLED. Explicit gear=%d, speed cap=%.3f m/s, output=%s',model,gear,cap,output)
    started=previous=time.monotonic();last_status=0.;last_control=(0.,0.)
    try:
        while not rospy.is_shutdown():
            with lock:
                # Sample after acquiring the same lock as receipt callbacks.
                # Otherwise a newer callback can appear to be in the future.
                tick=time.monotonic();elapsed=tick-previous;previous=tick
                problem=health.check(tick,gear)
                if guard.enabled and problem:guard.stop(problem)
                before=last_control
                applied=guard.tick(tick,elapsed if elapsed>timeout else max(1e-6,min(elapsed,1/hz)))
                msg=publish(applied);change=guard.plant.control[1]-before[1]
                last_control=guard.plant.control
                if model=='omni':change=math.atan2(math.sin(change),math.cos(change))
                rates=abs(guard.plant.control[0]-before[0])/max(1e-6,elapsed),abs(change)/max(1e-6,elapsed)
                writer.writerow([tick-started,elapsed,*xyz(guard.target),*xyz(applied),*guard.plant.control,*rates,
                    guard.enabled,guard.stop_override,guard.reason,gear,msg.ctrl_cmd_x_linear,msg.ctrl_cmd_z_angular,
                    msg.ctrl_cmd_y_linear,not bool(problem),health.gear,*health.velocity,health.estop,health.joypad_control,
                    tick-health.ctrl_at if health.ctrl_at is not None else '',
                    tick-health.io_at if health.io_at is not None else '']);stream.flush()
                if tick-last_status>=.2:
                    enabled_pub.publish(Bool(guard.enabled))
                    status=DiagnosticStatus();status.name='FW-mini command bridge';status.hardware_id='FW-mini'
                    status.level=DiagnosticStatus.OK if guard.enabled else DiagnosticStatus.WARN
                    status.message=guard.reason+('; '+problem if problem else '')
                    status.values=[KeyValue(k,str(v)) for k,v in dict(gear=gear,feedback_gear=health.gear,kinematics=model,
                        speed_limit=cap,enabled=guard.enabled,joypad_control=health.joypad_control,
                        applied_feedback='guarded_command',output=str(output)).items()]
                    arr=DiagnosticArray();arr.header.stamp=rospy.Time.now();arr.status=[status];diagnostics.publish(arr)
                    last_status=tick
            time.sleep(max(0.,1/hz-(time.monotonic()-tick)))
    finally:
        with lock:
            guard.stop('shutdown');publish((0.,0.));enabled_pub.publish(Bool(False))
            tick=time.monotonic();elapsed=max(1e-6,tick-previous)
            change=guard.plant.control[1]-last_control[1]
            if model=='omni':change=math.atan2(math.sin(change),math.cos(change))
            writer.writerow([tick-started,elapsed,0.,0.,0.,0.,0.,0.,*guard.plant.control,
                abs(guard.plant.control[0]-last_control[0])/elapsed,abs(change)/elapsed,
                False,True,'shutdown',gear,0.,0.,0.,False,health.gear,*health.velocity,health.estop,health.joypad_control,
                tick-health.ctrl_at if health.ctrl_at is not None else '',tick-health.io_at if health.io_at is not None else ''])
            stream.flush()
        stream.close()


if __name__=='__main__':main()
