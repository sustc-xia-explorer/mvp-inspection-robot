#!/usr/bin/env python3
"""Enable a dedicated test bridge for a bounded XY pulse, then stop and disable."""
import argparse
import math
import time


def main():
    import rospy
    import rosgraph
    from geometry_msgs.msg import Twist
    from std_srvs.srv import SetBool
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--vx',type=float,default=0.);parser.add_argument('--vy',type=float,default=0.)
    parser.add_argument('--seconds',type=float,default=1.)
    parser.add_argument('--settle',type=float,default=0.,
        help='Additional time with the same command before the observation window, in [0,3] s.')
    parser.add_argument('--max-test-speed',type=float,choices=(.03,.05,.10),default=.03,
        help='Explicit test ceiling; default retains the original 0.03 m/s pulse limit.')
    parser.add_argument('--bridge',default='/fw_mini_bridge');parser.add_argument('--topic',default='/fw_mini/test_cmd')
    args=parser.parse_args();speed=math.hypot(args.vx,args.vy)
    if (not math.isfinite(speed) or not 0<speed<=args.max_test_speed or
            not math.isfinite(args.seconds) or not .1<=args.seconds<=2 or
            not math.isfinite(args.settle) or not 0<=args.settle<=3):
        parser.error('Use a finite XY vector within --max-test-speed, --seconds in [0.1,2], and --settle in [0,3]')
    rospy.init_node('fw_mini_translation_probe',anonymous=True)
    bridge=args.bridge.rstrip('/');topic=rospy.resolve_name(args.topic)
    if not topic.endswith('/test_cmd') or rospy.get_param(bridge+'/command_topic_resolved','')!=topic:
        raise SystemExit('Start start_planner:=false command_topic:=/fw_mini/test_cmd first; planner input is not accepted.')
    cap=rospy.get_param(bridge+'/speed_limit',None)
    if cap is None or not 0<cap<=max(.05,args.max_test_speed) or speed>cap:
        raise SystemExit('Bridge speed_limit must cover the pulse and remain within the selected test ceiling (at least the original 0.05 m/s bridge cap).')
    service=rospy.ServiceProxy(bridge+'/enable',SetBool);rospy.wait_for_service(bridge+'/enable',timeout=5)
    publisher=rospy.Publisher(topic,Twist,queue_size=1);master=rosgraph.Master(rospy.get_name())
    deadline=time.monotonic()+3
    while True:
        peers=dict(master.getSystemState()[0]).get(topic,[])
        if publisher.get_num_connections() and peers==[rospy.get_name()]:break
        if time.monotonic()>deadline:raise SystemExit('No bridge subscriber or another publisher owns the test input.')
        time.sleep(.05)
    def send_for(seconds,vx=0.,vy=0.):
        msg=Twist();msg.linear.x,msg.linear.y=vx,vy;end=time.monotonic()+seconds
        while time.monotonic()<end and not rospy.is_shutdown():publisher.publish(msg);time.sleep(.02)
    attempted_enable=False
    try:
        send_for(.2)
        attempted_enable=True
        reply=service(True)
        if not reply.success:raise SystemExit('Bridge refused enable: '+reply.message)
        if args.settle:
            print('Command active during settling: {:.1f}s, vx={:.3f}, vy={:.3f} m/s'.format(args.settle,args.vx,args.vy),flush=True)
            send_for(args.settle,args.vx,args.vy)
        print('Observation window: {:.1f}s; the same XY command remains active.'.format(args.seconds),flush=True)
        send_for(args.seconds,args.vx,args.vy)
        send_for(max(.4,speed/.2+.1))
    finally:
        # Also disable if the enable request reached the server but its reply failed.
        if attempted_enable:
            try:publisher.publish(Twist())
            except rospy.ROSException:pass
            try:service(False)
            except rospy.ROSException:pass
    print('Translation pulse finished; bridge disabled.')


if __name__=='__main__':main()
