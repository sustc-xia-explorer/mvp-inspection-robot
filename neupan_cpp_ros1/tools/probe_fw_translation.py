#!/usr/bin/env python3
"""Enable the dedicated low-speed test bridge for one short XY pulse, then stop."""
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
    parser.add_argument('--bridge',default='/fw_mini_bridge');parser.add_argument('--topic',default='/fw_mini/test_cmd')
    args=parser.parse_args();speed=math.hypot(args.vx,args.vy)
    if not math.isfinite(speed) or not 0<speed<=.03 or not math.isfinite(args.seconds) or not .1<=args.seconds<=2:
        parser.error('Use a finite nonzero XY vector <=0.03 m/s and duration in [0.1,2] s')
    rospy.init_node('fw_mini_translation_probe',anonymous=True)
    bridge=args.bridge.rstrip('/');topic=rospy.resolve_name(args.topic)
    if not topic.endswith('/test_cmd') or rospy.get_param(bridge+'/command_topic_resolved','')!=topic:
        raise SystemExit('Start start_planner:=false command_topic:=/fw_mini/test_cmd first; planner input is not accepted.')
    cap=rospy.get_param(bridge+'/speed_limit',None)
    if cap is None or not 0<cap<=.05 or speed>cap:raise SystemExit('Dedicated bridge speed_limit must be <=0.05 m/s and >= pulse speed.')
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
    armed=False
    try:
        send_for(.2)
        reply=service(True)
        if not reply.success:raise SystemExit('Bridge refused enable: '+reply.message)
        armed=True
        send_for(args.seconds,args.vx,args.vy)
        send_for(.4)
    finally:
        if armed:
            try:publisher.publish(Twist())
            except rospy.ROSException:pass
            try:service(False)
            except rospy.ROSException:pass
    print('Translation pulse finished; bridge disabled.')


if __name__=='__main__':main()
