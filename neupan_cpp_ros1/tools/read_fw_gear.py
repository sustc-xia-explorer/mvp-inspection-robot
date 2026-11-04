#!/usr/bin/env python3
"""Read stable chassis gear without publishing any command."""
import argparse
import collections
import json
import time


def main():
    import rospy
    from yhs_can_msgs.msg import ctrl_fb
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--topic',default='/ctrl_fb');parser.add_argument('--samples',type=int,default=20)
    parser.add_argument('--timeout',type=float,default=5.);args=parser.parse_args()
    if args.samples<1 or args.timeout<=0:parser.error('positive samples/timeout required')
    rospy.init_node('read_fw_gear',anonymous=True);values=[]
    sub=rospy.Subscriber(args.topic,ctrl_fb,lambda msg:values.append(msg.ctrl_fb_gear),queue_size=50)
    end=time.monotonic()+args.timeout
    while len(values)<args.samples and time.monotonic()<end and not rospy.is_shutdown():time.sleep(.01)
    if len(values)<args.samples:raise SystemExit('No stable feedback; start the existing chassis driver and check CAN.')
    counts=collections.Counter(values[:args.samples]);gear,count=counts.most_common(1)[0]
    if count!=args.samples:raise SystemExit('Gear changed during capture: '+str(dict(counts)))
    print(json.dumps(dict(ctrl_fb_gear=gear,samples=args.samples,
        note='Read while the already-verified RC translation mode is selected; this tool does not infer its meaning.'),ensure_ascii=False))


if __name__=='__main__':main()
