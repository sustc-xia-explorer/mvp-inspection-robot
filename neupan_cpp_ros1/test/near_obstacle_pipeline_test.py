#!/usr/bin/env python3
"""Real ROS1 transport regression on a private master. Never opens CAN."""
import argparse, json, math, os, signal, socket, subprocess, sys, time
from pathlib import Path
import numpy as np
p=argparse.ArgumentParser();p.add_argument('--output',required=True,type=Path);p.add_argument('--package-root',type=Path,default=Path(__file__).resolve().parents[1]);a=p.parse_args();a.output.mkdir(parents=True,exist_ok=False)
pkg=a.package_root.resolve();project=pkg.parent;sys.path.insert(0,str(project/'script'));import fw_mini_bringup as b
env=b.load_environment(b.arguments(['--no-rviz']))
with socket.socket() as s:s.bind(('127.0.0.1',0));port=s.getsockname()[1]
uri='http://127.0.0.1:'+str(port);env.update(ROS_MASTER_URI=uri,ROS_IP='127.0.0.1',ROS_HOSTNAME='127.0.0.1');os.environ.update(env)
children=[];rospy=None

def start(name,command):
 with (a.output/(name+'.log')).open('w') as stream:c=subprocess.Popen(command,env=env,stdout=stream,stderr=subprocess.STDOUT,start_new_session=True,stdin=subprocess.DEVNULL)
 children.append(c);return c
try:
 start('master',['rosmaster','--core','-p',str(port)]);end=time.monotonic()+8
 while not b.master_alive(uri):assert time.monotonic()<end;time.sleep(.05)
 import rospy,tf2_ros
 from tf.transformations import quaternion_matrix,quaternion_from_euler
 from sensor_msgs.msg import PointCloud2,LaserScan
 from sensor_msgs import point_cloud2
 from geometry_msgs.msg import TransformStamped,PoseStamped
 from diagnostic_msgs.msg import DiagnosticArray
 from livox_ros_driver2.msg import CustomMsg,CustomPoint
 rospy.init_node('near_cloud_transport_test',anonymous=True,disable_signals=True)
 import uuid
 rospy.set_param('/run_id',str(uuid.uuid4()))
 latest={};counts={}
 def callback(msg,topic):latest[topic]=msg;counts[topic]=counts.get(topic,0)+1
 subs=[rospy.Subscriber(t,k,callback,callback_args=t,queue_size=2) for t,k in [('/neupan/obstacle_cloud',PointCloud2),('/livox/lidar_local',CustomMsg),('/scan',LaserScan),('/neupan_diagnostics',DiagnosticArray)]]
 pub=rospy.Publisher('/livox/lidar',CustomMsg,queue_size=2)
 goalpub=rospy.Publisher('/neupan_goal',PoseStamped,queue_size=1,latch=True)
 static=tf2_ros.StaticTransformBroadcaster();moving=tf2_ros.TransformBroadcaster()
 # A tilted IMU and a nonzero origin catch wrong transform direction/2D-only transforms.
 q=quaternion_from_euler(.03,.8,.1);rotation=quaternion_matrix(q)[:3,:3];translation=np.array([.19,-.025,-.40])
 ts=TransformStamped();ts.header.frame_id='body';ts.child_frame_id='base_link';ts.transform.translation.x,ts.transform.translation.y,ts.transform.translation.z=translation;ts.transform.rotation.x,ts.transform.rotation.y,ts.transform.rotation.z,ts.transform.rotation.w=q;static.sendTransform(ts)
 # I<-B = rotation,translation. The inverse places base_link at map identity.
 inverse_q=[-q[0],-q[1],-q[2],q[3]];inverse_t=-rotation.T.dot(translation)
 def pose():
  t=TransformStamped();t.header.stamp=rospy.Time.now();t.header.frame_id='map';t.child_frame_id='body';t.transform.translation.x,t.transform.translation.y,t.transform.translation.z=inverse_t;t.transform.rotation.x,t.transform.rotation.y,t.transform.rotation.z,t.transform.rotation.w=inverse_q;moving.sendTransform(t)
 filterproc=start('filter',['roslaunch',str(pkg/'launch/fw_mini_livox_filter.launch')]);start('scan',['roslaunch',str(pkg/'launch/livox_scan.launch')])
 # The actual deployed planner is tested too; only on this isolated master.
 start('planner',[env['NEUPAN_OMNI_NODE_BINARY'],'__name:=neupan_node','_config_file:='+str(pkg/'config/profiles/ros1/fw_mini_omni_light_turn_v2.yaml'),'_dune_checkpoint:='+str(pkg/'models/fw_mini.bin'),'_map_frame:=map','_base_frame:=base_link','_lidar_frame:=base_link','_scan_range_min:=0.02','_scan_range_max:=8.0'])
 t_il=np.array([-.011,-.02329,.04412])
 desired=[(.3475,.04,.06),(.6475,-.12,.08),(2.,.7,.3),(7.9,0.,.1),(.27,-.04,.04),(.55,.20,0.),(0.,0.,.15),(8.01,0.,.1)]
 raw=[rotation.dot(np.asarray(v))+translation-t_il for v in desired]
 m=CustomMsg();m.header.frame_id='livox_frame';m.lidar_id=2;m.timebase=123456
 for i,v in enumerate(raw):
  pt=CustomPoint();pt.x,pt.y,pt.z=v;pt.reflectivity=42+i;pt.line=i%4;pt.tag=0x10;pt.offset_time=1000000*i;m.points.append(pt)
 # Noise/nonfinite/sensor-origin returns should never become obstacles.
 for xyz,tag in [((.3,0.,0.),0x20),((float('nan'),0.,0.),0),((0.,0.,0.),0)]:
  pt=CustomPoint();pt.x,pt.y,pt.z=xyz;pt.tag=tag;m.points.append(pt)
 m.point_num=len(m.points)
 goal=PoseStamped();goal.header.frame_id='map';goal.pose.position.x=1.;goal.pose.orientation.w=1.
 end=time.monotonic()+12;sent_goal=False
 while time.monotonic()<end:
  pose();m.header.stamp=rospy.Time.now()-rospy.Duration(.03);pub.publish(m)
  if '/scan' in latest and not sent_goal:goal.header.stamp=rospy.Time.now();goalpub.publish(goal);sent_goal=True
  if all(k in latest for k in ['/neupan/obstacle_cloud','/livox/lidar_local','/scan','/neupan_diagnostics']):
   values={v.key:v.value for v in latest['/neupan_diagnostics'].status[0].values}
   if int(values.get('obstacle_points','0'))>=3:break
  time.sleep(.05)
 assert '/scan' in latest,('No scan from real C++ filter',counts)
 xyz=np.asarray(list(point_cloud2.read_points(latest['/neupan/obstacle_cloud'],field_names=('x','y','z'),skip_nans=True)))
 expected=np.asarray(desired[:6]);assert xyz.shape==expected.shape,(xyz,expected)
 assert np.max(np.abs(xyz-expected))<1e-5,(xyz,expected)
 kept=latest['/livox/lidar_local'];assert kept.point_num==6 and kept.timebase==123456 and kept.lidar_id==2
 assert [p.offset_time for p in kept.points]==[1000000*i for i in range(6)]
 scan=latest['/scan'];finite=np.asarray([v for v in scan.ranges if math.isfinite(v)])
 assert scan.header.frame_id=='base_link' and abs(scan.range_min-.02)<1e-6 and scan.range_max==8.
 for x,y,z in desired[:5]:
  angle=math.atan2(y,x);index=int((angle-scan.angle_min)/scan.angle_increment);nearby=scan.ranges[max(0,index-1):index+2]
  assert any(math.isfinite(v) and abs(v-math.hypot(x,y))<1e-4 for v in nearby),(x,y,z,nearby)
 assert len(finite)==5,finite # Floor retained in 3D, excluded only in the 2D height crop.
 diagnostics=latest.get('/neupan_diagnostics');assert diagnostics is not None,'Planner did not consume the scan'
 values={v.key:v.value for v in diagnostics.status[0].values}
 assert int(values['obstacle_points'])>=3 and float(values['min_distance'])<.08,values
 # A real offset floor must not become a dense false obstacle sheet after lowering
 # the 2D height threshold. The localization branch must keep its ground features.
 elevated=CustomMsg();elevated.header.frame_id=m.header.frame_id;elevated.timebase=m.timebase
 elevated_desired=[(x,y,z+.05) for x,y,z in desired[:6]]
 elevated_desired += [(.6+i*.11,-.8+j*.10,.05) for i in range(16) for j in range(16)]
 for i,v in enumerate(elevated_desired):
  pt=CustomPoint();pt.x,pt.y,pt.z=rotation.dot(np.asarray(v))+translation-t_il
  pt.reflectivity=64;pt.line=i%4;pt.tag=0x10;pt.offset_time=i*1000;elevated.points.append(pt)
 elevated.point_num=len(elevated.points)
 deadline=time.monotonic()+8
 while time.monotonic()<deadline:
  pose();elevated.header.stamp=rospy.Time.now()-rospy.Duration(.03);pub.publish(elevated);time.sleep(.05)
  cc=latest.get('/neupan/obstacle_cloud');lk=latest.get('/livox/lidar_local')
  if cc is not None and cc.width==5 and lk is not None and lk.point_num==len(elevated_desired):break
 else:raise AssertionError('offset ground removal/localization preservation failed')
 ground_xyz=np.asarray(list(point_cloud2.read_points(cc,field_names=('x','y','z'),skip_nans=True)))
 assert np.max(np.abs(ground_xyz-np.asarray(elevated_desired[:5])))<1e-5,ground_xyz
 # No cache of old obstacle frames: stopping source filter must stop scan updates.
 os.killpg(filterproc.pid,signal.SIGINT);filterproc.wait(timeout=7);time.sleep(.3);count=counts['/scan']
 until=time.monotonic()+.7
 while time.monotonic()<until:pose();m.header.stamp=rospy.Time.now()-rospy.Duration(.03);pub.publish(m);time.sleep(.05)
 assert counts['/scan']==count,'Stale clouds were replayed'
 result={'passed':True,'private_master':uri,'input_points':m.point_num,'accepted_points':len(xyz),'scan_points':len(finite),'near_front_10cm_kept':True,'small_4cm_high_obstacle_kept':True,'far_8m_rejected':True,'self_return_rejected':True,'invalid_and_noise_rejected':True,'point_timestamps_preserved':True,'full_3d_transform_verified':True,'offset_floor_5cm_removed':True,'localization_keeps_ground':True,'planner_obstacle_points':int(values['obstacle_points']),'planner_min_distance':float(values['min_distance']),'filter_loss_stops_scan':True,'vehicle_driver_started':False}
 (a.output/'summary.json').write_text(json.dumps(result,indent=2)+'\n');print(json.dumps(result,indent=2))
finally:
 if rospy is not None:rospy.signal_shutdown('private test complete')
 for c in reversed(children):
  if c.poll() is None:
   os.killpg(c.pid,signal.SIGINT)
   try:c.wait(timeout=8)
   except subprocess.TimeoutExpired:os.killpg(c.pid,signal.SIGTERM)
