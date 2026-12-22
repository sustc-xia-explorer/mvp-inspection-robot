#!/usr/bin/env python3
"""ROS adapter for the virtual Mid-360S. No global vehicle topics."""
import math
import numpy as np
from scipy.spatial.transform import Rotation
import fw_mini_sim_sensor as mid


def matrix(v):
    m=np.eye(4)
    m[:3,:3]=mid.rotation(np.asarray(v[3:],float))
    m[:3,3]=v[:3]
    return m


def planar(p):
    return matrix([p[0],p[1],0,0,0,math.sin(p[2]/2),math.cos(p[2]/2)])


MAP_INIT=matrix(mid.TF['map->camera_init'])
BODY_BASE=matrix(mid.TF['body->base_link'])
BODY_LIDAR=np.eye(4)
BODY_LIDAR[:3,3]=mid.LIO['extrinsic_T']
BODY_LIDAR[:3,:3]=np.asarray(mid.LIO['extrinsic_R']).reshape(3,3)


def transform(stamp, parent, child, m):
    from geometry_msgs.msg import TransformStamped
    t=TransformStamped()
    t.header.stamp,t.header.frame_id,t.child_frame_id=stamp,parent,child
    p,q=t.transform.translation,t.transform.rotation
    p.x,p.y,p.z=m[:3,3]
    convert=Rotation.from_matrix if hasattr(Rotation,'from_matrix') else Rotation.from_dcm
    q.x,q.y,q.z,q.w=convert(m[:3,:3]).as_quat()
    return t


def pointcloud(stamp, base, cloud):
    from sensor_msgs.msg import PointCloud2, PointField
    msg=PointCloud2()
    msg.header.frame_id,msg.header.stamp=base,stamp
    msg.height,msg.width=1,len(cloud)
    msg.fields=[PointField(name=k,offset=4*i,datatype=PointField.FLOAT32,count=1)
                for i,k in enumerate(('x','y','z','intensity','support'))]
    msg.is_dense=True
    msg.point_step,msg.row_step=20,20*len(cloud)
    # Use actual neighbouring returns, never triplicate a planar ray.
    msg.data=np.column_stack((cloud,np.full(len(cloud),30.),mid.supported(cloud))).astype('<f4').tobytes()
    return msg


def fields(raw):
    """Serial layout of livox_ros_driver2/CustomPoint, 19 bytes with no padding."""
    pts=np.empty(len(raw),dtype=[('t','<u4'),('xyz','<f4',3),('reflectivity','u1'),
                                ('tag','u1'),('line','u1')])
    idx=np.arange(len(raw))
    pts['t']=idx*(1e9/mid.SPEC['points_per_second'])
    pts['xyz']=raw
    pts['reflectivity']=np.where(np.any(raw,axis=1),30,0)
    pts['tag']=0
    pts['line']=idx%mid.SPEC['channels']
    return pts


class RosSensor:
    def __init__(self, world, fastlio):
        import rospy
        from nav_msgs.msg import Odometry
        self.world=world
        self.fastlio=fastlio
        ns=world.base.rsplit('/',1)[0]
        self.body=ns+'/body'
        self.init=ns+'/camera_init'
        self.reset(world.state)
        if fastlio:
            from livox_ros_driver2.msg import CustomMsg
            from sensor_msgs.msg import Imu
            if rospy.get_namespace()=='/' or world.plant.model!='dual_ackermann':
                raise ValueError('FAST-LIO needs an isolated FW-mini dual Ackermann namespace')
            self.raw_pub=rospy.Publisher('livox/lidar',CustomMsg,queue_size=3)
            self.imu_pub=rospy.Publisher('livox/imu',Imu,queue_size=200)
            self.odom_sub=rospy.Subscriber('lio/odometry',Odometry,self.receive,queue_size=5)

    def reset(self, state):
        self.initial=planar(state)
        self.alignment=None
        self.last=None
        self.pose=tuple(state)
        self.sensor=mid.Sensor(self.world.world.planner,self.world.world.dynamic.seed)
        self.previous_stamp=None
        self.next_imu=None

    def statics(self, stamp):
        w=self.world
        return [transform(stamp,w.frame,w.odom_frame,np.eye(4)),
                transform(stamp,w.frame,self.init,MAP_INIT),
                transform(stamp,self.body,w.base,BODY_BASE),
                transform(stamp,self.body,w.laser,BODY_LIDAR)]

    def report(self, stamp, base):
        # camera_init is the field-calibrated parent. Offset arbitrary scene
        # starts in the dynamic edge, never by changing either static TF.
        body=np.linalg.inv(MAP_INIT) @ base @ np.linalg.inv(BODY_BASE)
        self.world.tf.sendTransform(transform(stamp,self.init,self.body,body))
        self.pose=(float(base[0,3]),float(base[1,3]),math.atan2(base[1,0],base[0,0]))
        self.last=stamp

    def receive(self, msg):
        p,q=msg.pose.pose.position,msg.pose.pose.orientation
        observed=matrix([p.x,p.y,p.z,q.x,q.y,q.z,q.w]) @ BODY_BASE
        with self.world.lock:
            if self.alignment is None:
                self.alignment=self.initial @ np.linalg.inv(observed)
            if self.last is None or msg.header.stamp>self.last:
                self.report(msg.header.stamp,self.alignment @ observed)

    def ready(self, stamp):
        return self.last is not None and 0<=(stamp-self.last).to_sec()<.5

    def raw(self, now, v, w):
        """Publish only synthetic CustomMsg and IMU to the isolated LIO graph."""
        from livox_ros_driver2.msg import CustomMsg,CustomPoint
        from sensor_msgs.msg import Imu
        import rospy
        stamp=now-rospy.Duration.from_sec(mid.SPEC['scan_age_s'])
        interval=1./mid.SPEC['imu']['rate']
        if self.next_imu is None:
            self.next_imu=stamp
        end=stamp+rospy.Duration.from_sec(mid.PERIOD)
        count=max(0,round((end-self.next_imu).to_sec()/interval))
        if count:
            for sample in self.sensor.imu.sample(v,w,count*interval):
                msg=Imu()
                msg.header.stamp,msg.header.frame_id=self.next_imu,self.body
                msg.orientation_covariance[0]=-1.
                a,g=msg.linear_acceleration,msg.angular_velocity
                a.x,a.y,a.z,g.x,g.y,g.z=sample
                self.imu_pub.publish(msg)
                self.next_imu+=rospy.Duration.from_sec(interval)
        msg=CustomMsg()
        msg.header.stamp,msg.header.frame_id=stamp,self.world.laser
        msg.timebase=stamp.to_nsec()
        msg.point_num=mid.N
        # Feed uncompensated, time-ordered beams. Each point has its own
        # acquisition pose during the scan, before FAST-LIO deskew.
        env=self.world.world
        raw=mid.rolling_returns(self.world.state,env.wall_surfaces,env.surfaces(),
                                self.sensor.index,v,w)
        self.sensor.index+=1
        pts=fields(raw)
        msg.points=[CustomPoint(t,x,y,z,r,tag,line)
                    for t,(x,y,z),r,tag,line in pts.tolist()]
        self.raw_pub.publish(msg)

    def sample(self, stamp, v, w):
        import rospy
        if self.fastlio:
            self.raw(stamp,v,w)
            return
        s=self.world
        dt=mid.PERIOD if self.previous_stamp is None else (stamp-self.previous_stamp).to_sec()
        self.previous_stamp=stamp
        frame=s.world.observe(self.sensor,s.state,(v,w),dt,confirm=False)
        time=stamp-rospy.Duration.from_sec(min(self.sensor.stamp,mid.SPEC['odom_age_s']))
        self.report(time,planar(frame.pose))
        if self.sensor.stamp<self.sensor.age:
            return
        capture=stamp-rospy.Duration.from_sec(frame.age)
        if s.cloud_mode:
            s.cloud_pub.publish(pointcloud(capture,s.base,frame.cloud))
        else:
            from sensor_msgs.msg import LaserScan
            scan=LaserScan()
            scan.header.stamp,scan.header.frame_id=capture,s.base
            scan.angle_min,scan.angle_max,scan.angle_increment=-math.pi,math.pi,mid.INC
            scan.scan_time=mid.PERIOD
            scan.range_min,scan.range_max=mid.SPEC['range_min'],mid.SPEC['range_max']
            scan.ranges=frame.ranges.tolist()
            s.scan_pub.publish(scan)
