#!/usr/bin/env python3
"""Static calibration and message-contract checks. No planner, drive, or scenario loops."""
import io
import json
import math
from pathlib import Path
import sys
import unittest
import xml.etree.ElementTree as ET

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
import fw_mini_sim_sensor as mid
import fw_mini_sim_ros as adapter
from fw_mini_sim_localization import Imu, LocalMap


class Calibration(unittest.TestCase):
    def test_field_frames(self):
        self.assertEqual(mid.TF['body->base_link'],
                         [.131010082,-.037316179,-.403727501,.020379563,-.264301054,0.,.964224884])
        self.assertEqual(mid.TF['map->camera_init'],
                         [.190258853,.024107867,.375,-.020379563,.264301054,0.,.964224884])
        lens = np.linalg.inv(adapter.BODY_BASE) @ adapter.BODY_LIDAR
        np.testing.assert_allclose(lens[:3,:3],mid.LASER_R,atol=1e-12)
        np.testing.assert_allclose(lens[:3,3],mid.LASER_T,atol=1e-12)
        np.testing.assert_allclose(mid.LASER_T,[.105943038,.033145196,.456736740],atol=1e-8)
        self.assertFalse(mid.SPEC['ultrasound']['enabled'])
        self.assertEqual(mid.FILTER['max_range'],8.)   # the vehicle is not being reconfigured
        self.assertEqual((mid.LIO['blind'], mid.LIO['det_range']),(.05,10.))
        self.assertEqual(mid.SPEC['body'],dict(length=.495,width=.36,height=.32))
        self.assertEqual(json.loads(json.dumps(mid.metadata())),mid.metadata())

    def test_measured_directions(self):
        self.assertEqual((mid.N,mid.BINS,mid.SPEC['channels']),(20000,720,4))
        self.assertEqual(mid.SPEC['points_per_second'],200000)
        self.assertEqual(mid.SPEC['rate'],10.)
        self.assertEqual(mid.SPEC['imu']['rate'],200)
        self.assertEqual(mid.sensor_config()['vertical_deg'],[-7.,47.])
        first=mid.rays(0)
        for index in [0,11,12,24]:
            direction=mid.rays(index)
            self.assertEqual(direction.shape,(20000,3))
            valid=np.any(direction!=0.,axis=1)
            np.testing.assert_allclose(np.linalg.norm(direction[valid],axis=1),1.,atol=1e-12)
            el=np.rad2deg(np.arcsin(direction[valid,2]))
            self.assertGreaterEqual(el.min(),-7.-1e-6)
            self.assertLessEqual(el.max(),47.+1e-6)
            self.assertGreater(el.max(),46.5)
            self.assertLess(el.min(),-5.)
            if index:
                self.assertFalse(np.allclose(direction,first))
        packet=adapter.fields(first)
        self.assertEqual(packet.dtype.itemsize,19)
        self.assertEqual(packet['t'][-1],99995000)
        self.assertEqual(np.bincount(packet['line']).tolist(),[5000]*4)

    def test_elevation_gate_preserves_time_and_channel(self):
        q,_=mid.pattern()
        self.assertGreater(np.degrees(q[:,1]).max(),47.)  # raw template retained
        for index in (0, 12, 13, 24):
            slots=(np.arange(mid.N)+index*mid.N)%len(q)
            elevation=q[slots,1]
            expected=(elevation>=math.radians(-7.)) & (elevation<=math.radians(47.))
            directions=mid.rays(index)
            self.assertTrue(np.any(~expected))
            np.testing.assert_array_equal(np.any(directions!=0.,axis=1),expected)
            np.testing.assert_allclose(np.arcsin(directions[expected,2]),elevation[expected],atol=1e-12)
            packet=adapter.fields(directions)
            np.testing.assert_array_equal(packet['line'],np.arange(mid.N)%4)
            np.testing.assert_array_equal(packet['t'],np.arange(mid.N)*5000)
            self.assertTrue((packet['reflectivity'][~expected]==0).all())
            _,cloud=mid.filter_returns(directions[~expected])
            self.assertEqual(len(cloud),0)

    def test_mount_and_height_defaults(self):
        from dynamic_obstacles import disc_height
        self.assertEqual(disc_height({'keyframes': [[0,1,1],[5,1,1]]}),.6)
        self.assertEqual(disc_height({'keyframes': [[0,1,1],[5,1,2]]}),1.70)
        self.assertEqual(disc_height({'height':.31}),.31)
        # Measured angular template transformed to base_link, no room or trajectory.
        rays = mid.rays(0) @ mid.LASER_R.T
        forward = rays[rays[:,0]>.7]
        backward = rays[rays[:,0]<-.7]
        self.assertLess(forward[:,2].min(),-.5)
        self.assertGreater(backward[:,2].min(),.15)
        self.assertEqual(mid.SPEC['physical_blind'],.1)
        self.assertEqual(mid.SPEC['reference_only_below'],.2)

    def test_projection_bounds(self):
        xyz=np.array([[.05,0,.2],[.10,0,.2],[0,10.,.4],[-.049,0,.35],[0,-10.01,.1]])
        ranges,xy=mid.project(xyz)
        self.assertEqual(len(ranges),720)
        self.assertAlmostEqual(ranges[360],.05)
        self.assertAlmostEqual(ranges[540],10.)
        self.assertEqual(len(xy),2)
        self.assertTrue(np.isinf(mid.project(np.empty((0,3)))[0]).all())
        # Point-only tests of base frame, self exclusion, and separate LIO branch.
        base=np.array([[0.,0.,.08],[1.,0.,0.],[.4,0.,.2],[.6,0.,1.1],[10.1,0.,.5]])
        lio,obs=mid.filter_returns((base-mid.LASER_T) @ mid.LASER_R)
        np.testing.assert_allclose(lio,base[1:4],atol=1e-12)
        np.testing.assert_allclose(obs,base[2:3],atol=1e-12)
        self.assertEqual(mid.supported(np.array([[1.,0.,.1],[1.,0.,.12],[1.,0.,.14]])).sum(),3)

    def test_rotation_policy(self):
        from types import SimpleNamespace
        from rviz_sim import World
        stub = SimpleNamespace(live_circles=[], dynamic=SimpleNamespace(discs=[]),
                               radius=.31, planner={'collision_threshold':.10},
                               point_clearance=lambda x,y: .60)
        pose = (0.,0.,0.)
        self.assertTrue(World.static_rotation_clearance(stub,pose))
        stub.dynamic.discs.append(object())
        self.assertFalse(World.static_rotation_clearance(stub,pose))
        stub.dynamic.discs.clear()
        stub.live_circles.append((0.,0.,.2))
        self.assertFalse(World.static_rotation_clearance(stub,pose))

    def test_stationary_imu_and_frames(self):
        samples=Imu().sample(0.,0.,mid.PERIOD)
        self.assertEqual(samples.shape,(20,6))
        np.testing.assert_allclose(samples[:,:3].mean(0)@mid.BODY_R.T,[0,0,1],atol=.01)
        p=np.zeros(3)
        empty=np.empty((0,3))
        self.assertEqual(LocalMap().align(p,empty)[1],0)
        obs=mid.Sensor({'robot':dict(kinematics='dual_ackermann')})
        obs.history.append((0.,p,p,[]))
        self.assertEqual(len(obs._at(0.)),3)
        self.assertAlmostEqual(obs.age,.118105)

    def test_launch_and_templates(self):
        expected=mid.sensor_config()
        files=[p for p in (ROOT/'config').glob('scenario*.yaml') if not p.stem.endswith(('_legacy','_original'))]
        files.extend((ROOT/'config/stress').glob('*_scenario.yaml'))
        for f in files:
            opts=yaml.safe_load(f.read_text())['sensor']
            for key in ('model','range_min','range_max','offset','beams','angle_increment','channels','points_per_frame','rate'):
                self.assertEqual(opts[key],expected[key],(f,key))
        for name in ('complete','dynamic_avoidance','mid360s','dual_ackermann','local_avoidance_demo'):
            root=ET.parse(ROOT/f'launch/sim_{name}.launch')
            args={a.get('name'):a.get('default') for a in root.findall('arg')}
            if 'scan_range_min' in args:
                self.assertEqual(float(args['scan_range_min']),expected['range_min'])
                self.assertEqual(float(args['scan_range_max']),expected['range_max'])
            self.assertFalse(any(n.get('pkg') in ('yhs_can_control','livox_ros_driver2') for n in root.iter('node')))
        launch=ET.parse(ROOT/'launch/sim_mid360s.launch')
        fields={x.get('name'):x.get('value') for x in launch.find('node').findall('param')}
        for key in ('min_height','max_height','angle_increment'):
            self.assertAlmostEqual(float(fields[key]),expected[key])
        self.assertEqual(math.ceil((float(fields['angle_max'])-float(fields['angle_min']))/float(fields['angle_increment'])),720)
        self.assertEqual(float(fields['scan_time']),mid.PERIOD)
        self.assertTrue(fields['target_frame'].endswith('/base_link'))

    def test_serialization_if_ros_installed(self):
        try:
            from livox_ros_driver2.msg import CustomPoint,CustomMsg
        except ImportError:
            self.skipTest('ROS1 Livox messages are verified in the IPC environment')
        import rospy
        t=adapter.transform(rospy.Time(1),'body','base_link',adapter.BODY_BASE)
        self.assertAlmostEqual(t.transform.translation.x,.131010082)
        cloud=adapter.pointcloud(rospy.Time(1),'base_link',np.array([[1.,0,.2],[1.,0,.21],[1.,0,.22]]))
        self.assertEqual(cloud.point_step,20)
        self.assertEqual(cloud.width,3)
        self.assertEqual(len(cloud.data),60)
        data=adapter.fields(mid.rays(0))
        msg=CustomMsg()
        msg.point_num=mid.N
        msg.points=[CustomPoint(t,x,y,z,r,tag,line) for t,(x,y,z),r,tag,line in data.tolist()]
        b=io.BytesIO()
        msg.serialize(b)
        self.assertEqual(len(b.getvalue()),36+19*mid.N)
        self.assertEqual(b.getvalue()[36:],data.tobytes())


if __name__=='__main__':
    unittest.main()
