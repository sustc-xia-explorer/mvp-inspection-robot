#!/usr/bin/env python3
"""Pure point/pose regression tests. No ROS master or serial port required."""
import math
from pathlib import Path
from types import SimpleNamespace
import sys
import unittest
import xml.etree.ElementTree as ET
import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from fw_mini_fusion import (Fusion, HISTORY, ULTRASOUND, FRONT_GROUND, IDENTITY,
                            SCAN_MIN_Z, SCAN_MAX_Z, probe_ranges, ranges_from_values)
from fw_mini_ultrasonic_cloud import Projection
from fw_mini_fusion import fusion_status, select_echo

EMPTY = np.empty((0, 5))
GROUND = (-.06, 0., 0.)


def pose(x=0., y=0., yaw=0.):
    m = IDENTITY.copy()
    c, s = math.cos(yaw), math.sin(yaw)
    m[:2,:2] = [[c,-s],[s,c]]
    m[:2,3] = [x,y]
    return m


class FusionTest(unittest.TestCase):
    def setUp(self):
        self.cfg = {}
        for name in ('ultrasonic', 'fusion'):
            self.cfg.update(yaml.safe_load((ROOT/f'config/fw_mini_{name}.yaml').read_text()))
        self.engine = Fusion(self.cfg)

    def test_exact_lidar_in_every_quadrant_no_side_estimates(self):
        cloud = np.array([[x,y,.14,13,1] for x in (-.42,.4) for y in (-.35,.35)] +
                         [[-.3,9.,.3,11,1],[0.,-.3,.12,0,1]], np.float32)
        out, status = self.engine.update(cloud,1.,IDENTITY,(.9,IDENTITY,1.2,1.2))
        np.testing.assert_array_equal(out[:,:5],cloud)
        self.assertFalse(out[:,5:].any())
        self.assertEqual(status['axial'],0)

    def test_direct_mode_one_axial_echo_per_probe_and_exact_range_limit(self):
        self.engine = Fusion(dict(self.cfg, front_ground_fallback=False))
        out, status = self.engine.update(EMPTY,1.,IDENTITY,(.9,IDENTITY,.4,.15))
        np.testing.assert_allclose(out[:,:3],[[.6475,0.,.32],[-.3975,0.,.32]])
        np.testing.assert_allclose(out[:,5:], [[ULTRASOUND,.1,2],[ULTRASOUND,.1,1]])
        self.assertEqual(status['axial'],2)
        for raw in (0.,float('nan'),.401,1.2,None):
            out,_ = self.engine.update(EMPTY,1.1,IDENTITY,(1.,IDENTITY,raw,raw))
            self.assertEqual(len(out),0)

    def test_direct_mode_does_not_invert_nonmonotone_echo_or_fill_from_ground_alone(self):
        self.cfg['front_ground_fallback'] = False
        self.engine = Fusion(self.cfg)
        for d, z, raw in [(.25,.10,.40),(.30,.10,.43),(.40,.10,.50),
                          (.30,.195,.43),(.36,.195,.47),(.40,.195,.41),(.40,.195,.42),
                          (.22,.35,.225)]:
            engine = Fusion(self.cfg)
            points = np.array([[s*(.2475+d),.025,z-.06,11,1] for s in (1,-1)])
            out, stats = engine.update(points,1.,IDENTITY,(.9,IDENTITY,raw,raw),GROUND)
            self.assertEqual((stats['front'],stats['rear']),('lidar','lidar'),(d,z,raw))
            np.testing.assert_allclose(out[:,:5],points)
            lost, stats = engine.update(EMPTY,1.5,IDENTITY,(1.4,IDENTITY,raw,raw),GROUND)
            self.assertEqual(stats['retained'],2)
            self.assertTrue(np.all(lost[:,5]==HISTORY))
            self.assertFalse(lost[:,4].any())
            np.testing.assert_allclose(lost[np.argsort(-lost[:,0]),:3],points[:,:3])
            gone, _ = engine.update(EMPTY,1.95,IDENTITY,(1.9,IDENTITY,.47,.47),GROUND)
            self.assertEqual(len(gone),0)
        out,_ = self.engine.update(EMPTY,2.,IDENTITY,(1.9,IDENTITY,.43,.5),GROUND)
        self.assertEqual(len(out),0)

    def test_only_actual_distinct_returns_seed_history(self):
        points = np.array([[.55,.1,.135,7,0.]])
        for t in [1.,1.]:
            self.engine.update(points,t,IDENTITY,ground=GROUND)
        self.assertEqual(len(self.engine.update(EMPTY,1.1,IDENTITY)[0]),0)
        for t in [1.2,1.3]:
            self.engine.update(points,t,IDENTITY,ground=GROUND)
        for t in [1.4,1.5,1.6]:
            out, _ = self.engine.update(EMPTY,t,IDENTITY)
            self.assertEqual(len(out),1)
            self.assertAlmostEqual(out[0,6],t-1.3)
        self.assertEqual(len(self.engine.update(EMPTY,1.7,IDENTITY)[0]),0)

    def test_direct_mode_ground_fit_and_echo_must_agree_for_extended_hold(self):
        points = np.array([[.555,.08,.135,7,1.]])
        for plane, raw in [(None,.46),(GROUND,1.2)]:
            engine=Fusion(dict(self.cfg, front_ground_fallback=False))
            engine.update(points,1.,IDENTITY,ground=plane)
            out, _ = engine.update(EMPTY,1.5,IDENTITY,(1.4,IDENTITY,raw,None),plane)
            self.assertFalse(len(out))

    def test_a22_no_target_is_not_a_missing_sample_or_free_space(self):
        geometry = Projection(self.cfg)
        def sample(rear, front, t, tf=IDENTITY):
            _, packet = geometry.project((rear, front, 0, 0))
            return (t, tf, *ranges_from_values({k: str(v) for k, v in packet.items()}))

        cloud = np.array([[-.39, .02, .15, 7., 1.]])
        out, diag = self.engine.update(cloud, 1., IDENTITY, sample(65533, 2367, .9))
        self.assertEqual((diag['front'], diag['rear']), ('outside_window', 'no_target'))
        np.testing.assert_allclose(out[:, :5], cloud)
        out, diag = self.engine.update(EMPTY, 1.1, IDENTITY, sample(65533, 65533, 1.))
        self.assertEqual((diag['front'], diag['rear']), ('no_target', 'no_target'))
        self.assertEqual(diag['axial'], 0)
        self.assertEqual(diag['retained'], 1)
        out, diag = self.engine.update(EMPTY, 2., IDENTITY, sample(82, 65533, 1.9))
        self.assertEqual((diag['front'], diag['rear']), ('no_target', 'axial'))
        self.assertAlmostEqual(out[0, 0], -.2475-.082)
        for echo in [None, sample(0, 65533, 2.), sample(65534, 65533, 2.),
                     sample(65535, 65533, 2.), sample(65533, 65533, 1.),
                     sample(65533, 65533, 2., None)]:
            _, diag = Fusion(self.cfg).update(EMPTY, 2.1, IDENTITY, echo)
            self.assertEqual(diag['rear'], 'unknown')
        _, diag = Fusion(self.cfg).update(EMPTY, 2.1, None, sample(65533, 65533, 2.))
        self.assertEqual(diag['rear'], 'unknown')
        self.assertEqual(ranges_from_values(dict(front_state='no_target',front_raw='65534')), (None, None))

    def test_interference_keeps_original_echo_pose_age_and_other_new_measurements(self):
        geometry = Projection(self.cfg)
        def packet(t, rear, front):
            _, values = geometry.project((rear, front, 0, 0))
            raw = {k:str(v) for k,v in values.items()}
            return SimpleNamespace(to_sec=lambda: t), (ranges_from_values(raw), raw)

        def lookup(t, wait):
            return pose(x=.05) if t.to_sec() > 1. else IDENTITY

        older = packet(1., 247, 2369)
        newest = packet(1.25, 65534, 200)
        echo, raw, history = select_echo([newest, older], lookup)
        out, stats = self.engine.update(EMPTY, 1.3, pose(x=.05), echo, None, history)
        self.assertEqual(fusion_status(stats, raw), (True, 'tracking'))
        self.assertEqual(stats['rear_previous_age_s'], .3)
        np.testing.assert_allclose(out[:,0], [.4475, -.2475-.247-.05])
        np.testing.assert_allclose(out[:,6], [.05, .3])
        for records, stamp, tf in [
            ([newest], 1.3, lookup),
            ([newest, older], 1.71, lookup),
            ([newest, packet(1.1, 65535, 100), older], 1.3, lookup),
            ([newest, older], 1.3, lambda t,w: IDENTITY if t.to_sec()>1 else None),
        ]:
            echo, raw, history = select_echo(records, tf)
            _, stats = Fusion(self.cfg).update(EMPTY, stamp, IDENTITY, echo, None, history)
            self.assertEqual(stats['rear'], 'unknown')
            self.assertFalse(fusion_status(stats, raw)[0])
        records = [packet(1.4, 65534, 65534), newest, packet(1., 65533, 65533)]
        echo, raw, history = select_echo(records, lookup)
        _, stats = Fusion(self.cfg).update(EMPTY, 1.5, IDENTITY, echo, None, history)
        self.assertEqual((stats['rear'], stats['front']), ('no_target', 'axial'))
        self.assertEqual((stats['rear_previous_age_s'], stats['front_previous_age_s']), (.5, .25))
        self.assertEqual(fusion_status(stats, raw), (True, 'tracking'))

    def test_only_synchronized_interference_is_distinguished_from_a_sensor_failure(self):
        geometry = Projection(self.cfg)
        for rear, front in [(65534, 2369), (247, 65534), (65534, 65534),
                            (65534, 65535), (0, 65534), (65535, 2369)]:
            _, diag = geometry.project((rear, front, 0, 0))
            raw = {k: str(v) for k, v in diag.items()}
            echo = (.9, IDENTITY, *ranges_from_values(raw))
            out, stats = Fusion(self.cfg).update(EMPTY, 1., IDENTITY, echo)
            ok, reason = fusion_status(stats, raw)
            self.assertFalse(ok)
            self.assertEqual(len(out), int(rear == 247))
            self.assertEqual(reason == "A22 interference", not {0, 65535}.intersection((front, rear)))
            for t, tf in [(2., IDENTITY), (1., None)]:
                _, lost = Fusion(self.cfg).update(EMPTY, t, tf, echo)
                self.assertEqual(fusion_status(lost, raw), (False, "missing TF or probe data"))

    def test_blind_front_uses_long_echo_rear_remains_direct(self):
        # The direct receiver flags >40 cm even when the fusion projection is in range.
        from types import SimpleNamespace as Item
        status = Item(values=[Item(key=k, value=v) for k,v in dict(
            front_state='outside_window', front_m='0.439', rear_state='hit', rear_m='0.363').items()])
        echo = (.9, IDENTITY, *probe_ranges(status))
        out, stats = self.engine.update(EMPTY,1.,IDENTITY,echo,GROUND)
        self.assertEqual((stats['front'],stats['rear']), ('ground_projected','axial'))
        self.assertAlmostEqual(stats['front_m'],.439)
        self.assertAlmostEqual(stats['front_projected_m'],math.sqrt(.439**2-.32**2))
        self.assertAlmostEqual(stats['rear_projected_m'],.363)
        np.testing.assert_allclose(out[:,0], [.2475+math.sqrt(.439**2-.32**2),-.2475-.363])
        np.testing.assert_allclose(out[:,4:], [[0,FRONT_GROUND,.1,2],[0,ULTRASOUND,.1,1]])
        self.assertFalse(len(self.engine.cache))
        # Projections do not create history or survive the source packet.
        self.assertFalse(len(self.engine.update(EMPTY,1.61,IDENTITY,echo,GROUND)[0]))

    def test_projected_range_boundaries_and_rear_never_inverts(self):
        for r in (.1,.3,.32,.363,.4,.41,.43,.47,.5,math.hypot(.4,.32),.513,1.27):
            cloud,stats = Fusion(self.cfg).update(EMPTY,1.,IDENTITY,(1.,IDENTITY,r,r))
            front=cloud[cloud[:,7]==2]
            rear=cloud[cloud[:,7]==1]
            self.assertEqual(len(front), int(r<=math.hypot(.4,.32)),r)
            self.assertEqual(len(rear), int(r<=.4),r)
            if len(front):
                d=math.sqrt(r*r-.32**2) if r>.32 else r
                self.assertAlmostEqual(float(front[0,0])-.2475,d,places=6)
                self.assertEqual(front[0,5],FRONT_GROUND if r>.32 else ULTRASOUND)
            if len(rear):
                self.assertAlmostEqual(-float(rear[0,0])-.2475,r,places=6)
                self.assertEqual(rear[0,5],ULTRASOUND)
        for r in (float('nan'),0.,-1.,None,float('inf')):
            self.assertFalse(len(Fusion(self.cfg).update(EMPTY,1.,IDENTITY,(1.,IDENTITY,r,r))[0]))

    def test_lidar_and_short_dropout_win_over_front_projection(self):
        for d,z,raw in [(.30,.1,.439),(.40,.195,.41),(.36,.195,.47),(.37,.35,.37)]:
            engine = Fusion(self.cfg)
            points = np.array([[.2475+d,.055,z-.06,11,1.]])
            now,status = engine.update(points,1.,IDENTITY,(.9,IDENTITY,raw,None),GROUND)
            self.assertEqual(status['front'],'lidar')
            np.testing.assert_allclose(now[:,:5],points)
            lost,status = engine.update(EMPTY,1.45,IDENTITY,(1.4,IDENTITY,raw,None),GROUND)
            self.assertEqual(status['front'],'retained')
            self.assertEqual(lost[0,5],HISTORY)
            np.testing.assert_allclose(lost[:,:3],points[:,:3])
            late,status = engine.update(EMPTY,1.95,IDENTITY,(1.9,IDENTITY,raw,None),GROUND)
            self.assertEqual(status['front'],'ground_projected')
            self.assertEqual(late[:,5].tolist(),[FRONT_GROUND])

    def test_visible_far_tall_surface_never_creates_a_second_near_target(self):
        point = np.array([[.2475+.439,0.,.31,7.,1.]])
        out,status = self.engine.update(point,1.,IDENTITY,(.9,IDENTITY,.439,.439),GROUND)
        self.assertEqual(status['front'],'lidar')
        np.testing.assert_allclose(out[:,:5],point)
        out,status = self.engine.update(EMPTY,1.1,IDENTITY,(1.05,IDENTITY,.439,.439),GROUND)
        self.assertEqual(len(out),0)
        self.assertEqual(status['ground_projected'],0)
        # A side return at this distance cannot suppress the front echo.
        point[:,1] = .35
        out,status = Fusion(self.cfg).update(point,1.,IDENTITY,(.9,IDENTITY,.439,None),GROUND)
        self.assertEqual(out[:,5].tolist(),[0,FRONT_GROUND])

    def test_near_floor_returns_do_not_mask_sonar_or_become_history(self):
        # Measured MID360S hits during the CH2 439 mm / 30 cm low-board check.
        points = np.array([[.7282065,-.1151693,.0014116,7.,1.],
                           [.7201456,-.1180198,.0074859,15.,1.],
                           [-.6105,0.,.029,14.,1.]])
        for t in (1.,1.1,1.2):
            out,stats = self.engine.update(points,t,IDENTITY,(.95,IDENTITY,.439,.363),GROUND)
            np.testing.assert_allclose(out[:len(points),:5],points)
            self.assertEqual(out[len(points):,5].tolist(),[FRONT_GROUND,ULTRASOUND])
            self.assertEqual(stats['retained'],0)
        self.assertFalse(len(self.engine.cache))
        self.assertFalse(len(self.engine.update(EMPTY,1.3,IDENTITY)[0]))

    def test_front_projection_uses_echo_pose_and_calibrated_dimensions(self):
        cfg = dict(self.cfg, body_length_m=.6, body_height_m=.3, near_limit_m=.35)
        out,status = Fusion(cfg).update(EMPTY,1.,pose(.05,0,math.pi/2),(.9,IDENTITY,.45,None))
        np.testing.assert_allclose(out[0,:3],[0.,-(.30+math.sqrt(.45**2-.3**2)-.05),.3],atol=1.e-6)
        for t,base,sample in [(.29,IDENTITY,IDENTITY),(1.01,IDENTITY,IDENTITY),
                              (.9,None,IDENTITY),(.9,IDENTITY,None)]:
            self.assertFalse(len(Fusion(cfg).update(EMPTY,1.,base,(t,sample,.45,None))[0]))
        self.assertFalse(len(Fusion(cfg).update(EMPTY,1.,IDENTITY,(.9,IDENTITY,.47,None))[0]))

    def test_point_only_view_does_not_load_outlines_or_labels(self):
        for name in ('fusion','hardware'):
            rviz = yaml.safe_load((ROOT/f'rviz/fw_mini_{name}.rviz').read_text())
            displays = rviz['Visualization Manager']['Displays']
            self.assertFalse(any(d.get('Marker Topic','').startswith('/neupan/confirmation_')
                                 for d in displays))
            self.assertTrue(any(d.get('Enabled') and d.get('Topic')=='/neupan/confirmed_obstacles'
                                for d in displays))

    def test_compensate_translation_and_rotation_at_measurement_time(self):
        measured = np.array([[.55,.08,.12,5,1]])
        self.engine.update(measured,1.,IDENTITY,ground=GROUND)
        out, _ = self.engine.update(EMPTY,1.2,pose(.05,0,math.pi/2))
        np.testing.assert_allclose(out[0,:3],[.08,-.50,.12])
        out, _ = Fusion(self.cfg).update(EMPTY,1.2,pose(.05),(1.,IDENTITY,None,.2))
        np.testing.assert_allclose(out[0,:3],[-.4975,0.,.32])

    def test_no_stale_future_or_missing_transform_and_reset_on_rewind(self):
        for t, base, sample in [(.29,IDENTITY,IDENTITY),(1.01,IDENTITY,IDENTITY),
                                 (.9,None,IDENTITY),(.9,IDENTITY,None)]:
            out, stats = self.engine.update(EMPTY,1.,base,(t,sample,.2,.2))
            self.assertFalse(len(out))
            self.assertEqual(stats['rear'],'unknown')
        points = np.array([[-.46,.02,.12,5,1]])
        self.engine.update(points,5.,IDENTITY)
        self.assertEqual(len(self.engine.update(EMPTY,4.9,IDENTITY)[0]),0)
        self.engine.update(points,6.,IDENTITY)
        out,_ = self.engine.update(points,6.1,None,(6.,IDENTITY,.2,.2))
        np.testing.assert_allclose(out[:,:5],points)
        self.assertEqual(len(self.engine.update(EMPTY,6.2,IDENTITY)[0]),0)

    def test_history_reaching_footprint_is_not_self_filtered(self):
        self.engine.update(np.array([[.31,0.,.13,7,1]]),1.,IDENTITY,ground=GROUND)
        out, _ = self.engine.update(EMPTY,1.2,pose(.07))
        self.assertEqual(len(out),1)
        self.assertAlmostEqual(out[0,0],.24)
        self.assertAlmostEqual(out[0,6],.2)
        self.assertFalse(len(self.engine.update(EMPTY,1.4,pose(.07))[0]))

    def test_scan_includes_both_sides_of_rear_seam(self):
        tree=ET.parse(ROOT/'launch/livox_scan.launch')
        limits={n.get('name'):float(n.get('default')) for n in tree.iter('arg')
                if n.get('name') in ('min_height','max_height')}
        self.assertEqual((limits['min_height'],limits['max_height']),(SCAN_MIN_Z,SCAN_MAX_Z))
        params={p.get('name'):float(p.get('value')) for p in tree.iter('param')
                if p.get('name').startswith('angle_')}
        params.update({p.get('name'):float(p.get('default')) for p in tree.iter('arg')
                       if p.get('name').startswith('range_')})
        amin,amax,step=[np.float32(params['angle_'+k]) for k in ('min','max','increment')]
        self.assertEqual(math.ceil(float((amax-amin)/step)),720)
        for a in (math.pi,-math.pi):
            self.assertTrue(amin <= a <= amax)
            self.assertIn(int((a-amin)/step),(0,719))
        self.assertEqual((params['range_min'],params['range_max']),(.05,10.))


if __name__ == '__main__':
    unittest.main()
