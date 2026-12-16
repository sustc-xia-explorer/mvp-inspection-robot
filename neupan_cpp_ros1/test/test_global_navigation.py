#!/usr/bin/env python3
"""Observed-map, footprint and external-path regression tests; no ROS/CAN."""
import math
from pathlib import Path
import sys
from types import SimpleNamespace
import unittest

import numpy as np
import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT/'scripts'))
from cloud_grid_mapping import StaticGridMapper, cloud_xyz, rotation_matrix, estimate_ground_plane
from occupancy_grid_world import GridWorld
from fw_mini_global_planner import remaining_path_safe


class GlobalNavigationTests(unittest.TestCase):
    def config(self):
        return yaml.safe_load((ROOT/'config/fw_mini_dual_ackermann_navigation.yaml').read_text())

    def data(self):
        data = np.zeros((140, 180), dtype=int)
        data[[0, -1], :] = 100
        data[:, [0, -1]] = 100
        return data

    def world(self, data=None, **options):
        return GridWorld(self.data() if data is None else data, .05, (-4.5, -3.5, 0.),
                         self.config(), options)

    def test_shared_astar_detours_with_real_hardware_stop_margin(self):
        data = self.data()
        data[50:90, 84:96] = 100
        w = self.world(data)
        path = w.route([-2.5, 0., 0.], [2.5, 0.])
        self.assertEqual(path[-1], (2.5, 0.))
        self.assertGreater(max(abs(p[1]) for p in path), 1.4)
        self.assertGreaterEqual(min(w.planning_clearance(*p) for p in path), w.margin)
        self.assertLess(abs(math.atan2(path[1][1], path[1][0]+2.5)), math.radians(5.))

    def test_unknown_barrier_is_not_a_route(self):
        data = self.data()
        data[:, 85:95] = -1
        with self.assertRaises(ValueError):
            self.world(data).route([-2.5, 0., 0.], [2.5, 0.])

    def test_goal_in_obstacle_or_outside_map_is_rejected(self):
        data = self.data()
        data[65:75, 85:95] = 100
        for goal in ([0., 0.], [15., 0.]):
            with self.assertRaises(ValueError):
                self.world(data).route([-2., 0., 0.], goal)

    def test_grid_origin_rotation_is_respected(self):
        w = GridWorld(self.data(), .05, (2., 4., math.pi/3), self.config())
        for cell in ((1, 2), (75, 80), (179, 139)):
            self.assertEqual(w.cell(w.point(cell)), cell)

    def test_orientation_fallback_handles_a_rotated_narrow_grid(self):
        data = np.full((140, 180), 100, dtype=int)
        data[59:91, 1:-1] = 0
        # Retain the original tight corridor geometry with 45 cm clearance.
        w = GridWorld(data, .05, (2., 4., math.pi/3), self.config(), {'safety_margin': .45})
        a, b = w.point((40, 75)), w.point((140, 75))
        self.assertFalse(w.free((40, 75)))
        path = w.route([*a, math.pi/3], b)
        self.assertEqual(w.route_backend, 'orientation_grid_forward_rolling')
        self.assertLess(max(abs(w.cell(p)[1]-75) for p in path), 2)

    def test_global_margin_cannot_undercut_local_stop(self):
        w = self.world(safety_margin=.01)
        self.assertGreaterEqual(w.margin, self.config()['collision_threshold'] + .05)
        legacy = dict(self.config(), collision_threshold=.40)
        w = GridWorld(self.data(), .05, (-4.5, -3.5, 0.), legacy, {'safety_margin': .01})
        self.assertGreaterEqual(w.margin, .45)
        data = self.data()
        data[50:90, 84:96] = 100
        w = GridWorld(data, .05, (-4.5, -3.5, 0.), legacy)
        path = w.route([-2.5, 0., 0.], [2.5, 0.])
        self.assertGreaterEqual(min(w.planning_clearance(*p) for p in path), .45)

    def test_already_arrived_target_does_not_create_a_turning_loop(self):
        path = self.world().route([0., 0., math.pi/2], [.05, 0.])
        self.assertEqual(path, [(0., 0.), (.05, 0.)])

    def test_new_obstacle_invalidates_previous_route(self):
        w = self.world()
        path = w.route([-2.5, 0., 0.], [2.5, 0.])
        self.assertTrue(remaining_path_safe(w, path, [-2.5, 0., 0.]))
        d = self.data()
        d[68:72, 86:94] = 100
        self.assertFalse(remaining_path_safe(self.world(d), path, [-2.5, 0., 0.]))

    def test_budget_is_enforced(self):
        with self.assertRaisesRegex(ValueError, 'time budget'):
            self.world(planning_timeout=-1.).route([-2., 0., 0.], [2., 0.])

    def mapper(self):
        return StaticGridMapper(width=20., height=20., resolution=.05)

    def test_small_single_hit_near_body_is_retained(self):
        m = self.mapper()
        x = .495/2+.10
        m.integrate([[x, 0., .25]], [.225, 0., .3], [0., 0., 0.])
        i, j = m.cell([x, 0.])
        self.assertEqual(m.data[j, i], 100)

    def test_body_clearance_excludes_near_body_returns(self):
        m = StaticGridMapper(width=20., height=20., resolution=.05, body_clearance=.20)
        near = .495/2+.10
        m.integrate([[near, 0., .25]], [.225, 0., .3], [0., 0., 0.])
        i, j = m.cell([near, 0.])
        self.assertEqual(m.data[j, i], -1)
        far = .495/2+.25
        m.integrate([[far, 0., .25]], [.225, 0., .3], [0., 0., 0.])
        i, j = m.cell([far, 0.])
        self.assertEqual(m.data[j, i], 100)

    def test_far_ground_ceiling_and_nonfinite_points_are_removed(self):
        m = self.mapper()
        counts = m.integrate([[1., 0., .4], [8.5, 0., .4], [1., 1., -.05],
                              [1., -1., 2.], [math.nan, 0., .3]], [0., 0., .3], [0., 0., 0.])
        self.assertEqual(counts['retained_points'], 1)

    def test_high_ray_does_not_erase_low_obstacle_or_free_occluded_cells(self):
        m = self.mapper()
        m.integrate([[1., 0., .1]], [0., 0., .3], [0., 0., 0.])
        m.integrate([[3., 0., .9]], [0., 0., .3], [0., 0., 0.])
        x, y = m.cell([1., 0.])
        self.assertEqual(m.data[y, x], 100)
        x, y = m.cell([2., 0.])
        self.assertEqual(m.data[y, x], -1)

    def test_front_returns_do_not_invent_rear_free_space(self):
        m = self.mapper()
        m.integrate([[3., 0., .4]], [.225, 0., .3], [0., 0., 0.])
        x, y = m.cell([-1., 0.])
        self.assertEqual(m.data[y, x], -1)

    def test_pointcloud_padding_offsets_and_big_endian(self):
        for endian in ('<', '>'):
            payload = bytearray(64)
            fields = [SimpleNamespace(name=n, offset=i*4+4, datatype=7) for i, n in enumerate(('x', 'y', 'z'))]
            dtype = np.dtype({'names': ['x', 'y', 'z'], 'formats': [endian+'f4']*3,
                              'offsets': [4, 8, 12], 'itemsize': 16})
            a = np.ndarray((2, 1), dtype=dtype, buffer=payload, strides=(32, 16))
            a['x'], a['y'], a['z'] = [[1.], [4.]], [[2.], [5.]], [[3.], [6.]]
            msg = SimpleNamespace(fields=fields, point_step=16, row_step=32,
                                  width=1, height=2, data=payload, is_bigendian=endian == '>')
            np.testing.assert_allclose(cloud_xyz(msg), [[1, 2, 3], [4, 5, 6]])

    def test_full_3d_tf_rotation_is_used(self):
        r = rotation_matrix([0., math.sin(math.pi/4), 0., math.cos(math.pi/4)])
        np.testing.assert_allclose(r@np.array([1., 0., 0.]), [0., 0., -1.], atol=1e-10)

    def test_ground_fit_is_independent_of_the_base_origin_height(self):
        xx, yy = np.meshgrid(np.linspace(-2., 2., 24), np.linspace(-2., 2., 24))
        floor = np.column_stack((xx.ravel(), yy.ravel(), .01*xx.ravel()-.04))
        plane = estimate_ground_plane(floor, [0., 0., .4])
        np.testing.assert_allclose(plane, [.01, 0., -.04], atol=1e-7)
        m = StaticGridMapper(ground_plane=plane, ground_z=-.04)
        counts = m.integrate(np.vstack((floor, [[1., 0., .10]])), [0., 0., .4], [0., 0., 0.])
        self.assertEqual(counts['retained_points'], 1)

    def test_wall_only_cloud_does_not_create_a_fake_floor(self):
        y, z = np.meshgrid(np.linspace(-2., 2., 20), np.linspace(-.1, .7, 20))
        wall = np.column_stack((np.ones(y.size), y.ravel(), z.ravel()))
        with self.assertRaises(ValueError):
            estimate_ground_plane(wall, [0., 0., .4])

    def test_dominant_floor_wins_over_a_lower_noisy_fringe(self):
        xx, yy = np.meshgrid(np.linspace(-1.8, 1.8, 20), np.linspace(-1.5, 1.5, 20))
        floor = np.c_[xx.ravel(), yy.ravel(), np.full(xx.size, .015)]
        xx, yy = np.meshgrid(np.linspace(-1.8, 1.8, 12), np.linspace(-1.5, 1.5, 12))
        fringe = np.c_[xx.ravel(), yy.ravel(), np.full(xx.size, -.06)]
        plane = estimate_ground_plane(np.vstack((floor, fringe)), [0., 0., .4])
        np.testing.assert_allclose(plane, [0., 0., .015], atol=1e-7)

    def test_floor_only_returns_prove_free_space_without_a_wall_or_rear_scan(self):
        m = self.mapper()
        m.integrate([[3., 0., 0.]], [.225, 0., .3], [0., 0., 0.])
        x, y = m.cell([2., 0.])
        self.assertEqual(m.data[y, x], 0)
        x, y = m.cell([-1., 0.])
        self.assertEqual(m.data[y, x], -1)

    def test_repeated_direct_floor_observations_clear_a_former_hit(self):
        m = self.mapper()
        m.integrate([[1., 0., .1]], [0., 0., .3], [0., 0., 0.])
        x, y = m.cell([1., 0.])
        m.integrate([[1., 0., 0.]], [0., 0., .3], [0., 0., 0.])
        self.assertEqual(m.data[y, x], 100)
        m.integrate([[1., 0., 0.]], [0., 0., .3], [0., 0., 0.])
        self.assertEqual(m.data[y, x], 0)

    def test_low_obstacle_wins_when_floor_and_obstacle_share_a_cell(self):
        m = self.mapper()
        x, y = m.cell([1., 0.])
        for _ in range(10):
            m.integrate([[1., 0., 0.], [1., 0., .08]], [0., 0., .3], [0., 0., 0.])
            self.assertEqual(m.data[y, x], 100)

    def test_actual_footprint_clears_a_ghost_without_inflating_into_a_nearby_obstacle(self):
        m = self.mapper()
        m.data[:] = 100
        m.evidence[:] = 3
        m.integrate([], [.225, 0., .3], [0., 0., math.pi/4])
        x, y = m.cell([0., 0.])
        self.assertEqual(m.data[y, x], 0)
        x, y = m.cell([.4, 0.])
        self.assertEqual(m.data[y, x], 100)

    def test_floor_model_updates_after_the_initial_plane_becomes_inaccurate(self):
        m = StaticGridMapper(width=20., height=20., adaptive_ground=True,
                             ground_plane=[.025, 0., -.015])
        xx, yy = np.meshgrid(np.linspace(-3.5, -.5, 30), np.linspace(-1.5, 1.5, 30))
        floor = np.c_[xx.ravel(), yy.ravel(), -.018*xx.ravel()+.003]
        counts = m.integrate(floor, [-2., 0., .4], [-2., 0., 0.])
        self.assertTrue(counts['ground_updated'])
        self.assertEqual(counts['retained_points'], 0)
        self.assertGreater(counts['ground_points'], 500)
        np.testing.assert_allclose(m.ground_plane, [-.018, 0., .003], atol=1e-7)


if __name__ == '__main__':
    unittest.main()
