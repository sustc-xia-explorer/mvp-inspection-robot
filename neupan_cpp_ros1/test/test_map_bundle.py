#!/usr/bin/env python3
"""File integrity, unknown-space semantics and manual 6-DoF alignment."""
import json
import math
from pathlib import Path
import shutil
import sys
import tempfile
import unittest
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1]/'scripts'))
import map_bundle as mb
from cloud_grid_mapping import rotation_matrix


class MapBundleTests(unittest.TestCase):
    def metadata(self):
        return dict(frame='map', ground_plane=[.01, -.02, -.08],
                    base_ground_offset=.07, base_level_rotation=np.eye(3).tolist())

    def save(self, root, **kw):
        return mb.save_bundle(np.array([[-1, 0, 100], [100, -1, 0]], dtype=np.int8),
            .05, [-2., -3., .25], [[1., 2., -1.], [.1, .2, 3.]],
            self.metadata(), root/'2d', root/'3d', **kw)

    def test_separate_paths_preserve_grid_unknowns_height_and_origin(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            saved = self.save(root)
            loaded = mb.load_bundle(saved)
            np.testing.assert_array_equal(loaded['grid'], [[-1, 0, 100], [100, -1, 0]])
            np.testing.assert_allclose(loaded['origin'], [-2., -3., .25])
            np.testing.assert_allclose(loaded['points'], [[1., 2., -1.], [.1, .2, 3.]], atol=1e-6)
            self.assertEqual(Path(loaded['pcd']).resolve().parent, (root/'3d').resolve())
            self.assertEqual(saved.parent, root/'2d')

    def test_existing_maps_are_not_overwritten(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            one = self.save(root)
            content = one.read_bytes()
            two = self.save(root)
            self.assertNotEqual(one, two)
            self.assertEqual(one.read_bytes(), content)
            mb.load_bundle(one)
            mb.load_bundle(two)

    def test_pair_can_be_moved_together_to_another_root(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            saved = self.save(root/'old')
            shutil.copytree(root/'old', root/'new')
            shutil.rmtree(root/'old')
            mb.load_bundle(root/'new/2d'/saved.name)

    def test_checksum_rejects_corrupt_2d_and_3d(self):
        for key in ('pgm', 'pcd'):
            with self.subTest(key=key), tempfile.TemporaryDirectory() as tmp:
                saved = self.save(Path(tmp))
                target = Path(mb.load_bundle(saved)[key])
                data = bytearray(target.read_bytes())
                data[-1] ^= 1
                target.write_bytes(data)
                with self.assertRaisesRegex(ValueError, 'checksum'):
                    mb.load_bundle(saved)

    def test_failed_pcd_write_does_not_publish_half_bundle(self):
        with tempfile.TemporaryDirectory() as tmp:
            with patch.object(mb, '_atomic_pcd', side_effect=OSError('disk full')):
                with self.assertRaises(OSError):
                    self.save(Path(tmp))
            self.assertFalse(list(Path(tmp).rglob('*.yaml')))
            self.assertFalse(list(Path(tmp).rglob('*.pgm')))

    def test_missing_3d_is_not_reported_as_successfully_loaded(self):
        with tempfile.TemporaryDirectory() as tmp:
            saved = self.save(Path(tmp))
            Path(mb.load_bundle(saved)['pcd']).unlink()
            with self.assertRaises(OSError):
                mb.load_bundle(saved)

    def test_empty_cloud_cannot_create_loadable_map(self):
        with tempfile.TemporaryDirectory() as tmp:
            with self.assertRaises(ValueError):
                mb.save_bundle([[0]], .05, [0, 0, 0], [], self.metadata(), Path(tmp), Path(tmp)/'3d')
            self.assertFalse(list(Path(tmp).glob('*.yaml')))

    def test_geometry_edit_requires_a_new_consistent_bundle(self):
        with tempfile.TemporaryDirectory() as tmp:
            saved = self.save(Path(tmp))
            saved.write_text(saved.read_text().replace('resolution: 0.05', 'resolution: 0.1'))
            with self.assertRaisesRegex(ValueError, 'geometry'):
                mb.load_bundle(saved)

    def test_binary_pgm_does_not_strip_whitespace_valued_pixels(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'edge.pgm'
            path.write_bytes(b'P5\n# comment\n3 1\n255\n'+bytes([10, 13, 32]))
            np.testing.assert_array_equal(mb.read_pgm(path), [[10, 13, 32]])

    def test_manual_alignment_cancels_new_lio_origin_and_30_degree_tilt(self):
        roll, pitch = .03, math.radians(30.)
        q = [math.sin(roll/2)*math.cos(pitch/2), math.cos(roll/2)*math.sin(pitch/2),
             -math.sin(roll/2)*math.sin(pitch/2), math.cos(roll/2)*math.cos(pitch/2)]
        lio_r, lio_t = rotation_matrix(q), np.array([.8, -.6, .3])
        x, y, yaw = 4., -2., 1.1
        ar, at = mb.manual_alignment(x, y, yaw, lio_r, lio_t, self.metadata())
        np.testing.assert_allclose(ar@lio_r, mb.yaw_rotation(yaw), atol=1e-8)
        np.testing.assert_allclose(ar@lio_t+at, [x, y, .01*x-.02*y-.08+.07], atol=1e-8)

    def test_saved_base_roll_pitch_is_preserved(self):
        meta = self.metadata()
        residual = rotation_matrix([math.sin(.02), 0, 0, math.cos(.02)])
        meta['base_level_rotation'] = residual.tolist()
        r, _ = mb.manual_alignment(1., 2., -.7, np.eye(3), [0, 0, 0], meta)
        np.testing.assert_allclose(r, mb.yaw_rotation(-.7)@residual, atol=1e-8)

    def test_matrix_to_quaternion_including_half_turn(self):
        for yaw in (0., .5, -2., math.pi):
            r = mb.yaw_rotation(yaw)
            np.testing.assert_allclose(rotation_matrix(mb.quaternion_from_matrix(r)), r, atol=1e-8)

    def test_invalid_alignment_or_missing_metadata_is_rejected(self):
        for x, r in ((math.nan, np.eye(3)), (0., np.zeros((3, 3)))):
            with self.assertRaises(ValueError):
                mb.manual_alignment(x, 0, 0, r, [0, 0, 0], self.metadata())

    def test_voxel_deduplication_and_reopening_disk_cache(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'cache.sqlite'
            cloud = mb.VoxelCloud(.04, cache_path=path)
            cloud.add([[0, 0, 0], [.001, 0, 0], [float('nan'), 0, 0]])
            self.assertEqual(cloud.point_count, 1)
            cloud.close()
            cloud = mb.VoxelCloud(.04, cache_path=path)
            self.assertEqual(cloud.point_count, 1)
            cloud.add([[.001, 0, 0], [.08, 0, 0]])
            self.assertEqual(cloud.point_count, 2)
            cloud.close()
            with self.assertRaisesRegex(ValueError, 'Voxel size'):
                mb.VoxelCloud(.05, cache_path=path)

    def test_more_than_old_capacity_survives_streamed_bundle_and_snapshot_isolation(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            cloud = mb.VoxelCloud(.04, cache_path=root/'cache.sqlite')
            count = 500123
            for start in range(0, count, 32768):
                index = np.arange(start, min(count, start+32768))
                points = np.column_stack((index % 1000, index//1000, np.zeros(len(index))))*.08
                cloud.add(points)
            self.assertEqual(cloud.point_count, count)
            snapshot = cloud.snapshot()
            cloud.add([[-1, -1, -1]])
            saved = mb.save_bundle([[0]], .05, [0, 0, 0], snapshot,
                self.metadata(), root/'2d', root/'3d')
            self.assertEqual(len(mb.load_bundle(saved)['points']), count)
            self.assertEqual(cloud.point_count, count+1)
            snapshot.close()
            self.assertFalse(snapshot.path.exists())
            cloud.close()

    def test_loading_more_than_two_million_points_has_no_fixed_cap(self):
        with tempfile.TemporaryDirectory() as tmp:
            count = 2000001
            path = Path(tmp)/'large.pcd'
            mb._atomic_pcd(path, count, (np.zeros((min(32768, count-start), 3))
                for start in range(0, count, 32768)))
            points = mb.read_pcd(path)
            self.assertEqual(len(points), count)
            self.assertIsInstance(points, np.memmap)

    def test_stream_length_mismatch_never_exposes_partial_pcd(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp)/'broken.pcd'
            with self.assertRaisesRegex(ValueError, 'point count'):
                mb._atomic_pcd(path, 2, [np.zeros((1, 3))])
            self.assertFalse(list(Path(tmp).iterdir()))


if __name__ == '__main__':
    unittest.main()
