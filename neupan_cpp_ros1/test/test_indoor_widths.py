"""Fixture geometry and acceptance rules. No world or hardware nodes."""
from pathlib import Path
import sys
import tempfile
import unittest
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from validate_indoor_widths import prepare, CONFIG, PROFILES
from dynamic_checks import check_motion


class AisleFixture(unittest.TestCase):
    def test_matched_cases_have_one_map_and_no_hidden_cart_in_astar(self):
        with tempfile.TemporaryDirectory() as td:
            scenes = [prepare(Path(td),134,k)[1] for k in ('empty','static','mixed')]
            self.assertEqual(len({s['map_file'] for s in scenes}),1)
            self.assertEqual([len(s['dynamic_obstacles']['objects']) for s in scenes],[0,1,2])
            obstacles = yaml.safe_load(Path(scenes[0]['map_file']).read_text())['obstacles']
            self.assertEqual(len(obstacles),14)
            sides = {round(abs(o['pose']['y'])-o['shape']['width']/2,5) for o in obstacles
                     if 0 < abs(o['pose']['y']) < 1}
            self.assertEqual(sides,{.53,.67})
            cart = scenes[1]['dynamic_obstacles']['objects'][0]
            self.assertAlmostEqual(.67+cart['keyframes'][0][2]-cart['radius'],.75)
            self.assertEqual(scenes[0]['sensor']['range_max'],10.)

    def test_full_width_reproduces_original_motion_and_map(self):
        with tempfile.TemporaryDirectory() as td:
            _,s = prepare(Path(td),162,'mixed')
            old = yaml.safe_load((CONFIG/'scenario_dynamic_indoor_mixed.yaml').read_text())
            self.assertEqual(s['dynamic_obstacles'], old['dynamic_obstacles'])
            self.assertEqual(yaml.safe_load(Path(s['map_file']).read_text()),
                             yaml.safe_load((CONFIG/old['map_file']).read_text()))

    def test_experiment_does_not_change_braking_or_motion_limits(self):
        v3 = yaml.safe_load(PROFILES['v3'].read_text())
        trial = yaml.safe_load((Path(__file__).parent/'data/indoor_trial16.yaml').read_text())
        for key in ('collision_threshold','robot','dual_ackermann','adjust','step_time','ref_speed'):
            self.assertEqual(v3[key],trial[key])

    def test_blocked_must_drive_then_stop_before_the_gate(self):
        checks = dict(blocked_interval=[2,5], require_wait_seconds=2, expect_arrival=False, seconds=5)
        parked = [(i,-1,0,0) for i in range(6)]
        self.assertFalse(check_motion(parked,checks,False)['motion_passed'])
        parked[1] = (1,-1,.1,0)
        self.assertTrue(check_motion(parked,checks,False)['motion_passed'])
        parked[-1] = (5,.01,0,0)
        self.assertFalse(check_motion(parked,checks,False)['motion_passed'])


if __name__=='__main__':
    unittest.main()
