"""Offline evidence must retain stop causes and distinguish commands from feedback."""
import csv
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'tools'))
from analyze_hardware_run import analyze


FIELDS = ['wall_seconds', 'dt', 'target_x', 'target_y', 'command_x', 'command_y',
          'enabled', 'stop_override', 'reason', 'gear', 'feedback_gear', 'feedback_fresh',
          'measured_x', 'measured_y', 'measured_w_radps']


class HardwareRunAnalysis(unittest.TestCase):
    def report(self, overrides):
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / 'commands.csv'
            with path.open('w', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=FIELDS)
                writer.writeheader()
                for index, changes in enumerate(overrides):
                    row = dict(wall_seconds=(index + 1) * .02, dt=.02, target_x=.05, target_y=0.,
                               command_x=.05, command_y=0., enabled=True, stop_override=False,
                               reason='tracking', gear=8, feedback_gear=8, feedback_fresh=True,
                               measured_x=.05, measured_y=0., measured_w_radps=0.)
                    row.update(changes)
                    writer.writerow(row)
            return analyze(path)

    def test_command_and_measured_motion_are_not_conflated(self):
        report = self.report([dict(target_y=.01, command_y=.01, measured_y=0., measured_w_radps=.2),
                              dict(target_y=-.01, command_y=-.01, measured_y=0., measured_w_radps=-.2)])
        self.assertEqual(report['sign_changes_over_2mmps']['target_y'], 1)
        self.assertEqual(report['sign_changes_over_2mmps']['command_y'], 1)
        self.assertAlmostEqual(report['command_vs_reported_velocity_rms_mps'], .01)
        self.assertAlmostEqual(report['reported_yaw_rate_rms_radps'], .2)
        lateral = report['by_requested_lateral_direction']
        self.assertAlmostEqual(lateral['left_positive_y']['active_seconds'], .02)
        self.assertAlmostEqual(lateral['right_negative_y']['mean_command_y_mps'], -.01)

    def test_disabled_and_stale_rows_do_not_pollute_tracking_metrics(self):
        report = self.report([{}, dict(enabled=False, stop_override=True, reason='operator_disable',
                                      command_x=0., measured_x=4.),
                              dict(feedback_fresh=False, measured_x=4.)])
        self.assertAlmostEqual(report['active_seconds'], .04)
        self.assertAlmostEqual(report['active_fresh_feedback_seconds'], .02)
        self.assertEqual(report['active_feedback_not_healthy_samples'], 1)
        self.assertAlmostEqual(report['command_vs_reported_velocity_rms_mps'], 0.)
        self.assertAlmostEqual(report['active_peak']['measured'], .05)

    def test_fault_before_manual_stop_and_actual_parking_are_preserved(self):
        report = self.report([{}, dict(enabled=False, stop_override=True, reason='gear_mismatch', feedback_gear=1),
                              dict(enabled=False, stop_override=True, reason='operator_disable', feedback_gear=1)])
        self.assertEqual(report['first_park_feedback']['reason'], 'gear_mismatch')
        self.assertEqual(report['first_park_feedback']['command_gear'], '8')
        self.assertEqual(report['last_state_transitions'][-2]['reason'], 'gear_mismatch')
        self.assertEqual(report['last_state_transitions'][-1]['reason'], 'operator_disable')

    def test_low_speed_quantization_and_partial_tail(self):
        report = self.report([dict(command_x=.0004, command_y=-.0003, measured_x=0.),
                              dict(command_x='', command_y='')])
        self.assertEqual(report['samples'], 1)
        self.assertEqual(report['invalid_or_partial_rows'], 1)
        self.assertEqual(report['estimated_can_zero_despite_nonzero_command_samples'], 1)
        self.assertEqual(report['nonzero_commands_below_5mmps_samples'], 1)


if __name__ == '__main__':
    unittest.main()
