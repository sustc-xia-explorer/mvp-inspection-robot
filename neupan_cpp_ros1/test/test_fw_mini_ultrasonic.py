#!/usr/bin/env python3
"""Regression tests for the two physical probes, independent of ROS and hardware."""
import os
from pathlib import Path
import pty
import struct
import sys
import termios
import unittest

import yaml

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'scripts'))
from fw_mini_ultrasonic_cloud import Decoder, Projection, receiver, samples
from fw_mini_ultrasonic_view import full_range_hits


def packet(*words):
    data = struct.pack('>B4H', 255, *words)
    return data + bytes([sum(data) & 255])


class UltrasonicTest(unittest.TestCase):
    def setUp(self):
        self.config = yaml.safe_load((ROOT / 'config/fw_mini_ultrasonic.yaml').read_text())
        self.geometry = Projection(self.config)

    def test_board_sequence(self):
        # CH2 changes with the front board, CH1 with the rear board.
        check = Decoder()
        initial, front, rear = check.feed(bytes.fromhex(
            'ff008701fe000e009e31 ff00870179000e009eac ff01710179000e009e97'))
        self.assertEqual(initial, (135, 510, 14, 158))
        self.assertEqual(front, (135, 377, 14, 158))
        self.assertEqual(rear, (369, 377, 14, 158))
        points, states = self.geometry.project(initial)
        self.assertEqual(states['front_state'], 'outside_window')
        self.assertEqual(len(points), 1)
        self.assertAlmostEqual(points[0][0], -.3825)
        self.assertEqual(points[0][1:], (0., .32, .135, 1))
        points, _ = self.geometry.project(front)
        self.assertEqual([p[4] for p in points], [2, 1])
        self.assertAlmostEqual(points[0][0], .6245)
        self.assertAlmostEqual(points[1][0], -.3825)
        self.assertAlmostEqual(self.geometry.project(rear)[0][1][0], -.6165)

    def test_no_target_is_a_valid_packet_without_a_range(self):
        for words in [(0xfffd, 2367, 14, 158), (2367, 0xfffd, 14, 158), (0xfffd, 0xfffd, 0, 0)]:
            decoded, = Decoder().feed(packet(*words))
            points, states = self.geometry.project(decoded)
            self.assertFalse(points)
            for side, raw in zip(('rear', 'front'), words[:2]):
                if raw == 0xfffd:
                    self.assertEqual(states[side+'_state'], 'no_target')
                    self.assertNotIn(side+'_m', states)
                    self.assertNotIn(side, full_range_hits(states, .2475, .32))
                else:
                    self.assertEqual(states[side+'_state'], 'outside_window')

    def test_ignored_words_invalid_values_and_face_limit(self):
        for raw in (0, 65534, 65535):
            points, states = self.geometry.project((raw, raw, 100, 100))
            self.assertFalse(points)
            self.assertEqual(states['rear_state'], 'invalid')
        points, states = self.geometry.project((401, 400, 16, 158))
        self.assertEqual(len(points), 1)
        self.assertAlmostEqual(points[0][0], .6475)
        self.assertEqual(states['rear_state'], 'outside_window')
        self.assertEqual(len(self.geometry.project((83, 91, 0, 0))[0]), 2)

    def test_full_view_keeps_far_hits_and_rejects_missing_echoes(self):
        for rear, front in [(369, 510), (401, 400), (2100, 3050)]:
            near, values = self.geometry.project((rear, front, 14, 158))
            hits = full_range_hits({k: str(v) for k, v in values.items()},
                                   self.geometry.half, self.geometry.height)
            self.assertEqual(len(near), int(rear <= 400) + int(front <= 400))
            self.assertAlmostEqual(hits['front'][0], .2475 + front / 1000.)
            self.assertAlmostEqual(hits['rear'][0], -.2475 - rear / 1000.)
            self.assertEqual((hits['rear'][4], hits['front'][4]), (1, 2))
        _, values = self.geometry.project((65534, 0, 14, 158))
        self.assertFalse(full_range_hits(values, .2475, .32))
        self.assertFalse(full_range_hits({}, .2475, .32))
        for invalid in ('nan', 'inf', '-1', '0', 'n/a'):
            bad = dict(front_state='outside_window', front_m=invalid, front_channel='2')
            self.assertFalse(full_range_hits(bad, .2475, .32))

    def test_config(self):
        for bad in (dict(front_channel=1), dict(rear_channel=0), dict(timeout_s=-1),
                    dict(near_limit_m=float('nan')), dict(body_height_m=0)):
            with self.assertRaises(ValueError):
                Projection(dict(self.config, **bad))
        adjusted = Projection(dict(self.config, body_length_m=.6, body_height_m=.27,
                                   front_bias_m=-.01, rear_scale_m=.002))
        points, _ = adjusted.project((100, 200, 14, 158))
        self.assertAlmostEqual(points[0][0], .49)
        self.assertAlmostEqual(points[1][0], -.50)
        self.assertEqual(points[0][2], .27)

    def test_sync_after_corruption_and_split_frames(self):
        first = packet(101, 255, 14, 159)
        second = packet(90, 0xfffe, 13, 160)
        broken = bytearray(first)
        broken[-1] ^= 1
        for split in range(11):
            decoder = Decoder()
            words = decoder.feed(b'junk' + broken + second[:split])
            words += decoder.feed(second[split:] + first)
            self.assertEqual(words, [(90, 65534, 13, 160), (101, 255, 14, 159)])
            self.assertGreater(decoder.bad_checksums, 0)

    def test_receive_only_tty_stale_and_restore(self):
        master, slave = pty.openpty()
        path = os.ttyname(slave)
        old = termios.tcgetattr(slave)
        os.close(slave)
        try:
            with receiver(path) as fd:
                with self.assertRaises(RuntimeError):
                    with receiver(path):
                        self.fail('Second user of tty must be refused')
                reader = samples(fd, .15, Decoder(), lambda: False)
                self.assertIsNone(next(reader))
                os.write(master, packet(115, 190, 15, 157) + packet(135, 377, 14, 158))
                self.assertEqual(next(reader), (135, 377, 14, 158))
                self.assertIsNone(next(reader))
            with open(path, 'rb', buffering=0) as handle:
                self.assertEqual(termios.tcgetattr(handle), old)
        finally:
            os.close(master)


if __name__ == '__main__':
    unittest.main()
