#!/usr/bin/env python3
"""Write unified parameter diffs for the 2026-12-14 report."""
import difflib
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CFG = ROOT / 'neupan_cpp_ros1/config/profiles/ros1'
OUT = ROOT / 'docs/validation/params_20261214'
PAIRS = [
    ('v3_vs_v3_ref015', 'fw_mini_dual_ackermann_indoor_dynamic_v3.yaml',
     'fw_mini_dual_ackermann_indoor_dynamic_v3_ref015.yaml'),
    ('v3_vs_v4_initial', 'fw_mini_dual_ackermann_indoor_dynamic_v3.yaml',
     'fw_mini_dual_ackermann_indoor_dynamic_v4.yaml'),
    ('v4_initial_vs_fine_only', 'fw_mini_dual_ackermann_indoor_dynamic_v4.yaml',
     'fw_mini_dual_ackermann_indoor_dynamic_v4_fine_only.yaml'),
    ('v4_initial_vs_passing', 'fw_mini_dual_ackermann_indoor_dynamic_v4.yaml',
     'fw_mini_dual_ackermann_indoor_dynamic_v4_passing.yaml'),
    ('passing_vs_m010', 'fw_mini_dual_ackermann_indoor_dynamic_v4_passing.yaml',
     'fw_mini_dual_ackermann_indoor_dynamic_v4_passing_m010.yaml'),
]


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    for name, left, right in PAIRS:
        a = (CFG / left).read_text().splitlines(keepends=True)
        b = (CFG / right).read_text().splitlines(keepends=True)
        diff = difflib.unified_diff(a, b, fromfile=left, tofile=right)
        path = OUT / (name + '.diff')
        path.write_text(''.join(diff))
        print('WROTE', path)


if __name__ == '__main__':
    main()
