#!/usr/bin/env python3
"""Inspect diagnostics around a time window for a V7B BLOCK run."""
import argparse
import json
from pathlib import Path
import sys

PACKAGE = Path(__file__).resolve().parents[1] / 'neupan_cpp_ros1'
sys.path.insert(0, str(PACKAGE / 'test'))
import indoor_dynamic_metrics as idm  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run_dir', type=Path)
    ap.add_argument('--start', type=float, default=0.0)
    ap.add_argument('--end', type=float, default=60.0)
    ap.add_argument('--step', type=float, default=0.5)
    args = ap.parse_args()
    run = args.run_dir
    summ = json.loads((run / 'world/summary.json').read_text())
    t0g = float(summ['goals'][0]['wall_seconds'])
    rows = idm.load_trajectory(run / 'world/trajectory.csv', t0g)
    d = json.loads((run / 'diagnostics.json').read_text())
    off = rows[0]['stamp'] / 1e9 - rows[0]['t'] if rows[0].get('stamp') is not None else t0g
    last = -1e9
    for x in d:
        t = float(x.get('time', 0)) - off
        if not (args.start <= t <= args.end):
            continue
        if t - last < args.step:
            continue
        last = t
        print('%6.2f' % t,
              'x=%s y=%s yaw=%s' % (x.get('robot_x'), x.get('robot_y'), x.get('robot_yaw')),
              'cmd_v=%s' % x.get('cmd_v'),
              'state=%s phase=%s' % (x.get('avoidance_state'), x.get('motion_phase')),
              'obs=%s pass=%s onc=%s tracks=%s gap=%s lim=%s' % (
                  x.get('observing_crossing'), x.get('passing_stopped'),
                  x.get('oncoming_separated'), x.get('dynamic_tracks'),
                  x.get('observation_gap_m'), x.get('observation_limit_mps')),
              'reason=%s strat=%s blocked=%s' % (
                  x.get('local_avoidance_reason'), x.get('local_avoidance_strategy'),
                  x.get('local_avoidance_blocked')))


if __name__ == '__main__':
    main()
