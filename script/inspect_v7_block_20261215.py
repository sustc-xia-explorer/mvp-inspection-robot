#!/usr/bin/env python3
"""Print V7 BLOCK diagnostics/truth timeline samples for inspection."""
import argparse
import json
from pathlib import Path
import sys

PACKAGE = Path(__file__).resolve().parents[1] / 'neupan_cpp_ros1'
sys.path.insert(0, str(PACKAGE / 'test'))
import indoor_dynamic_metrics as idm  # noqa: E402


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('run_dirs', nargs='+', type=Path)
    ap.add_argument('--step', type=float, default=0.5)
    args = ap.parse_args()
    for run in args.run_dirs:
        summary = json.loads((run / 'world/summary.json').read_text())
        t0g = float(summary['goals'][0]['wall_seconds'])
        rows = idm.load_trajectory(run / 'world/trajectory.csv', t0g)
        d = json.loads((run / 'diagnostics.json').read_text())
        off = rows[0]['stamp'] / 1e9 - rows[0]['t'] if rows[0].get('stamp') is not None else t0g
        print('===', run.name, 'offset', round(off, 4), 'n', len(d))
        prev = None
        last_t = -1e9
        for x in d:
            t = float(x.get('time', 0)) - off
            key = (x.get('avoidance_state'), x.get('motion_phase'),
                   x.get('observing_crossing'), x.get('passing_stopped'),
                   x.get('oncoming_separated'), x.get('local_avoidance_reason'),
                   x.get('local_avoidance_strategy'), x.get('dynamic_tracks'))
            if key != prev or (t - last_t >= args.step and 0 <= t <= 14):
                print('%6.2f' % t, 'v=%s raw=%s cmd=%s gap=%s lim=%s' % (
                    x.get('cmd_v'), x.get('raw_v'), x.get('cmd_v'),
                    x.get('observation_gap_m'), x.get('observation_limit_mps')),
                    'state=%s phase=%s obs=%s pass=%s onc=%s tracks=%s reason=%s strat=%s' % (
                        x.get('avoidance_state'), x.get('motion_phase'),
                        x.get('observing_crossing'), x.get('passing_stopped'),
                        x.get('oncoming_separated'), x.get('dynamic_tracks'),
                        x.get('local_avoidance_reason'), x.get('local_avoidance_strategy')))
                prev = key
                last_t = t


if __name__ == '__main__':
    main()
