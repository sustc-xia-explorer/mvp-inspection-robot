#!/usr/bin/env python3
"""Separate 'moving but not yet aligned' from 'stopped after clear'."""
import argparse
import csv
import json
import math
from pathlib import Path
import sys

PACKAGE = Path(__file__).resolve().parents[1] / 'neupan_cpp_ros1'
sys.path.insert(0, str(PACKAGE / 'test'))
import indoor_dynamic_metrics as idm  # noqa: E402


def analyze_run(run_dir):
    world = run_dir / 'world'
    summary = json.loads((world / 'summary.json').read_text())
    goal = summary['goals'][0]
    t0 = float(goal['wall_seconds'])
    rows = idm.load_trajectory(world / 'trajectory.csv', t0)
    path = json.loads((world / 'goal_001_path.json').read_text())
    dense = idm.densify(path)
    metrics = json.loads((run_dir / 'metrics.json').read_text())
    out = []
    for event in metrics.get('recovery_events', []):
        end = event.get('end')
        if end is None:
            continue
        near = min(rows, key=lambda row: abs(row['t'] - end))
        ok, herr = idm.heading_ok(near, dense)
        first_move = None
        first_aligned = None
        max_herr = 0.0
        for row in rows:
            if row['t'] < end - 1e-9:
                continue
            _, h = idm.heading_ok(row, dense)
            if first_move is None and row['v'] >= 0.05:
                first_move = row['t'] - end
            if abs(h) > max_herr and row['t'] <= end + 30.0:
                max_herr = abs(h)
            if (first_aligned is None and row['v'] >= 0.05 and
                    abs(h) <= math.radians(10.0)):
                first_aligned = row['t'] - end
                break
        out.append(dict(
            name=run_dir.name,
            clear_t=end,
            v_at_clear=near['v'],
            stopped_at_clear=bool(abs(near['v']) < 0.01),
            heading_error_at_clear_deg=math.degrees(herr),
            max_heading_error_after_clear_deg=math.degrees(max_herr),
            first_move_after_clear_s=first_move,
            first_aligned_after_clear_s=first_aligned,
            recovery_s=event.get('recovery_s'),
            had_stop=event.get('had_stop'),
            open_at_end=event.get('open_at_end')))
    return out


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--batch-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, default=None)
    args = parser.parse_args()
    root = args.batch_root.resolve()
    out = (args.output or root / 'analysis_final').resolve()
    out.mkdir(parents=True, exist_ok=True)
    names = []
    for batch in ('v4_final_full', 'v4_pass_s1s2', 'supp_pass_m010'):
        runs = root / batch / 'runs'
        if not runs.is_dir():
            continue
        for run_dir in sorted(runs.iterdir()):
            metrics = run_dir / 'metrics.json'
            if not metrics.is_file():
                continue
            data = json.loads(metrics.read_text())
            kind = data.get('kind')
            if kind in ('mixed_opposing', 'reversal') or (
                    data.get('recovery_max_s') is not None and
                    data['recovery_max_s'] > 1.5):
                names.append((batch, run_dir, kind))
    rows = []
    for batch, run_dir, kind in names:
        try:
            for item in analyze_run(run_dir):
                item.update(batch=batch, kind=kind)
                rows.append(item)
        except Exception as exc:  # keep failures as evidence
            rows.append(dict(batch=batch, name=run_dir.name, kind=kind,
                             error='%s: %s' % (type(exc).__name__, exc)))
    (out / 'slow_recovery.json').write_text(
        json.dumps(rows, indent=2, ensure_ascii=False) + '\n')
    if rows:
        keys = list(rows[0].keys())
        with (out / 'slow_recovery.csv').open('w', newline='') as stream:
            writer = csv.DictWriter(stream, fieldnames=keys, extrasaction='ignore')
            writer.writeheader()
            writer.writerows(rows)
    print('WROTE', out, 'rows', len(rows))


if __name__ == '__main__':
    main()
