#!/usr/bin/env python3
"""Export measured FW-mini traces and solved horizon states to one offline file."""
import argparse
import csv
import json
from pathlib import Path
import yaml


def pack(folder, stats):
    case = folder / f"{stats['case']}_{stats['seed']}"
    scene = json.loads((case / 'scene.json').read_text())
    cfg = yaml.safe_load((case / 'planner.yaml').read_text())
    samples = json.loads((case / 'frames.json').read_text())
    with (case / 'trace.csv').open() as f:
        rows = list(csv.DictReader(f))
    if len(rows) != len(samples) or not rows:
        raise ValueError(f'Incomplete telemetry in {case}')
    frames = []
    for row, sample in zip(rows, samples):
        def rounded(points):
            return [[round(t, 4) for t in p] for p in points]
        values = [round(float(row[k]), 5) for k in
                  ('t', 'x', 'y', 'yaw', 'v', 'w', 'gap', 'hard', 'qp_fail', 'tracks')]
        # The planner receives the full scan. Decimate only the replay layer.
        frames.append(values + [rounded(sample['plan']), rounded(sample['returns'][::2]),
                                rounded(sample['actors'])])
    return dict(stats=stats, path=scene['path'], walls=scene['walls'], fixed=scene['static'],
                body=[cfg['robot']['length'], cfg['robot']['width']],
                dt=cfg.get('control_period', cfg['step_time']), steps=cfg['receding'],
                step=cfg['step_time'], frames=frames)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('folders', type=Path, nargs='+')
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    runs = [pack(folder, stats) for folder in args.folders
            for stats in json.loads((folder/'audit.json').read_text())]
    if not runs:
        raise ValueError('No runs')
    html = Path(__file__).with_name('core_demo.html').read_text()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(html.replace('__DATA__', json.dumps(
        runs, separators=(',', ':'), allow_nan=False).replace('<', r'\u003c')))


if __name__ == '__main__':
    main()
