#!/usr/bin/env python3
"""Export replay.html for completed B_opposing runs using the normal exporter."""
import argparse
import subprocess
import sys
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--batch', action='append', required=True,
                        help='LABEL=DIR where DIR contains runs/B_opposing_*')
    parser.add_argument('--tool', type=Path,
                        default=Path('neupan_cpp_ros1/tools/export_dynamic_replay.py'))
    args = parser.parse_args()
    total = 0
    failures = 0
    for spec in args.batch:
        label, sep, d = spec.partition('=')
        if not sep:
            raise SystemExit('bad --batch: %s' % spec)
        batch = Path(d)
        runs = batch / 'runs'
        log_path = batch / 'opposing_replay_export.log'
        log = []
        for run in sorted(p for p in runs.glob('B_opposing_*') if p.is_dir()):
            if not (run / 'verification.json').is_file():
                log.append('SKIP missing verification %s' % run)
                continue
            proc = subprocess.run(
                [sys.executable, '-I', str(args.tool), str(run),
                 '--output', str(run / 'replay.html')],
                stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
            if proc.returncode == 0:
                total += 1
                log.append('OK %s' % run)
            else:
                failures += 1
                log.append('FAIL %s rc=%d\n%s' % (run, proc.returncode, proc.stdout))
        log_path.write_text('\n'.join(log) + '\n')
        print('EXPORTED', label, len(log), 'log', log_path)
    print('replays=%d failures=%d' % (total, failures))
    return 1 if failures else 0


if __name__ == '__main__':
    raise SystemExit(main())
