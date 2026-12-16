#!/usr/bin/env python3
"""Export V7 pilot replay.html files with the normal exporter and stage them."""
import argparse
import shutil
import subprocess
import sys
from pathlib import Path


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--batch', action='append', required=True,
                    help='LABEL=DIR where DIR has runs/*/verification.json')
    ap.add_argument('--stage', type=Path, required=True)
    ap.add_argument('--tool', type=Path,
                    default=Path('neupan_cpp_ros1/tools/export_dynamic_replay.py'))
    args = ap.parse_args()
    total = 0
    failures = 0
    for spec in args.batch:
        label, _, d = spec.partition('=')
        batch = Path(d)
        for run in sorted(batch.glob('runs/*')):
            if not (run / 'verification.json').is_file():
                continue
            out = run / 'replay.html'
            p = subprocess.run([sys.executable, '-I', str(args.tool), str(run),
                                '--output', str(out)],
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                               text=True)
            log = batch / 'replay_export.log'
            with log.open('a') as f:
                f.write(('OK %s\n' % run) if p.returncode == 0
                        else ('FAIL %s rc=%d\n%s\n' % (run, p.returncode, p.stdout)))
            if p.returncode != 0:
                failures += 1
                continue
            data = out.read_text()
            if 'replay-ended' not in data or '#autoplay' not in data:
                raise SystemExit('missing replay markers in %s' % out)
            dst = args.stage / label / run.name / 'replay.html'
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(out, dst)
            total += 1
    print('EXPORTED', total, 'failures', failures)
    return 1 if failures else 0


if __name__ == '__main__':
    raise SystemExit(main())
