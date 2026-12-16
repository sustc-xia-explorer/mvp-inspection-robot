#!/usr/bin/env python3
"""Flatten V7E exported replay.html files into an output replays/<case>/ tree."""
import argparse
import shutil
from pathlib import Path


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--staging', type=Path, required=True)
    ap.add_argument('--output', type=Path, required=True)
    args = ap.parse_args()
    count = 0
    names = set()
    for batch in ('v7e_block', 'v7e_rest'):
        base = args.staging / batch
        if not base.is_dir():
            continue
        for p in sorted(base.glob('*/replay.html')):
            text = p.read_text()
            if 'replay-ended' not in text or '#autoplay' not in text:
                raise SystemExit('missing marker %s' % p)
            dst = args.output / p.parent.name / 'replay.html'
            dst.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(p, dst)
            names.add(p.parent.name)
            count += 1
    print('COLLECTED', count, 'unique', len(names))


if __name__ == '__main__':
    main()
