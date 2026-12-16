#!/usr/bin/env python3
"""Collect exported opposing replay.html files into the offline delivery tree."""
import argparse
import tarfile
from pathlib import Path


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--archive', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    count = 0
    with tarfile.open(args.archive, 'r:gz') as tf:
        for member in tf.getmembers():
            parts = Path(member.name).parts
            if not member.isfile() or parts[-1] != 'replay.html':
                continue
            # results_20261214/opp_a/runs/<case>/replay.html
            if len(parts) != 5 or parts[0] != 'results_20261214':
                continue
            batch, case = parts[1], parts[3]
            version_map = {'opp_a': 'A', 'opp_b': 'B', 'opp_c': 'C',
                           'opp_d': 'D', 'opp_e': 'E', 'opp_f': 'F'}
            if batch not in version_map:
                continue
            version = version_map[batch]
            data = tf.extractfile(member).read()
            text = data.decode('utf-8')
            if 'replay-ended' not in text or '#autoplay' not in text:
                raise SystemExit('missing replay markers in %s' % member.name)
            dst = args.output / 'replays' / version / case / 'replay.html'
            dst.parent.mkdir(parents=True, exist_ok=True)
            dst.write_bytes(data)
            count += 1
    print('COLLECTED replays=%d' % count)


if __name__ == '__main__':
    main()
