#!/usr/bin/env python3
"""Set require_wait_seconds=0 for every non-D fixture copy.

The user's hard wait requirement applies to the D stay/release specialisation
only.  B_gate, B_blocked and C_triple_stay may legally pass without stopping;
their waiting time is still measured and reported.  D keeps its 2 s minimum.
"""
import json
from pathlib import Path
import sys

import yaml

KINDS = {'gate', 'blocked', 'triple_stay'}


def main():
    for directory in sys.argv[1:]:
        root = Path(directory)
        changed = []
        for path in sorted(root.glob('scenario_*.yaml')):
            data = yaml.safe_load(path.read_text())
            meta = data.get('test_metadata', {})
            validation = data.get('validation', {})
            if meta.get('kind') in KINDS and validation.get('require_wait_seconds'):
                changed.append((path.name, validation['require_wait_seconds']))
                validation['require_wait_seconds'] = 0.0
                path.write_text(yaml.safe_dump(data, sort_keys=False,
                                               default_flow_style=False))
        print(directory, 'relaxed', len(changed))
        for name, before in changed:
            print('  %s %.1f -> 0.0' % (name, before))


if __name__ == '__main__':
    main()
