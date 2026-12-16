#!/usr/bin/env python3
"""Copy a fixture directory and relax require_wait for B_blocked only.

The user's acceptance definition for B_blocked is arrival within 135 s without
collision; a valid detour without stopping is allowed.  Explicit waiting is a
hard requirement only for the D stay/release specialisation.  The wait time is
still measured and reported for every run.  Geometry, seeds and timing are
copied byte-identically from the source fixtures.
"""
import argparse
import json
from pathlib import Path
import shutil
import sys

import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('source', type=Path)
    parser.add_argument('dest', type=Path)
    args = parser.parse_args()
    src = args.source.resolve()
    dst = args.dest.resolve()
    if dst.exists():
        sys.exit('destination already exists: %s' % dst)
    shutil.copytree(src, dst)
    manifest_path = dst / 'manifest.json'
    manifest = json.loads(manifest_path.read_text())
    old_prefix = str(src) + '/'
    new_prefix = str(dst) + '/'
    changed = []
    for case in manifest:
        scenario = case.get('scenario')
        if scenario and scenario.startswith(old_prefix):
            case['scenario'] = new_prefix + scenario[len(old_prefix):]
    manifest_path.write_text(json.dumps(manifest, indent=2, ensure_ascii=False) + '\n')
    for path in sorted(dst.glob('scenario_*.yaml')):
        data = yaml.safe_load(path.read_text())
        meta = data.get('test_metadata', {})
        validation = data.get('validation', {})
        if meta.get('kind') == 'blocked' and 'require_wait_seconds' in validation:
            before = validation['require_wait_seconds']
            validation['require_wait_seconds'] = 0.0
            path.write_text(yaml.safe_dump(data, sort_keys=False,
                                           default_flow_style=False))
            changed.append((path.name, before))
    summary = dst / 'wait_relaxation.json'
    summary.write_text(json.dumps(dict(source=str(src), dest=str(dst),
                                       relaxed=changed), indent=2) + '\n')
    print('copied %d cases, relaxed %d B_blocked fixtures' %
          (len(manifest), len(changed)))
    for name, before in changed:
        print('  %s %.3f -> 0.0' % (name, before))


if __name__ == '__main__':
    main()
