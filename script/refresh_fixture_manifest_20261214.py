#!/usr/bin/env python3
"""Refresh manifest paths/hashes after fixture copy/wait-relaxation edits."""
import argparse
import hashlib
import json
from pathlib import Path

import yaml


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('directories', type=Path, nargs='+')
    args = parser.parse_args()
    for directory in args.directories:
        root = directory.resolve()
        manifest_path = root / 'manifest.json'
        manifest = json.loads(manifest_path.read_text())
        updated = 0
        for case in manifest:
            scenario_path = root / ('scenario_%s.yaml' % case['name'])
            scenario = yaml.safe_load(scenario_path.read_text())
            map_path = root / scenario['map_file']
            if not map_path.is_file():
                raise FileNotFoundError(map_path)
            new = dict(case)
            new['scenario'] = str(scenario_path)
            new['map'] = str(map_path)
            new['scenario_sha256'] = hashlib.sha256(
                scenario_path.read_bytes()).hexdigest()
            new['map_sha256'] = hashlib.sha256(map_path.read_bytes()).hexdigest()
            if new != case:
                updated += 1
            case.clear()
            case.update(new)
        manifest_path.write_text(json.dumps(manifest, indent=2,
                                            ensure_ascii=False) + '\n')
        print(root, 'cases', len(manifest), 'updated', updated)


if __name__ == '__main__':
    main()
