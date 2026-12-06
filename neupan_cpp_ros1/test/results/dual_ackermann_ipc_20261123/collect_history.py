"""Read historical IPC traces; write statistics only in the new result folder."""
import csv
import hashlib
import json
from pathlib import Path

import numpy as np
import yaml

HOME_DIR = Path.home()
BASE = HOME_DIR/'neupan_sim_results'
OUT = BASE/'dual_ackermann_ipc_20261123'


def yes(value):
    return str(value).lower() in ('true', '1', '1.0')


def stats(values):
    return dict(samples=len(values), average_ms=float(np.mean(values)),
                p95_ms=float(np.percentile(values, 95)), max_ms=max(values)) if values else None


def main():
    sources = dict(omni_v2_core='light_turn_v2_core_20261028_131807/core',
                   omni_large_core='omni_turns_ipc/stress_core',
                   diff_corridor='balanced_corridor',
                   omni_v2_rviz='light_turn_v2_rviz_20261028_131155')
    reports = {}
    raw = []
    for name, relative in sources.items():
        folder = BASE/relative
        summary = json.loads((folder/'summary.json').read_text())
        cfg = yaml.safe_load((folder/'planner.yaml').read_text())
        if isinstance(summary, list):
            wanted = [r['case'] for r in summary if not r.get('geometric_no_path')]
        else:
            wanted = ['trajectory']
        per_case = {}
        hashes = {}
        for case in wanted:
            path = folder/(case+'.csv')
            hashes[path.name] = hashlib.sha256(path.read_bytes()).hexdigest()
            values = []
            previous = None
            for row in csv.DictReader(path.open()):
                if name == 'omni_v2_rviz':
                    signature = tuple(row.get(k, '') for k in
                        ('solved', 'solver_status', 'planner_ms', 'control_speed', 'control_direction'))
                    duplicate = signature == previous
                    previous = signature
                    if duplicate or not yes(row.get('active')) or not yes(row.get('acknowledged')) or yes(row.get('arrived')):
                        continue
                value = row.get('solve_ms', row.get('planner_ms', ''))
                if not value or not yes(row.get('solved')) or yes(row.get('arrived', row.get('arrive'))):
                    continue
                value = float(value)
                if value <= 0:
                    continue
                values.append(value)
                raw.append(dict(source=name, case=case, planner_ms=value))
            per_case[case] = stats(values)
        all_ms = [r['planner_ms'] for r in raw if r['source'] == name]
        reports[name] = dict(directory=str(folder), statistics=stats(all_ms), per_case=per_case,
            source_csv_sha256=hashes, profile_sha256=hashlib.sha256((folder/'planner.yaml').read_bytes()).hexdigest(),
            budget=dict(T=cfg['receding'], dt=cfg['step_time'], PAN=cfg['pan']['iter_num'],
                        DUNE=cfg['pan']['dune_max_num'], NRMP=cfg['pan']['nrmp_max_num']),
            interpretation='Adjacent-diagnostic-value deduplication estimate' if name.endswith('rviz') else 'One native forward call per CSV row')
    (OUT/'historical_statistics.json').write_text(json.dumps(reports, indent=2)+'\n')
    with (OUT/'historical_timings.csv').open('w') as stream:
        writer = csv.DictWriter(stream, fieldnames=['source', 'case', 'planner_ms'])
        writer.writeheader()
        writer.writerows(raw)
    for name, report in reports.items():
        print(name, report['statistics'])


if __name__ == '__main__':
    main()
