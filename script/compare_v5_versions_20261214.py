#!/usr/bin/env python3
"""Paired comparison of V5 (A), V5S original 1.5m check and V5S tuned final."""
import argparse
import csv
import json
from pathlib import Path


def load(path):
    if not path.is_file():
        return {}
    data = json.loads(path.read_text())
    return {row['name']: row for row in data if 'name' in row}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--batch-root', type=Path, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    root = args.batch_root.resolve()
    batches = dict(
        v5_a=root / 'v5_formal_main_stop',
        v5s_orig=root / 'v5s_formal_18',
        v5s_final=root / 'v5s_final_18',
        v5_pilot=root / 'v5_pilot_s07',
        v5_stop_pilot=root / 'v5_pilot_stop_s07')
    data = {}
    for label, path in batches.items():
        speed = load(path / 'analysis_speed.json')
        v5 = load(path / 'analysis_v5.json')
        data[label] = dict(speed=speed, v5=v5)
    rows = []
    names = sorted(set(data['v5_a']['v5']) & set(data['v5s_final']['v5']))
    for name in names:
        a_v5 = data['v5_a']['v5'].get(name, {})
        b_v5 = data['v5s_final']['v5'].get(name, {})
        a_sp = data['v5_a']['speed'].get(name, {})
        b_sp = data['v5s_final']['speed'].get(name, {})
        a_open = a_sp.get('opening_s', {})
        b_open = b_sp.get('opening_s', {})
        rows.append(dict(
            name=name,
            a_success=a_v5.get('success'), b_success=b_v5.get('success'),
            a_min_clearance=a_v5.get('min_clearance_m'),
            b_min_clearance=b_v5.get('min_clearance_m'),
            a_simultaneous=a_v5.get('simultaneous_pass'),
            b_simultaneous=b_v5.get('simultaneous_pass'),
            a_vehicle_y=a_v5.get('vehicle_opening_y_extreme'),
            b_vehicle_y=b_v5.get('vehicle_opening_y_extreme'),
            a_ped_y=a_v5.get('ped_y_at_opening'),
            b_ped_y=b_v5.get('ped_y_at_opening'),
            a_open_min_applied=a_open.get('min_applied'),
            b_open_min_applied=b_open.get('min_applied'),
            a_open_mean_applied=a_open.get('mean_applied'),
            b_open_mean_applied=b_open.get('mean_applied'),
            a_open_below_010=a_open.get('below_applied_s'),
            b_open_below_010=b_open.get('below_applied_s'),
            a_opening_s=((a_sp.get('opening_t1') or 0) -
                         (a_sp.get('opening_t0') or 0)) if a_sp else None,
            b_opening_s=((b_sp.get('opening_t1') or 0) -
                         (b_sp.get('opening_t0') or 0)) if b_sp else None))
    tuning_rows = []
    for name in sorted(set(data['v5s_orig']['speed']) &
                       set(data['v5s_final']['speed'])):
        a = data['v5s_orig']['speed'].get(name, {})
        b = data['v5s_final']['speed'].get(name, {})
        a_open = a.get('opening_s', {})
        b_open = b.get('opening_s', {})
        tuning_rows.append(dict(
            name=name,
            orig_open_min=a_open.get('min_applied'),
            final_open_min=b_open.get('min_applied'),
            orig_open_mean=a_open.get('mean_applied'),
            final_open_mean=b_open.get('mean_applied'),
            orig_below=a_open.get('below_applied_s'),
            final_below=b_open.get('below_applied_s')))
    stop_pair = []
    if 'V5_stop_gap1500_s07' in data['v5_stop_pilot']['v5'] and \
            'V5_stop_gap1500_s07' in data['v5s_final']['v5']:
        stop_pair.append(dict(
            name='V5_stop_gap1500_s07',
            a_stop_s=data['v5_stop_pilot']['v5']['V5_stop_gap1500_s07'].get(
                'vehicle_pre_stop_s'),
            b_stop_s=data['v5s_final']['v5']['V5_stop_gap1500_s07'].get(
                'vehicle_pre_stop_s'),
            a_resume_s=data['v5_stop_pilot']['v5']['V5_stop_gap1500_s07'].get(
                'vehicle_resume_after_stop_s'),
            b_resume_s=data['v5s_final']['v5']['V5_stop_gap1500_s07'].get(
                'vehicle_resume_after_stop_s')))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(json.dumps(dict(
        paired=rows, tuning=tuning_rows, stop_pair=stop_pair),
        indent=2, ensure_ascii=False) + '\n')
    for suffix, items in (('paired', rows), ('tuning', tuning_rows),
                          ('stop_pair', stop_pair)):
        if items:
            keys = list(items[0].keys())
            with (args.output.parent / ('v5_compare_%s.csv' % suffix)).open(
                    'w', newline='') as stream:
                writer = csv.DictWriter(stream, fieldnames=keys)
                writer.writeheader()
                writer.writerows(items)
    print('WROTE', args.output, 'paired', len(rows), 'tuning', len(tuning_rows))


if __name__ == '__main__':
    main()
