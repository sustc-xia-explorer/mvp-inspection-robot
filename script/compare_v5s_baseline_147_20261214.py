#!/usr/bin/env python3
"""Per-scene baseline comparison for all 147 V5S cases: V3, V4 PASSING, V5S mc012.

V3 rows come from v3_acd_p12 + v3_b_p12; V4 rows from v4_final_full in the old
rows_all.csv; V5S rows from v5s_147_cases.csv.  Matching is by scenario name.
V3 uses phase p12 (nominal 0.12 m/s) while V4/V5S use p15 (nominal 0.15 m/s);
identical layout/seed but different timing phase, so differences are not
single-parameter attribution.  V3/V4 recovery_max is the had_stop definition;
V5S is shown both in that same definition and in the primary all-clear-event
definition.  The 18 V5-only scenes have no old version and are left blank.
"""
import argparse
import csv
from pathlib import Path

VERSIONS = [
    ('V3', 'V3 (0.12 m/s, p12)', ('v3_acd_p12', 'v3_b_p12')),
    ('V4', 'V4 PASSING (0.15 m/s, p15)', ('v4_final_full',)),
]
V5 = ('V5S', 'V5S mc012 (0.15 m/s, p15)')
FIELDS = [
    ('success', 'success'),
    ('min_clearance_m', 'min_clearance_m'),
    ('stop_count', 'stop_count'),
    ('wait_total_s', 'wait_total_s'),
    ('wait_max_s', 'wait_max_s'),
    ('recovery_max_s', 'recovery_max_hadstop_s'),
    ('arrival_time_s', 'arrival_time_s'),
]


def num(value):
    if value in (None, ''):
        return ''
    try:
        number = float(value)
        if number == int(number):
            return str(int(number))
        return ('%.4f' % number).rstrip('0').rstrip('.')
    except (TypeError, ValueError):
        return str(value)


def fmt(value, digits=3):
    if value in (None, ''):
        return ''
    try:
        return ('%.' + str(digits) + 'f') % float(value)
    except (TypeError, ValueError):
        return str(value)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--old-rows', type=Path, default=Path(
        'docs/validation/old_20261214/analysis/rows_all.csv'))
    parser.add_argument('--v5s-cases', type=Path, default=Path(
        'docs/validation/v5s_full_147_analysis/v5s_147_cases.csv'))
    parser.add_argument('--output-dir', type=Path, default=Path(
        'docs/validation/v5s_full_147_analysis'))
    args = parser.parse_args()
    old = {}
    with args.old_rows.open() as stream:
        for row in csv.DictReader(stream):
            matrix = row.get('matrix')
            batch = row.get('batch')
            name = row.get('name')
            if matrix == 'V3' and batch in ('v3_acd_p12', 'v3_b_p12'):
                old[('V3', name)] = row
            elif matrix == 'V4' and batch == 'v4_final_full':
                old[('V4', name)] = row
    with args.v5s_cases.open() as stream:
        v5s = list(csv.DictReader(stream))
    v5s.sort(key=lambda r: (r.get('group', ''), r.get('kind', ''),
                            r.get('name', '')))
    headers = ['场景名', '组', '场景类型', 'seed', '净宽_m',
               '动态标称速度_mps']
    for key, label, _ in VERSIONS:
        for _, col_label in FIELDS:
            headers.append('%s %s' % (label, col_label))
    for _, col_label in FIELDS:
        headers.append('%s %s' % (V5[1], col_label))
    headers += ['%s recovery_max_primary_all_s' % V5[1],
                '%s recovery_p90_primary_all_s' % V5[1],
                '备注']
    out_rows = []
    missing_old = []
    for row in v5s:
        name = row['name']
        out = dict(zip(headers[:6], [
            name, row.get('group', ''), row.get('kind', ''),
            row.get('seed', ''), row.get('gap_m', ''),
            row.get('speed_label_mps', '')]))
        any_old = False
        for key, label, batches in VERSIONS:
            source = old.get((key, name))
            if source is not None:
                any_old = True
            for field, col_label in FIELDS:
                out['%s %s' % (label, col_label)] = (
                    '' if source is None else num(source.get(field)))
        for field, col_label in FIELDS:
            out['%s %s' % (V5[1], col_label)] = num(row.get(field))
        out['%s recovery_max_primary_all_s' % V5[1]] = num(
            row.get('recovery_max_all_s'))
        out['%s recovery_p90_primary_all_s' % V5[1]] = num(
            row.get('recovery_p90_all_s'))
        if not any_old:
            out['备注'] = 'V5 新增场景，无 V3/V4 旧版数据（留空）'
            missing_old.append(name)
        elif row.get('group') == 'C' and row.get('kind') == 'mixed_opposing':
            out['备注'] = 'V5S 无该例（旧版含 3 个已排除 0.8m 压力例）'
        else:
            out['备注'] = ''
        out_rows.append(out)
    args.output_dir.mkdir(parents=True, exist_ok=True)
    csv_path = args.output_dir / 'baseline_compare_147.csv'
    with csv_path.open('w', newline='', encoding='utf-8-sig') as stream:
        writer = csv.DictWriter(stream, fieldnames=headers)
        writer.writeheader()
        writer.writerows(out_rows)
    md_path = args.output_dir / 'baseline_compare_147.md'
    lines = [
        '# V5S 全 147 例逐场基线与调后对照（V3 / V4 PASSING / V5S mc012）', '',
        '- 数据来源：V3 = `docs/validation/old_20261214/analysis/rows_all.csv` 中 '
        '`v3_acd_p12` + `v3_b_p12`；V4 = 同文件 `v4_final_full`；V5S = '
        '`docs/validation/v5s_full_147_analysis/v5s_147_cases.csv`。按场景名逐一配对，'
        '覆盖本轮 147 例；18 个 V5 新增场景无旧版数据，对应单元格留空。',
        '- **相位说明**：V3 为 p12 相位（标称 0.12 m/s），V4 与 V5S 为 p15 相位'
        '（标称 0.15 m/s）；三者场景几何/seed 相同但动态障碍相遇时间表不同'
        '（A 静态相同）。因此本表是跨相位对照，**不做单参数归因**（速度、算法、'
        '动态相位变化共同影响）。',
        '- **成功口径**：均为 135 s 内 `/neupan_arrive=true` 且无碰撞；等待、恢复、'
        '超时/旧 10 cm 等单列。',
        '- **等待口径**：停车且存在等待上下文（真值路径占用/控制器等待/声明区间）的'
        '累计与最长时长；三版本采用同一修正后统计。',
        '- **恢复口径**：V3/V4 原始数据仅有 `had_stop=true` 口径的恢复最大时间，'
        '表中 `recovery_max_hadstop_s` 为三版本同口径比较；V5S 另列'
        '`recovery_max_primary_all_s` 与 `recovery_p90_primary_all_s`，为全部原路线'
        '清空已恢复事件（含无事前停车，未清空/未恢复单列）的主口径。',
        '- V3/V4 的旧数据保存在 IPC `formal_matrix_20261214_112724` 与本地 '
        '`docs/validation/old_20261214/`；V5S 为 build_v5s + mc012 + p15_v5。', '',
        '| ' + ' | '.join(headers) + ' |',
        '|' + '---|' * len(headers)]
    for out in out_rows:
        lines.append('| ' + ' | '.join(str(out.get(h, '')) for h in headers) + ' |')
    md_path.write_text('\n'.join(lines) + '\n')
    print('WROTE', csv_path, 'and', md_path, 'rows', len(out_rows),
          'v3_matched', sum(1 for r in out_rows if r.get('V3 (0.12 m/s, p12) success')),
          'v4_matched', sum(1 for r in out_rows if r.get('V4 PASSING (0.15 m/s, p15) success')),
          'v5_only', len(missing_old))


if __name__ == '__main__':
    main()
