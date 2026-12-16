#!/usr/bin/env python3
"""V7E 150-case serial matrix runner (BLOCK 3 + p15_v5 129 + V5 18).

Supports full 150 in one output path, --names subsets, --exclude-names,
priority group ordering, SHA-aware resume (skip only completed results whose
node_sha256/profile_sha256 match this V7E build/config), STOP/collision abort,
and --dry-run without creating output or running any simulation.
"""
import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

NODE_SHA = '251d392965d63013b9e649c546a499218c2ef7d3c89c7c3557c72cab04ebc7c3'
CFG_SHA = 'b1567135a316afddb55650a9b84fe66194bcc2065cd36387a086c2209dfe9211'
EXCLUDED_MIXED_OPPOSING = {
    'C_mixed_opposing_gap800_v040_s07',
    'C_mixed_opposing_gap800_v040_s19',
    'C_mixed_opposing_gap800_v040_s42',
}
GROUP_ORDER = [
    'block_hold', 'a_static', 'b_opposing', 'b_crossing', 'd_stay',
    'b_reversal', 'b_gate', 'b_blocked', 'b_occlusion', 'b_square',
    'c_mixed_cross', 'c_triple_stay', 'v5_pass_yield', 'v5_stop_yield',
    'v5_static',
]


def atomic(path, data):
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(json.dumps(data, indent=2, ensure_ascii=False) + '\n')
    tmp.replace(path)


def group_name(case):
    g = str(case.get('group', '')).lower()
    k = str(case.get('kind', '')).lower()
    if k == 'block_hold':
        return 'block_hold'
    if k == 'stay_release':
        return 'd_stay'
    if k == 'triple_stay':
        return 'c_triple_stay'
    if k == 'mixed_cross':
        return 'c_mixed_cross'
    if g == 'a' and k == 'static':
        return 'a_static'
    if g == 'v5':
        return 'v5_' + k.replace('v5_', '') if not k.startswith('v5_') else k
    return (g + '_' + k)


def load_cases(root):
    specs = [
        ('results_20261214/fixtures_block_hold_20261214', True),
        ('results_20261214/fixtures_p15_v5', False),
        ('results_20261214/fixtures_v5_20261214', True),
    ]
    cases = []
    for rel, include_all in specs:
        manifest_path = root / rel / 'manifest.json'
        manifest = json.loads(manifest_path.read_text())
        for c in manifest:
            if c['name'] in EXCLUDED_MIXED_OPPOSING:
                continue
            if rel.endswith('fixtures_p15_v5') and c.get('kind') == 'mixed_opposing':
                # explicitly exclude the three 0.8 m extreme cases
                continue
            cc = dict(c)
            cc['_fixtures_rel'] = rel
            cc['_group'] = group_name(cc)
            cases.append(cc)
    # Priority group order, preserve manifest order inside each group
    out = []
    for g in GROUP_ORDER:
        out += [c for c in cases if c['_group'] == g]
    # any unexpected group appended at end
    out += [c for c in cases if c['_group'] not in GROUP_ORDER]
    return out


def collision_of(run_dir):
    for fn in ('metrics.json', 'verification.json'):
        p = run_dir / fn
        if not p.is_file():
            continue
        try:
            d = json.loads(p.read_text())
        except Exception:
            continue
        if isinstance(d.get('world'), dict):
            c = d['world'].get('collision_count', 0)
            if c and c > 0:
                return (fn, c)
        c = d.get('collision_count')
        if c and c > 0:
            return (fn, c)
        if d.get('collision') is True:
            return (fn, True)
    return None


def existing_status(run_dir):
    vp = run_dir / 'verification.json'
    if not vp.is_file():
        return 'absent'
    try:
        v = json.loads(vp.read_text())
    except Exception:
        return 'invalid'
    if v.get('node_sha256') != NODE_SHA or v.get('profile_sha256') != CFG_SHA:
        return 'sha_mismatch'
    if 'world' not in v or v.get('passed') is None:
        return 'incomplete'
    col = collision_of(run_dir)
    if col:
        return 'collision'
    return 'ok'


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--config', type=Path, default=Path(
        'neupan_cpp_ros1/config/profiles/ros1/fw_mini_dual_ackermann_indoor_dynamic_v7.yaml'))
    ap.add_argument('--seconds', type=float, default=135.0)
    ap.add_argument('--case-timeout', type=float, default=220.0)
    ap.add_argument('--names', default='')
    ap.add_argument('--exclude-names', default='')
    ap.add_argument('--groups', default='')
    ap.add_argument('--kinds', default='')
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--resume', action='store_true')
    ap.add_argument('--wait-for-status', type=Path, default=None)
    args = ap.parse_args()
    root = Path(__file__).resolve().parents[1]
    package = root / 'neupan_cpp_ros1'
    config = args.config if args.config.is_absolute() else root / args.config
    if not config.is_file():
        raise SystemExit('missing config %s' % config)
    if hashlib_sha256(config) != CFG_SHA:
        raise SystemExit('config SHA mismatch: %s' % hashlib_sha256(config))
    all_cases = load_cases(root)
    names = [c['name'] for c in all_cases]
    if len(all_cases) != 150 or len(set(names)) != 150:
        raise SystemExit('full selection must be 150 unique names, got %d/%d' % (
            len(all_cases), len(set(names))))
    selected = list(all_cases)
    names_filter = {x.strip() for x in args.names.split(',') if x.strip()}
    exclude = {x.strip() for x in args.exclude_names.split(',') if x.strip()}
    if names_filter:
        unknown = names_filter - set(names)
        if unknown:
            raise SystemExit('unknown --names: %s' % sorted(unknown))
        selected = [c for c in selected if c['name'] in names_filter]
    if exclude:
        selected = [c for c in selected if c['name'] not in exclude]
    groups_filter = {x.strip() for x in args.groups.split(',') if x.strip()}
    if groups_filter:
        selected = [c for c in selected if c['_group'] in groups_filter]
    kinds_filter = {x.strip() for x in args.kinds.split(',') if x.strip()}
    if kinds_filter:
        selected = [c for c in selected if c.get('kind') in kinds_filter]
    if not selected:
        raise SystemExit('no cases selected')
    grouped = {}
    for g in GROUP_ORDER + sorted({c['_group'] for c in selected} - set(GROUP_ORDER)):
        gs = [c for c in selected if c['_group'] == g]
        if gs:
            grouped[g] = gs
    if args.dry_run:
        for g, gs in grouped.items():
            print('## %s %d (%s)' % (g, len(gs), gs[0]['_fixtures_rel']))
            for c in gs:
                print(c['name'])
        print('TOTAL_SELECTED', len(selected), 'unique', len({c['name'] for c in selected}),
              'groups', len(grouped))
        return 0
    out = args.output.resolve()
    if out.exists() and any(out.iterdir()) and not args.resume:
        raise SystemExit('output directory is not empty; use a new directory or --resume: %s' % out)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'logs').mkdir(exist_ok=True)
    status_path = out / 'matrix_status.json'
    group_path = out / 'groups_status.json'
    lock = root / 'exclusive.lock'
    stop = root / 'STOP_SIMULATION'
    validator = package / 'test/validate_indoor_dynamic_ros.py'
    status = dict(started=time.strftime('%Y-%m-%dT%H:%M:%S'), node_sha256=NODE_SHA,
                  profile_sha256=CFG_SHA, config=str(config),
                  output=str(out), seconds=args.seconds, bag=True, jobs=1,
                  cases=[], current=None)
    atomic(status_path, status)
    groups_state = []
    for g, gs_cases in grouped.items():
        groups_state.append(dict(name=g, count=len(gs_cases), completed=0, failed=0,
                                 skipped_existing=0, status='pending', cases=[],
                                 fixtures=gs_cases[0]['_fixtures_rel']))
    atomic(group_path, dict(groups=groups_state))
    (out / 'cases_plan.json').write_text(json.dumps(
        [dict(group=g, names=[c['name'] for c in gs_cases]) for g, gs_cases in grouped.items()],
        indent=2, ensure_ascii=False) + '\n')
    print('activate=build_v7e/activate.bash node_sha256=%s config_sha256=%s output=%s cases=%d' % (
        NODE_SHA, CFG_SHA, out, len(selected)), flush=True)
    # Wait for prior queue (BLOCK) to finish cleanly before starting.
    if args.wait_for_status is not None:
        wp = args.wait_for_status if args.wait_for_status.is_absolute() else root / args.wait_for_status
        print('WAIT_STATUS', wp, flush=True)
        while True:
            if stop.exists():
                print('ABORT STOP_SIMULATION present while waiting', flush=True)
                status['aborted'] = 'STOP_SIMULATION while waiting'
                atomic(status_path, status)
                return 3
            guard = subprocess.run([sys.executable, '-I', str(root / 'ipc_guard.py'), '--check'],
                                   capture_output=True, text=True)
            ready = wp.is_file() and '"finished"' in wp.read_text()
            if ready and guard.stdout.strip() == '{}':
                break
            time.sleep(5)
        b_runs = wp.parent / 'runs'
        if b_runs.is_dir():
            for rd in sorted(p for p in b_runs.iterdir() if p.is_dir()):
                col = collision_of(rd)
                if col:
                    print('ABORT collision in prior queue %s: %s' % (rd.name, col), flush=True)
                    status['aborted'] = 'collision in prior queue %s' % rd.name
                    atomic(status_path, status)
                    return 5
        print('PRIOR_QUEUE_IDLE', time.strftime('%F %T'), flush=True)
    started_all = time.monotonic()
    for gs in groups_state:
        g = gs['name']
        gs_cases = grouped[g]
        gs['status'] = 'running'
        gs['started'] = time.strftime('%Y-%m-%dT%H:%M:%S')
        atomic(group_path, dict(groups=groups_state))
        print('=== GROUP %s cases=%d start %s' % (g, len(gs_cases), gs['started']), flush=True)
        gbegin = time.monotonic()
        for ci, case in enumerate(gs_cases, 1):
            if stop.exists():
                gs['status'] = 'aborted_stop'
                atomic(group_path, dict(groups=groups_state))
                status['aborted'] = 'STOP_SIMULATION present'
                atomic(status_path, status)
                print('ABORT STOP_SIMULATION present', flush=True)
                return 3
            name = case['name']
            run_dir = out / 'runs' / name
            log_path = out / 'logs' / (name + '.log')
            ex = existing_status(run_dir)
            if ex == 'collision':
                gs['status'] = 'aborted_collision'
                status['aborted'] = 'existing result has collision: %s' % name
                atomic(status_path, status); atomic(group_path, dict(groups=groups_state))
                print('ABORT existing collision', name, flush=True)
                return 5
            if ex == 'ok':
                try:
                    v = json.loads((run_dir / 'verification.json').read_text())
                    m = json.loads((run_dir / 'metrics.json').read_text())
                    rec = dict(name=name, group=g, status='skipped_existing_sha_ok',
                               run_dir=str(run_dir), node_sha256_ok=True,
                               success=v.get('success'), passed=v.get('passed'),
                               qp_failures=v.get('qp_failures'),
                               min_clearance=v.get('world', {}).get('min_true_clearance'),
                               arrival_time_s=m.get('arrival_time_s'),
                               finished=time.strftime('%Y-%m-%dT%H:%M:%S'))
                except Exception:
                    rec = dict(name=name, group=g, status='skipped_existing_sha_ok',
                               run_dir=str(run_dir))
                status['cases'].append(rec); gs['cases'].append(rec)
                gs['completed'] += 1; gs['skipped_existing'] += 1
                atomic(status_path, status); atomic(group_path, dict(groups=groups_state))
                print('[%s %d/%d] SKIP_SHA_OK %s' % (g, ci, len(gs_cases), name), flush=True)
                continue
            if run_dir.exists() and ex != 'absent':
                stamp = time.strftime('%Y%m%d_%H%M%S')
                archived = run_dir.parent / ('%s.incompat_%s' % (name, stamp))
                run_dir.rename(archived)
                status.setdefault('archived_incompatible', []).append(
                    dict(name=name, reason=ex, from_=str(run_dir), to=str(archived)))
            elif run_dir.exists():
                stamp = time.strftime('%Y%m%d_%H%M%S')
                archived = run_dir.parent / ('%s.incomplete_%s' % (name, stamp))
                run_dir.rename(archived)
                status.setdefault('archived_incomplete', []).append(
                    dict(name=name, from_=str(run_dir), to=str(archived)))
            scenario = case['scenario']
            if not os.path.isabs(scenario):
                scenario = str(root / scenario)
            command = [
                'flock', '-x', '-w', '7200', str(lock),
                'timeout', '--signal=INT', '--kill-after=20', str(args.case_timeout),
                sys.executable, str(validator),
                '--scenario', scenario, '--config', str(config),
                '--output', str(run_dir), '--seconds', str(args.seconds),
                '--label', name]
            status['current'] = dict(name=name, group=g, index=ci, total=len(gs_cases),
                                     command=command, started=time.strftime('%Y-%m-%dT%H:%M:%S'))
            atomic(status_path, status)
            begin = time.monotonic()
            with log_path.open('w') as log:
                proc = subprocess.Popen(command, stdout=log, stderr=subprocess.STDOUT,
                                        start_new_session=True)
                try:
                    rc = proc.wait(timeout=args.case_timeout + 60)
                except subprocess.TimeoutExpired:
                    os.killpg(proc.pid, signal.SIGKILL)
                    proc.wait(); rc = -9
            elapsed = time.monotonic() - begin
            verification = run_dir / 'verification.json'
            record = dict(name=name, group=g, status='ok' if rc == 0 else 'failed',
                          rc=rc, duration_s=elapsed, run_dir=str(run_dir),
                          log=str(log_path), finished=time.strftime('%Y-%m-%dT%H:%M:%S'))
            if verification.is_file():
                try:
                    result = json.loads(verification.read_text())
                    record.update(success=result.get('success'),
                                  passed=result.get('passed'),
                                  pipeline_passed=result.get('pipeline_passed'),
                                  arrived=result.get('arrived_signal'),
                                  qp_failures=result.get('qp_failures'),
                                  min_clearance=result.get('world', {}).get('min_true_clearance'),
                                  node_sha256=result.get('node_sha256'),
                                  profile_sha256=result.get('profile_sha256'))
                except Exception as exc:
                    record['verification_error'] = '%s: %s' % (type(exc).__name__, exc)
            status['cases'].append(record); gs['cases'].append(record)
            gs['completed'] += 1
            if rc != 0:
                gs['failed'] += 1
            gs['elapsed_s'] = round(time.monotonic() - gbegin, 2)
            status['current'] = None
            status['last_finished'] = record
            status['elapsed_total_s'] = round(time.monotonic() - started_all, 2)
            status['failures'] = sum(1 for c in status['cases'] if c.get('rc', 0) != 0)
            atomic(status_path, status); atomic(group_path, dict(groups=groups_state))
            print('[%s %d/%d] %s rc=%d %.1fs' % (g, ci, len(gs_cases), name, rc, elapsed), flush=True)
            col = collision_of(run_dir)
            if col:
                gs['status'] = 'aborted_collision'
                status['aborted'] = 'collision %s %s' % (name, col)
                atomic(status_path, status); atomic(group_path, dict(groups=groups_state))
                print('ABORT COLLISION', name, col, flush=True)
                return 5
            if stop.exists():
                gs['status'] = 'aborted_stop'
                status['aborted'] = 'STOP_SIMULATION present after %s' % name
                atomic(status_path, status); atomic(group_path, dict(groups=groups_state))
                print('ABORT STOP_SIMULATION present after', name, flush=True)
                return 3
        gs['status'] = 'done'
        gs['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S')
        gs['duration_s'] = round(time.monotonic() - gbegin, 2)
        atomic(group_path, dict(groups=groups_state))
        print('=== GROUP_DONE %s cases=%d failed=%d skipped=%d %.1fs' % (
            g, len(gs_cases), gs['failed'], gs['skipped_existing'], gs['duration_s']), flush=True)
    for gs in groups_state:
        if gs['status'] in ('pending', 'running'):
            gs['status'] = 'done'
    status['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S')
    status['elapsed_total_s'] = round(time.monotonic() - started_all, 2)
    status['failures'] = sum(1 for c in status['cases'] if c.get('rc', 0) != 0)
    atomic(group_path, dict(groups=groups_state))
    atomic(status_path, status)
    print('DONE cases=%d failures=%d elapsed=%.1fs' % (
        len(status['cases']), status['failures'], status['elapsed_total_s']), flush=True)
    return 0


def hashlib_sha256(path):
    import hashlib
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


if __name__ == '__main__':
    raise SystemExit(main())
