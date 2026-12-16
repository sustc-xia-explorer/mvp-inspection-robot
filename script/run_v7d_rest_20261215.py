#!/usr/bin/env python3
"""V7D single-instance queue for the remaining 147 cases after BLOCK_hold 3.

Ordered batches: D_stay 9 -> C_triple_stay 12 -> B_opposing 12 -> remaining
p15_v5 kinds -> V5 18.  Uses the same validator command, exclusive flock,
timeout, 135 s, bag/log retention; checks STOP before every case and stops
the queue immediately on any collision."""
import argparse
import json
import os
import signal
import subprocess
import sys
import time
from pathlib import Path


def atomic(path, data):
    tmp = path.with_suffix(path.suffix + '.tmp')
    tmp.write_text(json.dumps(data, indent=2, ensure_ascii=False) + '\n')
    tmp.replace(path)


def select(manifest, kinds=None, groups=None):
    out = []
    for c in manifest:
        if kinds and c.get('kind') not in kinds:
            continue
        if groups and c.get('group') not in groups:
            continue
        out.append(c)
    return out


def build_groups(root):
    p15 = json.loads((root / 'results_20261214/fixtures_p15_v5/manifest.json').read_text())
    v5 = json.loads((root / 'results_20261214/fixtures_v5_20261214/manifest.json').read_text())
    # Exclude the 3 extreme 0.8 m mixed_opposing cases by explicit name filter.
    excluded = {c['name'] for c in p15 if c.get('kind') == 'mixed_opposing'}
    if excluded != {'C_mixed_opposing_gap800_v040_s07',
                    'C_mixed_opposing_gap800_v040_s19',
                    'C_mixed_opposing_gap800_v040_s42'}:
        raise SystemExit('unexpected mixed_opposing names: %s' % sorted(excluded))
    p15 = [c for c in p15 if c['name'] not in excluded]
    specs = [
        ('d_stay', 'results_20261214/fixtures_p15_v5', select(p15, kinds={'stay_release'})),
        ('c_triple_stay', 'results_20261214/fixtures_p15_v5', select(p15, kinds={'triple_stay'})),
        ('b_opposing', 'results_20261214/fixtures_p15_v5', select(p15, kinds={'opposing'})),
        ('b_crossing', 'results_20261214/fixtures_p15_v5', select(p15, kinds={'crossing'})),
        ('b_gate', 'results_20261214/fixtures_p15_v5', select(p15, kinds={'gate'})),
        ('b_blocked', 'results_20261214/fixtures_p15_v5', select(p15, kinds={'blocked'})),
        ('b_occlusion', 'results_20261214/fixtures_p15_v5', select(p15, kinds={'occlusion'})),
        ('b_reversal', 'results_20261214/fixtures_p15_v5', select(p15, kinds={'reversal'})),
        ('b_square', 'results_20261214/fixtures_p15_v5', select(p15, kinds={'square'})),
        ('a_static', 'results_20261214/fixtures_p15_v5', select(p15, kinds={'static'})),
        ('c_mixed_cross', 'results_20261214/fixtures_p15_v5', select(p15, kinds={'mixed_cross'})),
        ('v5_pass_yield', 'results_20261214/fixtures_v5_20261214', select(v5, kinds={'v5_pass_yield'})),
        ('v5_stop_yield', 'results_20261214/fixtures_v5_20261214', select(v5, kinds={'v5_stop_yield'})),
        ('v5_static', 'results_20261214/fixtures_v5_20261214', select(v5, kinds={'v5_static'})),
    ]
    groups = []
    for name, fixtures, cases in specs:
        groups.append(dict(name=name, fixtures=fixtures,
                           cases=[dict(c, fixtures=fixtures) for c in cases]))
    return groups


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


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument('--output', type=Path, required=True)
    ap.add_argument('--config', type=Path, required=True)
    ap.add_argument('--seconds', type=float, default=135.0)
    ap.add_argument('--case-timeout', type=float, default=220.0)
    ap.add_argument('--dry-run', action='store_true')
    ap.add_argument('--wait-block-status', type=Path, default=None,
                    help='wait until this v7d_block matrix_status.json is finished and guard idle')
    args = ap.parse_args()
    root = Path(__file__).resolve().parents[1]
    package = Path(__file__).resolve().parents[1] / 'neupan_cpp_ros1'
    groups = build_groups(root)
    names = [c['name'] for g in groups for c in g['cases']]
    if len(names) != 147:
        raise SystemExit('expected 147 rest cases, got %d' % len(names))
    if len(set(names)) != 147:
        raise SystemExit('duplicate names in rest selection')
    if args.dry_run:
        for g in groups:
            print('## %s %d (%s)' % (g['name'], len(g['cases']), g['fixtures']))
            for c in g['cases']:
                print(c['name'])
        print('TOTAL_REST', len(names), 'groups', len(groups))
        return 0
    out = args.output.resolve()
    if out.exists() and any(out.iterdir()):
        raise SystemExit('output directory is not empty: %s' % out)
    if not args.config.is_file():
        raise SystemExit('missing config %s' % args.config)
    out.mkdir(parents=True, exist_ok=True)
    (out / 'logs').mkdir(exist_ok=True)
    lock = root / 'exclusive.lock'
    stop = root / 'STOP_SIMULATION'
    validator = package / 'test/validate_indoor_dynamic_ros.py'
    status_path = out / 'matrix_status.json'
    group_path = out / 'groups_status.json'
    status = dict(started=time.strftime('%Y-%m-%dT%H:%M:%S'), config=str(args.config),
                  seconds=args.seconds, bag=True, jobs=1, cases=[], current=None)
    atomic(status_path, status)
    atomic(group_path, dict(groups=[]))
    planned = [dict(group=g['name'], fixtures=g['fixtures'],
                    names=[c['name'] for c in g['cases']]) for g in groups]
    (out / 'cases_plan.json').write_text(
        json.dumps(planned, indent=2, ensure_ascii=False) + '\n')
    # Wait for the already-running BLOCK queue to finish completely.
    if args.wait_block_status is not None:
        print('WAIT_BLOCK', args.wait_block_status, flush=True)
        while True:
            if stop.exists():
                print('ABORT STOP_SIMULATION present while waiting BLOCK', flush=True)
                return 3
            guard = subprocess.run([sys.executable, '-I', str(root / 'ipc_guard.py'),
                                    '--check'], capture_output=True, text=True)
            ready_status = args.wait_block_status.is_file() and 'finished' in args.wait_block_status.read_text()
            if ready_status and guard.stdout.strip() == '{}':
                break
            time.sleep(5)
        # BLOCK collision check before starting the rest queue.
        bdir = args.wait_block_status.parent / 'runs'
        for r in sorted(p for p in bdir.iterdir() if p.is_dir()) if bdir.is_dir() else []:
            col = collision_of(r)
            if col:
                print('ABORT collision in BLOCK %s: %s' % (r.name, col), flush=True)
                return 5
        print('BLOCK_DONE_IDLE', time.strftime('%F %T'), flush=True)
    started_all = time.monotonic()
    groups_state = []
    for gi, g in enumerate(groups, 1):
        gs = dict(name=g['name'], fixtures=g['fixtures'],
                  count=len(g['cases']), completed=0, failed=0,
                  started=time.strftime('%Y-%m-%dT%H:%M:%S'), status='running',
                  cases=[])
        groups_state.append(gs)
        atomic(group_path, dict(groups=groups_state))
        print('=== GROUP %d/%d %s cases=%d start %s' % (
            gi, len(groups), g['name'], len(g['cases']), gs['started']), flush=True)
        gbegin = time.monotonic()
        for ci, case in enumerate(g['cases'], 1):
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
            if (run_dir / 'verification.json').is_file():
                rec = dict(name=name, group=g['name'], status='skipped_existing',
                           run_dir=str(run_dir), finished=time.strftime('%Y-%m-%dT%H:%M:%S'))
                status['cases'].append(rec); gs['cases'].append(rec); gs['completed'] += 1
                atomic(status_path, status); atomic(group_path, dict(groups=groups_state))
                print('SKIP_EXISTING', name, flush=True)
                continue
            if run_dir.exists():
                stamp = time.strftime('%Y%m%d_%H%M%S')
                archived = run_dir.parent / ('%s.incomplete_%s' % (name, stamp))
                run_dir.rename(archived)
                status.setdefault('archived_incomplete', []).append(
                    dict(name=name, from_=str(run_dir), to=str(archived)))
            scenario = case['scenario']
            command = [
                'flock', '-x', '-w', '7200', str(lock),
                'timeout', '--signal=INT', '--kill-after=20', str(args.case_timeout),
                sys.executable, str(validator),
                '--scenario', scenario, '--config', str(args.config),
                '--output', str(run_dir), '--seconds', str(args.seconds),
                '--label', name]
            status['current'] = dict(name=name, group=g['name'], index=ci,
                                     total=len(g['cases']), global_index=len(status['cases']) + 1,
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
            record = dict(name=name, group=g['name'], status='ok' if rc == 0 else 'failed',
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
                                  min_clearance=result.get('world', {}).get('min_true_clearance'))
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
            status['failures'] = sum(1 for c in status['cases'] if c.get('rc') != 0)
            atomic(status_path, status); atomic(group_path, dict(groups=groups_state))
            print('[%s %d/%d] %s rc=%d %.1fs' % (
                g['name'], ci, len(g['cases']), name, rc, elapsed), flush=True)
            col = collision_of(run_dir)
            if col:
                gs['status'] = 'aborted_collision'
                atomic(group_path, dict(groups=groups_state))
                status['aborted'] = 'collision %s %s' % (name, col)
                atomic(status_path, status)
                print('ABORT COLLISION %s %s' % (name, col), flush=True)
                return 5
            if stop.exists():
                gs['status'] = 'aborted_stop'
                atomic(group_path, dict(groups=groups_state))
                status['aborted'] = 'STOP_SIMULATION present after case %s' % name
                atomic(status_path, status)
                print('ABORT STOP_SIMULATION present after', name, flush=True)
                return 3
        gs['status'] = 'done'
        gs['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S')
        gs['duration_s'] = round(time.monotonic() - gbegin, 2)
        atomic(group_path, dict(groups=groups_state))
        print('=== GROUP_DONE %s cases=%d failures=%d %.1fs' % (
            g['name'], len(g['cases']), gs['failed'], gs['duration_s']), flush=True)
    status['finished'] = time.strftime('%Y-%m-%dT%H:%M:%S')
    status['elapsed_total_s'] = round(time.monotonic() - started_all, 2)
    status['failures'] = sum(1 for c in status['cases'] if c.get('rc') != 0)
    for gs in groups_state:
        if gs['status'] == 'running':
            gs['status'] = 'done'
    atomic(group_path, dict(groups=groups_state))
    atomic(status_path, status)
    print('DONE_REST cases=%d failures=%d elapsed=%.1fs' % (
        len(status['cases']), status['failures'], status['elapsed_total_s']), flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
