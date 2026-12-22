#!/usr/bin/env python3
"""Index audited replay bundles without a webserver, browser plugin or network."""
import argparse
from pathlib import Path
import json
from evidence import OUT, TITLES, load, table
from replay import BUNDLES, BUNDLE_LABELS, pack

DISPLAY = {'ipc':'工控机','local':'本机','baseline':'F04'}
PAGE = {s:b for b,suites in BUNDLES.items() for s in suites}
FIELDS = ('suite name strict functional collision hold min_gap_m stop_count stops_s '
          'wait_s duration_s mean_v peak_v effective_error_m max_offset_m jerk_rms '
          'frame_p99_ms frame_max_ms recovery_s truth_motion_frames min_sample_s '
          'strict_failures stall_5s qp_failed_frames pan_unsolved yaw_repeated_switches '
          'unplanned_s length_ratio derived_recovery_s solved_zero_unfiltered_s '
          'still_time late_time').split()

def compact(r):
    def clean(k,v):
        if k in ('suite','name','strict_failures'):
            return v
        if v=='':return None
        if v in ('True','False'):return v=='True'
        if k in ('recovery_s','derived_recovery_s'):return json.loads(v)
        return round(float(v),6)
    return [clean(k,r[k]) for k in FIELDS]

def generate(src,dest,local_only=False):
    devices = ['local','baseline'] if local_only else list(DISPLAY)
    data={}
    for host in devices:
        summaries=load(src/(host+'_summary.json'))
        rows=table(src/(host+'_cases.csv'))
        by_id={(r['suite'],r['name']):r for r in rows}
        for r in rows:
            r.update(still_time='', late_time='')
        for suffix in ('_recovery.csv','_derived_recovery.csv'):
            f=src/(host+suffix)
            if not f.exists():
                continue
            for event in table(f):
                case=by_id[event['suite'],event['name']]
                if event['stopped_at_clear']=='True' and case['still_time']=='':
                    case['still_time']=event['clear_s']
                if (not event['recovery_s'] or float(event['recovery_s'])>2.) and case['late_time']=='':
                    case['late_time']=event['clear_s']
        trials=[compact(r) for r in rows]
        keys={(r['suite'],r['name']) for r in rows}
        assert len(keys)==len(trials)
        assert len(keys)==sum(d['count'] for d in summaries['suites'].values())
        assert all(k in PAGE for k,n in keys)
        data[host]=dict(s=summaries['suites'],trials=trials,paced=summaries['paced'])
    additional={file:label for file,label in [('report-read.html','完整报告'),('brief.html','六页简报'),
                    ('holdout.html','本机额外抽查')]
                if (dest/file).is_file()}
    payload=pack(dict(devices=DISPLAY,fields=FIELDS,groups=TITLES,bundles=BUNDLE_LABELS,
                      page=PAGE,values=data,additional=additional)).replace('<','\\u003c')
    dest.mkdir(parents=True,exist_ok=True)
    template=Path(__file__).with_name('dashboard.html').read_text()
    (dest/'index.html').write_text(template.replace('__EVIDENCE__',payload))
    print('Dashboard',sum(len(v['trials']) for v in data.values()),'trajectories',dest/'index.html')

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--src',type=Path,default=OUT)
    parser.add_argument('--out',type=Path,default=OUT)
    parser.add_argument('--local-only',action='store_true')
    args=parser.parse_args()
    generate(args.src,args.out,args.local_only)
