#!/usr/bin/env python3
"""Check portable links and decode every offline trajectory before handing out the report."""
import argparse
import base64
import csv
import gzip
from html import unescape
import json
from pathlib import Path
import re
from urllib.parse import parse_qs,unquote,urlsplit

from evidence import OUT, table
from reader import TITLE, MAIN_PAGES, read_page
from replay import BUNDLES

DEVICES={'local':'本机','ipc':'工控机','baseline':'F04'}
PAGES=tuple(BUNDLES)+('holdout',)


def records(path):
    # write_page leaves one complete record per line, even for 50+ MB bundles.
    active=False
    with path.open() as stream:
        for row in stream:
            if not active:
                if not row.startswith('const meta='):
                    continue
                meta,row=row.split(', DB=[',1)
                assert json.loads(meta[len('const meta='):])['bundle']==path.stem
                active=True
            data=row.rstrip()
            done=data.endswith('];')
            assert done or data.endswith(','),path
            yield json.loads(data[:-2] if done else data[:-1])
            if done:
                return
    raise ValueError('missing replay data: '+str(path))


def check_pages(out,tags=PAGES):
    trials={}
    regular={(v,r['suite'],r['name']):r for host,v in DEVICES.items() if (out/(host+'_cases.csv')).is_file()
             for r in table(out/(host+'_cases.csv'))}
    if 'holdout' in tags:
        regular.update({('本机',r['suite'],r['name']):r for r in table(out/'holdout_cases.csv')})
    stats={}
    for tag in tags:
        result=dict(records=0,frames=0,with_layers=0)
        for entry in records(out/(tag+'.html')):
            key=tuple(entry[k] for k in ('device','suite','name'))
            assert key not in trials,key
            samples=entry['seq']
            assert len(samples)>1 and len(entry['path'])>=2,key
            assert all(len(row)==25 for row in samples),key
            if not entry['hold']:
                assert len({tuple(r[:2]) for r in samples})>1,key
            if key[0]!='F04-IPC':
                row=regular[key]
                assert int(row['steps'])==len(samples),key
                assert (row['strict']=='True')==entry['passed'],key
                assert (row['collision']=='True')==entry['collision'],key
                assert abs(float(row['min_gap_m'])-entry['gap'])<1.e-7,key
            if entry['layers']:
                layers=json.loads(gzip.decompress(base64.b64decode(entry['layers'],validate=True)))
                assert len(layers)==len(samples) and all(len(l)==4 for l in layers),key
                result['with_layers']+=1
            elif key[0] in ('本机','工控机'):
                assert key[1]=='paced',key
            if 'lag' in key[1]:
                assert len(entry['wheel'])==len(samples),key
            if key[1]=='paced':
                assert len(entry['wall'])==len(samples),key
            trials[key]=(tag,len(samples))
            result['records']+=1
            result['frames']+=len(samples)
        print(tag,result,flush=True)
        stats[tag]=result
    if tags==PAGES:
        assert set(regular)=={k for k in trials if k[0]!='F04-IPC'}
        assert len([k for k in trials if k[0]=='F04-IPC'])==32
    return stats,trials


def check_links(out,trials):
    root=out.parent.parent.parent
    article=out.parent/(TITLE+'.md')
    instructions=root/'neupan_cpp_ros1/test/tune_v11/README.md'
    checked=0
    jumps=0
    def check(path,link):
        nonlocal checked,jumps
        u=urlsplit(link)
        assert not (u.scheme or u.netloc or u.query),(path,link)
        dest=(path.parent/unquote(u.path)).resolve() if u.path else path
        assert dest.is_file() and root in dest.parents,(path,link,dest)
        checked+=1
        if u.fragment and dest.stem in PAGES:
            frag=parse_qs(u.fragment)
            key=tuple(frag[k][0] for k in ('d','s','n'))
            page,n=trials[key]
            assert page==dest.stem,(path,link,key,page)
            if 't' in frag:
                assert -.001<=float(frag['t'][0])<=n*.1+.001,(link,n)
            jumps+=1
        elif u.fragment:
            assert 'id="'+u.fragment+'"' in dest.read_text(),(path,link)
    for path in [article,instructions,root/'TUNING_PROGRESS.md',*out.glob('*.md')]:
        body=path.read_text()
        assert not re.search(r'%%[a-z_]+%%',body),path
        for link in re.findall(r'\]\(([^)]+)\)',body):
            check(path,link)
    for name in [read_page(k) for k in MAIN_PAGES]+['brief.html','index.html','scene_clocks.html']:
        path=out/name
        doc=path.read_text()
        if name=='scene_clocks.html':
            source=instructions.with_name('scene_clocks.py').read_text()
            assert unescape(doc.split('<pre><code>',1)[1].split('</code></pre>',1)[0])==source
        for link in re.findall(r'(?:href|src)="([^"]+)"',doc.split('<script>')[0]):
            check(path,unescape(link))
    for path in out.glob('*.csv'):
        with path.open(encoding='utf-8-sig') as f:
            for row in csv.DictReader(f):
                for key,value in row.items():
                    if value and (key=='replay' or '.html#d=' in value):
                        check(path,value)
    return dict(local_links=checked,trajectory_links=jumps)


def check(root):
    out=root.resolve()
    stats,trials=check_pages(out)
    result=dict(pages=stats,records=len(trials),**check_links(out,trials))
    print(json.dumps(result,indent=2))
    (out/'verification.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--out',type=Path,default=OUT)
    args=p.parse_args()
    check(args.out)
