#!/usr/bin/env python3
"""Prepare a new work directory from fully recorded trials of an interrupted suite.

The launcher already checked the current command and source fingerprints.
The validator additionally compares versions.json, the binary and the profile
before starting any process. A failed navigation is a result, never retried.
"""
import argparse
import csv
import hashlib
import json
from pathlib import Path
import shutil

def digest(path):
    return hashlib.sha256(path.read_bytes()).hexdigest()

def restore(previous, dest):
    versions=json.loads((previous/'versions.json').read_text())
    assert versions['vehicle_connected'] is False and not versions['paced']
    assert versions['capture'] and not versions['trace']
    phase=versions['mode']=='phase'
    assert versions['config']==digest(previous/'planner.yaml')
    assert versions['binary']==digest(previous/'neupan_ros1_sim_backend')
    dest.mkdir()
    for name in ('versions.json','neupan_ros1_sim_backend','planner.yaml'):
        shutil.copy2(previous/name,dest/name)
    marker='phase_result.json' if phase else 'measured.json'
    kept=[]
    for name in versions['names']:
        assert name and Path(name).name==name and name not in ('.','..')
        case=previous/name
        if not (case/marker).is_file():
            continue
        result=json.loads((case/marker).read_text())
        assert result['name']==name and 'error' not in result
        assert result['frames']>0 and digest(case/'planner.yaml')==versions['config']
        for filename in ('trace.csv','timing.csv'):
            with (case/filename).open(newline='') as stream:
                assert sum(1 for row in csv.DictReader(stream))==result['frames'],case
        assert (case/'backend.log').stat().st_size>0
        assert (case/'scene.json').is_file()
        assert not phase or (case/'phase.json').is_file()
        shutil.copytree(case,dest/name)
        kept.append(name)
    return kept

if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('previous',type=Path)
    parser.add_argument('dest',type=Path)
    opt=parser.parse_args()
    kept=restore(opt.previous,opt.dest)
    (opt.dest/'retained.json').write_text(json.dumps(kept,indent=2)+'\n')
    print('Retained',len(kept),'complete trials from',opt.previous)
