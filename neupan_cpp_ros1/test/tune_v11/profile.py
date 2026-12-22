"""Derive a named variant without editing an existing profile."""
import json,sys,yaml
from pathlib import Path
def make(source, dest, sets):
    cfg=yaml.safe_load(source.read_text())
    before={}
    for change in sets:
        key,val=change.split('=',1)
        names=key.split('.')
        obj=cfg
        for k in names[:-1]:obj=obj[k]
        before[key]=[obj.get(names[-1]),yaml.safe_load(val)]
        obj[names[-1]]=before[key][1]
    cfg['profile']='FW-4WS-V11-'+dest.stem.upper()+'-SIM'
    dest.parent.mkdir(parents=True,exist_ok=True)
    with dest.open('x') as f:
        f.write('# Simulation only. Do not load on hardware.\n')
        yaml.safe_dump(cfg,f,sort_keys=False)
    dest.with_suffix('.json').write_text(json.dumps(dict(base=source.name,changes=before),indent=2))
if __name__=='__main__':make(Path(sys.argv[1]),Path(sys.argv[2]),sys.argv[3:])
