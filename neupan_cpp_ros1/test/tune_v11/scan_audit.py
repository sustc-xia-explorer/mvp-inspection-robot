"""Audit projection on recorded speed-suite poses, keeping the legacy 2-D audit separate.

Run offline against recorded poses. No planner or ROS process is started.
"""
import argparse
from pathlib import Path
import sys
import warnings
import math
import numpy as np

from audit import digest, export
from evidence import COUNTS, PKG, geometry, group, positions, table, load
sys.path.insert(0,str(PKG/'test'))
import validate_speed as simulation


def check_projection(d,r):
    # An independent scalar implementation of the 3-D -> planar bin assignment.
    # This tests the projection at recorded poses, not timing or the controller.
    from dynamic_obstacles import disc_height
    mid=simulation.mid
    name=r['name']
    scene=geometry(d,r)
    assert scene['sensor']==mid.sensor_config()
    rows=table(d/name/'trace.csv')
    xy=positions(scene,r,rows)
    count=points=0
    for i,(row,actors) in enumerate(zip(rows,xy)):
        circles=scene['static']+[(*pt,o['radius'],disc_height(o)) for pt,o in zip(actors,scene['actors'])]
        state=tuple(float(row[k]) for k in ('x','y','yaw'))
        raw,_,cloud,ranges,hits=mid.measure(state,scene['walls'],circles,i)
        assert np.isfinite(raw).all() and np.isfinite(hits).all(),(name,row['t'])
        expected=np.full(mid.BINS,np.inf)
        for x,y,_ in cloud:
            dist=math.hypot(x,y)
            if mid.SPEC['range_min']<=dist<=mid.SPEC['range_max']:
                index=math.floor((math.atan2(y,x)+math.pi)/mid.INC)%mid.BINS
                expected[index]=min(expected[index],dist)
        np.testing.assert_allclose(ranges,expected,rtol=1e-10,err_msg=f'{name} frame {i}')
        assert len(hits)==np.isfinite(expected).sum()
        count+=len(hits)
        points+=len(cloud)
    return dict(case=name,ticks=len(rows),rays=len(rows)*mid.N,cloud_points=points,returns=count,
                warn_ticks=0,nonfinite_hits=0,different_scans=0)


def masked_scan(state,walls,circles):
    # Used exclusively with the archived planar version of validate_speed.py.
    x,y,yaw=state
    theta=simulation.ANGLES+yaw
    dx,dy=np.cos(theta),np.sin(theta)
    dist=np.full(dx.shape,np.inf)
    for cx,cy,r in circles:
        a,b=cx-x,cy-y
        dot=a*dx+b*dy
        disc=r*r-(a*dy-b*dx)**2
        valid=disc>=0.
        hit=dot[valid]-np.sqrt(disc[valid])
        dist[valid]=np.minimum(dist[valid],np.where(hit>0,hit,np.inf))
    parallel=0
    for ax,ay,bx,by in walls:
        ux,uy=bx-ax,by-ay
        den=dx*uy-dy*ux
        select=np.abs(den)>=1.e-10
        parallel+=select.size-int(np.count_nonzero(select))
        t=((ax-x)*uy-(ay-y)*ux)/den[select]
        u=((ax-x)*dy[select]-(ay-y)*dx[select])/den[select]
        active=(t>0)&(u>=0)&(u<=1)
        dist[select]=np.minimum(dist[select],np.where(active,t,np.inf))
    hit=(dist>=.05)&(dist<=8.)
    return np.column_stack((x+dist[hit]*dx[hit],y+dist[hit]*dy[hit])),parallel


def analyze(d,r):
    name=r['name']
    scene=geometry(d,r)
    rows=table(d/name/'trace.csv')
    xy=positions(scene,r,rows)
    count=rays=parallel=warns=parallel_frames=0
    for row,actors in zip(rows,xy):
        circles=scene['static']+[(*pt,o['radius']) for pt,o in zip(actors,scene['actors'])]
        state=tuple(float(row[k]) for k in ('x','y','yaw'))
        with warnings.catch_warnings(record=True) as captured:
            warnings.simplefilter('always',RuntimeWarning)
            previous=np.asarray(simulation.scan(state,scene['walls'],circles),dtype=float).reshape((-1,2))
        with np.errstate(invalid='raise',divide='raise',over='raise'):
            masked,num=masked_scan(state,scene['walls'],circles)
        if captured:
            assert num>0 and all('invalid value encountered' in str(w.message) for w in captured),captured
            warns+=1
        assert np.isfinite(previous).all() and np.array_equal(previous,masked),(name,row['t'])
        count+=len(previous)
        parallel_frames+=int(num>0)
        parallel+=num
        rays+=len(simulation.ANGLES)
    return dict(case=name,ticks=len(rows),rays=rays,returns=count,parallel_pairs=parallel,
                parallel_ticks=parallel_frames,warn_ticks=warns,nonfinite_hits=0,different_scans=0)


def run(path,host,out,suites):
    checks=[]
    for key in suites:
        d,results=group(path,key)
        version=load(d/'versions.json')
        assert version['files']['test/validate_speed.py']==digest(Path(simulation.__file__))
        if 'sensor_model' in version:
            assert version['sensor_model']==simulation.mid.metadata()
            method=check_projection
        else:
            method=analyze
        with warnings.catch_warnings():
            warnings.simplefilter('error',RuntimeWarning)
            items=[dict(device=host,numpy=np.__version__,suite=key,**method(d,r)) for r in results]
        print(host,key,len(items),'ticks',sum(r['ticks'] for r in items),'warn ticks',
              sum(r['warn_ticks'] for r in items),flush=True)
        checks.extend(items)
    export(out,checks)
    print('Same finite returns',len(checks),'cases',sum(r['returns'] for r in checks),'points')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('root',type=Path)
    p.add_argument('host')
    p.add_argument('csv',type=Path)
    p.add_argument('--suites',default='speed,lag-speed')
    args=p.parse_args()
    keys=[s for s in COUNTS if s not in ('static','matched','original','aligned','lag','paced')]
    selected=keys if args.suites=='all' else args.suites.split(',')
    assert selected and set(selected)<=set(keys)
    run(args.root,args.host,args.csv,selected)
