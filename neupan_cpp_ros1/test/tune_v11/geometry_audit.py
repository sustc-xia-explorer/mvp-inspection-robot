#!/usr/bin/env python3
"""Independent footprint checks on logged poses, including a between-sample bound.

This does not change the 50 Hz validator result. For the replay interpolant,
the triangle inequality bounds how far any footprint point and actor may
move from the nearer endpoint. Raw frame locations have no mm quantization.
"""
import argparse
import math
from pathlib import Path
import numpy as np
from audit import export
from evidence import OUT, COUNTS, config, geometry, group, positions, table

def signed_box(p,sizes):
    q=np.abs(p)-sizes
    return np.linalg.norm(np.maximum(q,0.),axis=-1)+np.minimum(np.max(q,axis=-1),0.)

def walls_to_box(a,b,half):
    # The closest points of disjoint planar segments include an endpoint.
    # Explicitly test intersection by all three separating axes as well.
    v=b-a
    ll=np.sum(v*v,axis=-1)
    assert (ll>0).all()
    distance=np.minimum(signed_box(a,half),signed_box(b,half))
    for direction in ((-1,-1),(-1,1),(1,1),(1,-1)):
        p=direction*half-a
        t=np.clip(np.sum(p*v,axis=-1)/ll,0.,1.)
        distance=np.minimum(distance,np.linalg.norm(p-v*t[:,:,None],axis=-1))
    overlap=((np.minimum(a,b)<=half)&(np.maximum(a,b)>=-half)).all(axis=-1)
    line=np.abs(v[:,:,0]*a[:,:,1]-v[:,:,1]*a[:,:,0])
    radius=half[0]*np.abs(v[:,:,1])+half[1]*np.abs(v[:,:,0])
    return np.where(overlap&(line<=radius),0.,distance)

def evaluate(d,r):
    static='hold_expected' in r
    name=r['case' if static else 'name']
    rows=table(d/(name+'.csv' if static else name+'/trace.csv'))
    scene=geometry(d,r)
    body=config(d)['robot']
    half=np.array([body['length'],body['width']])*.5
    assert body.get('wheelbase',0.)==0.
    if 'body' in scene:assert list(2*half)==scene['body']
    flat=np.array([[float(z[k]) for k in ('x','y','yaw')] for z in rows])
    actors=np.asarray(positions(scene,r,rows),dtype=float)
    fixed=np.asarray(scene['static'],dtype=float)
    wall=np.asarray(scene['walls'],dtype=float)
    times=np.array([float(z['t']) for z in rows])
    if static:
        flat=np.vstack((scene['start'],flat))
        times=np.r_[0.,times+.1]
    xy=flat[:,:2]
    c,s=np.cos(flat[:,2:3]),np.sin(flat[:,2:3])
    def local(p):
        diff=p-xy[:,None,:]
        return np.stack((diff[:,:,0]*c+diff[:,:,1]*s,-diff[:,:,0]*s+diff[:,:,1]*c),axis=-1)
    far=np.full(len(flat),np.inf)
    stationary=far.copy()
    moving=far.copy()
    motion=np.zeros(len(flat)-1)
    if len(wall):
        stationary=walls_to_box(local(wall[:,:2]),local(wall[:,2:]),half).min(axis=1)
    if len(fixed):
        gap=signed_box(local(fixed[:,:2]),half)-fixed[:,2]
        stationary=np.minimum(stationary,gap.min(axis=1))
    if actors.size:
        gaps=signed_box(local(actors),half)-np.array([a['radius'] for a in scene['actors']])
        for i,obj in enumerate(scene['actors']):
            if obj.get('stationary',False):
                stationary=np.minimum(stationary,gaps[:,i])
                assert np.ptp(actors[:,i,:],axis=0).max()<1e-7
            else:
                moving=np.minimum(moving,gaps[:,i])
                motion=np.maximum(motion,np.linalg.norm(np.diff(actors[:,i,:],axis=0),axis=-1))
    gap=np.minimum(stationary,moving)
    assert np.isfinite(gap).all(),name
    # Endpoints at 10 Hz compared to the original 5-substep minimum.
    scored=r['min_clearance' if static else 'gap_exact']
    if static:
        assert np.allclose(gap[1:],[float(z['clearance']) for z in rows],atol=1e-7,rtol=0.),name
    # The speed suite records five subsamples after each STEP, excluding
    # the initial state. At the endpoint of a STEP the next 10 Hz sample
    # must still have at least the scored minimum.
    assert np.min(gap[1:] if not static and 'occupied' not in rows[0] else gap)>=scored-1e-7,(name,min(gap),scored)
    translation=np.linalg.norm(np.diff(xy,axis=0),axis=-1)
    angle=np.abs(np.diff(np.unwrap(flat[:,2])))
    swept=translation+angle*np.linalg.norm(half)
    def lower(values,change):
        return float(np.min(np.minimum(values[:-1],values[1:])-.5*change))
    bound=min(lower(stationary,swept),lower(moving,swept+motion))
    return dict(name=name,samples=len(gap),scored_min_m=scored,
        sample_min_m=gap.min(),nearest_s=times[gap.argmin()],min_fixed_m=stationary.min() if np.isfinite(stationary.min()) else None,
        min_actors_m=moving.min() if np.isfinite(moving.min()) else None,
        max_actor_step_m=motion.max(),interpolation_lower_m=bound,
        nonpositive_interpolation_bound=bound<=0.,max_translation_step_m=translation.max(),
        max_swept_step_m=swept.max(),sample_overlap=gap.min()<=0.)

def audit(path,out,host):
    results=[]
    for suite in COUNTS:
        d,rs=group(path,suite)
        checks=[dict(device=host,suite=suite,**evaluate(d,r)) for r in rs]
        print(host,suite,len(checks),round(min(x['interpolation_lower_m'] for x in checks),4),
              sum(x['sample_overlap'] for x in checks),flush=True)
        results.extend(checks)
    export(out/(host+'_footprint.csv'),results)
    assert not any(x['sample_overlap'] or x['nonpositive_interpolation_bound'] for x in results)

if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('device',choices=['local','ipc'])
    p.add_argument('root',type=Path)
    p.add_argument('--out',type=Path,default=OUT)
    args=p.parse_args()
    audit(args.root,args.out,args.device)
