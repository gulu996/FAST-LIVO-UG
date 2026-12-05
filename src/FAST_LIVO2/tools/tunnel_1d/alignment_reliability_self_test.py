#!/usr/bin/env python3
"""Regression fixtures for station history, bounded windows and spatial confidence."""
import argparse
from copy import deepcopy
import json
import math
from pathlib import Path

import numpy as np

from online_alignment import MAX_WINDOWS, WINDOW_LIFE_S, OnlineAlignment, Window, yaw_matrix
from selection import TunnelSelector


CFG=json.loads(Path(__file__).with_name('uwb3_corridor_experiment.json').read_text())
ANCHORS=np.array([a['position'] for a in CFG['anchors']])


def instance(stage):
    cfg=deepcopy(CFG)
    cfg['online_alignment']['reliability_stage']=stage
    return OnlineAlignment(cfg,TunnelSelector(cfg),(1.,23.),.10,.05)


def rate_checks():
    a=instance('V1')
    a.static_start=0.
    rows=[]
    def event(t,k,value,uid=None,valid=True):
        uid=uid or str(len(rows))
        a.collect(dict(uid=uid,anchor=k,t=t,stamp_ns=round(t*1e9),range_m=value,
                       valid=valid,los_quality_ok=True,time_uncertainty_s=.011))
        result=a.observations[-1]['reason']
        rows.append(dict(t=t,anchor=k,range_m=value,result=result))
        return result
    assert event(1.,1,12.)=='STATIC_PAIR_WAIT'
    assert event(1.1,2,10.5)=='STATIC_PAIR_ACCEPTED'
    assert a.paired[2]==(1.1,10.5)
    assert event(1.3,2,4.)=='RANGE_RATE'
    assert a.received[2]==(1.3,4.) and a.station_history[2]==(1.1,10.5)
    assert event(1.5,2,4.1)=='RANGE_RATE'
    assert event(1.6,1,12.9)=='STATIC_PAIR_WAIT'  # ordinary motion near 2 m/s
    assert event(1.7,2,10.7)=='STATIC_PAIR_ACCEPTED'
    assert a.station_history[1]==(1.6,12.9) and a.station_history[2]==(1.7,10.7)
    assert event(1.71,2,9.,uid='2')=='DUPLICATE'
    assert event(1.69,2,10.7)=='STALE_STATION_TIME'
    assert event(4.1,2,6.)=='RATE_REACQUIRING'
    assert event(4.3,2,6.2)=='RATE_REACQUIRING'
    assert event(4.5,2,9.)=='RATE_REACQUIRING'  # broken consecutive sequence
    assert event(4.7,2,9.2)=='RATE_REACQUIRING'
    assert event(4.9,2,9.6)=='STATIC_PAIR_WAIT'
    assert a.station_history[2]==(4.9,9.6) and a.paired[2]==(1.7,10.7)
    assert event(5.1,2,9.99)=='STATIC_PAIR_WAIT'  # 1.95 m/s
    assert event(5.2,2,10.,valid=False)=='DEVICE_OR_RF_INVALID'
    assert a.station_history[2]==(5.1,9.99)
    a.reset(5.3,'UWB_DEVICE_SESSION_CHANGED')
    assert not a.station_history and not a.paired and not a.received
    a.static_start=5.3
    assert event(6.,2,3.)=='STATIC_PAIR_WAIT'
    assert a.transform is None  # rate recovery is never an assertion of range accuracy
    return rows


def policy_checks():
    a=instance('V3')
    a.height_reference=np.array([1.,-.2,0.])
    posts=[(0.,0.),(2.,.08),(4.,.16),(5.2,-.8),(7.,.8)]
    for i,xy in enumerate(posts[:4]):
        a.windows.append(Window(10.+i*20,np.array([*xy,0.]),np.array([4.,19.]),'unassigned'))
    chosen=a.choose_windows(71.)
    validation=[w for w in chosen if w.role=='validation']
    assert len(validation)==1 and validation[0] is not a.windows[-1]
    assert a.geometry_score([w for w in chosen if w.role=='train'])[0]>.12
    a.start=0.
    a.update(121.,121.,np.array([2.,2.,0.]),[])
    assert len(a.windows)==4 and a.history[-2]['state']=='FAILED'
    old=a.windows[0]
    a.update(251.,251.,np.array([2.,2.,0.]),[])
    assert old not in a.windows and a.height_reference is not None
    # Drive the real static-window admission/capacity branch without solving.
    a=instance('V2')
    a.estimate=lambda *args:None
    for i in range(MAX_WINDOWS+3):
        t=10.*i+.1
        q=np.array([1.+i,.65,0.])
        a.static_point=q.copy()
        a.static_start=t
        a.static_poses=[q]
        a.pairs=[(4.,19.)]*6
        a.update(t+3.1,t+3.1,q,[])
        assert len(a.windows)<=MAX_WINDOWS
    assert len(a.windows)==MAX_WINDOWS and any(r['action']=='EXPIRE_CAPACITY' for r in a.window_policy)
    a.reset(WINDOW_LIFE_S+1.,'LIVO_COORDINATE_EPOCH_CHANGED')
    assert not a.windows and a.height_reference is None and not a.holdout_sites


def fit_case(stage, model, yaw_deg, seed=7, height_bias=0.):
    al=instance(stage)
    z=al.tag_z
    al.tag_z+=height_bias
    if model=='narrow' or model=='near_collinear':
        xy=[[3,.1],[6,.1],[9,.1],[12,.1],[16,.1],[19,.1]]
    elif model=='weak_lateral_false_lock':
        xy=[[5.7,.00],[8.,-.20],[11.,.40],[14.,.55],[17.,-.07],[19.,.56]]
    else:
        xy=[[.65,-1.70],[.85,1.8],[3.5,1.81],[9.7,-1.55],[11.0,1.7],
            [17.3,-1.75],[20.9,1.75],[21.55,-1.7]]
    xyz=np.column_stack([xy,np.full(len(xy),z)])
    r=yaw_matrix(math.radians(yaw_deg))
    t=np.array([4.1,-1.9,-.32])
    livo=xyz@r.T+t
    d=np.linalg.norm(xyz[:,None]-ANCHORS,axis=2)
    rng=np.random.default_rng(seed)
    if model=='weak_lateral_false_lock':
        alternative=np.array(xyz)
        alternative[:,1]+=.74
        d=np.linalg.norm(alternative[:,None]-ANCHORS,axis=2)
    if model=='station_bias':
        d[:,0]+=.18
    if model=='varying_bias':
        d[:,1]+=np.linspace(-.30,.30,len(xy))
    if model=='correlated':
        d+=rng.normal(0,.08,(len(xy),1))
    if model=='id2_spike':
        d[1,1]-=3.
    val=(3,5) if len(xy)>6 else (3,)
    al.windows=[Window(float(i)*12,livo[i],d[i],'validation' if i in val else 'train') for i in range(len(xy))]
    al.height_reference=livo[0]
    al.span=float(np.linalg.norm(np.ptp(livo[:,:2],axis=0)))
    al.estimate(float(len(xy))*12)
    status=al.summary()
    if al.transform:
        rnew,tnew=al.transform
        targets=np.array([[0.,0.,z],[11.09,0.,z],[22.18,0.,z]])
        delta=((targets@r.T+t-tnew)@rnew-targets)
        maximum=np.max(abs(delta[:,:2]),axis=0)
        status['max_actual_xy_error_m']=maximum.tolist()
        status['classification']='CORRECT_LOCK' if np.all(maximum<=np.array([.25,.50])) else 'FALSE_LOCK'
    else:
        status['classification']='REFUSED'
    return dict(stage=stage,model=model,yaw_deg=yaw_deg,height_bias_m=height_bias,**{
        ('estimated_yaw_deg' if k=='yaw_deg' else k): v for k,v in status.items()})


def main(output):
    rate_rows=rate_checks()
    policy_checks()
    tests=[]
    for model in ('clean','near_collinear','weak_lateral_false_lock','station_bias','varying_bias','correlated','id2_spike'):
        for heading in (0.,-90.,180.,67.):
            for stage in ('V3','V4'):
                tests.append(fit_case(stage,model,heading))
    for h in (-.10,-.05,-.02,.02,.05,.10):
        for stage in ('V3','V4'):
            tests.append(fit_case(stage,'clean',23.,height_bias=h))
    assert all(x['classification']=='REFUSED' for x in tests if x['model']=='near_collinear' and x['stage']=='V4')
    assert any(x['classification']=='FALSE_LOCK' for x in tests if x['model']=='weak_lateral_false_lock' and x['stage']=='V3')
    assert all(x['classification']=='REFUSED' for x in tests if x['model']=='weak_lateral_false_lock' and x['stage']=='V4')
    assert any(x['classification']=='CORRECT_LOCK' for x in tests if x['model']=='clean' and x['stage']=='V4'),tests[:8]
    if output:
        output.write_text(json.dumps(dict(rate=rate_rows,fits=tests),indent=2,allow_nan=False)+'\n')
    print('PASS trusted station history, bounded reacquisition, timeout retention, geometry and session reset')
    print('PASS V4 correct decisions for strong noiseless geometry and weak/mirror controls')


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--output',type=Path)
    main(p.parse_args().output)
