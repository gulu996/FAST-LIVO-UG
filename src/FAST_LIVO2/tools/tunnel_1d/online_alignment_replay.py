#!/usr/bin/env python3
"""Replay only the recorded odometry and UWB topics through the actual node and graph."""
import argparse
from collections import Counter
from copy import deepcopy
import csv
import json
import math
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import rosbag
import rospy
from tf.transformations import quaternion_from_euler, quaternion_matrix, quaternion_multiply

from experiment_config import SITE_CONFIG, load_config
from online_alignment import yaw_matrix
from uwb3_experimental_node import DEADLINE_S, Experiment, pose_parts


def reframe(msg, angle, offset):
    """Pose covariance uses parent-frame axes; Odometry twist is in child_frame_id."""
    result = deepcopy(msg)
    position, quat = pose_parts(msg)
    rot = yaw_matrix(angle)
    p, q = result.pose.pose.position, result.pose.pose.orientation
    p.x,p.y,p.z = rot @ position + offset
    q.x,q.y,q.z,q.w = quaternion_multiply(quaternion_from_euler(0.,0.,angle),quat)
    jac = np.zeros((6,6))
    jac[:3,:3] = jac[3:,3:] = rot
    result.pose.covariance = (jac @ np.array(msg.pose.covariance).reshape(6,6) @ jac.T).ravel().tolist()
    return result


def open_experiment(config, out, binary, sinks):
    params = {'~audit_csv':str(out/'tunnel_1d_experiment.csv'),'~graph_binary':str(binary)}
    with patch.multiple(rospy,get_param=params.__getitem__,Subscriber=lambda *_,**__:None,
                        Publisher=lambda name,*_,**__:SimpleNamespace(publish=sinks.get(name,lambda _:None))):
        return Experiment(config)


def replay(stream, out, binary, config, start=0., angle_deg=0., shift=(0.,0.,0.)):
    out.mkdir()
    odom, raw, arrivals, diagnostics = [], [], [], []
    sinks={'~odom':odom.append,'~diagnostics':diagnostics.append}
    experiment = open_experiment(config,out,binary,sinks)
    discarded_before_start = 0
    try:
        for wall,kind,msg in stream:
            if wall < start:
                discarded_before_start += 1
                continue
            while experiment.nodes and wall-experiment.nodes[0][0]>=DEADLINE_S:
                experiment.finalize(experiment.nodes.popleft())
            if kind=='odom':
                if angle_deg or any(shift):
                    msg = reframe(msg,math.radians(angle_deg),np.array(shift))
                raw.append(msg)
                arrivals.append(wall)
            experiment.accept_input(wall,kind,msg)
        while experiment.nodes:
            experiment.finalize(experiment.nodes.popleft())
    finally:
        if experiment.graph:
            experiment.graph.close()
        experiment.close_outputs()

    assert not experiment.graph_fault and not experiment.input_fault
    ns = [msg.header.stamp.to_nsec() for msg in raw]
    assert [msg.header.stamp.to_nsec() for msg in odom]==ns
    a = np.array([np.r_[pose_parts(m)[0],pose_parts(m)[1]] for m in raw])
    b = np.array([np.r_[pose_parts(m)[0],pose_parts(m)[1]] for m in odom])
    assert np.array_equal(a[:,2:],b[:,2:])
    assert all(x.pose.covariance==y.pose.covariance and x.twist==y.twist for (x,y) in zip(raw,odom))
    with (out/'tunnel_1d_experiment.csv').open() as stream:
        audit = list(csv.DictReader(stream))
    positions = [row for row in audit if row['kind']=='position']
    accepted = [row for row in audit if row['kind']=='graph' and row['decision']=='ACCEPTED']
    event_uids = [uid for row in accepted for uid in row['uid'].split(';')]
    assert len(set(event_uids))==len(event_uids)==4*len(accepted)
    mode = config['alignment_mode']
    locked = mode=='fixed_transform' or experiment.alignment.lock_stamp is not None
    correction = np.array([float(row['correction_m']) for row in positions])
    if locked:
        axis=experiment.axis
        assert np.max(np.abs((b[:,:3]-a[:,:3])@[-axis[1],axis[0],0.]))<1e-12
    if mode!='fixed_transform':
        init_events=(experiment.alignment.initialization_events if mode=='corridor_parallel'
                     else experiment.alignment.seen)
        assert init_events.isdisjoint(event_uids)
        if locked:
            pre = np.asarray(ns)*1e-9 <= experiment.alignment.lock_stamp+5e-7
            assert np.array_equal(a[pre],b[pre]) and not np.any(correction[pre])
            assert all(int(row['stamp_ns'])*1e-9>experiment.alignment.lock_stamp for row in accepted)
        else:
            assert np.array_equal(a,b) and not accepted
    for m in diagnostics:
        v={kv.key:kv.value for kv in m.status[0].values}
        assert v['time_sync_status'].endswith('TIME_UNVERIFIED') and v['absolute_offset_known']=='false'
        assert v['alignment_mode']==mode
    elapsed=(np.array(ns,dtype=np.int64)-ns[0])*1e-9
    accept_times=[elapsed[int(r['node'])] for r in accepted]
    with (out/'state.csv').open('w',newline='') as sink:
        writer=csv.writer(sink)
        writer.writerow(('stamp_ns','bag_s','elapsed_s','accepted_total','correction_m','abs_step_m','state'))
        for i,(row,step) in enumerate(zip(positions,np.r_[0.,abs(np.diff(correction))])):
            writer.writerow((ns[i],arrivals[i],elapsed[i],row['accepted_total'],correction[i],step,row['decision']))
    counts=Counter(row['decision'] for row in audit if row['kind']!='position')
    info=dict(mode=mode,start_bag_s=start,frame_yaw_deg=angle_deg,frame_translation_m=list(shift),
              odom=len(odom),uwb_received=experiment.input_uwb_count,discarded_before_start=discarded_before_start,
              accepted=len(accepted),unique_factor_events=len(event_uids),diagnostics=len(diagnostics),
              first_factor_elapsed_s=accept_times[0] if accept_times else None,
              max_factor_gap_s=float(max(np.diff(accept_times))) if len(accept_times)>1 else None,
              max_correction_m=float(max(abs(correction))),max_step_m=float(max(abs(np.diff(correction)))),
              counts=dict(counts))
    if experiment.selector.baseline.long or experiment.output.smooth:
        info['baseline'] = experiment.selector.baseline.summary()
    if experiment.alignment:
        info['alignment']=experiment.alignment.summary()
        info['alignment']['lock_elapsed_s']=None if not locked else experiment.alignment.lock_stamp-ns[0]*1e-9
    (out/'summary.json').write_text(json.dumps(info,indent=2,allow_nan=False)+'\n')
    return info


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--bag',type=Path,required=True)
    cli.add_argument('--graph',type=Path,required=True)
    cli.add_argument('--out',type=Path,required=True)
    cli.add_argument('--config',type=Path,default=SITE_CONFIG)
    cli.add_argument('--alignment-mode')
    cli.add_argument('--start',type=float,default=0.,help='start in bag-relative seconds')
    cli.add_argument('--historical-matrix',action='store_true',help='run the old comparison with an explicit fixed-transform JSON')
    args=cli.parse_args()
    cfg=load_config(args.config, args.alignment_mode)
    if args.historical_matrix and cfg['alignment_mode']!='fixed_transform':
        cli.error('--historical-matrix requires the historical fixed-transform configuration')
    args.graph=args.graph.resolve()
    odom='/backend/livo_odom_raw'
    with rosbag.Bag(str(args.bag)) as bag:
        t0=bag.get_start_time()
        stream=[(t.to_sec()-t0,'odom' if topic==odom else 'range',msg)
                for topic,msg,t in bag.read_messages([odom,'/uwb/ranges'])]
    if not args.historical_matrix:
        result=replay(stream,args.out,args.graph,cfg,start=args.start)
        print('poses',result['odom'],'factors',result['accepted'],result.get('alignment',{}).get('state'))
        return
    args.out.mkdir(exist_ok=True)
    results={}
    for name,mode,t,yaw,shift,floor in [
        ('B_fixed','fixed_transform',0.,0.,(0.,0.,0.),0.),
        ('C_online','online_initialize',0.,0.,(0.,0.,0.),0.),
        ('C_rot30','online_initialize',0.,30.,(2.4,-5.,.7),0.),
        ('C_rot90','online_initialize',0.,90.,(-10.,3.,-.8),0.),
        ('C_rot180','online_initialize',0.,180.,(.3,3.,.2),0.),
        ('C_rotm90','online_initialize',0.,-90.,(1.,4.,-.3),0.),
        ('C_restart_P3','online_initialize',53.,90.,(2.,3.,-.5),0.),
        ('C_restart_P7','online_initialize',179.,-90.,(-2.,1.,.5),-.02),
    ]:
        local=deepcopy(cfg)
        local['alignment_mode']=mode
        if mode=='online_initialize':
            local.pop('yaw_livo_from_uwb_deg')
            local.pop('translation_livo_from_uwb_m')
            local['online_alignment']['initial_floor_z_m']=floor
        results[name]=replay(stream,args.out/name,args.graph,local,t,yaw,shift)
        print(name,results[name]['odom'],results[name]['accepted'],results[name].get('alignment',{}).get('state'),flush=True)
    # A is the unmodified raw LIVO stream saved by B; both use the exact same input poses.
    (args.out/'A_raw_livo.tum').write_bytes((args.out/'B_fixed'/'livo_raw_online.tum').read_bytes())
    base=results['C_online']['alignment']
    for name,run in results.items():
        if not name.startswith('C_rot'):
            continue
        alignment=run['alignment']
        assert alignment['state']==base['state'] and run['accepted']==results['C_online']['accepted']
        assert abs(run['max_correction_m']-results['C_online']['max_correction_m'])<1e-6
        if base['state']=='LOCKED':
            rot=yaw_matrix(math.radians(run['frame_yaw_deg']))
            expect=rot @ base['translation_m']+run['frame_translation_m']
            assert np.linalg.norm(expect-alignment['translation_m'])<1e-5
            assert abs(math.remainder(base['yaw_deg']+run['frame_yaw_deg']-alignment['yaw_deg'],360.))<1e-4
            assert alignment['lock_timestamp']==base['lock_timestamp']
    (args.out/'replay_runs.json').write_text(json.dumps(results,indent=2,allow_nan=False)+'\n')


if __name__=='__main__':
    main()
