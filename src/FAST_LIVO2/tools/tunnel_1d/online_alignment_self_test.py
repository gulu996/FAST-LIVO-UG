#!/usr/bin/env python3
"""Known-transform and observability checks for the experimental initializer."""
from collections import Counter
from copy import deepcopy
import argparse
import json
import math
from pathlib import Path

import numpy as np

from online_alignment import OnlineAlignment, predict, yaw_matrix
from selection import TunnelSelector

CONFIG = json.loads(Path(__file__).with_name('uwb3_corridor_experiment.json').read_text())
ANCHORS = np.array([a['position'] for a in CONFIG['anchors']])
Z = CONFIG['online_alignment']['tag_height_above_floor_m']


def known_case(start, yaw, seed=0, noise=0, shape='area', height_error=0,
               fault=None, timeout=False, surveyed_side=None):
    cfg = deepcopy(CONFIG)
    settings = cfg['online_alignment']
    settings['tag_height_above_floor_m'] += height_error
    if surveyed_side is not None:
        settings.update(surveyed_side=surveyed_side,surveyed_side_source='synthetic survey')
    result = OnlineAlignment(cfg, TunnelSelector(cfg), (1.,23.), .10, .05)
    rng = np.random.default_rng(seed)
    rot = yaw_matrix(math.radians(yaw))
    origin = rng.uniform(-10.,10.,3)
    direction = 1 if start[0] < 11 else -1
    # Different measured TAG world trajectories can have any body orientation.
    route = np.array([[0,0], [2.8,0], [1.2,.88], [4.0,.66], [2.3,-.48], [5.0,0.]])
    route[:,0] *= direction
    if start[1] > .6:
        route[:,1] *= -1
    if shape in ('line','static','line_then_area'):
        route[:4 if shape=='line_then_area' else len(route),1] = 0.
    if shape=='line_then_area':
        route = np.vstack((route[:4],[[-2.7,1.7],[-1.5,-.9],[-2.5,-1.1],[2.1,1.8]]))
    if shape=='static':
        route[:] = 0.
    route += start
    sites = np.column_stack((route, np.full(len(route), Z)))
    t, seq = 0., 0
    if timeout:
        result.update(0.,0.,origin,[])
        t = cfg['online_alignment']['timeout_s'] + .1
    for site in sites:
        tag = rot @ site + origin
        for i in range(40):
            t += .1
            k = i%2+1
            seq += 1
            distance=float(np.linalg.norm(site-ANCHORS[k-1])+rng.normal(0.,noise))
            valid=fault!='missing' or k==1
            if fault=='id2_short' and k==2 and i%8==1:
                distance=.33 if i%16==1 else distance-4.5
            event = dict(uid=f'event/{seq}',anchor=k,t=t,stamp_ns=round(t*1e9),range_m=distance,
                         valid=valid,los_quality_ok=True,time_uncertainty_s=.011)
            result.update(t,t,tag,[event])
            if result.transform is not None:
                break
        if result.transform is not None:
            break
    summary=result.summary()
    if result.transform is not None:
        estimated_r, estimated_t = result.transform
        summary['yaw_error_deg'] = math.degrees(math.atan2((rot.T@estimated_r)[1,0], (rot.T@estimated_r)[0,0]))
        summary['translation_error_m'] = (estimated_t-origin).tolist()
        summary['start_tag_error_m'] = float(np.linalg.norm((estimated_r@sites[0]+estimated_t)-(rot@sites[0]+origin)))
    summary.update(seed=seed,input_yaw_deg=yaw,start_xy=list(start),range_noise_m=noise,height_error_m=height_error)
    return result,summary


def main(output):
    x = np.array([.73,5.03,.87])
    points = np.array([[0.,0.,Z],[1.7,-.8,Z],[3.3,.2,Z-.02]])
    _, _, jac = predict(x,points,ANCHORS)
    finite = np.column_stack([((predict(x+e,points,ANCHORS)[1]-predict(x-e,points,ANCHORS)[1]) / 2e-6).ravel()
                              for e in np.eye(3)*1e-6])
    assert np.max(abs(jac-finite))<1e-7
    cases={}
    missing_height=deepcopy(CONFIG)
    missing_height['online_alignment']['initial_floor_z_m']=None
    waiting=OnlineAlignment(missing_height,TunnelSelector(missing_height),(1.,23.),.10,.05)
    waiting.update(1.,1.,np.zeros(3),[])
    assert waiting.state=='WAITING_FOR_SENSORS' and waiting.reason=='MISSING_HEIGHT_PRIOR' and waiting.transform is None
    cases['missing_height']=waiting.summary()
    for index,(start,yaw) in enumerate([((1.7,.4),25),((10.,.4),32),((20.5,.45),-153),((5.,1.05),64),
                                        ((6.,-1.05),48),((4.,-.55),90),((8.,.3),180),((16.,-.45),-90)],2):
        _, s=known_case(start,yaw)
        assert s['state']=='LOCKED' and abs(s['yaw_error_deg'])<1e-5 and s['start_tag_error_m']<1e-6,s
        cases[f'T{index:02d}']=s
    for index,shape in ((11,'static'),(12,'line'),(13,'line_then_area')):
        alignment,s=known_case((4.,-.55),143,shape=shape)
        assert (s['state']=='LOCKED')==(index==13),s
        if index in (12,13):
            assert any(r['reason']=='MIRROR_OR_MULTIPLE_SOLUTIONS' for r in alignment.history),alignment.history
        cases[f'T{index:02d}']=s
    alignment,s=known_case((4.,-.55),143,shape='line',surveyed_side=-1)
    assert s['state']=='LOCKED' and abs(s['yaw_error_deg'])<1e-5,s
    cases['optional_measured_side']=s
    for index,fault in ((14,'id2_short'),(15,'missing')):
        _,s=known_case((4.,-.55),143,fault=fault)
        assert (s['state']=='LOCKED')==(index==14),s
        if index==14:
            assert sum(s['counts'].get(k,0) for k in ('PHYSICAL_RANGE','TWO_SPHERES_INFEASIBLE','RANGE_RATE'))>0,s
            assert s['start_tag_error_m']<1e-5,s
        cases[f'T{index:02d}']=s
    alignment,s=known_case((4.,-.55),-17,timeout=True)
    assert s['state']=='LOCKED' and any(x['state']=='FAILED' for x in alignment.history),s
    cases['T17']=s

    rng=np.random.default_rng(20261204)
    noise=[]
    for seed in range(20):
        _,row=known_case((rng.uniform(1.6,20.6),rng.uniform(-1.2,1.15)),rng.uniform(-180,180),seed)
        assert row['state']=='LOCKED' and abs(row['yaw_error_deg'])<1e-4,row
        cases.setdefault('T10',[]).append(row)
        start=row['start_xy']
        _,row=known_case(start,row['input_yaw_deg'],seed,.05)
        noise.append(row)
    sensitivity=[]
    for height in (-.10,-.05,-.02,0.,.02,.05,.10):
        for seed in range(8):
            _,row=known_case((5.,-.7),137,seed,.04,height_error=height)
            sensitivity.append(row)
    data=dict(deterministic_cases=cases,noise_mc=noise,height_sensitivity=sensitivity)
    if output:
        output.write_text(json.dumps(data,indent=2,allow_nan=False)+'\n')
    print('PASS finite-difference Jacobian, T02–T15 and T17 known geometry, mirror and recovery')
    print('Monte Carlo:',dict(Counter(row['state'] for row in noise)),'of',len(noise))
    print('Height sensitivity:',dict(Counter(row['state'] for row in sensitivity)),'of',len(sensitivity))


def ros_check(out, binary):
    """T18–T20 through the real experimental ROS node, with generated sensor fixtures."""
    import csv
    import signal
    import subprocess
    import time

    from diagnostic_msgs.msg import DiagnosticArray
    from nav_msgs.msg import Odometry
    import rosgraph
    import rospy
    from tf.transformations import quaternion_from_euler
    from uwb_serial_driver.msg import UwbRange, UwbRangeArray

    stages=rosgraph.Master('/alignment_self_test').getSystemState()
    assert {node for stage in stages for _, nodes in stage for node in nodes}<={'/rosout'}
    rospy.init_node('alignment_self_test')
    pose_pub=rospy.Publisher('/backend/livo_odom_raw',Odometry,queue_size=100)
    range_pub=rospy.Publisher('/uwb/ranges',UwbRangeArray,queue_size=100)
    poses, diagnostics = [], []
    subscriptions=[
        rospy.Subscriber('/tunnel_1d_experiment/odom',Odometry,poses.append,queue_size=500),
        rospy.Subscriber('/tunnel_1d_experiment/diagnostics',DiagnosticArray,diagnostics.append,queue_size=500),
    ]
    out.mkdir()
    cfg=deepcopy(CONFIG)
    cfg.pop('yaw_livo_from_uwb_deg')
    cfg.pop('translation_livo_from_uwb_m')
    (out/'config.json').write_text(json.dumps(cfg))
    route=np.array([[4.,-.55],[6.8,-.55],[5.2,.33],[8.,.11],[6.3,-1.03],[9.,-.55]])
    sites=np.column_stack((route,np.full(len(route),Z)))
    samples=[sites[0]]*40
    for first,second in zip(sites,sites[1:]):
        samples.extend(np.linspace(first,second,37)[1:])
        samples.extend([second]*40)
    samples.extend(np.linspace(sites[-1],sites[-1]+[2.,0.,0.],60)[1:])
    origin=np.array([1.7,-4.1,.25])
    rot=yaw_matrix(math.radians(90.))
    arm=np.array(cfg['tag_arm_body_m'])
    recorded=[]
    begin=1700000000000000000
    with (out/'roslaunch.log').open('w') as stream:
        proc=subprocess.Popen(['roslaunch','fast_livo','uwb3_tunnel_experimental.launch',
                               'enable_experiment:=true','alignment_mode:=online_initialize',
                               f'graph_binary:={binary}',f'run_dir:={out}',f'config:={out/"config.json"}'],
                              stdout=stream,stderr=subprocess.STDOUT)
        try:
            deadline=time.monotonic()+10
            while not all(x.get_num_connections()>0 for x in (pose_pub,range_pub,*subscriptions)):
                assert time.monotonic()<deadline and proc.poll() is None
                time.sleep(.05)
            for i, tag in enumerate(samples+[samples[-1]]*8):
                ns=begin+i*100000000
                epoch='odom' if i<len(samples) else 'odom_after_reset'
                msg=Odometry()
                msg.header.stamp=rospy.Time(ns//10**9,ns%10**9)
                msg.header.frame_id,msg.child_frame_id=epoch,'body'
                yaw=-math.pi*.5+.30*math.sin(i*.04)
                drift=max(0.,i-len(samples)+60)*.004
                p=rot @ (tag+[drift,0.,0.])+origin-yaw_matrix(yaw)@arm
                position,orientation=msg.pose.pose.position,msg.pose.pose.orientation
                position.x,position.y,position.z=p
                orientation.x,orientation.y,orientation.z,orientation.w=quaternion_from_euler(0,0,yaw)
                pose_pub.publish(msg)
                recorded.append(msg)
                if i and epoch=='odom':
                    anchor=i%2
                    measured=ns-35_000_000
                    q=tag*.65+samples[i-1]*.35
                    distance=float(np.linalg.norm(q-ANCHORS[anchor]))+cfg['candidate_bias_m'][anchor]
                    obs=UwbRange(anchor_id=anchor+1,source_format='uwb3',protocol_version=1,device_segment=1,
                                 device_session=1,sequence=i,sequence_state='next',valid=True,crc_valid=True,
                                 device_valid=True,time_valid=True,time_consistent=True,status='OK',
                                 distance_m=distance,quality_valid=True,rx_power_dbm=-82.,fp_power_dbm=-84.)
                    event=UwbRangeArray(protocol='uwb3',mapping_state=UwbRangeArray.RELATIVE_VALID,
                                        timestamp_source=UwbRangeArray.TIM5_RELATIVE_LIVOX,
                                        relative_uncertainty_ns=11000000,anchor_imu_stamp_ns=measured,
                                        anchor_host_monotonic_ns=ns-begin,host_measure_monotonic_ns=ns-begin,
                                        host_receive_monotonic_ns=ns-begin+15000000,ranges=[obs])
                    event.header.stamp=rospy.Time(measured//10**9,measured%10**9)
                    range_pub.publish(event)
                time.sleep(.015)
            deadline=time.monotonic()+6
            while len(poses)<len(recorded):
                assert time.monotonic()<deadline and proc.poll() is None, (len(poses),len(recorded))
                time.sleep(.05)
        finally:
            proc.send_signal(signal.SIGINT)
            proc.wait(timeout=12)
    history=list(csv.DictReader((out/'alignment_state_history.csv').open()))
    locks=[r for r in history if r['state']=='LOCKED']
    assert len(locks)==1 and any(r['reason']=='LIVO_COORDINATE_EPOCH_CHANGED' for r in history),history
    lock=float(locks[0]['stamp'])
    audit=list(csv.DictReader((out/'tunnel_1d_experiment.csv').open()))
    unique=lambda rows:{u for r in rows for u in r['uid'].split(';')}
    accepted=[r for r in audit if r['kind']=='graph' and r['decision']=='ACCEPTED']
    assert len(accepted)>0 and len(unique(accepted))==4*len(accepted)
    assert all(int(r['stamp_ns'])*1e-9>lock for r in accepted)
    observed=[r for r in csv.DictReader((out/'alignment_observations.csv').open()) if r['kind']=='event']
    assert not {r['uid'] for r in observed} & unique(accepted)
    max_correction=0.
    for msg,fused in zip(recorded,poses):
        assert msg.header.stamp==fused.header.stamp and msg.header.frame_id==fused.header.frame_id
        a,b=msg.pose.pose,fused.pose.pose
        delta=np.array([b.position.x-a.position.x,b.position.y-a.position.y,b.position.z-a.position.z])
        assert abs(delta@rot[:,1])<1e-10 and delta[2]==0 and a.orientation==b.orientation
        if msg.header.stamp.to_sec()<=lock+1e-6 or msg.header.frame_id=='odom_after_reset':
            assert a==b
        max_correction=max(max_correction,float(np.linalg.norm(delta)))
    assert max_correction>1e-5
    status=[{v.key:v.value for v in m.status[0].values} for m in diagnostics]
    assert any(v['alignment_ready']=='True' for v in status)
    assert status[-1]['alignment_ready']=='False' and status[-1]['absolute_offset_known']=='false'
    evidence=dict(nodes=len(poses),accepted=len(accepted),lock_time=lock,coordinate_epoch_reset=True,
                  max_longitudinal_correction_m=max_correction,diagnostics=status)
    (out/'integration.json').write_text(json.dumps(evidence,indent=2)+'\n')
    print('PASS T18–T20 ROS lock continuity, aligned four-event graph, pose preservation and reset')


if __name__=='__main__':
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output',type=Path)
    parser.add_argument('--ros-run-dir',type=Path)
    parser.add_argument('--graph',type=Path)
    args=parser.parse_args()
    main(args.output)
    if args.ros_run_dir:
        ros_check(args.ros_run_dir,args.graph.resolve())
