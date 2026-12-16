#!/usr/bin/env python3
"""Deterministic two-topic fixtures through the existing node and GTSAM pipe."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import rospy
import yaml
from nav_msgs.msg import Odometry
from tf.transformations import quaternion_from_euler
from uwb_serial_driver.msg import UwbRange, UwbRangeArray

from corridor_parallel import axial_observation
from experiment_config import HISTORICAL_CONFIG, SITE_CONFIG, load_config, range_limits
from online_alignment import yaw_matrix
from online_alignment_replay import replay
from selection import TunnelSelector


def fixture(cfg,start_x,side,heading,sign,kind,travel=10.,drift_rate=0.,profile=None,faults=None):
    rot=yaw_matrix(math.radians(heading))
    shift=np.array([5.,-3.,.24])
    prior = cfg['online_alignment']
    phase_z=prior['tag_height_above_floor_m']+prior['initial_floor_z_m']
    anchors=np.array([a['position'] for a in cfg['anchors']])
    arm=np.array(cfg['tag_arm_body_m'])
    origin=1700000000000000000
    distance_at, duration = profile or (lambda t: min(travel,max(0.,t-3.)),travel+5.)
    faults = faults or {}
    def tag(t):
        travelled=distance_at(t)
        y=side+(.95*math.sin(.66*travelled) if kind=='bend' else 0.)
        return np.array([start_x+sign*travelled,y,phase_z])
    for i in range(round(duration*10)+1):
        t=i*.1
        ns=origin+i*100000000
        measured=ns-35000000
        source=tag(t)
        drift=.023*max(0.,min(5.,t-8.5)) if kind=='good' else drift_rate*max(0.,t-8.5)
        body_yaw=math.radians(heading+103.+12.*math.sin(t))
        p=rot@(source+[sign*drift,0.,0.])+shift-yaw_matrix(body_yaw)@arm
        pose=Odometry()
        pose.header.stamp=rospy.Time(ns//10**9,ns%10**9)
        pose.header.frame_id,pose.child_frame_id='odom','body'
        xyz,quat=pose.pose.pose.position,pose.pose.pose.orientation
        xyz.x,xyz.y,xyz.z=p
        quat.x,quat.y,quat.z,quat.w=quaternion_from_euler(0.,0.,body_yaw)
        yield t,'odom',pose
        if i==0 or kind=='site_faults' and 16.<=t<18.:
            continue
        k=i%2
        timed=tag(t-.035)
        d=float(np.linalg.norm(timed-anchors[k]))+cfg['candidate_bias_m'][k]
        if k==1 and (kind=='bad_id2' or kind=='good' and 10.0<=t<=10.4):
            d=.334
        if kind=='site_faults' and k==1 and 11.<=t<11.4:
            d=.334
        if kind=='site_faults' and k==0 and 13.2<=t<13.3:
            d+=4.
        distance_fault = faults.get(i)
        if distance_fault == 'short':
            d=.334
        elif distance_fault in ('jump','stationary_jump'):
            d+=7. if distance_fault=='jump' else 1.5
        m=UwbRange(anchor_id=k+1,source_format='uwb3',protocol_version=1,device_segment=1,device_session=1,
                   sequence=i,sequence_state='next',valid=True,crc_valid=True,device_valid=True,time_valid=True,
                   time_consistent=True,status='OK',distance_m=d,quality_valid=True,rx_power_dbm=-82.,fp_power_dbm=-84.)
        event=UwbRangeArray(protocol='uwb3', mapping_state=UwbRangeArray.RELATIVE_VALID,
                            timestamp_source=UwbRangeArray.TIM5_RELATIVE_LIVOX,
                            relative_uncertainty_ns=45000000 if distance_fault=='time' else 11000000,
                            anchor_imu_stamp_ns=measured,anchor_host_monotonic_ns=ns-origin,
                            host_measure_monotonic_ns=ns-origin,host_receive_monotonic_ns=ns-origin+15000000,ranges=[m])
        event.header.stamp=rospy.Time(measured//10**9,measured%10**9)
        yield t+.001,'range',event


def check_sites(graph,out):
    site=yaml.safe_load(SITE_CONFIG.read_text())['uwb_tunnel_1d']
    legacy=load_config(HISTORICAL_CONFIG)
    nominal=load_config(SITE_CONFIG)
    for key in ('centerline','anchors','tag_arm_body_m','candidate_bias_m','online_alignment'):
        assert nominal[key]==legacy[key],key
    stats={}
    for length,start,sign,side,yaw,travel,drift in (
        (10.,1.,1,.6,124.,7.5,0.),(22.18,19.8,-1,-1.1,-83.,10.,0.),
        (50.,4.,1,.8,178.,32.,.08),(100.,94.,-1,-1.2,48.,45.,.085),
    ):
        site['baseline_m']=length
        config_path=out/f'{length:g}.yaml'
        config_path.write_text(yaml.safe_dump({'uwb_tunnel_1d':site}))
        config=load_config(config_path)
        limits=range_limits(config)
        assert limits[1][1]>length and limits[2][1]>length
        kind='site_faults' if length==100. else 'site'
        folder=out/f'site_{length:g}'
        result=replay(fixture(config,start,side,yaw,sign,kind,travel,drift),folder,graph,config)
        alignment=result['alignment']
        assert alignment['lock_timestamp'] and result['accepted']>0,result
        assert abs(math.remainder(alignment['yaw_deg']-yaw,360.))<.5,alignment
        with (folder/'state.csv').open() as stream:
            states=list(csv.DictReader(stream))
        factors=[r for i,r in enumerate(states[1:],1) if r['accepted_total']!=states[i-1]['accepted_total']]
        stats[str(length)]={'limits_m':limits,**result}
        if drift:
            final_drift=drift*(travel+5.-8.5)
            assert final_drift>1. and any(float(r['elapsed_s'])>8.5+1./drift for r in factors),result
            correction=float(states[-1]['correction_m'])
            assert abs(sign*final_drift+correction)<final_drift,(final_drift,correction)
            stats[str(length)].update(final_drift_m=sign*final_drift,final_correction_m=correction)
        if kind=='site_faults':
            assert alignment['counts']['PHYSICAL_RANGE']>=1 and alignment['counts']['RANGE_RATE']>=1
            assert any(14.<float(r['elapsed_s'])<16. for r in factors)
            assert any(18.<float(r['elapsed_s'])<20. for r in factors)
            assert not any(16.12<=float(r['elapsed_s'])<18. for r in factors)
    # Restricted LOS begins 5 m from ID1. No room for a 0.334 m slant range.
    site['id1']['los']=[[5.,30.]]
    site['baseline_m']=50.
    config_path=out/'restricted_los.yaml'
    config_path.write_text(yaml.safe_dump({'uwb_tunnel_1d':site}))
    restricted=range_limits(load_config(config_path))
    assert restricted[1][0]>4. and restricted[1][1]<31.
    site['device_range_m']=[.5,15.]
    config_path.write_text(yaml.safe_dump({'uwb_tunnel_1d':site}))
    capped=range_limits(load_config(config_path))
    assert capped[1][1]==15.-site['id1']['bias_m'] and capped[2][1]==15.
    site['id2']['los']=[[35.,50.]]
    config_path.write_text(yaml.safe_dump({'uwb_tunnel_1d':site}))
    try:
        load_config(config_path)
    except ValueError as error:
        assert 'do not overlap' in str(error)
    else:
        raise AssertionError('disjoint LOS should fail site validation')
    (out/'site_results.json').write_text(json.dumps(stats,indent=2)+'\n')
    print('PASS YAML geometry and graph for 10, 22.18, 50, 100 m; gradual drift, short range, jump and dropout recovery')


def check_platform_speeds(graph,out):
    site=yaml.safe_load(SITE_CONFIG.read_text())
    site['uwb_tunnel_1d']['baseline_m']=150.
    # Same vehicle profile for each speed, including stopped operation.
    site['uwb_tunnel_1d']['selection']['max_transport_speed_mps']=15.
    config_path=out/'vehicle_site.yaml'
    config_path.write_text(yaml.safe_dump(site))
    cfg=load_config(config_path)
    motion=TunnelSelector(cfg).motion
    stationary=motion.range_change((0.,20.,0.,.011),(.2,21.5,0.,.011),.05)
    assert stationary<1.5<15.*(.2+.022)
    motion.note_pair({1:(0.,20.),2:(.1,129.)})
    motion.note_pair({1:(.2,22.),2:(.3,127.)})
    assert 9.<motion.speed(.4,.04,0.)<15.
    assert motion.speed(2.,.04,0.)<1.
    motion.note_pair({1:(.4,24.),2:(.5,129.)})
    assert motion.dual_speed is None
    motion.clear()
    timing={v:motion.time_distance(0.,.011,v) for v in (0,2,5,10,15)}
    assert list(timing.values())==sorted(set(timing.values()))
    results={}
    for speed,sign in ((2.,1),(5.,-1),(10.,1),(15.,-1)):
        accel=3.
        rise=speed/accel
        coast=4.
        run=2*rise+coast
        def position(t):
            dt=max(0.,t-3.)
            if dt<rise:
                return .5*accel*dt**2
            if dt<rise+coast:
                return speed*(dt-.5*rise)
            return speed*(rise+coast)-.5*accel*max(0.,run-dt)**2
        cruise_index=math.ceil((3.+rise)*10)
        stop_index=math.ceil((3.+run)*10)
        faults={cruise_index+16:'short',cruise_index+23:'jump',cruise_index+30:'time',
                stop_index+18:'stationary_jump'}
        for label, injected in (('clean',{}),('faults',faults)):
            folder=out/f'vehicle_{speed:g}_{label}'
            stream=fixture(cfg,6. if sign>0 else 144.,.6,42.,sign,'vehicle',
                           profile=(position,3.+run+4.),faults=injected)
            result=replay(stream,folder,graph,cfg)
            assert result['alignment']['lock_timestamp'] is not None and result['accepted']>0,result
            with (folder/'tunnel_1d_experiment.csv').open() as stream:
                audit=list(csv.DictReader(stream))
            factor_rows=[r for r in audit if r['kind']=='graph' and r['decision']=='ACCEPTED']
            factor_sequences={int(uid.rsplit('/',1)[1]) for r in factor_rows for uid in r['uid'].split(';')}
            counts=result['alignment']['counts']
            if not injected:
                assert not any(counts.get(reason) for reason in ('PHYSICAL_RANGE','RANGE_RATE','PAIR_MOTION_BOUND',
                    'TWO_SPHERES_INFEASIBLE','PAIR_AXIAL_SPEED')),result
            else:
                assert not factor_sequences.intersection(faults)
                assert counts.get('PHYSICAL_RANGE',0)>=1 and counts.get('RANGE_RATE',0)>=2,result
                assert result['counts']['NEAREST_ASSOCIATION']==1
                assert max(factor_sequences)>max(faults)
            results[f'{speed:g}_{label}']=result
    (out/'vehicle_results.json').write_text(json.dumps(
        dict(per_range_timing_bound_at_11ms_m=timing,stationary_range_change_limit_m=stationary,runs=results),
        indent=2)+'\n')
    print('PASS 2, 5, 10 and 15 m/s vehicle replays with unchanged timing and stationary/high-speed fault cases')


def main(graph,out):
    cfg=load_config(HISTORICAL_CONFIG)
    cfg['alignment_mode']='corridor_parallel'
    cfg.pop('yaw_livo_from_uwb_deg')
    cfg.pop('translation_livo_from_uwb_m')
    anchors=np.array([a['position'] for a in cfg['anchors']])
    out.mkdir(exist_ok=True)
    # ID1 is sampled 100 ms before ID2 on a trajectory at 2 m/s and 1.4 m off-axis.
    ref=np.array([12.,1.4,.458])
    list_q=np.array([ref-[.20,0.,.012],ref])
    pair=[dict(tag_l=q,range_m=float(np.linalg.norm(q-a)),time_uncertainty_s=.011) for q,a in zip(list_q,anchors)]
    assert abs(axial_observation(pair,ref,np.array([1.,0.,0.]),.458,anchors,2.,2.,.10)[0]-12.)<1e-12
    stats={}
    for name,x,y,yaw,sign,kind in (
        ('forward_off_axis',2.1,.75,123,1,'good'),('reverse_off_axis',19.8,-1.1,-83,-1,'good'),
        ('midpoint_arbitrary_heading',10.5,1.15,178,-1,'good'),
        ('curve_rejected',4.,.3,62,1,'bend'),('single_station_short_rejected',4.,-.6,-27,1,'bad_id2'),
    ):
        result=replay(list(fixture(cfg,x,y,yaw,sign,kind)),out/name,graph,cfg)
        a=result['alignment']
        if kind=='good':
            assert a['lock_timestamp'] is not None and result['accepted']>0,result
            assert abs(math.remainder(a['yaw_deg']-yaw,360.))<.5,a
            q0=yaw_matrix(math.radians(yaw))@np.array([x,y,.458])+np.array([5.,-3.,.24])
            assert abs(np.array(a['corridor_axis_l'])@q0+a['corridor_offset_m']-x)<.05,a
            assert a['full_3d_alignment'] is False and a['counts']['PHYSICAL_RANGE']>0
            assert result['max_correction_m']>1e-5,result
            with (out/name/'tunnel_1d_experiment.csv').open() as stream:
                factors=[int(r['stamp_ns']) for r in csv.DictReader(stream)
                         if r['kind']=='graph' and r['decision']=='ACCEPTED']
            # Station 2 publishes on odd ticks, so node 101 is the first fault.
            fault_start=1700000010100000000
            fault_end=1700000010500000000
            assert any(t<fault_start for t in factors) and any(t>fault_end for t in factors)
            assert not any(fault_start<=t<fault_end for t in factors)
        else:
            assert a['lock_timestamp'] is None and result['accepted']==0,result
        stats[name]=result
    (out/'result.json').write_text(json.dumps(stats,indent=2)+'\n')
    print('PASS asynchronous squared-range transport and five synthetic callback/graph fixtures')
    for mode in ('long_baseline_dist','long_baseline_time'):
        config = load_config(SITE_CONFIG)
        config['baseline'].update(mode=mode, fallback='short_baseline')
        result = replay(fixture(config,4.,.3,62.,1,'site_faults',travel=15.,drift_rate=.04),
                        out/mode,graph,config)
        counts = result['baseline']['counts']
        assert counts['coast'] and counts['short_fallback'] and counts['long_candidates']
        assert result['accepted'] and result['max_step_m'] <= .02500001
    print('PASS long time and distance spans, fresh short fallback and bounded live output')
    check_sites(graph,out)
    check_platform_speeds(graph,out)


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--graph',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    a=p.parse_args()
    main(a.graph.resolve(),a.out)
