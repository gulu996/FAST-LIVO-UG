#!/usr/bin/env python3
"""Deterministic two-topic fixtures through the existing node and GTSAM pipe."""
import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np
import rospy
from nav_msgs.msg import Odometry
from tf.transformations import quaternion_from_euler
from uwb_serial_driver.msg import UwbRange, UwbRangeArray

from corridor_parallel import axial_observation
from online_alignment import yaw_matrix
from online_alignment_replay import replay


CFG=Path(__file__).with_name('uwb3_corridor_experiment.json')


def fixture(cfg,start_x,side,heading,sign,kind):
    rot=yaw_matrix(math.radians(heading))
    shift=np.array([5.,-3.,.24])
    phase_z=.458
    anchors=np.array([a['position'] for a in cfg['anchors']])
    arm=np.array(cfg['tag_arm_body_m'])
    origin=1700000000000000000
    def tag(t):
        travelled=min(10.,max(0.,t-3.))
        y=side+(.95*math.sin(.66*travelled) if kind=='bend' else 0.)
        return np.array([start_x+sign*travelled,y,phase_z])
    for i in range(151):
        t=i*.1
        ns=origin+i*100000000
        measured=ns-35000000
        source=tag(t)
        drift=.023*max(0.,min(5.,t-8.5)) if kind=='good' else 0.
        body_yaw=math.radians(heading+103.+12.*math.sin(t))
        p=rot@(source+[sign*drift,0.,0.])+shift-yaw_matrix(body_yaw)@arm
        pose=Odometry()
        pose.header.stamp=rospy.Time(ns//10**9,ns%10**9)
        pose.header.frame_id,pose.child_frame_id='odom','body'
        xyz,quat=pose.pose.pose.position,pose.pose.pose.orientation
        xyz.x,xyz.y,xyz.z=p
        quat.x,quat.y,quat.z,quat.w=quaternion_from_euler(0.,0.,body_yaw)
        yield t,'odom',pose
        if i==0:
            continue
        k=i%2
        timed=tag(t-.035)
        d=float(np.linalg.norm(timed-anchors[k]))+cfg['candidate_bias_m'][k]
        if k==1 and (kind=='bad_id2' or kind=='good' and 10.0<=t<=10.4):
            d=.334
        m=UwbRange(anchor_id=k+1,source_format='uwb3',protocol_version=1,device_segment=1,device_session=1,
                   sequence=i,sequence_state='next',valid=True,crc_valid=True,device_valid=True,time_valid=True,
                   time_consistent=True,status='OK',distance_m=d,quality_valid=True,rx_power_dbm=-82.,fp_power_dbm=-84.)
        event=UwbRangeArray(protocol='uwb3', mapping_state=UwbRangeArray.RELATIVE_VALID,
                            timestamp_source=UwbRangeArray.TIM5_RELATIVE_LIVOX,relative_uncertainty_ns=11000000,
                            anchor_imu_stamp_ns=measured,anchor_host_monotonic_ns=ns-origin,
                            host_measure_monotonic_ns=ns-origin,host_receive_monotonic_ns=ns-origin+15000000,ranges=[m])
        event.header.stamp=rospy.Time(measured//10**9,measured%10**9)
        yield t+.001,'range',event


def main(graph,out):
    cfg=json.loads(CFG.read_text())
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


if __name__=='__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--graph',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    a=p.parse_args()
    main(a.graph.resolve(),a.out)
