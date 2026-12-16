#!/usr/bin/env python3
"""Unit boundaries and three real ROS/UDP loopback cases. Requires an isolated local ROS master."""
import argparse
from datetime import date, datetime, timezone
import json
import math
from pathlib import Path
import re
import signal
import socket
import subprocess
import tempfile
import time
from unittest.mock import patch

from diagnostic_msgs.msg import DiagnosticArray
from fast_livo.msg import GnssStatus, RtkBackendStatus
from gnss_serial_driver.msg import GnssPvtStamped
from nav_msgs.msg import Odometry
import numpy as np
import rosgraph
import rospy
from sensor_msgs.msg import Imu
import yaml

from udp_report_node import (Latest, Origin, POSE_TOPICS, Reporter, gps_week_tow,
                             manual_rotation, payload, utc_to_gps, yaw_value)

CONFIG = Path(__file__).resolve().parents[2]/'config/udp_report.yaml'
FIELDS = ('cmd peopleId x y z relX relY relZ yaw state acc online deviceSeq deviceTime gpsWeek gpsTime').split()


def unit_check(cfg):
    for direction, heading in (((0,1,0),0),((1,0,0),90),((0,-1,0),180),((-1,0,0),270)):
        assert yaw_value(direction,'deg','north_cw')==heading
        assert yaw_value(direction,'deg','east_ccw')==(90-heading)%360
        r=manual_rotation((1,0,0),heading)
        assert abs(yaw_value(r@np.array([1.,0.,0.]),'deg','north_cw')%360-heading)<1e-9
    assert np.allclose(Origin(0.,0.,0.).reverse([6378137*math.radians(.001),0.,0.])[:2],[.001,0.],atol=1e-11)
    assert np.allclose(Origin(35.,90.,20.).reverse([0.,0.,0.]),[35.,90.,20.])
    assert Origin(179.9999,0.,0.).reverse([100.,0.,0.])[0]<-179.99
    t=int(datetime(2017,1,1,tzinfo=timezone.utc).timestamp())*10**9
    assert utc_to_gps(t,18)==(1930,18000)
    assert gps_week_tow(2400,604799.9998)==(2401,0)
    try:
        payload(1,(math.nan,0.,0.),(0.,0.,0.),0.,0,0.,1,(0,0))
    except ValueError:
        pass
    else:
        raise AssertionError('NaN packet')
    table=Latest()
    with patch('udp_report_node.time.monotonic',return_value=1.):
        table.put(1,'first')
    with patch('udp_report_node.time.monotonic',return_value=5.):
        table.put(1,'revision')
    assert table.get(9.,2.) is None and table.get(1.5,2.)=='revision'
    with patch('udp_report_node.socket.socket',side_effect=AssertionError('unexpected socket')):
        try:
            Reporter(dict(cfg,en=True))
        except ValueError as error:
            assert 'non-loopback' in str(error)
        else:
            raise AssertionError('public template must fail closed')
        with patch.object(rospy,'get_param',return_value=True):
            try:
                Reporter(dict(cfg,en=True,allow_public_send=True))
            except ValueError as error:
                assert 'live ROS time' in str(error)
            else:
                raise AssertionError('public output permitted under replay time')
        try:
            Reporter(dict(cfg,en=True,target_ip='127.0.0.1',pose_source='uwb_fused'))
        except ValueError as error:
            assert 'allow_experimental_uwb' in str(error)
        else:
            raise AssertionError('UWB output permitted without explicit opt-in')
        with patch.object(rospy,'get_param',return_value=False):
            try:
                Reporter(dict(cfg,en=True,allow_public_send=True,people_id=1,body_forward_axis='+x'))
            except ValueError as error:
                assert 'origin_longitude' in str(error)
            else:
                raise AssertionError('public output requires a real origin')
    reporter=Reporter.__new__(Reporter)
    reporter.c=dict(cfg,gps_minus_utc_sec=18)
    reporter.gps,reporter.time_policy=Latest(),'system_gps'
    reporter.offset_expiry,reporter.host_sync_checked=date(2018,1,1),-math.inf
    with patch('udp_report_node.time.time_ns',return_value=t):
        with patch('udp_report_node.subprocess.check_output',return_value='yes\n'):
            assert reporter.gps_time(1.)==((1930,18000),'HOST_UTC_TO_GPS')
        with patch('udp_report_node.subprocess.check_output',return_value='no\n'):
            try:
                reporter.gps_time(32.)
            except ValueError as error:
                assert str(error)=='HOST_UTC_NOT_SYNCHRONIZED'
            else:
                raise AssertionError('unsynchronized host UTC used')
    # Verify fixed indoor ENU rotation for initial_heading_deg in {0,90,180,270} and shared reference.
    for hdg, expected_delta in ((0., [0., 10., 1.]), (90., [10., 0., 1.]), (180., [0., -10., 1.]), (270., [-10., 0., 1.])):
        r = manual_rotation((1., 0., 0.), hdg)
        assert np.allclose(r @ np.array([10., 0., 1.]), expected_delta, atol=1e-9)
        assert np.allclose(r @ np.array([0., 0., 0.]), [0., 0., 0.], atol=1e-9)
    # Verify legacy_gui_unlock parameter validation (bounds & allowed state).
    with patch('udp_report_node.socket.socket', side_effect=AssertionError('unexpected socket')):
        base_ok = dict(cfg, en=True, target_ip='127.0.0.1', people_id=2, body_forward_axis='+x',
                       origin_longitude=120., origin_latitude=30., origin_altitude=2., initial_heading_deg=0.)
        for bad_patch in (
            {'legacy_gui_unlock_enabled': 'yes'},
            {'legacy_gui_unlock_frames': 0},
            {'legacy_gui_unlock_frames': 99},
            {'legacy_gui_unlock_state': 0},
            {'legacy_gui_unlock_state': 3},
        ):
            try:
                Reporter(dict(base_ok, **bad_patch))
            except ValueError:
                pass
            else:
                raise AssertionError(f'bad legacy_gui_unlock accepted: {bad_patch}')
    # Verify default template rejects null people_id / origin / heading / forward_axis.
    assert cfg['en'] is False and cfg['allow_public_send'] is False and cfg['legacy_gui_unlock_enabled'] is False
    assert cfg['people_id'] is None and cfg['origin_longitude'] is None and cfg['initial_heading_deg'] is None
    print('PASS cardinals, ENU rotation, WGS84, nonfinite, GPS leap and rollover, stale revisions, public interlock, legacy_gui_unlock validation',flush=True)


def pose(stamp, xyz, graph=False, turn=False):
    m=Odometry(); m.header.stamp=stamp
    m.header.frame_id, m.child_frame_id = ('map' if graph else 'odom'),'body'
    m.pose.pose.position.x,m.pose.pose.position.y,m.pose.pose.position.z=xyz
    m.pose.pose.orientation.w=math.sqrt(.5) if turn else 1.
    m.pose.pose.orientation.z=math.sqrt(.5) if turn else 0.
    return m


def verify(data):
    assert data.startswith(b'{') and data.endswith(b'}') and b'\n' not in data and b'\x00' not in data and b' ' not in data
    row=json.loads(data)
    assert list(row)==FIELDS and row['cmd']=='upload' and row['online'] is True
    for k in ('peopleId','state','deviceSeq','gpsWeek'):
        assert type(row[k]) is int
    for key in ('x','y','z','relX','relY','relZ','yaw','acc','gpsTime'):
        n=8 if key in ('x','y') else 3
        assert type(row[key]) is float and re.search(rb'"'+key.encode()+rb'":-?\d+\.\d{'+str(n).encode()+rb'}(?=[,}])',data)
    assert type(row['deviceTime']) is str
    assert row['deviceTime']==f"{row['gpsWeek']}:{row['gpsTime']:.3f}"
    return row


def integration(cfg,output):
    # The test emits only documentation points to an OS-assigned local port.
    stages = rosgraph.Master('/udp_report_self_test').getSystemState()
    assert {node for stage in stages for _,nodes in stage for node in nodes} <= {'/rosout'}, 'use an empty ROS master'
    rospy.init_node('udp_report_gnss_fixture')
    pubs={key:rospy.Publisher(topic,Odometry,queue_size=1) for key,topic in POSE_TOPICS.items()}
    imu=rospy.Publisher('/livox/imu',Imu,queue_size=1)
    status=rospy.Publisher('/gnss_fusion/status',GnssStatus,queue_size=1)
    gnss_time=rospy.Publisher('/gnss/pvt_local',GnssPvtStamped,queue_size=1)
    back=rospy.Publisher('/rtk_backend/status',RtkBackendStatus,queue_size=1)
    diagnostics=[]
    diag_sub=rospy.Subscriber('/udp_position_reporter/diagnostics',DiagnosticArray,
                              lambda msg: diagnostics.extend(
                                  dict((kv.key,kv.value) for kv in item.values)
                                  for item in msg.status if item.message=='SENT_LOCALLY'))
    packets={}
    virtual_origin=(12.34567891,45.12345678,100.125)
    gnss_origin=Origin(12.,45.,100.)
    raw_poses=((20.,-4.,1.),(22.,-5.,1.2))
    mode_poses={'raw_livo':raw_poses,'uwb_fused':((21.,-4.,1.),(23.5,-5.,1.2)),
                'gnss_fused':((1.2,2.5,.6),(-2.4,5.5,1.8))}
    expected_enu={'raw_livo':((3.,4.,5.),(4.,6.,5.2)),
                  'uwb_fused':((3.,5.,5.),(4.,7.5,5.2)),
                  'gnss_fused':mode_poses['gnss_fused']}
    for mode in POSE_TOPICS:
        diagnostics.clear()
        gnss=mode=='gnss_fused'
        uwb=mode=='uwb_fused'
        captured=[]
        with socket.socket(socket.AF_INET,socket.SOCK_DGRAM) as rx, tempfile.TemporaryDirectory() as d:
            rx.bind(('127.0.0.1',0));rx.setblocking(False)
            cfg_local=dict(cfg,en=True,target_ip='127.0.0.1',target_port=rx.getsockname()[1],people_id=901734,
                           pose_source=mode,allow_experimental_uwb=uwb,origin_mode='gnss' if gnss else 'manual',
                           gnss_adapter_node=rospy.get_name(),
                           origin_longitude=None if gnss else virtual_origin[0],origin_latitude=None if gnss else virtual_origin[1],
                           origin_altitude=None if gnss else virtual_origin[2],initial_heading_deg=0.,initial_east=3.,initial_north=4.,
                           initial_up=5.,body_forward_axis='+x')
            path=Path(d)/'loopback.yaml';path.write_text(yaml.safe_dump({'udp_report':cfg_local}))
            with (output/(mode+'.log')).open('wb') as log:
                proc=subprocess.Popen(['roslaunch','fast_livo','udp_report.launch',f'config:={path}'],stdout=log,stderr=subprocess.STDOUT)
                try:
                    wait_t0=time.monotonic()
                    required=[pubs[mode],imu,diag_sub]
                    if uwb:
                        required.append(pubs['raw_livo'])
                    if gnss:
                        required.extend((status,gnss_time,back))
                    while any(item.get_num_connections()==0 for item in required):
                        if proc.poll() is not None:
                            raise AssertionError(f'UDP reporter stopped for {mode}')
                        if time.monotonic()-wait_t0>10:
                            raise AssertionError(f'UDP reporter did not subscribe for {mode}')
                        time.sleep(.05)
                    start=time.monotonic()
                    while time.monotonic()-start<9 and len(captured)<2:
                        if proc.poll() is not None:
                            raise AssertionError(f'UDP reporter stopped for {mode}')
                        elapsed=time.monotonic()-start
                        stamp=rospy.Time.now()
                        sample=len(captured)
                        if not gnss:
                            pubs['raw_livo'].publish(pose(stamp,raw_poses[sample],turn=bool(sample)))
                        accel=Imu(); accel.header.stamp=stamp;accel.linear_acceleration.z=1.;imu.publish(accel)
                        if uwb and elapsed>=1.4:
                            pubs[mode].publish(pose(stamp,mode_poses[mode][sample],turn=bool(sample)))
                        if gnss:
                            b=RtkBackendStatus(); b.header.stamp=stamp;b.header.frame_id='map';b.initialized=b.alignment_ready=True;b.gnss_factors=3;back.publish(b)
                            g=GnssStatus();g.header.stamp=stamp;g.valid_fix=True;g.raw_quality=GnssStatus.RTK_FIXED;status.publish(g)
                            p=GnssPvtStamped();p.header.stamp=stamp;p.utc_measurement_ns=stamp.to_nsec();p.utc_valid=True
                            p.pvt.time.week,p.pvt.time.tow=2410,123456.25;gnss_time.publish(p)
                            rospy.loginfo_throttle(.25,'[ORIGIN_AVERAGE_SUCCESS] samples=10 origin_lla=[45 12 100]')
                            # Publish the first pose after quality and receiver time have reached the reporter.
                            if elapsed>=.5:
                                pubs[mode].publish(pose(stamp,mode_poses[mode][sample],graph=True,turn=bool(sample)))
                        try:
                            data,_=rx.recvfrom(2048)
                        except BlockingIOError:
                            time.sleep(.04)
                            continue
                        row=verify(data); captured.append(data.decode('ascii'))
                        assert row['peopleId']==cfg_local['people_id'] and row['deviceSeq']==len(captured)
                        assert row['acc']==9.807
                        assert not uwb or elapsed>=1.4,'silent raw fallback'
                        enu=expected_enu[mode][sample]
                        assert tuple(row[k] for k in ('relX','relY','relZ'))==enu,(mode,row)
                        assert row['yaw']==((1.571,0.) if gnss else (0.,4.712))[sample],(mode,row)
                        assert row['state']==(4 if gnss else 0),(mode,row)
                        assert (row['gpsWeek'],row['gpsTime'])==((2410,123456.25) if gnss else (0,0.)),(mode,row)
                        lla=gnss_origin.reverse(enu) if gnss else virtual_origin
                        assert tuple(row[k] for k in 'xyz')==tuple(round(float(value),digits)
                            for value,digits in zip(lla,(8,8,3))),(mode,row)
                    assert len(captured)==2,mode
                    packets[mode]=captured
                    # While fresh IMU and raw positions continue, an absent UWB topic must expire without fallback.
                    if uwb:
                        stop=time.monotonic()
                        while time.monotonic()-stop<3.2:
                            stamp=rospy.Time.now();pubs['raw_livo'].publish(pose(stamp,(22,-4,1.2)))
                            accel.header.stamp=stamp;imu.publish(accel)
                            try:
                                data,_=rx.recvfrom(2048)
                                row=verify(data)
                                assert tuple(row[k] for k in 'xyz')==virtual_origin
                                assert time.monotonic()-stop<=2.15,'stale UWB still sent'
                            except BlockingIOError:
                                pass
                            time.sleep(.04)
                    elif gnss:
                        assert all(json.loads(captured[0])[k]!=json.loads(captured[1])[k] for k in 'xyz')
                    want_diag={'actual_source':mode,'legacy_gui_unlock':'OFF',
                               'real_state':'4' if gnss else '0','reported_state':'4' if gnss else '0',
                               'position_timing':'TIME_UNVERIFIED' if uwb else 'SOURCE_AS_PUBLISHED',
                               'gps_time_source':'GNSS' if gnss else 'ZERO_PLACEHOLDER'}
                    while not any(all(d.get(k)==v for k,v in want_diag.items()) for d in diagnostics):
                        assert time.monotonic()-start<10,(mode,diagnostics)
                        time.sleep(.04)
                finally:
                    proc.send_signal(signal.SIGINT)
                    proc.wait(timeout=10)
        print('PASS ROS to loopback',mode,flush=True)
    # Verify legacy_gui_unlock_enabled sends state=4 for first 5 frames then immediately restores real_state=0,
    # while diagnostics record real_state and reported_state separately.
    diagnostics.clear()
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as rx, tempfile.TemporaryDirectory() as d:
        rx.bind(('127.0.0.1', 0)); rx.setblocking(False)
        cfg_unlock = dict(cfg, en=True, target_ip='127.0.0.1', target_port=rx.getsockname()[1], rate_hz=10.0,
                          people_id=901735, pose_source='raw_livo', origin_mode='manual',
                          origin_longitude=120., origin_latitude=30., origin_altitude=2.,
                          initial_east=0., initial_north=0., initial_up=0.,
                          initial_heading_deg=90., body_forward_axis='+x',
                          legacy_gui_unlock_enabled=True, legacy_gui_unlock_frames=5, legacy_gui_unlock_state=4)
        path = Path(d) / 'unlock.yaml'; path.write_text(yaml.safe_dump({'udp_report': cfg_unlock}))
        with (output / 'legacy_unlock.log').open('wb') as log:
            proc = subprocess.Popen(['roslaunch', 'fast_livo', 'udp_report.launch', f'config:={path}'],
                                    stdout=log, stderr=subprocess.STDOUT)
            try:
                wait_t0 = time.monotonic()
                while any(item.get_num_connections()==0 for item in (pubs['raw_livo'],imu,diag_sub)):
                    if proc.poll() is not None:
                        raise AssertionError('UDP reporter stopped during legacy_gui_unlock test')
                    if time.monotonic() - wait_t0 > 10:
                        raise AssertionError('UDP reporter did not subscribe during legacy_gui_unlock test')
                    time.sleep(.05)
                start = time.monotonic(); unlock_rows = []; unlock_packets = []; seq_pub = 0
                while time.monotonic() - start < 10 and len(unlock_rows) < 7:
                    if proc.poll() is not None:
                        raise AssertionError('UDP reporter stopped during legacy_gui_unlock test')
                    seq_pub += 1
                    stamp = rospy.Time.now()
                    pubs['raw_livo'].publish(pose(stamp, (0.0 + 0.1 * seq_pub, 0.0, 0.0)))
                    accel = Imu(); accel.header.stamp = stamp; accel.linear_acceleration.z = 1.; imu.publish(accel)
                    try:
                        data, _ = rx.recvfrom(2048)
                    except BlockingIOError:
                        time.sleep(.04)
                        continue
                    unlock_rows.append(verify(data))
                    unlock_packets.append(data.decode('ascii'))
                assert len(unlock_rows) >= 7, f'expected >=7 unlock packets, got {len(unlock_rows)}'
                states = [r['state'] for r in unlock_rows[:7]]
                assert states == [4, 4, 4, 4, 4, 0, 0], f'unexpected unlock state sequence: {states}'
                assert all(tuple(r[k] for k in 'xyz')==(120.,30.,2.) for r in unlock_rows)
                assert unlock_rows[-1]['relX'] > unlock_rows[0]['relX'] and unlock_rows[-1]['relY']==0.
                for seq, expected in enumerate(states,1):
                    assert unlock_rows[seq-1]['deviceSeq']==seq
                    while not any(r.get('deviceSeq')==str(seq) for r in diagnostics):
                        assert time.monotonic()-start<10,diagnostics
                        time.sleep(.02)
                    diag=next(r for r in diagnostics if r.get('deviceSeq')==str(seq))
                    assert diag['real_state']=='0' and diag['reported_state']==str(expected),diag
                    assert diag['legacy_gui_unlock']==('ACTIVE' if expected==4 else 'DONE'),diag
                packets['legacy_gui_unlock']=unlock_packets
            finally:
                proc.send_signal(signal.SIGINT)
                proc.wait(timeout=10)
    diag_sub.unregister()
    print('PASS ROS to loopback legacy_gui_unlock (5x state=4 -> state=0)', flush=True)
    result={'packets_seen':{mode:len(rows) for mode,rows in packets.items()},'payloads':packets,
            'legacy_gui_diagnostics':diagnostics}
    (output/'results.json').write_text(json.dumps(result,indent=2)+'\n')


if __name__=='__main__':
    p=argparse.ArgumentParser();p.add_argument('--output',type=Path);args=p.parse_args()
    cfg=yaml.safe_load(CONFIG.read_text())['udp_report'];unit_check(cfg)
    if args.output:
        args.output.mkdir(parents=True,exist_ok=True)
        integration(cfg,args.output)
