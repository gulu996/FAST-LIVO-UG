#!/usr/bin/env python3
"""ROS1 pose-to-UDP adapter. It never feeds a localization estimator."""
from datetime import date, datetime, timezone
import ipaddress
import math
from pathlib import Path
import re
import socket
import subprocess
import threading
import time

import numpy as np
import rospy
import yaml
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from fast_livo.msg import GnssStatus, RtkBackendStatus
from geometry_msgs.msg import TransformStamped
from gnss_serial_driver.msg import GnssPvtStamped
from nav_msgs.msg import Odometry
from rosgraph_msgs.msg import Log
from sensor_msgs.msg import Imu
from std_msgs.msg import String
from tf.transformations import quaternion_matrix

POSE_TOPICS = {'raw_livo': '/backend/livo_odom_raw', 'uwb_fused': '/tunnel_1d_experiment/odom',
               'gnss_fused': '/rtk_backend/optimized_odom'}
GPS_EPOCH_UNIX = 315964800
WEEK_MS = 604800000
# WGS84 constants and Bowring inverse, as in gnss_serial_driver/gnss_math.cpp.
A, F = 6378137.0, 1/298.257223563
B, E2 = A*(1-F), F*(2-F)
E_PRIME2 = (A*A-B*B)/(B*B)


def number(value):
    if type(value) not in (int, float) or not math.isfinite(value):
        raise ValueError('expected a finite number')
    return float(value)


def finite_vec(values):
    return np.array([number(value) for value in values])


class Origin:
    def __init__(self, lon, lat, altitude):
        self.lla = finite_vec((lon, lat, altitude))
        if abs(lat)>90 or abs(lon)>180:
            raise ValueError('latitude or longitude out of range')
        p, l = map(math.radians, (lat, lon))
        sp, cp, sl, cl = math.sin(p), math.cos(p), math.sin(l), math.cos(l)
        n = A/math.sqrt(1-E2*sp*sp)
        self.ecef = np.array([(n+altitude)*cp*cl, (n+altitude)*cp*sl, (n*(1-E2)+altitude)*sp])
        self.enu = np.array([[-sl,cl,0],[-sp*cl,-sp*sl,cp],[cp*cl,cp*sl,sp]])

    def reverse(self, xyz):
        x, y, z = self.ecef + self.enu.T @ xyz
        horizontal = math.hypot(x,y)
        if horizontal < 1e-9:
            if abs(z) < 1e-9:
                raise ValueError('undefined geodetic origin at Earth center')
            return float(self.lla[0]), math.copysign(90.,z), abs(z)-B
        lon = math.atan2(y,x)
        t = math.atan2(z*A,horizontal*B)
        lat = math.atan2(z+E_PRIME2*B*math.sin(t)**3,horizontal-E2*A*math.cos(t)**3)
        sin, cos = math.sin(lat), math.cos(lat)
        height = horizontal*cos+z*sin - A*math.sqrt(1-E2*sin*sin)
        return math.degrees(lon),math.degrees(lat),height


def planar_heading(v):
    if math.hypot(v[0],v[1]) < 1e-6:
        raise ValueError('device forward axis has no horizontal projection')
    return math.atan2(v[0],v[1])


def yaw_value(forward, unit, convention):
    yaw = planar_heading(forward)
    if convention=='east_ccw':
        yaw = math.pi/2-yaw
    yaw %= math.tau
    return math.degrees(yaw) if unit=='deg' else yaw


def manual_rotation(forward, heading_deg):
    change = planar_heading(forward)-math.radians(heading_deg)
    s, c = math.sin(change), math.cos(change)
    return np.array([[c,-s,0],[s,c,0],[0,0,1]])


def gps_week_tow(week, tow):
    if type(week) is not int or week<1 or not 0<=number(tow)<604800:
        raise ValueError('invalid receiver GPS time')
    return divmod(week*WEEK_MS+int(round(tow*1000)),WEEK_MS)


def utc_to_gps(utc_ns, offset):
    ms = (utc_ns+(offset-GPS_EPOCH_UNIX)*10**9+500000)//1000000
    if ms<0:
        raise ValueError('UTC is before GPS epoch')
    return divmod(ms,WEEK_MS)


def payload(ident, lla, xyz, yaw, state, acc, seq, gps):
    lon,lat,alt = lla
    x,y,z = xyz
    if not all(math.isfinite(v) for v in (lon,lat,alt,x,y,z,yaw,acc)):
        raise ValueError('nonfinite packet')
    week,tow_ms = gps
    tow = f'{tow_ms//1000}.{tow_ms%1000:03d}'
    return (f'{{"cmd":"upload","peopleId":{ident},"x":{lon:.8f},"y":{lat:.8f},"z":{alt:.3f},'
            f'"relX":{x:.3f},"relY":{y:.3f},"relZ":{z:.3f},"yaw":{yaw:.3f},"state":{state},'
            f'"acc":{acc:.3f},"online":true,"deviceSeq":{seq},"deviceTime":"{week}:{tow}",'
            f'"gpsWeek":{week},"gpsTime":{tow}}}').encode('ascii')


def rotation(q):
    v = finite_vec((q.x,q.y,q.z,q.w))
    if abs(np.linalg.norm(v)-1)>0.01:
        raise ValueError('invalid pose quaternion')
    return quaternion_matrix(v)[:3,:3]


class Latest:
    """Timeout is monotonic. Equal-stamp pose revisions do not refresh freshness."""
    def __init__(self):
        self.stamp = 0
        self.progress = -math.inf
        self.value = None

    def put(self, stamp, value):
        if stamp<self.stamp or stamp<=0:
            return
        if stamp>self.stamp:
            self.stamp,self.progress = stamp,time.monotonic()
        self.value = value

    def get(self, now, max_age):
        return self.value if now-self.progress<=max_age else None


class Reporter:
    def __init__(self, cfg):
        self.c = cfg
        address = ipaddress.IPv4Address(cfg['target_ip'])
        if address.is_unspecified or address.is_multicast or int(address) == 0xffffffff:
            raise ValueError('target must be a unicast IPv4 address')
        self.loopback = address.is_loopback
        self.target = str(address),cfg['target_port']
        self.source = cfg['pose_source']
        self.gnss = self.source=='gnss_fused'
        if self.source not in POSE_TOPICS or cfg['origin_mode']!=('gnss' if self.gnss else 'manual'):
            raise ValueError('gnss_fused requires origin_mode=gnss; local sources require manual')
        if not self.loopback and (cfg['allow_public_send'] is not True or rospy.get_param('/use_sim_time',False)):
            raise ValueError('non-loopback output needs explicit approval and live ROS time')
        if self.source=='uwb_fused' and cfg['allow_experimental_uwb'] is not True:
            raise ValueError('explicit allow_experimental_uwb required')
        if type(cfg['people_id']) is not int or cfg['people_id']<=0:
            raise ValueError('configure assigned people_id')
        if type(self.target[1]) is not int or not 0<self.target[1]<=65535:
            raise ValueError('invalid UDP port')
        if any(number(cfg[k])<=0 for k in ('rate_hz','max_imu_age_sec','max_pose_age_sec','max_gnss_age_sec')):
            raise ValueError('reporting rate and age limits must be positive')
        axis = cfg['body_forward_axis']
        if axis not in ('+x','-x','+y','-y','+z','-z'):
            raise ValueError('configure measured body_forward_axis')
        self.axis = np.eye(3)['xyz'.index(axis[1])] * (1 if axis[0]=='+' else -1)
        if cfg['yaw_unit'] not in ('rad','deg') or cfg['yaw_convention'] not in ('north_cw','east_ccw'):
            raise ValueError('invalid yaw convention')
        self.imu_scale = {'g':9.80665,'m_s2':1.}[cfg['imu_acceleration_unit']]
        self.time_policy = cfg['missing_gnss_time']
        if self.time_policy not in ('zero','system_gps'):
            raise ValueError('invalid missing_gnss_time')
        self.offset_expiry = None
        self.host_sync, self.host_sync_checked = False, -math.inf
        if self.time_policy=='system_gps' and cfg['host_utc_trusted'] is True:
            seconds = cfg['gps_minus_utc_sec']
            if type(seconds) is not int or not 0<=seconds<60:
                raise ValueError('configure verified GPS−UTC offset')
            self.offset_expiry = date.fromisoformat(cfg['gps_offset_valid_until'])
        positions = [cfg['origin_'+k] for k in ('longitude','latitude','altitude')]
        if any(v is None for v in positions) and not (self.gnss and all(v is None for v in positions)):
            raise ValueError('configure origin_longitude, origin_latitude and origin_altitude together')
        self.origin = None if self.gnss and all(v is None for v in positions) else Origin(*positions)
        self.origin_conflict = False
        if self.gnss and rospy.get_param('/gnss_adapter/origin_mode','')=='manual':
            lat,lon,h = rospy.get_param('/gnss_adapter/origin_lla')
            self.set_gnss_origin(Origin(lon,lat,h))
        if not self.gnss:
            if cfg['initial_heading_deg'] is None:
                raise ValueError('configure measured initial_heading_deg')
            self.heading = number(cfg['initial_heading_deg'])
            if not 0<=self.heading<360:
                raise ValueError('initial heading must be in [0,360)')
            self.initial = finite_vec(cfg['initial_'+k] for k in ('east','north','up'))
        unlock_en = cfg.get('legacy_gui_unlock_enabled', False)
        if type(unlock_en) is not bool:
            raise ValueError('legacy_gui_unlock_enabled must be boolean')
        unlock_frames = cfg.get('legacy_gui_unlock_frames', 5)
        if type(unlock_frames) is not int or not 1 <= unlock_frames <= 20:
            raise ValueError('legacy_gui_unlock_frames must be an integer in [1,20]')
        unlock_state = cfg.get('legacy_gui_unlock_state', 4)
        if type(unlock_state) is not int or unlock_state not in (4, 5):
            raise ValueError('legacy_gui_unlock_state must be 4 or 5')
        self.legacy_unlock = unlock_en
        self.legacy_unlock_frames = unlock_frames
        self.legacy_unlock_state = unlock_state
        self.legacy_unlock_sent = 0
        self.reference = None
        self.lock = threading.Lock()
        self.poses = {key:Latest() for key in POSE_TOPICS}
        self.imu,self.status,self.pvt_state,self.gps,self.backend,self.map_tf = (Latest() for _ in range(6))
        self.seq = 0
        self.socket = socket.socket(socket.AF_INET,socket.SOCK_DGRAM)
        self.socket.setblocking(False)
        self.diag = rospy.Publisher('~diagnostics',DiagnosticArray,queue_size=1,latch=True)
        self.sent = rospy.Publisher('~last_payload',String,queue_size=1)
        sources = {self.source}
        if not self.gnss or cfg['fallback_to_raw'] is True:
            sources.add('raw_livo')
        self.subscribers = [rospy.Subscriber(POSE_TOPICS[key],Odometry,self.on_pose,key,queue_size=1) for key in sources]
        self.subscribers.extend([
            rospy.Subscriber(cfg['imu_topic'],Imu,self.on_imu,queue_size=1),
            rospy.Subscriber(cfg['gnss_status_topic'],GnssStatus,self.on_status,queue_size=1),
            rospy.Subscriber(cfg['gnss_time_topic'],GnssPvtStamped,self.on_gps,queue_size=1)])
        if self.gnss:
            self.subscribers.append(rospy.Subscriber('/rtk_backend/status',RtkBackendStatus,self.on_backend,queue_size=1))
            self.subscribers.append(rospy.Subscriber('/rosout',Log,self.on_origin_log,queue_size=10))
            if cfg['fallback_to_raw'] is True:
                self.subscribers.append(rospy.Subscriber('/rtk_backend/map_to_odom',TransformStamped,self.on_tf,queue_size=1))

    def set_gnss_origin(self, origin):
        if self.origin is not None and np.linalg.norm(self.origin.ecef-origin.ecef)>.05:
            self.origin_conflict = True
        else:
            self.origin = origin

    def on_origin_log(self, msg):
        if msg.name!=self.c['gnss_adapter_node']:
            return
        match = re.match(r'^\[(?:GNSS_ADAPTER_ORIGIN\] mode=\w+ lla|ORIGIN_AVERAGE_SUCCESS\] samples=\d+ origin_lla)=\[([^\]]+)\]',msg.msg)
        if match:
            try:
                lat,lon,h = map(float,match[1].split())
                origin = Origin(lon,lat,h)
            except ValueError:
                return
            with self.lock:
                self.set_gnss_origin(origin)

    def on_pose(self,msg,source):
        stamp = msg.header.stamp.to_nsec()
        p,q = msg.pose.pose.position,msg.pose.pose.orientation
        try:
            frame = 'map' if source=='gnss_fused' else 'odom'
            if (msg.header.frame_id,msg.child_frame_id)!=(frame,'body'):
                raise ValueError('unexpected pose frame')
            pos,rot = finite_vec((p.x,p.y,p.z)),rotation(q)
        except ValueError:
            pos,rot = None,None
        with self.lock:
            self.poses[source].put(stamp,(pos,rot) if pos is not None else None)
            if source=='raw_livo' and not self.gnss and self.reference is None and pos is not None and stamp>0:
                try:
                    self.reference = pos,manual_rotation(rot@self.axis,self.heading)
                except ValueError:
                    pass

    def on_imu(self,msg):
        a = msg.linear_acceleration
        accel = math.hypot(math.hypot(a.x,a.y),a.z)*self.imu_scale
        with self.lock:
            self.imu.put(msg.header.stamp.to_nsec(),accel if math.isfinite(accel) else None)

    def on_status(self,msg):
        # Send actual receiver quality using NMEA GGA conventions, not backend enum 3/5.
        quality = {1:1,2:2,3:5,4:4}.get(msg.raw_quality,0) if msg.valid_fix else 0
        with self.lock:
            self.status.put(msg.header.stamp.to_nsec(),quality)

    def on_gps(self,msg):
        pvt = msg.pvt
        gps = None
        if msg.utc_valid and msg.utc_measurement_ns>0:
            try:
                gps = gps_week_tow(pvt.time.week,pvt.time.tow)
            except ValueError:
                pass
        state = 0
        if pvt.valid_fix and pvt.fix_type in (2,3,4):
            state = {1:5,2:4}.get(pvt.carr_soln,2 if pvt.diff_soln else 1)
        with self.lock:
            stamp = msg.header.stamp.to_nsec()
            if stamp < self.pvt_state.stamp or stamp<=0:
                return
            self.pvt_state.put(stamp,state)
            if gps is None:
                self.gps.value = None
            else:
                self.gps.put(msg.utc_measurement_ns,gps)

    def on_backend(self,msg):
        good = (msg.header.frame_id=='map' and msg.initialized and msg.alignment_ready and msg.gnss_factors>0 and not msg.backend_error)
        with self.lock:
            self.backend.put(msg.header.stamp.to_nsec(),good)

    def on_tf(self,msg):
        try:
            if (msg.header.frame_id,msg.child_frame_id)!=('map','odom'):
                raise ValueError('unexpected transform frames')
            p = msg.transform.translation
            transform = finite_vec((p.x,p.y,p.z)),rotation(msg.transform.rotation)
        except ValueError:
            transform = None
        with self.lock:
            self.map_tf.put(msg.header.stamp.to_nsec(),transform)

    def choose(self,now):
        age = self.c['max_pose_age_sec']
        selected = self.poses[self.source].get(now,age)
        actual = self.source
        if self.gnss and (self.origin is None or self.origin_conflict or not self.backend.get(now,age)):
            raise ValueError('GNSS_ORIGIN_OR_ALIGNMENT_UNVERIFIED')
        if selected is None and self.source!='raw_livo' and self.c['fallback_to_raw'] is True:
            selected = self.poses['raw_livo'].get(now,age)
            actual = 'raw_livo'
        if selected is None:
            raise ValueError('POSE_UNINITIALIZED_STALE_OR_INVALID')
        pos,rot = selected
        if self.gnss and actual=='raw_livo':
            transform = self.map_tf.get(now,age)
            if transform is None:
                raise ValueError('NO_FRESH_MAP_TO_ODOM_FOR_FALLBACK')
            offset,frame_rot = transform
            xyz,forward = offset+frame_rot@pos,frame_rot@rot@self.axis
        elif self.gnss:
            xyz,forward = pos,rot@self.axis
        else:
            if self.reference is None:
                raise ValueError('WAIT_SHARED_RAW_LIVO_REFERENCE')
            p0,frame_rot = self.reference
            xyz,forward = self.initial+frame_rot@(pos-p0),frame_rot@rot@self.axis
        return actual,xyz,forward

    def gps_time(self,now):
        gps = self.gps.get(now,self.c['max_gnss_age_sec'])
        if gps is not None:
            return gps,'GNSS'
        if self.time_policy=='zero':
            if self.loopback or self.c['zero_time_confirmed'] is True:
                return (0,0),'ZERO_PLACEHOLDER'
            raise ValueError('ZERO_TIME_NOT_CONFIRMED_BY_RECEIVER')
        utc = time.time_ns()
        if self.offset_expiry is None or datetime.fromtimestamp(utc//10**9,timezone.utc).date()>=self.offset_expiry:
            raise ValueError('HOST_UTC_OR_GPS_UTC_OFFSET_UNVERIFIED')
        if now-self.host_sync_checked >= 30:
            self.host_sync_checked = now
            try:
                value = subprocess.check_output(['timedatectl','show','-p','NTPSynchronized','--value'],
                                                stderr=subprocess.DEVNULL,text=True,timeout=.5)
                self.host_sync = value.strip()=='yes'
            except (OSError,subprocess.SubprocessError):
                self.host_sync = False
        if not self.host_sync:
            raise ValueError('HOST_UTC_NOT_SYNCHRONIZED')
        return utc_to_gps(utc,self.c['gps_minus_utc_sec']),'HOST_UTC_TO_GPS'

    def unlock_status_label(self, active=False):
        if not self.legacy_unlock:
            return 'OFF', '0/0'
        progress = f'{self.legacy_unlock_sent}/{self.legacy_unlock_frames}'
        if active:
            return 'ACTIVE', progress
        return ('DONE' if self.legacy_unlock_sent >= self.legacy_unlock_frames else 'ARMED'), progress

    def tick(self):
        actual = time_source = '-'
        real_state = reported_state = '-'
        unlock_active = False
        try:
            if not self.loopback and rospy.get_param_cached('/use_sim_time',False):
                raise ValueError('REPLAY_PUBLIC_SEND_BLOCKED')
            with self.lock:
                now = time.monotonic()
                actual,xyz,forward = self.choose(now)
                accel = self.imu.get(now,self.c['max_imu_age_sec'])
                if accel is None:
                    raise ValueError('IMU_UNINITIALIZED_STALE_OR_INVALID')
                gps,time_source = self.gps_time(now)
                age = self.c['max_gnss_age_sec']
                real_state = self.status.get(now,age)
                if real_state is None:
                    real_state = self.pvt_state.get(now,age) or 0
                reported_state = real_state
                if self.legacy_unlock and self.legacy_unlock_sent < self.legacy_unlock_frames:
                    if real_state not in (4, 5):
                        reported_state = self.legacy_unlock_state
                        unlock_active = True
                lla = self.origin.reverse(xyz) if self.gnss else self.origin.lla
                data = payload(self.c['people_id'],lla,xyz,
                               yaw_value(forward,self.c['yaw_unit'],self.c['yaw_convention']),reported_state,accel,self.seq+1,gps)
            if self.socket.sendto(data,self.target)!=len(data):
                raise OSError('incomplete UDP datagram')
        except (ValueError,OSError) as exc:
            u_state, u_prog = self.unlock_status_label(False)
            report_status(self.diag,str(exc),self.source,actual,time_source,self.seq,False,actual=='uwb_fused',
                          real_state,reported_state,u_state,u_prog)
            return
        self.seq += 1
        if self.legacy_unlock and self.legacy_unlock_sent < self.legacy_unlock_frames:
            self.legacy_unlock_sent += 1
        u_state, u_prog = self.unlock_status_label(unlock_active)
        self.sent.publish(String(data=data.decode('ascii')))
        report_status(self.diag,'SENT_LOCALLY',self.source,actual,time_source,self.seq,True,
                      actual=='uwb_fused',real_state,reported_state,u_state,u_prog,unlock_active)

    def run(self):
        period = 1/self.c['rate_hz']
        try:
            while not rospy.is_shutdown():
                start = time.monotonic()
                self.tick()
                time.sleep(max(0.,period-(time.monotonic()-start)))
        finally:
            self.socket.close()


def report_status(pub,message,requested='-',actual='-',time_source='-',seq=0,sent=False,experimental=False,
                  real_state='-',reported_state='-',unlock_state='OFF',unlock_progress='0/0',unlock_active=False):
    values = {'requested_source':requested,'actual_source':actual,'deviceSeq':seq,'gps_time_source':time_source,
              'real_state':real_state,'reported_state':reported_state,
              'legacy_gui_unlock':unlock_state,'legacy_gui_unlock_progress':unlock_progress,
              'position_timing':'TIME_UNVERIFIED' if experimental else 'SOURCE_AS_PUBLISHED',
              'receiver_ack':'UNKNOWN_UDP'}
    item = DiagnosticStatus(name='udp_position_reporter',hardware_id='UDP',message=message,
                            level=DiagnosticStatus.OK if (sent and not experimental and not unlock_active) else DiagnosticStatus.WARN,
                            values=[KeyValue(key=k,value=str(v)) for k,v in values.items()])
    output = DiagnosticArray(status=[item]); output.header.stamp = rospy.Time.now()
    pub.publish(output)


def main():
    rospy.init_node('udp_position_reporter')
    try:
        cfg = yaml.safe_load(Path(rospy.get_param('~config')).read_text())['udp_report']
        if cfg['en'] is not True:
            rospy.loginfo('UDP reporter disabled in YAML')
            return
        reporter = Reporter(cfg)
    except (ValueError,TypeError,KeyError,OSError,yaml.YAMLError) as exc:
        diag = rospy.Publisher('~diagnostics',DiagnosticArray,queue_size=1,latch=True)
        rospy.logerr('UDP reporter configuration rejected: %s',exc)
        report_status(diag,'CONFIG_REJECTED: '+str(exc))
        rospy.spin()
        return
    rospy.loginfo('UDP %s -> %s:%d at %.3g Hz',reporter.source,*reporter.target,cfg['rate_hz'])
    reporter.run()


if __name__=='__main__':
    main()
