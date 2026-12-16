#!/usr/bin/env python3
"""Independent ROS experiment for the surveyed straight corridor. No production publication."""
from collections import Counter, deque
from contextlib import ExitStack
from copy import deepcopy
import csv
from datetime import datetime
import json
import math
import os
from pathlib import Path
import queue
import select
import subprocess
import threading
import time

from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path as RosPath
import numpy as np
import rospy
from tf.transformations import quaternion_matrix, quaternion_slerp
from uwb_serial_driver.msg import UwbRangeArray

from corridor_parallel import CorridorParallel
from experiment_config import TIME_LABEL, describe, load_config, range_limits
from online_alignment import OnlineAlignment, yaw_matrix
from replay import ASSOCIATION_S, DEADLINE_S, MAX_LIO_GAP_S
from selection import OutputOffset, TunnelSelector

GEOMETRY_BOUND, TIMING_BOUND = .20, ASSOCIATION_S


def pose_parts(msg):
    p, q = msg.pose.pose.position, msg.pose.pose.orientation
    return np.array([p.x, p.y, p.z]), np.array([q.x, q.y, q.z, q.w])


def audit_path(configured):
    if configured:
        return Path(configured).expanduser()
    run_dir = Path.home() / 'data' / datetime.now().strftime('%Y-%m-%d-%H%M%S')
    run_dir.mkdir(parents=True)
    return run_dir / 'tunnel_1d_experiment.csv'


def write_tum(stream, msg):
    stamp = msg.header.stamp.to_nsec()
    p, q = pose_parts(msg)
    values = ' '.join(f'{v:.17g}' for v in (*p, *q))
    stream.write(f'{stamp//10**9}.{stamp%10**9:09d} {values}\n')


def association_rejection(measure_t, bracket_start, node_t, uncertainty):
    if not all(math.isfinite(v) for v in (measure_t, bracket_start, node_t, uncertainty)) or not (
            bracket_start < measure_t <= node_t and uncertainty > 0.):
        return 'NO_CAUSAL_BRACKET'
    if node_t-bracket_start > MAX_LIO_GAP_S+1e-9:
        return 'LIVO_INTERPOLATION_GAP'
    if min(measure_t-bracket_start, node_t-measure_t)+uncertainty > ASSOCIATION_S+1e-9:
        return 'NEAREST_ASSOCIATION'
    return None


class ScreenedSelector(TunnelSelector):
    """Run the same range and cross-station checks when the second event arrives."""
    def __init__(self, config):
        super().__init__(config)
        self.range_limits = range_limits(config)
        self.station_history = {}
        self.screen = {}

    def barrier(self, reason):
        self._clear({'retired': []}, reason)
        self.dwell_start = self.last_pair_t = self.committed = None
        self.motion.clear()

    def _event_time_ok(self, event, node_t):
        # Association uses the nearest bracketing pose. The graph endpoint is
        # still the following node, with transport uncertainty from the real
        # measurement time to that endpoint handled by TunnelSelector.step.
        return association_rejection(event['t'], event['bracket_start_t'], node_t,
                                     event['time_uncertainty_s']) is None

    def _range(self, event, node_t, p_tag, seg, pair):
        if not event['valid']:
            return 'DEVICE_INVALID', None
        k, t, distance = event['anchor'], event['t'], event['range_m']
        low, high = self.range_limits[k]
        if not (distance > 0. and low <= distance <= high):
            return 'PHYSICAL_RANGE', None
        prev = self.station_history.get(k)
        reading = t,distance,event.get('tag_speed_mps'),event['time_uncertainty_s']
        if prev and 0 < t-prev[0] <= self.max_epoch_gap_s:
            bound = self.motion.range_change(prev,reading,TIMING_BOUND)
            if abs(distance-prev[1]) > bound:
                return 'RANGE_RATE', None
        if self.motion.settings is None:
            self.station_history[k] = reading
        partner = pair[1] if k == pair[0] else pair[0]
        older = self.pending.get(partner)
        if older and abs(t-older['t']) <= self.max_pair_skew_s+1e-9:
            rays = {k: (t,distance,event['tag_xyz']), partner: (older['t'],older['dist'],older['tag'])}
            inferred, sigmas, discrepancy = [], [], []
            for station, sign in zip(pair,(1,-1)):
                _,dist,tag = rays[station]
                anchor = self.anchor[station][1]
                perp = float(np.linalg.norm((tag-anchor)[1:]))
                length = math.sqrt(max(0.,dist*dist-perp*perp))
                if length/dist < self.min_abs_cos:
                    self.screen[older['uid']] = 'PAIR_WEAK_INVERSE'
                    return 'PAIR_WEAK_INVERSE', None
                inferred.append(anchor[0]+sign*length-tag[0])
                sigmas.append(self.range_sigma*dist/length)
                limits = [math.sqrt(max(0.,dist*dist-max(0.,perp+d)**2)) for d in (-GEOMETRY_BOUND,GEOMETRY_BOUND)]
                discrepancy.append(max(abs(v-length) for v in limits))
            skew = abs(t-older['t'])
            if self.motion.settings is None:
                transport = self.max_transport_speed_mps*(skew+2*TIMING_BOUND)
            else:
                span = skew+event['time_uncertainty_s']+older['uncertainty']
                transport = self.motion.speed(t,span,event.get('tag_speed_mps'),older['tag_speed_mps'])*span
            bound = 3*math.hypot(*sigmas)+sum(discrepancy)+transport
            if abs(inferred[1]-inferred[0]) > bound:
                self.screen[older['uid']] = 'PAIR_GEOMETRY'
                return 'PAIR_GEOMETRY', None
        reason,sample = super()._range(event,node_t,p_tag,seg,pair)
        if sample is not None and self.motion.settings is not None:
            self.station_history[k] = reading
        return reason,sample


class GraphPipe:
    """Drive the scalar executable one node at a time with a bounded read."""
    def __init__(self, binary, graph=None):
        command = [binary]
        if graph is not None:
            command += ['--gates', *(str(graph[k]) for k in ('nis_limit', 'huber_k', 'max_residual_m'))]
        self.process = subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.PIPE, bufsize=0)
        self.buffer = b''
        self.fields = None

    def _line(self):
        deadline = time.monotonic()+.25
        while b'\n' not in self.buffer:
            wait = deadline-time.monotonic()
            if wait <= 0 or not select.select([self.process.stdout], [], [], wait)[0]:
                raise TimeoutError('scalar graph response timeout')
            data = os.read(self.process.stdout.fileno(),4096)
            if not data:
                raise RuntimeError('scalar graph stopped')
            self.buffer += data
        line,self.buffer = self.buffer.split(b'\n',1)
        return next(csv.reader([line.decode('ascii')]))

    def append(self, index, t, s, motion_sigma, edge):
        i, ds, sd = (edge['i'],edge['ds'],edge['sigma_m']) if edge else (-1,0.,0.)
        self.process.stdin.write(f'{t:.17g} {s:.17g} {motion_sigma:.17g} {i} {ds:.17g} {sd:.17g}\n'.encode('ascii'))
        if self.fields is None:
            self.fields = self._line()
        line = self._line()
        if len(line) != len(self.fields):
            raise RuntimeError('unexpected scalar graph response width')
        result = dict(zip(self.fields,line))
        if int(result['index']) != index or float(result['t']) != t or not math.isfinite(float(result['correction'])):
            raise RuntimeError('unexpected scalar graph response')
        return result

    def close(self):
        self.process.stdin.close()
        try:
            self.process.wait(timeout=.4)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()
        self.process.stdout.close()


def extract(msg, bias):
    if msg.protocol != 'uwb3' or msg.tag_id != 0 or len(msg.ranges) != 1:
        return None,'BAD_UWB3_IDENTITY'
    r = msg.ranges[0]
    if r.anchor_id not in (1,2) or r.source_format!='uwb3' or r.protocol_version!=1 or not r.device_segment or not r.device_session:
        return None,'BAD_UWB3_IDENTITY'
    if r.duplicate:
        return None,'DUPLICATE'
    # Preserve the original message and the unverified absolute status.
    stamp = msg.header.stamp.to_nsec()
    anchor, mono = msg.anchor_imu_stamp_ns, msg.anchor_host_monotonic_ns
    dm, dr = msg.host_measure_monotonic_ns-mono, msg.host_receive_monotonic_ns-mono
    sigma = msg.relative_uncertainty_ns*1e-9
    if (msg.mapping_state!=msg.RELATIVE_VALID or msg.absolute_offset_known or
            msg.timestamp_source!=msg.TIM5_RELATIVE_LIVOX or not anchor or not mono or stamp!=anchor+dm or
            not 0<sigma<=ASSOCIATION_S or not -100_000_000<=dm<=dr<=100_000_000):
        return None,'NO_RELATIVE_CANDIDATE'
    if not r.crc_valid or r.sequence_state not in ('first','next','wrap','gap','wrap_gap'):
        return None,'BAD_UWB3_CRC_OR_SEQUENCE'
    uid = f'uwb3/{r.device_segment}/{r.device_session}/0/{r.anchor_id}/{r.sequence}'
    return dict(uid=uid,stamp_ns=stamp,session=f'{r.device_segment}:{r.device_session}',anchor=r.anchor_id,
        range_m=r.distance_m-bias[r.anchor_id-1], valid=bool(r.valid and r.device_valid and r.time_valid and
            r.time_consistent and r.status=='OK' and math.isfinite(r.distance_m) and r.distance_m>0.),
        device_status=r.status, los_quality_ok=bool(r.quality_valid and math.isfinite(r.rx_power_dbm) and math.isfinite(r.fp_power_dbm)),
        time_uncertainty_s=sigma),'BUFFER'


class Experiment:
    def __init__(self, config):
        if config['evidence']!=TIME_LABEL:
            raise ValueError('expected a reviewed corridor experiment configuration')
        self.alignment_mode = config.get('alignment_mode', 'fixed_transform')
        self.bias = config['candidate_bias_m']
        self.config = config
        self.selector = ScreenedSelector(config)
        self.output = OutputOffset(self.selector)
        self.alignment = None
        self.parallel = self.alignment_mode == 'corridor_parallel'
        if self.alignment_mode == 'online_initialize' or self.parallel:
            alignment = CorridorParallel if self.parallel else OnlineAlignment
            self.alignment = alignment(config, self.selector, self.selector.range_limits, self.selector.range_sigma, TIMING_BOUND)
            self.rot = self.origin = self.axis = None
        elif self.alignment_mode == 'fixed_transform':
            self.rot = yaw_matrix(math.radians(config['yaw_livo_from_uwb_deg']))
            self.origin = np.array(config['translation_livo_from_uwb_m'])
            self.axis = self.rot[:,0]
        else:
            raise ValueError('unknown alignment_mode')
        self.data = queue.Queue(maxsize=1024)
        self.overflow = threading.Event()
        self.nodes, self.ranges, self.unmapped_barriers = deque(), [], deque()
        self.previous = self.epoch = self.last_stamp_ns = self.frame = self.child_frame = None
        self.last_raw_position = self.caller = self.uwb_session = None
        self.last_tag_speed = None
        self.old_uwb_sessions = set()
        self.index = self.added = self.input_odom_count = self.input_uwb_count = 0
        self.graph_index = self.previous_epoch_added = 0
        self.correction = 0.
        self.last_factor_t = None
        self.graph_fault = self.input_fault = False
        self.counters = Counter()
        self.raw_path, self.exp_path = deque(maxlen=6000), deque(maxlen=6000)
        self.odom = rospy.Publisher('~odom',Odometry,queue_size=30)
        self.path = rospy.Publisher('~path',RosPath,queue_size=1)
        self.reference = rospy.Publisher('~livo_path',RosPath,queue_size=1)
        self.diagnostics = rospy.Publisher('~diagnostics',DiagnosticArray,queue_size=10,latch=True)
        log_path = audit_path(rospy.get_param('~audit_csv'))
        with ExitStack() as files:
            self.log = files.enter_context(log_path.open('x',newline='',buffering=1))
            self.raw_tum = files.enter_context(log_path.with_name('livo_raw_online.tum').open('x',buffering=1))
            self.experimental_tum = files.enter_context(log_path.with_name('tunnel_1d_experiment_online.tum').open('x',buffering=1))
            self.graph_binary = rospy.get_param('~graph_binary')
            self.graph = None if self.alignment else GraphPipe(self.graph_binary, config.get('graph'))
            self.output_files = files.pop_all()
        rospy.loginfo('Experiment output directory: %s', log_path.parent)
        self.writer = csv.writer(self.log)
        self.writer.writerow(['node','stamp_ns','kind','uid','anchor','device_status','decision','correction_m','accepted_total'])
        self.subscribers = [rospy.Subscriber('/backend/livo_odom_raw',Odometry,self.receive,callback_args='odom',queue_size=100),
                            rospy.Subscriber('/uwb/ranges',UwbRangeArray,self.receive,callback_args='range',queue_size=100)]

    def receive(self,msg,kind):
        try:
            self.data.put_nowait((time.monotonic(),kind,msg))
        except queue.Full:
            self.overflow.set()

    def audit(self, kind, reason, event=None, stamp=''):
        e = event or {}
        self.counters[reason] += 1
        self.writer.writerow([self.index,stamp,kind,e.get('uid',''),e.get('anchor',''),e.get('device_status',''),
                              reason,self.correction,self.previous_epoch_added+self.added])

    def invalidate_alignment(self, stamp, reason):
        self.audit('alignment', reason, stamp=stamp)
        self.alignment.reset(stamp * 1e-9, reason)
        if self.graph is not None:
            self.graph.close()
        self.graph = self.rot = self.origin = self.axis = None
        self.previous_epoch_added += self.added
        self.graph_index = self.added = 0
        self.correction = 0.
        self.last_factor_t = None
        self.graph_fault = self.input_fault = False
        self.selector.baseline.interrupt(reason)
        baseline = self.selector.baseline
        self.selector = ScreenedSelector(self.config)
        self.selector.baseline = baseline
        self.output = OutputOffset(self.selector)

    def accept_input(self, received, kind, msg):
        if kind=='odom':
            self.input_odom_count += 1
            stamp = msg.header.stamp.to_nsec()
            p,q = pose_parts(msg)
            if (not stamp or not msg.header.frame_id or not msg.child_frame_id or not np.isfinite(np.r_[p,q]).all() or
                    abs(np.linalg.norm(q)-1)>.001):
                self.audit('pose','INVALID_OR_CHANGED_ODOM',stamp=stamp)
                self.input_fault = True
                return
            caller = (getattr(msg, '_connection_header', None) or {}).get('callerid')
            if self.alignment is not None and self.last_stamp_ns is not None:
                dt = (stamp-self.last_stamp_ns)*1e-9
                changed_frame = (msg.header.frame_id,msg.child_frame_id) != (self.frame,self.child_frame)
                changed_caller = self.caller and caller and caller != self.caller
                jumped = dt > 0 and np.linalg.norm(p-self.last_raw_position) > max(
                    1.,2*self.selector.max_transport_speed_mps*dt)
                if changed_frame or changed_caller or dt < -.5 or jumped:
                    self.ranges.clear()
                    self.unmapped_barriers.clear()
                    while self.nodes:
                        self.finalize(self.nodes.popleft())
                    self.invalidate_alignment(stamp, 'LIVO_COORDINATE_EPOCH_CHANGED')
                    self.previous = self.epoch = self.last_stamp_ns = self.frame = self.child_frame = None
                    self.raw_path.clear()
                    self.exp_path.clear()
            if ((self.last_stamp_ns is not None and stamp <= self.last_stamp_ns) or
                    (self.frame is not None and (msg.header.frame_id,msg.child_frame_id) != (self.frame,self.child_frame))):
                self.audit('pose','INVALID_OR_CHANGED_ODOM',stamp=stamp)
                if self.alignment is None:
                    self.input_fault = True
                return
            self.last_stamp_ns = stamp
            self.last_raw_position,self.caller = p,caller
            self.frame,self.child_frame = msg.header.frame_id,msg.child_frame_id
            self.nodes.append((received,msg,stamp,p,q))
            return
        self.input_uwb_count += 1
        event,reason = extract(msg,self.bias)
        stamp = msg.header.stamp.to_nsec()
        if event is None:
            self.audit('ingress',reason,stamp=stamp)
            if reason=='NO_RELATIVE_CANDIDATE' and self.last_stamp_ns is not None:
                self.unmapped_barriers.append(received)
            return
        self.ranges.append((received,event))

    def finalize(self, item):
        received,msg,stamp,p,q = item
        if self.epoch is None:
            self.epoch = stamp
        t = (stamp-self.epoch)*1e-9
        previous = self.previous
        rotation = quaternion_matrix(q)[:3,:3]
        tag = p+rotation@self.selector.arm
        tag_speed = None
        if previous is not None:
            old_tag = previous[1]+quaternion_matrix(previous[2])[:3,:3]@self.selector.arm
            tag_speed = float(np.linalg.norm(tag-old_tag)/((stamp-previous[0])*1e-9))
        while self.unmapped_barriers and self.unmapped_barriers[0]<=received:
            self.unmapped_barriers.popleft()
            self.selector.barrier('NO_RELATIVE_CANDIDATE')
            if self.parallel:
                self.alignment.barrier(stamp*1e-9,'NO_RELATIVE_CANDIDATE')
        events, remaining = [], []
        for arrival,e in self.ranges:
            ns = e['stamp_ns']
            if ns>stamp:
                remaining.append((arrival,e))
                continue
            if previous is None:
                reason = 'NO_CAUSAL_BRACKET'
            elif ns<=previous[0]:
                reason = 'STALE_AFTER_FINALIZED'
            elif arrival>received+DEADLINE_S:
                reason = 'LATE_ARRIVAL'
            else:
                measure_t = (ns-self.epoch)*1e-9
                bracket_start_t = (previous[0]-self.epoch)*1e-9
                reason = association_rejection(measure_t,bracket_start_t,t,e['time_uncertainty_s'])
            if reason:
                self.audit('association',reason,e,ns)
                if not e['valid']:
                    self.selector.barrier('FAILED_DEVICE_EVENT')
                    if self.parallel:
                        self.alignment.barrier(stamp*1e-9,'FAILED_DEVICE_EVENT')
                continue
            fraction = (ns-previous[0])/(stamp-previous[0])
            pose = previous[1]*(1-fraction)+p*fraction
            rotation_at_measurement = quaternion_matrix(quaternion_slerp(previous[2],q,fraction))[:3,:3]
            e.update(t=measure_t, bracket_start_t=bracket_start_t, tag_l=pose+rotation_at_measurement@self.selector.arm,
                     tag_speed_mps=tag_speed)
            events.append(e)
        self.ranges = remaining
        self.last_tag_speed = tag_speed
        ranked = sorted(events,key=lambda e:e['t'])
        if self.alignment:
            ranked = self.alignment_events(ranked, stamp)
            if self.axis is None and not self.input_fault:
                self.alignment.update(stamp*1e-9,t,tag,ranked)
                ranked = []
                if self.parallel:
                    self.axis=self.alignment.axis
                elif self.alignment.transform is not None:
                    self.rot,self.origin = self.alignment.transform
                    self.axis = self.rot[:,0]
                if self.axis is not None:
                    self.audit('alignment','ALIGNMENT_LOCKED',stamp=stamp)
                    try:
                        self.graph = GraphPipe(self.graph_binary, self.config.get('graph'))
                    except OSError as e:
                        self.graph_fault = True
                        rospy.logerr('tunnel_1d graph start failed: %s',e)
        edge = None
        if self.parallel and self.axis is not None:
            along=float(self.axis@p)
            cosine=float(self.axis@rotation[:,0])
            if not self.input_fault and not self.graph_fault and stamp*1e-9>self.alignment.lock_stamp:
                edge=self.alignment.graph_step(self.graph_index,stamp*1e-9,t,p,tag,ranked)
        elif self.rot is not None:
            rot = self.rot.T@rotation
            local = (p-self.origin)@self.rot
            along,cosine=float(local[0]),rot[0,0]
            for e in ranked:
                e['tag_xyz'] = (e['tag_l']-self.origin)@self.rot
        if self.rot is not None and not self.input_fault:
            au,edge = self.selector.step(self.graph_index,t,local,rot,ranked)
            by_uid = {e['uid']:e for e in events}
            for check in au['events']:
                e = by_uid.get(check['uid'])
                self.audit('selector',check['reason'],e,stamp)
            for uid,reason in self.selector.screen.items():
                self.audit('paired_partner',reason,{'uid':uid,'anchor':uid.split('/')[-2]},stamp)
            self.selector.screen.clear()
            for uid,reason in au['retired']:
                self.audit('retired',reason,{'uid':uid,'anchor':uid.split('/')[-2]},stamp)
        state = 'ALIGNING' if self.axis is None else ('ACTIVE' if self.added else 'WARMUP')
        if self.parallel:
            state=self.alignment.state
        if self.graph is not None:
            sigma = math.sqrt(.001**2+(.05**2-.001**2)*cosine**2)
            try:
                result = self.graph.append(self.graph_index,t,along,sigma,edge)
                _, self.correction, _ = self.output.step(t, float(result['correction']),
                                                         result['decision']=='ACCEPTED')
                self.added = int(result['added_total'])
                if edge:
                    self.audit('graph',result['decision'],{'uid':';'.join(edge['event_uids'])},stamp)
                state = 'ACTIVE' if result['decision']=='ACCEPTED' else ('COAST' if self.added else 'WARMUP')
                if self.parallel:
                    if result['decision']=='ACCEPTED':
                        self.last_factor_t=t
                        self.alignment.transition('ACTIVE',stamp*1e-9,'FACTOR_ACCEPTED')
                    elif edge:
                        self.alignment.transition('COAST',stamp*1e-9,result['decision'])
                    elif self.last_factor_t is not None and t-self.last_factor_t>self.alignment.max_gap:
                        self.alignment.transition('COAST',stamp*1e-9,'NO_FRESH_ACCEPTED_FACTOR')
                    state=self.alignment.state
            except (OSError,RuntimeError,ValueError,KeyError,TimeoutError) as e:
                self.graph_fault = True
                rospy.logerr('tunnel_1d graph stopped, preserving last correction: %s',e)
                self.graph.close()
                self.graph = None
        if self.graph_fault or self.input_fault:
            state = 'GRAPH_FAULT_COAST' if self.graph_fault else 'INPUT_FAULT_COAST'
        corrected = deepcopy(msg)
        if self.axis is not None:
            corrected.pose.pose.position.x += float(self.axis[0]*self.correction)
            corrected.pose.pose.position.y += float(self.axis[1]*self.correction)
        write_tum(self.raw_tum,msg)
        write_tum(self.experimental_tum,corrected)
        self.odom.publish(corrected)
        self.exp_path.append(PoseStamped(header=corrected.header,pose=corrected.pose.pose))
        self.raw_path.append(PoseStamped(header=msg.header,pose=msg.pose.pose))
        self.audit('position',state,stamp=stamp)
        if self.index%5==0 or edge or state.endswith('_COAST'):
            self.publish_path(corrected)
            self.publish_status(state,corrected.header.stamp)
        self.previous = stamp,p,q
        self.index += 1
        if self.axis is not None:
            self.graph_index += 1

    def alignment_events(self, events, stamp):
        eligible = []
        for e in events:
            session = e['session']
            if session in self.old_uwb_sessions or (self.axis is not None and e['uid'] in self.alignment.seen):
                self.audit('alignment','OLD_SESSION_OR_INITIALIZATION_EVENT',e,stamp)
                continue
            if self.uwb_session is not None and session != self.uwb_session:
                self.old_uwb_sessions.add(self.uwb_session)
                self.invalidate_alignment(stamp,'UWB_DEVICE_SESSION_CHANGED')
                eligible.clear()
            self.uwb_session = session
            eligible.append(e)
        return eligible

    def publish_path(self,msg):
        self.path.publish(RosPath(header=msg.header,poses=list(self.exp_path)))
        self.reference.publish(RosPath(header=msg.header,poses=list(self.raw_path)))

    def publish_status(self,state,stamp):
        values = dict(time_status=TIME_LABEL,absolute_offset_known='false',fusion_state=state,
            accepted_experimental_factors=self.added,correction_m=self.correction,odom_received=self.input_odom_count,
            uwb_received=self.input_uwb_count,published=self.index+1,graph_fault=self.graph_fault,input_fault=self.input_fault,
            pose_covariance='inherited from raw LIVO',counters=json.dumps(self.counters,sort_keys=True))
        if self.selector.baseline.long or self.output.smooth:
            values['baseline'] = json.dumps(self.selector.baseline.summary(), sort_keys=True)
        values.update(alignment_mode=self.alignment_mode, alignment_ready=self.axis is not None,
                      accepted_total=self.previous_epoch_added+self.added, time_sync_status=TIME_LABEL)
        motion = self.alignment.motion if self.parallel or (self.alignment and self.axis is None) else self.selector.motion
        dual = motion.dual_speed
        now = (stamp.to_nsec()-self.epoch)*1e-9 if self.epoch is not None else None
        values.update(platform_tag_speed_max_mps=motion.ceiling, tag_speed_livo_mps=self.last_tag_speed,
                      uwb_radial_speed_lower_mps=dual[1] if dual and now is not None and
                      0.<=now-dual[0]<=motion.max_gap else 'UNKNOWN')
        if self.alignment:
            summary = self.alignment.summary()
            values.update({f'alignment_{k}': summary.get(k) if summary.get(k) is not None else 'UNKNOWN'
                           for k in ('state','reason','yaw_deg','translation_m','sample_count','static_window_count',
                                     'motion_span_m','geometry_rank','condition_number','candidate_count','ambiguity_detected',
                                     'train_rmse_m','validation_rmse_m','validation_p95_m','lock_timestamp')})
            values['height_prior_m'] = 'UNKNOWN' if summary['height_prior_m'] is None else summary['height_prior_m']
            values['alignment_reliability_stage'] = summary['reliability_stage']
            values['alignment_spatial_screen'] = ';'.join(summary.get('spatial_reasons',[]))
            values['alignment_failure_reason'] = (summary['reason'] or summary['last_failure'] or '') if self.axis is None else ''
            if self.parallel:
                values.update({key: summary[key] if summary[key] is not None else 'UNKNOWN'
                               for key in ('corridor_axis_l','corridor_offset_m','corridor_initial_station_m','required_motion_m',
                                           'station_valid_attempts','full_3d_alignment')})
                values['parallel_range_counts'] = json.dumps(summary['counts'],sort_keys=True)
        else:
            values.update(alignment_state='FIXED_TRANSFORM',
                          alignment_yaw_deg=self.config['yaw_livo_from_uwb_deg'],
                          alignment_translation_m=self.origin.tolist())
        status = DiagnosticStatus(level=DiagnosticStatus.ERROR if state.endswith('_COAST') else DiagnosticStatus.WARN,
            name='Tunnel 1D experimental',hardware_id='UWB3 ID1/ID2',message=state+' '+TIME_LABEL,
            values=[KeyValue(key=k,value=str(v)) for k,v in values.items()])
        m = DiagnosticArray(status=[status]); m.header.stamp=stamp; self.diagnostics.publish(m)

    def run(self):
        try:
            self.publish_status('WAITING_FOR_SENSORS',rospy.Time(0))
            while not rospy.is_shutdown():
                try:
                    self.accept_input(*self.data.get(timeout=.008))
                    for _ in range(255):
                        self.accept_input(*self.data.get_nowait())
                except queue.Empty:
                    pass
                if self.overflow.is_set() and not self.input_fault:
                    self.input_fault = True
                    self.audit('ingress','QUEUE_OVERFLOW')
                now = time.monotonic()
                # Expire samples during a stopped or lost LIVO stream without synthesizing a pose.
                stale = [(wall,e) for wall,e in self.ranges if now-wall>2*DEADLINE_S+.5]
                for _,e in stale:
                    self.audit('association','NO_LIVO_BEFORE_EXPIRY',e,e['stamp_ns'])
                if stale:
                    self.ranges = [(wall,e) for wall,e in self.ranges if now-wall<=2*DEADLINE_S+.5]
                    self.selector.barrier('NO_LIVO_BEFORE_EXPIRY')
                    if self.parallel:
                        self.alignment.barrier((self.last_stamp_ns or 0)*1e-9,'NO_LIVO_BEFORE_EXPIRY')
                while self.nodes and now-self.nodes[0][0]>=DEADLINE_S and not rospy.is_shutdown():
                    self.finalize(self.nodes.popleft())
        finally:
            try:
                if self.graph is not None:
                    self.graph.close()
            finally:
                self.close_outputs()

    def close_outputs(self):
        try:
            if self.alignment:
                self.alignment.save(Path(self.log.name).parent, alignment_mode=self.alignment_mode,
                                    time_sync_status=TIME_LABEL, accepted_total=self.previous_epoch_added+self.added)
        finally:
            self.output_files.close()


def main():
    rospy.init_node('tunnel_1d_experiment')
    if not rospy.get_param('~enabled',False):
        rospy.loginfo('experimental tunnel node disabled')
        return
    config = load_config(rospy.get_param('~config'), rospy.get_param('~alignment_mode',''))
    rospy.loginfo('Tunnel experiment config: %s', describe(config))
    rospy.loginfo('Corrected slant range bounds (m): %s', range_limits(config))
    Experiment(config).run()


if __name__=='__main__':
    main()
