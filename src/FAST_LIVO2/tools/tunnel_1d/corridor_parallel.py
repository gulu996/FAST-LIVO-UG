"""Opt-in straight-corridor initializer and four-event axial increment selector."""
from collections import deque
from copy import deepcopy
import csv
import math

import numpy as np

from experiment_config import historical_setting
from online_alignment import OnlineAlignment


def axial_observation(pair, ref, axis, ref_z, anchors, half_width, speed, sigma, height_bound=0.):
    """Solve the difference of *asynchronous* squared slant ranges at ref."""
    q = np.array([e['tag_l'] for e in pair])
    r = np.array([e['range_m'] for e in pair])
    displacement = q-ref
    along = displacement @ axis
    z = ref_z+displacement[:,2]-anchors[:,2]
    denom = anchors[1,0]+along[0]-along[1]
    if denom <= .9*anchors[1,0]:
        return None
    s = float((r[0]**2-r[1]**2-along[0]**2+(along[1]-anchors[1,0])**2-z[0]**2+z[1]**2)/(2*denom))
    # Bound unobserved cross-track range change and relative RF time uncertainty.
    side = np.array([-axis[1],axis[0],0.])
    delta_y = abs(float((q[1]-q[0])@side))
    unknown_lateral = half_width*delta_y/denom
    timing = (r @ (speed*np.array([e['time_uncertainty_s'] for e in pair])))/denom
    # A common TAG height error cancels except for the difference of the two vertical offsets.
    vertical = height_bound*abs(z[1]-z[0])/denom
    return s,float(sigma*np.linalg.norm(r)/denom),float(unknown_lateral+timing+vertical)


class CorridorParallel(OnlineAlignment):
    """Shares ingress and the trusted station history; does not estimate a 3-D transform."""
    def __init__(self, config, selector, range_limits, range_sigma, timing_bound):
        settings = config.get('corridor_parallel',{})
        cfg = deepcopy(config)
        cfg['online_alignment']['reliability_stage'] = 'V1'
        self.required_motion = float(settings.get('min_motion_m',5.))
        self.park_s = float(settings.get('static_s',1.5))
        self.motion_timeout = float(settings.get('motion_timeout_s',60.))
        self.site_ranging = config.get('ranging')
        self.legacy_prefit = historical_setting(config, 'historical_axial_prefit_m') if self.site_ranging is None else None
        self.alignment_audit = []
        self.initialization_events = set()
        if not (1. <= self.required_motion < selector.stations[-1] and .75 <= self.park_s <= 5.
                and math.isfinite(self.motion_timeout) and self.motion_timeout > 0.):
            raise ValueError('invalid corridor_parallel motion or static-window setting')
        self.baseline = selector.baseline
        super().__init__(cfg,selector,range_limits,range_sigma,timing_bound)
        self.dwell_s = selector.dwell_s
        self.end_margin = selector.hysteresis_m

    def reset(self, stamp, reason):
        super().reset(stamp,reason)
        self.axis = self.offset = self.lock_stamp = self.height_ref = None
        self.last_time = self.last_good_pair_t = self.dwell_since = self.last_axial = None
        self.baseline.interrupt(reason)
        self.valid_by_station = [0,0]
        self.reset_start(stamp,reason or 'NO_ASSOCIATED_TIME')

    def reset_start(self, stamp, reason):
        self.clear_window()
        self.parked_tag = self.parked_ranges = self.park_stamp = None
        self.path = deque(maxlen=1200)
        self.motion_pairs = deque(maxlen=650)
        self.motion_started = None
        self.span = 0.
        self.transition('WAIT_STATIC' if self.last_time is not None else 'WAIT_TIME',stamp,reason)

    def barrier(self, stamp, reason):
        self.baseline.interrupt(reason)
        self.pending.clear()
        self.motion.clear()
        self.dwell_since = self.last_good_pair_t = self.last_axial = None
        self.last_time = None
        if self.axis is None:
            self.reset_start(stamp,reason)
        else:
            self.transition('COAST',stamp,reason)

    def pairs_for_node(self, events, stamp):
        for e in events:
            self.last_time = e['t']
            if not self.screen_range(e):
                self.pending.clear()
                self.baseline.interrupt('UNRELIABLE_RANGE')
                self.dwell_since = None
                if self.axis is not None:
                    self.transition('COAST',stamp,'UNRELIABLE_RANGE')
                continue
            k=e['anchor']
            self.valid_by_station[k-1] += 1
            partner=self.pending.pop(3-k,None)
            if partner is None or abs(e['t']-partner['t'])>self.skew+1e-9:
                self.pending[k]=e
                self.record(e,'WAIT_PAIR')
                continue
            self.pending.clear()
            pair=sorted((partner,e),key=lambda a:a['anchor'])
            delta=(e['tag_l']-partner['tag_l'])
            skew=abs(e['t']-partner['t'])
            displacement = float(np.linalg.norm(delta))
            if displacement>self.max_speed*skew+.01:
                self.record(e,'PAIR_MOTION_BOUND',partner['uid'])
                self.baseline.interrupt('PAIR_MOTION_BOUND')
                self.dwell_since = None
                continue
            r1,r2=(a['range_m'] for a in pair)
            if self.motion.settings is None:
                transport = self.max_speed*skew
            else:
                motion_bound = self.motion.speed(e['t'],skew,e.get('tag_speed_mps'),partner.get('tag_speed_mps'))
                transport = max(displacement,motion_bound*skew) + sum(
                    self.motion.time_distance(a['t'],a['time_uncertainty_s'],a.get('tag_speed_mps')) for a in pair)
            margin=3*self.sigma+transport
            baseline=float(np.linalg.norm(self.anchors[1]-self.anchors[0]))
            if abs(r1-r2)>baseline+margin or r1+r2<baseline-margin:
                self.record(e,'TWO_SPHERES_INFEASIBLE',partner['uid'])
                self.baseline.interrupt('TWO_SPHERES_INFEASIBLE')
                self.dwell_since = None
                continue
            self.paired.update({a['anchor']:(a['t'],a['range_m']) for a in pair})
            if self.axis is None:
                self.motion.note_pair({a['anchor']:(a['t'],a['range_m']) for a in pair})
            self.record(e,'PARALLEL_PAIR',partner['uid'])
            yield pair

    def geometry_rejection(self, pair, axis, ref, station, parked_tag, check_direction=False):
        height_error = self.height_bound
        for e,a,los in zip(pair,self.anchors,self.los):
            q=e['tag_l']
            s=station+axis@(q-ref)
            if not self.end_margin<=s<=self.length-self.end_margin or not any(lo<=s<=hi for lo,hi in los):
                return 'STATION_OR_LOS'
            height=self.tag_z if self.site_ranging is not None else self.tag_z+q[2]-parked_tag[2]
            along=abs(s-a[0])
            vertical=abs(height-a[2])
            near=math.hypot(along,max(0.,vertical-height_error))
            far=math.sqrt(along**2+(vertical+height_error)**2+self.cross_track**2)
            margin=3*self.sigma+self.motion.time_distance(e['t'],e['time_uncertainty_s'],e.get('tag_speed_mps'))
            if not near-margin<=e['range_m']<=far+margin:
                return 'PAIR_GEOMETRY'
            if check_direction and along/e['range_m']<self.min_abs_cos:
                return 'WEAK_DIRECTION'
        return None

    @property
    def height_bound(self):
        return 0. if self.site_ranging is None else self.height_uncertainty+self.site_ranging['floor_variation_m']

    def sample(self, pair, ref, axis, ref_z):
        speeds = np.array([self.motion.speed(e['t'],e['time_uncertainty_s'],e.get('tag_speed_mps')) for e in pair])
        return axial_observation(pair,ref,axis,ref_z,self.anchors,self.cross_track,speeds,self.sigma,self.height_bound)

    def update(self, stamp, t, q, events):
        if self.tag_z is None:
            self.transition('WAIT_STATIC',stamp,'MISSING_HEIGHT_PRIOR')
            return
        if not events and (self.last_time is None or t-self.last_time>self.max_gap):
            if self.state!='WAIT_TIME':
                self.barrier(stamp,'WAIT_RELATIVE_TIME')
            return
        if self.parked_tag is None:
            self.transition('WAIT_STATIC',stamp,'COLLECT_STABLE_DUAL_STATION')
            if self.static_point is None or np.linalg.norm(q-self.static_point)>.04:
                self.clear_window()
                self.static_point,self.static_start=q,t
            self.static_poses.append(q)
            for pair in self.pairs_for_node(events,stamp):
                if min(e['t'] for e in pair)-self.static_start>=.25:
                    self.pairs.append([e['range_m'] for e in pair])
            if t-self.static_start>=self.park_s and len(self.pairs)>=6:
                median=np.median(self.pairs,axis=0)
                if np.max(np.median(abs(self.pairs-median),axis=0))<=self.sigma:
                    self.parked_tag=np.median(self.static_poses,axis=0)
                    self.parked_ranges=median
                    self.park_stamp=stamp
                    self.clear_window()
                    self.transition('WAIT_MOTION',stamp,'MOVE_PARALLEL_TO_ANCHOR_LINE')
                else:
                    self.clear_window()
                    self.transition('WAIT_STATIC',stamp,'STATIC_RANGE_MAD')
            elif t-self.static_start>12.:
                self.clear_window()
                self.transition('WAIT_STATIC',stamp,'STATIC_PAIR_SHORTAGE')
            return
        displacement=q[:2]-self.parked_tag[:2]
        self.span=float(np.linalg.norm(displacement))
        if self.motion_started is None and self.span>.15:
            self.motion_started=t
        if self.motion_started is not None and t-self.motion_started>self.motion_timeout:
            self.reset_start(stamp,'MOTION_TIMEOUT_REPARK')
            return
        if not self.path:
            self.path.append(self.parked_tag)
        if np.linalg.norm(self.path[-1][:2]-q[:2])>.02:
            self.path.append(q)
        for pair in self.pairs_for_node(events,stamp):
            if self.motion_started is not None:
                self.motion_pairs.append(pair)
        if self.span>=self.required_motion:
            self.check_alignment(stamp,q)

    def check_alignment(self, stamp, q):
        # Use the TAG path, never the body heading, to estimate the horizontal axis.
        path=np.vstack([*self.path,q])[:,:2]-self.parked_tag[:2]
        endpoint=q[:2]-self.parked_tag[:2]
        stroke=float(np.linalg.norm(endpoint))
        forward=endpoint/stroke
        _,_,vt=np.linalg.svd(path-path.mean(axis=0),full_matrices=False)
        axis=vt[0]
        if axis@forward<0:
            axis=-axis
        cross=abs(path@[-axis[1],axis[0]])
        chain=path@axis
        travel=float(np.linalg.norm(np.diff(path,axis=0),axis=1).sum())
        reverse=float(np.maximum(0.,-np.diff(chain)-.01).sum())
        net=float(chain[-1])
        mid=int(np.argmin(abs(chain-net*.5)))
        directions=(path[mid]-path[0],path[-1]-path[mid])
        turn_ok=all(d@axis>=math.cos(math.radians(12.))*np.linalg.norm(d) for d in directions)
        rectilinear = (net>=self.required_motion and np.max(cross)<=.22 and
                       np.sqrt(np.mean(cross**2))<=.10 and reverse<=.12*net and travel<=1.20*stroke and turn_ok)
        if not rectilinear:
            # A small axis-vs-chord discrepancy can mean one more sample is needed.
            if net<self.required_motion and np.max(cross)<=.22 and travel<=1.20*stroke and reverse<=.12*net:
                return
            self.reset_start(stamp,'NON_STRAIGHT_OR_REVERSING_INIT_REPARK')
            return
        if len(self.motion_pairs)<10:
            self.transition('WAIT_MOTION',stamp,'NEED_MORE_DUAL_EPOCHS')
            return
        self.transition('CHECK_ALIGNMENT',stamp)
        axis=np.r_[axis,0.]
        zero=np.zeros(3)
        seed_pair=[dict(tag_l=zero,range_m=float(r),time_uncertainty_s=0.) for r in self.parked_ranges]
        start=axial_observation(seed_pair,zero,axis,self.tag_z,self.anchors,self.cross_track,0.,self.sigma)[0]
        rough=[]
        for pair in list(self.motion_pairs)[-5:]:
            r1,r2=(e['range_m'] for e in pair)
            a1,a2=self.anchors
            rough.append((r1*r1-r2*r2+self.length**2+(self.tag_z-a2[2])**2-(self.tag_z-a1[2])**2)/(2*self.length))
        change=float(np.median(rough)-start)
        if abs(change)<.50*net:
            self.transition('WAIT_MOTION',stamp,'UNRESOLVED_ID1_TO_ID2_SIGN')
            return
        axis*=np.sign(change)
        offsets=[]
        evidence=[]
        for pair in self.motion_pairs:
            ref=max(pair,key=lambda e:e['t'])['tag_l']
            relative=float(axis@(ref-self.parked_tag))
            if abs(relative)<.15:
                continue
            ref_z=self.tag_z if self.site_ranging is not None else self.tag_z+ref[2]-self.parked_tag[2]
            data=self.sample(pair,ref,axis,ref_z)
            if data is not None:
                offsets.append(data[0]-axis@ref)
                evidence.append(pair)
        count=len(offsets)
        held=max(3,count//4)
        if count-held<6:
            self.transition('WAIT_MOTION',stamp,'NEED_INDEPENDENT_DUAL_EPOCHS')
            return
        static_offset=start-axis@self.parked_tag
        train=np.array(offsets[:-held])
        check=np.array(offsets[-held:])
        offset=float(np.median(np.r_[train,np.repeat(static_offset,3)]))
        train_mad=float(np.median(abs(train-offset)))
        residual=check-offset
        rmse=float(np.sqrt(np.mean(residual**2)))
        geometry=[self.geometry_rejection(p,axis,zero,offset,self.parked_tag) is None for p in evidence]
        head_end=np.array([evidence[count-held][0]['tag_l'],evidence[-1][-1]['tag_l']])
        validation_motion=float(abs(axis@(head_end[1]-head_end[0])))
        reason='ALIGNMENT_PASSED'
        if abs(static_offset-offset)>.20 or train_mad>.12 or rmse>.22 or np.max(abs(residual))>.35:
            reason='LONGITUDINAL_VALIDATION_RESIDUAL'
        elif np.mean(geometry[:-held])<.75 or not all(geometry[-held:]):
            reason='STATION_INTERVAL_INCONSISTENT'
        elif validation_motion<.12:
            reason='HELD_OUT_MOTION_TOO_SHORT'
        self.alignment_audit.append(dict(stamp=stamp,net_motion_m=net,reason=reason,training=count-held,
             validation=held,holdout_rmse_m=rmse,train_mad_m=train_mad,static_error_m=float(static_offset-offset),
             cross_rms_m=float(np.sqrt(np.mean(cross**2))),axis=axis.tolist(),offset_m=offset,
             parking_stamp=self.park_stamp,parking_tag_l=self.parked_tag.tolist()))
        if reason!='ALIGNMENT_PASSED':
            self.transition('WAIT_MOTION',stamp,reason)
            return
        self.axis,self.offset,self.height_ref,self.lock_stamp=axis,offset,self.parked_tag,stamp
        self.initialization_events.update(self.seen)
        self.pending.clear()
        self.motion_pairs.clear()
        self.transition('ALIGNED',stamp,reason)

    def graph_step(self, node, stamp, t, p, q, events):
        if (self.last_time is None or t-self.last_time>self.max_gap or
                (self.last_good_pair_t is not None and t-self.last_good_pair_t>self.max_gap)):
            self.baseline.interrupt("DUAL_EPOCH_GAP")
            self.dwell_since=self.last_axial=None
            self.motion.clear()
            self.transition('COAST',stamp,'DUAL_EPOCH_GAP')
        if self.baseline.expired(t):
            self.baseline.interrupt('LAG_EXPIRED')
        edge=None
        failures=('DEVICE_OR_RF_INVALID','PHYSICAL_RANGE','RANGE_RATE','RATE_REACQUIRING',
                  'PAIR_MOTION_BOUND','TWO_SPHERES_INFEASIBLE')
        rejected=sum(self.stats[k] for k in failures)
        for pair in self.pairs_for_node(events,stamp):
            ref_z=self.tag_z if self.site_ranging is not None else self.tag_z+q[2]-self.height_ref[2]
            sample=self.sample(pair,q,self.axis,ref_z)
            predictions = [e.get('tag_speed_mps') for e in pair]
            speed = max((value for value in predictions if value is not None),default=None)
            reason = 'AXIAL_INVERSE_DEGENERATE' if sample is None else None
            if self.site_ranging is None:
                # Replay the historical screen only for explicitly loaded legacy JSON.
                s_ref=self.axis@q+self.offset
                if self.geometry_rejection(pair,self.axis,q,s_ref,self.height_ref):
                    reason='STATION_INTERVAL_INCONSISTENT'
                elif sample is None or abs(sample[0]-s_ref)>self.legacy_prefit:
                    reason='AXIAL_PREFIT_GATE'
            elif sample is not None:
                s,sigma,bound=sample
                reason=self.geometry_rejection(pair,self.axis,q,s,self.height_ref,check_direction=True)
                if not reason and self.last_axial is not None:
                    old_t,old_s,old_sigma,old_bound,old_speed=self.last_axial
                    gap=t-old_t
                    limit=self.motion.speed(t,gap,old_speed,speed)*gap+3*math.hypot(sigma,old_sigma)+bound+old_bound
                    if abs(s-old_s)>limit:
                        reason='PAIR_AXIAL_SPEED'
            if reason:
                self.record(pair[1],reason,pair[0]['uid'])
                self.transition('COAST',stamp,reason)
                self.baseline.interrupt(reason)
                self.dwell_since = None
                edge=None
                continue
            s,sigma,bound=sample
            endpoint_gap=max(abs(t-e['t']) for e in pair)
            if endpoint_gap>self.skew+.15:
                self.transition('COAST',stamp,'EPOCH_TRANSPORT_TOO_LONG')
                self.baseline.interrupt('EPOCH_TRANSPORT_TOO_LONG')
                self.dwell_since = None
                edge=None
                continue
            # Reference motion is moved to the causal graph node using interpolated LIVO.
            if self.dwell_since is None:
                self.dwell_since=t
            self.last_axial=t,s,sigma,bound,speed
            self.motion.note_pair({a['anchor']:(a['t'],a['range_m']) for a in pair})
            self.last_good_pair_t=t
            # Threshold raw IMU-origin displacement, never the noisy axial observation.
            epoch = dict(node=node, t=t, s=float(self.axis@p), body_s=s-float(self.axis@(q-p)),
                         sigma=sigma, bound=bound, uids=[e['uid'] for e in pair])
            old, _ = self.baseline.offer(epoch, t-self.dwell_since+1e-9 >= self.dwell_s)
            if old is None or old['node'] == node:
                continue
            edge = dict(i=old['node'], ds=epoch['body_s']-old['body_s'],
                        sigma_m=math.sqrt(old['sigma']**2+sigma**2+(old['bound']+bound)**2),
                        event_uids=old['uids']+epoch['uids'])
        return edge if rejected==sum(self.stats[k] for k in failures) else None

    def summary(self):
        return dict(state=self.state,reason=self.reason,last_failure=self.last_failure,
                    motion_span_m=self.span,sample_count=self.sample_count,height_prior_m=self.tag_z,
                    lock_timestamp=self.lock_stamp,reliability_stage='V1_STATION_RATE',
                    yaw_deg=None if self.axis is None else math.degrees(math.atan2(self.axis[1],self.axis[0])),
                    corridor_axis_l=None if self.axis is None else self.axis.tolist(),
                    corridor_offset_m=self.offset,required_motion_m=self.required_motion,
                    parking_stamp=self.park_stamp,
                    corridor_initial_station_m=None if self.axis is None else float(self.axis@self.parked_tag+self.offset),
                    station_valid_attempts=self.valid_by_station,full_3d_alignment=False,
                    alignment_checks=len(self.alignment_audit),counts=dict(self.stats))

    def save(self,directory,**metadata):
        super().save(directory,**metadata)
        with (directory/'parallel_alignment_checks.csv').open('x',newline='') as f:
            keys=list(self.alignment_audit[0]) if self.alignment_audit else ['stamp','reason']
            writer=csv.DictWriter(f,fieldnames=keys)
            writer.writeheader()
            writer.writerows(self.alignment_audit)
