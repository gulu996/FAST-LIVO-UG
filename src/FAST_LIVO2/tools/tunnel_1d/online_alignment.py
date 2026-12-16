"""Causal, static-window UWB3 corridor registration for the experimental node."""
from collections import Counter
from copy import deepcopy
import csv
from dataclasses import dataclass
from itertools import combinations
import json
import math

import numpy as np

from alignment_uncertainty import local_spatial_sensitivity, profile_axis, spatial_failures


STAGES = ('V0', 'V1', 'V2', 'V3a', 'V3', 'V4')
MAX_WINDOWS = 8
WINDOW_LIFE_S = 240.


def yaw_matrix(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, -s, 0.], [s, c, 0.], [0., 0., 1.]])


def predict(parameters, points, anchors):
    """UWB coordinates about the first TAG point; yaw is LIVO-from-UWB."""
    rotation = yaw_matrix(parameters[0])
    xyz = points @ rotation
    xyz[:, :2] += parameters[1:]
    rays = xyz[:, None, :] - anchors
    distance = np.linalg.norm(rays, axis=2)
    horizontal = rays[:, :, :2] / np.maximum(distance[:, :, None], 1e-9)
    derivative = (horizontal[:, :, 0] * (xyz[:, 1] - parameters[2])[:, None]
                  - horizontal[:, :, 1] * (xyz[:, 0] - parameters[1])[:, None])
    return xyz, distance, np.dstack((derivative, horizontal)).reshape(-1, 3)


def fit(seed, points, measured, anchors, sigma):
    # ponytail: three variables and a few parked positions; damped soft-L1 Gauss–Newton.
    # Use a dedicated solver if this grows to a long trajectory or needs bound constraints.
    x = np.array(seed)
    damping = 1e-3
    for _ in range(40):
        _, pred, jac = predict(x, points, anchors)
        residual = (pred - measured).ravel()
        w = 1 / np.hypot(1., residual / sigma)
        cost = float(np.sum(np.hypot(1., residual / sigma) - 1.))
        hessian = jac.T @ (w[:, None] * jac)
        step = np.linalg.solve(hessian + damping * np.eye(3), -jac.T @ (w * residual))
        trial = x + step
        trial_residual = predict(trial, points, anchors)[1] - measured
        if np.sum(np.hypot(1., trial_residual / sigma) - 1.) <= cost:
            x = trial
            damping = max(1e-6, damping * .3)
            if np.linalg.norm(step) < 1e-7:
                break
        else:
            damping *= 10.
    x[0] = math.atan2(math.sin(x[0]), math.cos(x[0]))
    return x


@dataclass
class Window:
    stamp: float
    point: np.ndarray
    ranges: np.ndarray
    role: str


class OnlineAlignment:
    def __init__(self, config, selector, range_limits, range_sigma, timing_bound):
        options = config.get('online_alignment', {})
        self.stage = options.get('reliability_stage', 'V0')
        if self.stage not in STAGES:
            raise ValueError('unknown experimental reliability_stage')
        self.level = STAGES.index(self.stage)
        height = [options.get(key) for key in ('tag_height_above_floor_m','initial_floor_z_m','height_uncertainty_m')]
        self.height, self.floor_z, self.height_uncertainty = (None if v is None else float(v) for v in height)
        self.static_s = float(options.get('static_window_s', 3.))
        self.timeout_s = float(options.get('timeout_s', 120.))
        if not all(v is None or math.isfinite(v) for v in (self.height, self.floor_z, self.height_uncertainty)) or not (
                (self.height is None or self.height > 0) and
                (self.height_uncertainty is None or 0 < self.height_uncertainty <= .10) and
                math.isfinite(self.timeout_s) and 2 <= self.static_s <= 10 and self.timeout_s >= 5 * self.static_s):
            raise ValueError('invalid surveyed height or static-window settings')
        self.tag_z = self.height + self.floor_z if all(v is not None for v in height) else None
        self.side = options.get('surveyed_side')
        if self.side is not None and (type(self.side) is not int or self.side not in (-1, 1)
                                      or not options.get('surveyed_side_source')):
            raise ValueError('surveyed_side requires a measured side and its source')
        self.anchors = np.array([selector.anchor[station][1] for station in (1, 2)])
        self.length = float(self.anchors[1, 0] - self.anchors[0, 0])
        if (not np.allclose(self.anchors[:, 1], 0.) or not np.isclose(self.anchors[0, 0], 0.) or
                self.length <= 0 or len(selector.vertices) != 2 or
                not np.allclose(selector.vertices, [[0., 0., 0.], [self.length, 0., 0.]])):
            raise ValueError('online initialization requires the surveyed straight +X corridor')
        self.los = [selector.anchor[station][2] for station in (1, 2)]
        self.cross_track = selector.max_cross_track_m
        self.skew = selector.max_pair_skew_s
        self.max_gap = selector.max_epoch_gap_s
        self.max_speed = selector.max_transport_speed_mps
        self.motion = deepcopy(selector.motion)
        self.min_abs_cos = selector.min_abs_cos
        self.range_limits = range_limits if isinstance(range_limits, dict) else dict.fromkeys((1, 2), range_limits)
        self.sigma = range_sigma
        self.timing_bound = timing_bound
        self.history, self.observations, self.candidates, self.validation = [], [], [], []
        self.window_policy, self.spatial_profiles = [], []
        self.seen = set()
        self.stats = Counter()
        self.epoch = 0
        self.last_failure = None
        self.reset(None, 'STARTUP')

    def transition(self, state, stamp, reason=''):
        if (state, reason) != (self.state, self.reason):
            self.history.append(dict(epoch=self.epoch, stamp=stamp, state=state, reason=reason))
        self.state, self.reason = state, reason

    def reset(self, stamp, reason):
        self.motion.clear()
        self.state = self.reason = ''
        self.epoch += 1
        self.windows = []
        self.height_reference = self.window_serial = None
        self.holdout_sites = []
        self.received, self.reacquire, self.paired = {}, {}, {}
        self.sample_count = 0
        self.station_history = {}
        self.start = self.last_pose = self.lock_stamp = self.transform = None
        self.travel = self.span = 0.
        self.metrics = {}
        self.clear_window()
        self.transition('WAITING_FOR_SENSORS', stamp, reason)

    def clear_window(self):
        self.static_start = self.static_point = None
        self.pairs, self.pending, self.static_poses = [], {}, []

    def record(self, event, reason, partner=None):
        self.stats[reason] += 1
        self.observations.append(dict(epoch=self.epoch, kind='event', stamp=event['stamp_ns'] * 1e-9,
                                      uid=event['uid'], anchor=event['anchor'], range_m=event['range_m'],
                                      time_uncertainty_s=event['time_uncertainty_s'], reason=reason,
                                      paired_uid=partner))

    def screened_rate(self, k, reading):
        t, distance = reading[:2]
        prior = self.station_history.get(k)
        if prior is not None and t <= prior[0]:
            return 'STALE_STATION_TIME'
        if prior and t-prior[0]>self.max_gap:
            attempt = self.reacquire.get(k)
            count = 1
            if attempt:
                dt = t-attempt[0]
                if (0.<dt<=self.max_gap and
                        abs(distance-attempt[1])<=self.motion.range_change(attempt[:-1],reading,self.timing_bound)):
                    count = attempt[-1]+1
            self.reacquire[k] = (*reading,count)
            if count < 3:
                return 'RATE_REACQUIRING'
        elif prior and abs(distance-prior[1])>self.motion.range_change(prior,reading,self.timing_bound):
            return 'RANGE_RATE'
        self.station_history[k] = reading
        self.reacquire.pop(k,None)
        return None

    def screen_range(self, event):
        uid, k, t, distance = (event[key] for key in ('uid', 'anchor', 't', 'range_m'))
        if uid in self.seen:
            self.record(event, 'DUPLICATE')
            return
        self.seen.add(uid)
        self.sample_count += 1
        trusted_rate = self.level or self.motion.settings is not None
        if trusted_rate:
            if k in self.received and t <= self.received[k][0]:
                self.record(event,'STALE_STATION_TIME')
                return
            self.received[k] = t,distance
        if not event['valid'] or not event['los_quality_ok']:
            self.record(event, 'DEVICE_OR_RF_INVALID')
            self.pending.pop(k, None)
            self.reacquire.pop(k,None)
            return
        low, high = self.range_limits[k]
        if not (distance > 0. and low <= distance <= high):
            self.record(event, 'PHYSICAL_RANGE')
            self.pending.pop(k, None)
            self.reacquire.pop(k,None)
            return
        reading = (t,distance)
        if self.motion.settings is not None:
            reading += (event.get('tag_speed_mps'),event['time_uncertainty_s'])
        if trusted_rate:
            reason = self.screened_rate(k,reading)
        else:
            prev = self.station_history.get(k)
            self.station_history[k] = reading
            reason = ('RANGE_RATE' if prev and 0<t-prev[0]<=self.max_gap and
                      abs(distance-prev[1])>self.motion.range_change(prev,reading,self.timing_bound) else None)
        if reason:
            self.record(event,reason)
            self.pending.pop(k,None)
            return
        return True

    def collect(self, event):
        if not self.screen_range(event):
            return
        k, t = event['anchor'], event['t']
        if t < self.static_start + .35:
            self.record(event, 'STATIC_BOUNDARY_GUARD')
            return
        partner = self.pending.pop(3-k, None)
        if partner is None or abs(t-partner['t']) > self.skew + 1e-9:
            self.pending[k] = event
            self.record(event, 'STATIC_PAIR_WAIT')
            return
        self.pending.pop(k, None)
        pair = sorted((event, partner), key=lambda e: e['anchor'])
        r1, r2 = (e['range_m'] for e in pair)
        baseline = np.linalg.norm(self.anchors[1] - self.anchors[0])
        tolerance = 3 * self.sigma + 2 * .035
        if abs(r1-r2) > baseline + tolerance or r1+r2 < baseline - tolerance:
            self.record(event, 'TWO_SPHERES_INFEASIBLE')
            return
        self.pairs.append((r1, r2))
        if self.level or self.motion.settings is not None:
            self.paired.update({e['anchor']:(e['t'],e['range_m']) for e in pair})
            self.motion.note_pair({e['anchor']:(e['t'],e['range_m']) for e in pair})
        self.record(event, 'STATIC_PAIR_ACCEPTED', partner['uid'])

    def policy_log(self, stamp, action, window=None):
        self.window_policy.append(dict(epoch=self.epoch,stamp=stamp,action=action,
            window_stamp=None if window is None else window.stamp, role=None if window is None else window.role,
            count=len(self.windows)))

    @staticmethod
    def geometry_score(windows):
        xy = np.array([w.point[:2] for w in windows])
        singular = np.linalg.svd(xy-xy.mean(axis=0),compute_uv=False)
        return float(singular[-1]/np.sqrt(len(xy))),float(singular[0])

    def choose_windows(self, stamp):
        if self.level>=4 and any(w.role=='unassigned' for w in self.windows):
            pending = [w for w in self.windows if w.role=='unassigned']
            validation = [w for w in self.windows if w.role=='validation']
            previous_train = [w for w in self.windows if w.role=='train']
            if not validation:
                options = pending if previous_train else pending[1:]
                held = max(options,key=lambda h:(self.geometry_score(previous_train+[w for w in pending if w is not h]),
                                                 float(np.linalg.norm(h.point[:2]-self.height_reference[:2]))))
                held.role = 'validation'
                self.holdout_sites.append(held.point)
                self.policy_log(stamp,'ASSIGN_VALIDATION_FROM_GEOMETRY',held)
            elif validation and len(validation)==1 and len(self.windows)>=6:
                choices=[w for w in pending if np.linalg.norm(w.point[:2]-validation[0].point[:2])>=3.]
                if choices:
                    held=max(choices,key=lambda w:float(np.linalg.norm(w.point[:2]-validation[0].point[:2])))
                    held.role='validation'
                    self.holdout_sites.append(held.point)
                    self.policy_log(stamp,'ASSIGN_SPATIALLY_SEPARATE_VALIDATION',held)
            for w in pending:
                if w.role=='unassigned':
                    w.role='train'
                    self.policy_log(stamp,'ASSIGN_TRAIN',w)
        validation = [w for w in self.windows if w.role=='validation']
        train = [w for w in self.windows if w.role=='train']
        if self.level>=3 and len(train)>4:
            train=list(max(combinations(train,4),key=self.geometry_score))
        return sorted(train+validation,key=lambda w:w.stamp) if len(train)>=3 and validation else []

    def update(self, stamp, t, q, events):
        if self.tag_z is None:
            self.transition('WAITING_FOR_SENSORS', stamp, 'MISSING_HEIGHT_PRIOR')
            return
        if self.start is None:
            self.start = t
        if t-self.start > self.timeout_s:
            self.last_failure = self.reason or 'TIMEOUT_INSUFFICIENT_STATIC_OR_MOTION'
            self.transition('FAILED', stamp, self.last_failure)
            if self.level>=2:
                self.policy_log(stamp,'TIMEOUT_RETAINED_WINDOW_CACHE')
                self.transition('COLLECTING_MOTION' if self.windows else 'COLLECTING_STATIC',
                                stamp,'RETRY_WITH_BOUNDED_CACHE')
            else:
                self.reset(stamp, 'RETRY_AFTER_TIMEOUT')
            self.start = t
        if self.level>=2:
            while self.windows and stamp-self.windows[0].stamp>WINDOW_LIFE_S:
                self.policy_log(stamp,'EXPIRE_AGE',self.windows.pop(0))
        if self.last_pose is not None:
            self.travel += float(np.linalg.norm(q[:2] - self.last_pose[:2]))
        self.last_pose = q
        if self.static_point is not None and np.linalg.norm(q-self.static_point) > .035:
            self.clear_window()
        if self.static_point is None:
            self.static_start, self.static_point = t, q
        self.static_poses.append(q)
        for event in events:
            self.collect(event)
        if self.windows:
            self.transition('COLLECTING_MOTION', stamp, self.reason if self.state=='COLLECTING_MOTION' else '')
        elif self.sample_count:
            self.transition('COLLECTING_STATIC', stamp)
        if t-self.static_start < self.static_s:
            return
        if len(self.pairs) < 5:
            if t-self.static_start > 2*self.static_s:
                self.stats['WINDOW_TOO_FEW_PAIRS'] += 1
                self.clear_window()
            return
        ranges = np.median(self.pairs, axis=0)
        mad = np.median(np.abs(self.pairs-ranges), axis=0)
        pair_count = len(self.pairs)
        point = np.median(self.static_poses, axis=0)
        self.clear_window()
        if max(mad) > self.sigma:
            self.stats['WINDOW_RANGE_MAD'] += 1
            return
        if any(np.linalg.norm(point[:2]-w.point[:2]) < .45 for w in self.windows):
            self.stats['REVISIT_NOT_NEW_ALIGNMENT_SITE'] += 1
            return
        # Keep validation windows permanently out of the objective, including later retries.
        if self.level>=2:
            self.window_serial = 0 if self.window_serial is None else self.window_serial+1
        ordinal = len(self.windows) if self.window_serial is None else self.window_serial
        role = 'validation' if ordinal%4==3 else 'train'
        if self.level>=4:
            role = 'validation' if any(np.linalg.norm(point[:2]-p[:2])<.45 for p in self.holdout_sites) else 'unassigned'
        self.windows.append(Window(stamp, point, ranges, role))
        if self.height_reference is None:
            self.height_reference = point
        self.policy_log(stamp,'ADMIT',self.windows[-1])
        if self.level>=2 and len(self.windows)>MAX_WINDOWS:
            k = 0
            candidates = [i for i,w in enumerate(self.windows) if w.role!='validation']
            if self.level>=3 and len(candidates)>4:
                k=max(candidates,key=lambda i:self.geometry_score([self.windows[j] for j in candidates if j!=i]))
            self.policy_log(stamp,'EXPIRE_CAPACITY',self.windows.pop(k))
        self.observations.append(dict(epoch=self.epoch, kind='window', stamp=stamp, role=role,
                                      q_L=point.tolist(), medians_m=ranges.tolist(), mad_m=mad.tolist(),
                                      pair_count=pair_count))
        self.span = max(self.span, max(float(np.linalg.norm(point[:2]-w.point[:2])) for w in self.windows))
        if len(self.windows) >= 4:
            chosen=self.choose_windows(stamp) if self.level>=2 else self.windows
            if chosen:
                self.estimate(stamp,chosen)

    def estimate(self, stamp, windows=None):
        self.transition('ESTIMATING_TRANSFORM', stamp)
        windows = self.windows if windows is None else windows
        first = next(w for w in windows if w.role=='train')
        reference = self.height_reference if self.level>=2 else first.point
        tz = float(reference[2] - self.tag_z)
        points = np.array([w.point-first.point for w in windows])
        pivot_z = self.tag_z if self.level<2 else first.point[2]-tz
        points[:, 2] += pivot_z
        measured = np.array([w.ranges for w in windows])
        train = np.array([w.role=='train' for w in windows])
        p, r = points[train], measured[train]
        span = max(np.linalg.norm(a[:2]-b[:2]) for a in p for b in p) if self.level>=2 else self.span
        spread = np.linalg.svd(p[:, :2]-p[:, :2].mean(axis=0), compute_uv=False) / math.sqrt(len(p))
        dz = self.anchors[1, 2]-self.anchors[0, 2]
        along = (r[0, 0]**2-r[0, 1]**2+self.length**2+dz**2-
                 2*(p[0,2]-self.anchors[0, 2])*dz)/(2*self.length)
        cross = math.sqrt(max(.05**2, r[0, 0]**2-along**2-(p[0,2]-self.anchors[0, 2])**2))
        along = float(np.clip(along, 0., self.length))
        cross = min(cross, self.cross_track)
        seeds = [(yaw, along, sign*cross) for yaw in np.linspace(-math.pi, math.pi, 12, endpoint=False) for sign in (-1, 1)]
        solutions = []
        for seed in seeds:
            x = fit(seed, p, r, self.anchors, self.sigma)
            xyz, pred, jac = predict(x, points, self.anchors)
            if not any(np.max(np.linalg.norm(xyz-c[1], axis=1)) < .025
                       and abs(math.remainder(x[0]-c[0][0], 2*math.pi)) < .02 for c in solutions):
                solutions.append((x, xyz, pred-measured, jac))
        self.transition('VALIDATING_TRANSFORM', stamp)
        valid = []
        self.metrics = dict(candidate_count=len(solutions), selected_train_span_m=float(span),
                            noncollinear_rms_m=float(spread[-1]), ambiguity_detected=False)
        for idx, (x, xyz, residual, jac) in enumerate(solutions):
            # Dimensionless comparison: parameterize one radian by the training footprint scale.
            selected = jac[np.repeat(train, 2)].copy()
            selected[:, 0] /= max(1., float(spread[0]))
            singular = np.linalg.svd(selected, compute_uv=False) / math.sqrt(len(selected))
            rank = int(np.count_nonzero(singular > 1e-7))
            condition = float(singular[0]/singular[-1]) if rank==3 else None
            sigma_limits = None
            if rank == 3:
                # Static medians still share systematic uncertainty. Report single-window range-scale
                # noise propagation as a sensitivity diagnostic, not an external confidence interval.
                original = jac[np.repeat(train, 2)]
                sigma_limits = (self.sigma * np.linalg.norm(np.linalg.pinv(original), axis=1)).tolist()
            train_rmse = float(np.sqrt(np.mean(residual[train]**2)))
            val_rmse = float(np.sqrt(np.mean(residual[~train]**2)))
            val_p95 = float(np.percentile(np.abs(residual[~train]), 95))
            rotation = yaw_matrix(x[0])
            origin = first.point - rotation @ [x[1], x[2], p[0,2]]
            origin[2] = tz
            reasons = []
            if not np.isfinite(xyz).all() or np.any(abs(xyz[:, 1]) > self.cross_track) or any(
                    not all(any(a <= f <= b for a, b in intervals) for f in xyz[:, 0]) for intervals in self.los):
                reasons.append('OUTSIDE_SURVEYED_LOS_OR_CORRIDOR')
            if self.side is not None and np.any(self.side*xyz[:, 1] < -.03):
                reasons.append('SURVEYED_SIDE_MISMATCH')
            if rank != 3 or singular[-1] < .015 or condition > 80:
                reasons.append('WEAK_JACOBIAN')
            if train_rmse > .15 or val_rmse > .18 or val_p95 > .25:
                reasons.append('RESIDUAL_LIMIT')
            rays = xyz[:, None, :] - self.anchors
            cosine = np.abs(rays[:, :, 0]) / np.maximum(np.linalg.norm(rays, axis=2), 1e-9)
            if not np.any(np.all(cosine >= self.min_abs_cos, axis=1)):
                reasons.append('WEAK_LONGITUDINAL_INVERSE')
            row = dict(epoch=self.epoch, stamp=stamp, candidate=idx, yaw_deg=math.degrees(x[0]),
                       translation_m=origin.tolist(), geometry_rank=rank, singular_values=singular.tolist(),
                       condition_number=condition, train_rmse_m=train_rmse, validation_rmse_m=val_rmse,
                       validation_p95_m=val_p95, linear_range_sigma_yaw_xy=sigma_limits,
                       max_pair_min_abs_cos=float(np.max(np.min(cosine,axis=1))),
                       train_window_stamps=[w.stamp for w in windows if w.role=='train'],
                       validation_window_stamps=[w.stamp for w in windows if w.role=='validation'],
                       footprint_m=float(spread[-1]), reason=';'.join(reasons) or 'FEASIBLE')
            if self.stage=='V4':
                local,probes=local_spatial_sensitivity(x,points,self.anchors,train,residual,jac,predict)
                profiles=[] if reasons else profile_axis(x,points,measured,self.anchors,train,probes,self.sigma,predict)
                spatial=spatial_failures(local,profiles)
                row.update(local)
                row['spatial_reasons']=spatial
                self.spatial_profiles.extend(dict(epoch=self.epoch,stamp=stamp,candidate=idx,**p) for p in profiles)
            self.candidates.append(row)
            self.validation.extend(dict(epoch=self.epoch, stamp=stamp, candidate=idx, window=w.stamp,
                                        tag_U=xyz[i].tolist(), residual_m=residual[i].tolist())
                                   for i,w in enumerate(windows) if not train[i])
            if not reasons:
                valid.append((train_rmse, x, origin, xyz, row))
        valid.sort(key=lambda c:c[0])
        if valid:
            best = valid[0]
            self.metrics.update(best[4])
            competitors = [c for c in valid[1:] if c[0] <= best[0]+.04 and
                           (np.max(np.linalg.norm(c[3]-best[3], axis=1)) > .20 or
                            abs(math.remainder(c[1][0]-best[1][0], 2*math.pi)) > .05)]
            self.metrics.update(candidate_count=len(solutions), ambiguity_detected=bool(competitors))
            if competitors:
                self.transition('COLLECTING_MOTION', stamp, 'MIRROR_OR_MULTIPLE_SOLUTIONS')
                return
            if span >= 1.5 and (spread[-1] >= .12 or self.side is not None):
                if self.stage=='V4' and best[4]['spatial_reasons']:
                    self.transition('COLLECTING_MOTION',stamp,'WEAK_SPATIAL_CONFIDENCE')
                    return
                self.transform = yaw_matrix(best[1][0]), best[2]
                self.lock_stamp = stamp
                self.last_failure = None
                self.transition('LOCKED', stamp, 'INDEPENDENT_VALIDATION_PASSED')
                return
        reason = 'INSUFFICIENT_NONCOLLINEAR_MOTION' if spread[-1] < .12 else (
            'INSUFFICIENT_SPAN' if span < 1.5 else 'NO_VALIDATED_CANDIDATE')
        self.transition('COLLECTING_MOTION', stamp, reason)

    def summary(self):
        public_metrics = {k:v for k,v in self.metrics.items() if k not in
                          ('yaw_deg','translation_m','epoch','stamp','candidate','reason')}
        return dict(state=self.state, reason=self.reason, last_failure=self.last_failure, height_prior_m=self.tag_z,
                    tag_height_above_floor_m=self.height, initial_floor_z_m=self.floor_z,
                    height_uncertainty_m=self.height_uncertainty, lock_timestamp=self.lock_stamp,
                    static_window_count=len(self.windows), sample_count=self.sample_count,
                    motion_span_m=self.span, travel_m=self.travel,
                    yaw_deg=None if self.transform is None else self.metrics['yaw_deg'],
                    translation_m=None if self.transform is None else self.metrics['translation_m'],
                    reliability_stage=self.stage, counts=dict(self.stats), **public_metrics)

    def save(self, directory, **run_metadata):
        tables = dict(candidates=self.candidates, observations=self.observations,
                      state_history=self.history, validation=self.validation, window_policy=self.window_policy,
                      spatial_profiles=self.spatial_profiles)
        for name, rows in tables.items():
            with (directory / f'alignment_{name}.csv').open('x', newline='') as stream:
                keys = list(dict.fromkeys(k for row in rows for k in row))
                writer = csv.DictWriter(stream, fieldnames=keys)
                writer.writeheader()
                writer.writerows(rows)
        with (directory / 'alignment_summary.json').open('x') as stream:
            json.dump({**self.summary(), **run_metadata}, stream, indent=2, allow_nan=False)
            stream.write('\n')
