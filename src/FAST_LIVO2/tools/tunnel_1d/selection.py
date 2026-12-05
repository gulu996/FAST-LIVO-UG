"""Causal surveyed-bracket selection and disjoint relative range epochs (offline only)."""
from bisect import bisect_right
import math

import numpy as np


def xyz(value):
    vector = np.asarray(value, dtype=float)
    if vector.shape != (3,) or not np.isfinite(vector).all():
        raise ValueError("expected a finite XYZ vector")
    return vector


class TunnelSelector:
    """Select adjacent surveyed stations; each accepted edge consumes four distinct events."""

    def __init__(self, config):
        self.vertices = np.array([xyz(v) for v in config["centerline"]])
        delta = np.diff(self.vertices, axis=0)
        if len(delta) < 1 or np.any(np.abs(delta[:, 2]) > 1e-6):
            raise ValueError("centerline requires at least two points on a horizontal datum")
        delta[:, 2] = 0.  # Exactly horizontal even for sub-micrometre survey roundoff.
        self.length = np.linalg.norm(delta, axis=1)
        if np.any(self.length < 1e-6):
            raise ValueError("zero length centerline segment")
        self.axis = delta / self.length[:, None]
        self.start = np.r_[0., np.cumsum(self.length)]
        # Overlapping turnbacks must be represented by re-traversing the same chart.
        if any(np.dot(a, b) < -1.+1e-9 for a, b in zip(self.axis, self.axis[1:])):
            raise ValueError("overlapping centerline turnback")
        for i, (a, b) in enumerate(zip(self.vertices[:-1], self.vertices[1:])):
            for c, d in zip(self.vertices[i+2:-1], self.vertices[i+3:]):
                if np.any(np.maximum(np.minimum(a,b),np.minimum(c,d)) >
                          np.minimum(np.maximum(a,b),np.maximum(c,d))+1e-9):
                    continue
                def cross(u, v):
                    return u[0]*v[1] - u[1]*v[0]
                if (cross(b-a, c-a)*cross(b-a, d-a) <= 1e-12 and
                        cross(d-c, a-c)*cross(d-c, b-c) <= 1e-12):
                    raise ValueError("self-intersecting centerline")
        self.arm = xyz(config["tag_arm_body_m"])
        self.anchor, self.rf_quality, self.session, self.old_sessions = {}, {}, None, set()
        for station in config["anchors"]:
            if set(station)-{"rf_quality"} != {"id", "s", "position", "los_s"}:
                raise ValueError("each surveyed anchor requires id, s, position and los_s")
            key, s = station["id"], float(station["s"])
            if type(key) is not int or key < 0 or key in self.anchor:
                raise ValueError("anchor IDs must be unique nonnegative integers")
            if not math.isfinite(s) or not 0 <= s <= self.start[-1]+1e-8:
                raise ValueError("surveyed anchor chainage outside centerline")
            intervals = [(float(a), float(b)) for a, b in station["los_s"]]
            if any(not (0 <= a < b <= self.start[-1]+1e-8) for a, b in intervals):
                raise ValueError("invalid surveyed LOS interval")
            position = xyz(station["position"])
            along = self.start[:-1] + np.sum((position-self.vertices[:-1])*self.axis, axis=1)
            adjacent = (self.start[:-1]-1e-8 <= s) & (s <= self.start[1:]+1e-8)
            if min(abs(along[adjacent]-s)) > .10:
                raise ValueError("surveyed XYZ and chainage differ along centerline by over 0.10 m")
            self.anchor[key] = (s, position, intervals)
            if "rf_quality" in station:
                rf = station["rf_quality"]
                if set(rf) != {"min_fp_dbm","max_rx_fp_gap_db"} or not all(
                        math.isfinite(value) for value in rf.values()) or rf["max_rx_fp_gap_db"] < 0:
                    raise ValueError("invalid per-anchor RF quality thresholds")
                self.rf_quality[key] = rf
        self.ids = sorted(self.anchor, key=lambda a: self.anchor[a][0])
        self.stations = [self.anchor[a][0] for a in self.ids]
        if len(self.ids) < 2 or np.any(np.diff(self.stations) < 1e-6):
            raise ValueError("at least two distinct surveyed chainages required")
        defaults = dict(hysteresis_m=.30, dwell_s=.30, max_pair_skew_s=.12, max_cross_track_m=2.,
                        max_epoch_gap_s=1., min_abs_cos=.30, max_transport_speed_mps=2.)
        options = config.get("selection", {})
        if set(options) - set(defaults):
            raise ValueError("unknown tunnel selection option")
        defaults.update(options)
        for key, value in defaults.items():
            value = float(value)
            if not math.isfinite(value) or value <= 0:
                raise ValueError("selection limits must be finite and positive")
            setattr(self, key, value)
        if self.min_abs_cos > 1 or self.max_pair_skew_s > self.max_epoch_gap_s:
            raise ValueError("inconsistent direction / skew / gap limits")
        self.seen = set()  # ponytail: finite offline replay; a live adapter needs a session-scoped watermark.
        self.latest, self.recent, self.pending = {}, {}, {}
        self.seed = self.target = self.committed = self.dwell_start = self.last_pair_t = None
        self.last_node, self.last_t = -1, -math.inf

    def _project(self, p):
        offset = p - self.vertices[:-1]
        local = np.sum(offset * self.axis, axis=1)
        foot = np.clip(local, 0., self.length)
        error = offset - foot[:, None] * self.axis
        distances = np.linalg.norm(error[:, :2], axis=1)
        seg = int(np.argmin(distances))
        far_segments = abs(np.arange(len(distances))-seg) > 1
        ambiguous = np.any(distances[far_segments] <= distances[seg]+self.hysteresis_m)
        other = np.linalg.norm(self.axis-self.axis[seg], axis=1) > 1e-9
        margin = float(min(distances[other])-distances[seg]) if np.any(other) else None
        return seg, float(self.start[seg] + foot[seg]), float(local[seg]), ambiguous, margin

    def _target(self, seg, s_tag, local_body):
        j = bisect_right(self.stations, s_tag)
        if not 0 < j < len(self.ids):
            return None, "OUTSIDE_BRACKET"
        pair = tuple(self.ids[j-1:j+1])
        lo, hi = self.stations[j-1:j+1]
        if lo < self.start[seg]-1e-8 or hi > self.start[seg+1]+1e-8:
            return None, "BRACKET_SPANS_TURN"
        if (min(s_tag-lo, hi-s_tag) < self.hysteresis_m or
                min(local_body, self.length[seg]-local_body) < self.hysteresis_m):
            return None, "STATION_OR_CORNER_BAND"
        if any(not any(a <= s_tag <= b for a, b in self.anchor[k][2]) for k in pair):
            return None, "OUTSIDE_SURVEYED_LOS"
        return (seg, pair), "WAIT_PARTNER"

    def _range(self, event, node_t, p_tag, seg, pair):
        k, stamp = event["anchor"], event["t"]
        dist = event.get("range_m")
        if event.get("valid") is not True:
            return "INVALID_RANGE_STATUS", None
        if event.get("los_quality_ok") is not True:
            return "LOS_QUALITY_REJECT", None
        if k in self.rf_quality:
            rf = self.rf_quality[k]
            rx, fp = event.get("rx_power_dbm"), event.get("fp_power_dbm")
            if (event.get("quality_valid") is not True or
                    not all(isinstance(v,(float,int)) and math.isfinite(v) for v in (rx,fp)) or
                    fp < rf["min_fp_dbm"] or rx-fp > rf["max_rx_fp_gap_db"]):
                return "RF_QUALITY_REJECT", None
        if not isinstance(dist, (float, int)) or not math.isfinite(dist) or not .05 <= dist <= 250.:
            return "RANGE_LIMIT", None
        if "tag_xyz" in event:
            tag = xyz(event["tag_xyz"])
        elif abs(stamp-node_t) <= 1e-9:
            tag = p_tag
        else:
            return "NO_MEASUREMENT_POSE", None
        tangent = self.axis[seg]
        side_axis = np.array([-tangent[1], tangent[0], 0.])
        if abs((tag-self.vertices[seg]) @ side_axis) > self.max_cross_track_m:
            return "OUTSIDE_CORRIDOR", None
        event_s = self.start[seg] + float((tag-self.vertices[seg]) @ tangent)
        if not any(a <= event_s <= b for a, b in self.anchor[k][2]):
            return "OUTSIDE_SURVEYED_LOS", None
        if min(event_s-self.anchor[pair[0]][0], self.anchor[pair[1]][0]-event_s) < self.hysteresis_m:
            return "MEASUREMENT_OUTSIDE_BRACKET", None
        ray = tag-self.anchor[k][1]
        along = float(ray @ tangent)
        expected = float(np.linalg.norm(ray))
        side = 1. if k == pair[0] else -1.
        if expected < 1e-9 or along*side / expected < self.min_abs_cos:
            return "WEAK_DIRECTION", None
        if abs(dist-expected) > 6.:
            return "RANGE_PREFIT_GATE", None
        perp = ray-along*tangent
        radicand = dist*dist-float(perp@perp)
        if radicand <= 0 or math.sqrt(radicand)/dist < self.min_abs_cos:
            return "INVERSE_RANGE_DEGENERATE", None
        previous = self.recent.get(k)
        if previous and stamp-previous["t"] <= self.max_epoch_gap_s:
            innovation = (dist-previous["dist"]) - (expected-previous["expected"])
            if innovation*innovation > 9.*2.*.1**2:
                return "RANGE_CHANGE_GATE", None
        inferred = side*math.sqrt(radicand)
        return "BUFFERED", dict(uid=event["uid"], t=stamp, dist=dist, expected=expected,
                                uncertainty=event.get("time_uncertainty_s",0.),
                                tag=tag, offset=inferred-along, variance=(dist/inferred*.1)**2)

    def _event_time_ok(self, event, node_t):
        stamp = event.get("t")
        return isinstance(stamp, (int, float)) and math.isfinite(stamp) and abs(stamp-node_t) <= .05+1e-8

    def step(self, node, t, p_body_xyz, rotation_body_to_world, events):
        """Caller supplies bounded-arrival events and TAG positions at the declared measurement times."""
        if not math.isfinite(t) or t <= self.last_t or node <= self.last_node:
            raise ValueError("node indices and measurement times must strictly increase")
        self.last_node, self.last_t = node, t
        p, rotation = xyz(p_body_xyz), np.asarray(rotation_body_to_world, dtype=float)
        if (rotation.shape != (3, 3) or not np.isfinite(rotation).all() or
                not np.allclose(rotation.T@rotation, np.eye(3), atol=1e-6) or
                np.linalg.det(rotation) < .999999):
            raise ValueError("invalid body-to-world rotation")
        tag = p + rotation@self.arm
        seg, s, local, ambiguous, margin = self._project(p)
        s_tag = self.start[seg] + float((tag-self.vertices[seg]) @ self.axis[seg])
        target, reason = self._target(seg, s_tag, local)
        tangent = self.axis[seg]
        if abs((p-self.vertices[seg]) @ [-tangent[1], tangent[0], 0.]) > self.max_cross_track_m:
            target, reason = None, "OUTSIDE_CORRIDOR"
        if ambiguous:
            target, reason = None, "AMBIGUOUS_SEGMENT"
        pair = target[1] if target else ()
        audit = dict(node=node, t=t, s_lio=s, segment=seg, tangent=self.axis[seg].tolist(),
                     end_clearance_m=float(min(local, self.length[seg]-local)), projection_margin_m=margin,
                     target_pair=list(pair), pair=[], switch=None, reason=reason, events=[], retired=[])
        if target != self.target:
            self._clear(audit, "TARGET_CHANGED")
            self.recent.clear()
            self.target, self.dwell_start, self.last_pair_t = target, None, None
        for e in events:
            k, stamp, uid = e.get("anchor"), e.get("t"), e.get("uid")
            record = dict(anchor=k, uid=uid, t=stamp, input_row=e.get("input_row"))
            audit["events"].append(record)
            if not isinstance(uid, str) or not uid:
                record["reason"] = "INVALID_IDENTITY"
                continue
            if uid in self.seen:
                record["reason"] = "DUPLICATE"
                continue
            self.seen.add(uid)
            if type(k) is not int or k not in self.anchor:
                record["reason"] = "UNKNOWN_ANCHOR"
                continue
            if not self._event_time_ok(e, t):
                record["reason"] = "TIME_ASSOCIATION"
                continue
            session = e.get("session")
            if not isinstance(session, str) or not session or session in self.old_sessions:
                record["reason"] = "INVALID_OR_OLD_SESSION"
                continue
            if session != self.session:
                if self.session is not None:
                    self.old_sessions.add(self.session)
                self._clear(audit, "SESSION_CHANGED")
                self.recent.clear()
                self.latest.clear()
                self.dwell_start = self.last_pair_t = self.committed = None
                self.session = session
            if stamp <= self.latest.get(k, -math.inf):
                record["reason"] = "STALE_OR_DUPLICATE_STAMP"
                continue
            self.latest[k] = stamp
            if k not in pair:
                record["reason"] = "OUTSIDE_TARGET_PAIR" if pair else reason
                continue
            record["reason"], sample = self._range(e, t, tag, seg, pair)
            if k in self.pending:
                audit["retired"].append((self.pending.pop(k)["uid"], "SUPERSEDED"))
            if sample:
                self.recent[k] = self.pending[k] = sample
            else:
                # An explicitly failed active station breaks continuity, even with an older good sample.
                self._clear(audit, "STATION_REJECTED")
                self.dwell_start = self.last_pair_t = None
        if not pair or not all(k in self.pending for k in pair):
            return audit, None
        samples = [self.pending[k] for k in pair]
        if abs(samples[0]["t"]-samples[1]["t"]) > self.max_pair_skew_s+1e-9:
            stale = min(pair, key=lambda k: self.pending[k]["t"])
            audit["retired"].append((self.pending.pop(stale)["uid"], "PAIR_SKEW"))
            audit["reason"] = "PAIR_SKEW"
            return audit, None
        self.pending.clear()
        if any(np.linalg.norm(r["tag"]-tag) > self.max_transport_speed_mps*abs(r["t"]-t)+.001
               for r in samples):
            audit["retired"].extend((r["uid"], "TRANSPORT_SPEED_BOUND") for r in samples)
            self._clear(audit, "TRANSPORT_SPEED_BOUND")
            self.dwell_start = self.last_pair_t = None
            audit["reason"] = "TRANSPORT_SPEED_BOUND"
            return audit, None
        if self.last_pair_t is None or t-self.last_pair_t > self.max_epoch_gap_s:
            self._clear(audit, "PAIR_INTERRUPTED")
            self.dwell_start = t
        self.last_pair_t = t
        if t-self.dwell_start+1e-9 < self.dwell_s:
            audit["retired"].extend((r["uid"], "DWELL") for r in samples)
            audit["reason"] = "SWITCH_DWELL"
            return audit, None
        if self.committed != target:
            audit["switch"] = dict(previous=list(self.committed[1]) if self.committed else [],
                                   current=list(pair))
            self.committed = target
        audit["pair"] = list(pair)
        epoch = dict(node=node, s=s, t=t, samples=samples)
        if self.seed is None:
            self.seed = epoch
            audit["reason"] = "SEED_EPOCH"
            return audit, None
        prev, self.seed = self.seed, None
        ds, variances, bounds, uids = [], [], [], []
        for first, last in zip(prev["samples"], samples):
            ds.append(s-prev["s"] + last["offset"]-first["offset"])
            # Movement between an event and the common epoch is transported by raw LIO.
            # Bound the asynchronous component separately from radial range noise.
            bounds.append(self.max_transport_speed_mps*(abs(first["t"]-prev["t"])+abs(last["t"]-t)
                                                        +first["uncertainty"]+last["uncertainty"]))
            variances.append(first["variance"]+last["variance"])
            uids.extend((first["uid"], last["uid"]))
        disagreement = (ds[0]-ds[1])**2 / (sum(variances)+sum(bounds)**2)
        audit["station_nis"] = disagreement
        if disagreement > 9.:
            audit["retired"].extend((uid, "STATION_DISAGREEMENT") for uid in uids)
            audit["reason"] = "STATION_DISAGREEMENT"
            return audit, None
        weights = 1./(np.array(variances)+np.square(bounds))
        weights /= weights.sum()
        # Shared motion transport uncertainty must not shrink as independent station noise.
        variance = float(np.square(weights)@variances + (weights@bounds)**2)
        audit["reason"] = "EDGE_PROPOSED"
        return audit, dict(i=prev["node"], j=node, ds=float(weights@ds),
                           sigma_m=math.sqrt(variance), event_uids=uids,
                           pair=list(pair), station_ds=ds, station_nis=disagreement)

    def _clear(self, audit, why):
        audit["retired"].extend((r["uid"], why) for r in self.pending.values())
        self.pending.clear()
        if self.seed:
            audit["retired"].extend((r["uid"], why) for r in self.seed["samples"])
        self.seed = None
