#!/usr/bin/env python3
"""File-only tunnel research replay. All poses and surveyed geometry share one gravity-aligned frame."""
import argparse
import bisect
from collections import Counter, defaultdict
import csv
import hashlib
import io
import json
import math
from pathlib import Path
import subprocess
import sys

import numpy as np
from tf.transformations import quaternion_matrix, quaternion_slerp
import yaml

from selection import TunnelSelector

POSE = 't x y z qx qy qz qw'.split()
EVENT = 'protocol session tag anchor sequence t arrival_s range_m valid los_quality_ok'.split()
SIGNAL = 'quality_valid rx_power_dbm fp_power_dbm'.split()
EVIDENCE = dict(source='SYNTHETIC', clock='SYNTHETIC_MEASUREMENT', geometry='SYNTHETIC_SURVEY',
                lever_arm='SYNTHETIC_KNOWN', los='SYNTHETIC_SURVEY')
ASSOCIATION_S, MAX_LIO_GAP_S, DEADLINE_S = .05, .15, .25
CORNER_BLEND_M = 1.


def read_csv(path, required, optional=()):
    with path.open(newline='') as stream:
        reader = csv.DictReader(stream)
        if not reader.fieldnames or not set(required) <= set(reader.fieldnames):
            raise ValueError(f'{path} requires columns {required}')
        fields = list(required) + [k for k in optional if k in reader.fieldnames]
        return [{k: r[k] for k in fields} for r in reader]


def file_digest(path):
    with path.open('rb') as stream:
        digest = hashlib.sha256()
        for block in iter(lambda:stream.read(1024*1024), b''):
            digest.update(block)
        return digest.hexdigest()


def inputs(args, selector, evidence):
    if args.events is not None:
        if evidence != EVIDENCE:
            raise ValueError('CSV replay requires the documented SYNTHETIC evidence contract')
        return 'SIMULATED', read_csv(args.events, EVENT, SIGNAL)
    # Real attempts can only come from the recorded manager topic via the native
    # production message contract. The survey & timing review is human evidence.
    if not isinstance(evidence,dict) or evidence.get('source') != 'UWB3_MANAGER_BAG':
        raise ValueError('native bag replay requires a reviewed UWB3_MANAGER_BAG manifest')
    if set(selector.ids)-{1,2} or set(selector.rf_quality)!=set(selector.ids):
        raise ValueError('real UWB3 v1 requires surveyed ID1/ID2 and per-station RF limits')
    for key in ('geometry','lever_arm','los','clock'):
        ref = evidence[key]
        path = args.config.parent / ref['file']
        if not path.is_file() or not path.stat().st_size or file_digest(path)!=ref['sha256']:
            raise ValueError(f'missing or changed review evidence: {key}')
    for path, key in ((args.poses,'poses_sha256'),(args.uwb3_bag,'bag_sha256')):
        if file_digest(path)!=evidence[key]:
            raise ValueError(f'input differs from reviewed {key}')
    if not isinstance(evidence.get('reviewer'),str) or not evidence['reviewer'].strip():
        raise ValueError('missing survey/time reviewer')
    caller = evidence.get('manager_callerid')
    if not isinstance(caller,str) or not caller.startswith('/') or len(caller)<2:
        raise ValueError('missing Manager publisher identity from the acquisition review')
    reader = args.graph.resolve().with_name('tunnel_read_uwb3_bag')
    result = subprocess.run([str(reader),str(args.uwb3_bag)], text=True, stdout=subprocess.PIPE, check=True)
    rows = list(csv.DictReader(io.StringIO(result.stdout)))
    if not rows:
        raise ValueError('no recorded Manager attempts in this bag')
    for row in rows:
        row['los_quality_ok'] = row['quality_valid']
        if row['reason']=='OK' and row.get('callerid')!=caller:
            row['reason']='UNVERIFIED_MANAGER_PUBLISHER'
    return 'uwb3', rows


def write_csv(path, fields, rows):
    with path.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def flag(value):
    if value.lower() in ('1', 'true'):
        return True
    if value.lower() in ('0', 'false'):
        return False
    raise ValueError('invalid boolean')


def associate(rows, times, positions, quaternions, rotations, arm, protocol):
    # Finite, recorded arrival stream. A node is finalized at t + DEADLINE_S;
    # only already arrived events and bracketing LIO poses can contribute then.
    buckets, trace, unique = defaultdict(list), [], {}
    previous_arrival = -math.inf
    for i, raw in enumerate(rows):
        record = dict(raw, input_row=i, uid='', node='', decision='', used=0, graph_decision='')
        trace.append(record)
        if protocol == 'uwb3' and raw.get('reason') != 'OK':
            record['decision'] = raw.get('reason') or 'MISSING_NATIVE_DECISION'
            record['uid'] = '/'.join(raw[k] for k in ('protocol','session','tag','anchor','sequence'))
            continue
        try:
            arrival = float(raw['arrival_s'])
            anchor, tag, sequence = (int(raw[key]) for key in ('anchor','tag','sequence'))
            t, distance = float(raw['t']), float(raw['range_m'])
            valid, quality = flag(raw['valid']), flag(raw['los_quality_ok'])
            time_uncertainty = float(raw.get('time_uncertainty_s',0.))
            quality_valid = flag(raw.get('quality_valid','false'))
            rx, fp = (float(raw.get(k,'nan')) for k in ('rx_power_dbm','fp_power_dbm'))
            if not math.isfinite(arrival) or not math.isfinite(t):
                raise ValueError('nonfinite time')
        except (ValueError, AttributeError, TypeError):
            record['decision'] = 'INVALID_FIELDS'
            continue
        if arrival < previous_arrival:
            if protocol == 'SIMULATED':
                raise ValueError('file rows must follow arrival_s order; measurement times may reorder')
            record['decision'] = 'DELIVERY_CLOCK_REGRESSION'
            continue
        previous_arrival = arrival
        identity = (raw['protocol'],raw['session'],tag,anchor,sequence)
        uid = '/'.join(map(str,identity))
        record['uid'] = uid
        if raw['protocol'] != protocol:
            record['decision'] = 'UNSUPPORTED_SOURCE'
        elif tag != 0 or anchor < 0 or sequence < 0 or not raw['session'].strip() or '/' in raw['session']:
            record['decision'] = 'INVALID_IDENTITY'
        elif arrival < t:
            record['decision'] = 'ARRIVAL_BEFORE_MEASUREMENT'
        elif uid in unique:
            record['decision'] = 'DUPLICATE'
        else:
            unique[uid] = record
            j = bisect.bisect_left(times, t)
            if t < times[0] or t > times[-1]:
                record['decision'] = 'OUTSIDE_LIO'
                continue
            k = j if j == 0 or times[j]-t < t-times[j-1] else j-1
            record['node'] = k
            if not math.isfinite(time_uncertainty) or time_uncertainty < 0 or (protocol=='uwb3' and time_uncertainty==0):
                record['decision'] = 'INVALID_TIME_UNCERTAINTY'
            elif abs(times[k]-t)+time_uncertainty > ASSOCIATION_S+1e-9:
                record['decision'] = 'TIME_ASSOCIATION'
            elif arrival > times[k]+DEADLINE_S+1e-9:
                record['decision'] = 'LATE_ARRIVAL'
            elif times[j] != t and (times[j]-times[j-1] > MAX_LIO_GAP_S+1e-9 or
                                     times[j] > times[k]+DEADLINE_S):
                record['decision'] = 'LIO_INTERPOLATION_GAP'
            else:
                if times[j] == t:
                    tag_xyz = positions[j]+rotations[j]@arm
                else:
                    alpha = (t-times[j-1])/(times[j]-times[j-1])
                    q = quaternion_slerp(quaternions[j-1], quaternions[j], alpha)
                    tag_xyz = positions[j-1]*(1-alpha)+positions[j]*alpha+quaternion_matrix(q)[:3,:3]@arm
                buckets[k].append(dict(uid=uid, input_row=i, session=raw['session'], anchor=anchor,
                                       t=t, range_m=distance, tag_xyz=tag_xyz, valid=valid,
                                       los_quality_ok=quality, arrival_s=arrival, time_uncertainty_s=time_uncertainty,
                                       quality_valid=quality_valid,rx_power_dbm=rx,fp_power_dbm=fp))
    return buckets, trace, unique


def run(args):
    config = yaml.safe_load(args.config.read_text())
    if config['rtk_backend'].get('uwb_fusion_mode') != 'tunnel_1d':
        raise ValueError('research replay requires explicit tunnel_1d; range_3d uses the existing ROS backend')
    settings = config['tunnel']
    if set(settings) - {'centerline','anchors','tag_arm_body_m','evidence','selection'}:
        raise ValueError('unexpected tunnel option; this model accepts no range bias or time offset')
    selector = TunnelSelector(settings)
    protocol, attempts = inputs(args, selector, settings.get('evidence'))
    poses = read_csv(args.poses, POSE)
    values = np.array([[float(row[k]) for k in POSE] for row in poses])
    if len(poses) < 2 or not np.isfinite(values).all() or np.any(np.diff(values[:,0]) <= 0):
        raise ValueError('need finite LIO poses with increasing times')
    if np.max(np.abs(np.linalg.norm(values[:,4:], axis=1)-1.)) > 1e-6:
        raise ValueError('input requires unit body-to-world quaternions in xyzw order')
    times, pos, quaternions = values[:,0], values[:,1:4], values[:,4:]
    rotations = [quaternion_matrix(q)[:3,:3] for q in quaternions]
    buckets, events, unique = associate(attempts, times, pos, quaternions, rotations, selector.arm, protocol)
    audits, graph_input = [], []
    for i, t in enumerate(times):
        rotation = rotations[i]
        audit, edge = selector.step(i, float(t), pos[i], rotation,
                                    sorted(buckets[i], key=lambda e:(e['t'],e['input_row'])))
        audit['edge'] = edge
        audits.append(audit)
        for item in audit['events']:
            unique[item['uid']]['decision'] = item['reason']
        for uid, reason in audit['retired']:
            unique[uid]['decision'] = reason
        if edge:
            for uid in edge['event_uids']:
                unique[uid]['decision'] = 'PROPOSED'
        # Project the frozen MID360 body translation variance on the actual segment tangent.
        cosine = float(np.dot(audit['tangent'],rotation[:,0]))
        sigma = math.sqrt(.001**2 + (.05**2-.001**2)*cosine**2)
        start, ds, sd = (-1,0.,0.) if args.lio_only or not edge else (edge['i'],edge['ds'],edge['sigma_m'])
        graph_input.append(f"{t:.17g} {audit['s_lio']:.17g} {sigma:.17g} {start} {ds:.17g} {sd:.17g}\n")
    for row in unique.values():
        if row['decision']=='BUFFERED':
            row['decision']='END_UNPAIRED'
    process = subprocess.run([str(args.graph.resolve())], input=''.join(graph_input), text=True,
                             stdout=subprocess.PIPE, check=True)
    graph = list(csv.DictReader(io.StringIO(process.stdout)))
    if len(graph) != len(poses):
        raise RuntimeError('scalar graph row count does not match LIO node plan')
    trajectory = []
    for i, (row, audit) in enumerate(zip(graph, audits)):
        if int(row['index']) != i or float(row['t']) != times[i]:
            raise RuntimeError('scalar graph node mismatch')
        if audit['edge']:
            for uid in audit['edge']['event_uids']:
                sample = unique[uid]
                if sample['graph_decision']:
                    raise RuntimeError(f'event reused: {uid}')
                sample['graph_decision'] = 'LIO_ONLY' if args.lio_only else row['decision']
                sample['used'] = int(row['decision']=='ACCEPTED')
        seg = audit['segment']
        tangent = np.array(audit['tangent'])
        # Only interior vertices change tangent. Make the displayed correction
        # vanish continuously at a sharp bend; the scalar graph is untouched.
        s = audit['s_lio']
        clearance = min(s-selector.start[seg] if seg else math.inf,
                        selector.start[seg+1]-s if seg+1<len(selector.length) else math.inf)
        if audit['projection_margin_m'] is not None:
            clearance = min(clearance, audit['projection_margin_m'])
        u = max(0., min(1., clearance/CORNER_BLEND_M))
        gain = u*u*(3.-2.*u)
        applied = gain*float(row['correction'])
        p = pos[i]+tangent*applied
        trajectory.append(dict(row, x=p[0],y=p[1],z=poses[i]['z'],
                               **{k:poses[i][k] for k in POSE[4:]},
                               segment=seg, pair='/'.join(map(str,audit['pair'])),
                               switch=int(bool(audit['switch'])), reason=audit['reason'],
                               applied_m=applied, gain=gain, ux=tangent[0],uy=tangent[1],uz=tangent[2]))
    total_s = times[-1]-times[0]
    pair_s = sum(dt for dt,a in zip(np.diff(times),audits) if a['pair'])
    accepted = sum(r['decision']=='ACCEPTED' for r in graph)
    if any(not e['decision'] for e in events) or sum(e['used'] for e in events)!=4*accepted:
        raise RuntimeError('event accounting mismatch')
    summary = dict(mode='tunnel_1d',source=protocol,lio_only=args.lio_only,
                   nodes=len(poses), received=len(events), consumed_events=4*accepted,
                   accepted_factors=accepted, fresh_pair_epoch_fraction_s=pair_s/total_s,
                   node_reasons=dict(Counter(a['reason'] for a in audits)),
                   event_decisions=dict(Counter(e['decision'] for e in events)),
                   graph_decisions=dict(Counter(r['decision'] for r in graph)),
                   mean_graph_ms=float(np.mean([float(r['update_ms']) for r in graph])))
    args.out.mkdir(parents=True, exist_ok=False)
    write_csv(args.out/'trajectory.csv', list(trajectory[0]), trajectory)
    write_csv(args.out/'events.csv', list(events[0]) if events else EVENT+['input_row','uid','node','decision','used','graph_decision'], events)
    with (args.out/'selection.jsonl').open('x') as stream:
        for audit,row in zip(audits,graph):
            audit['graph_decision']=row['decision']
            stream.write(json.dumps(audit,allow_nan=False)+'\n')
    (args.out/'summary.json').write_text(json.dumps(summary,indent=2)+'\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    for name in ('config','poses','graph','out'):
        parser.add_argument('--'+name, required=True, type=Path)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument('--events',type=Path,help='synthetic CSV only')
    source.add_argument('--uwb3-bag',type=Path,help='original reviewed manager bag; requires native reader build')
    parser.add_argument('--lio-only',action='store_true')
    try:
        run(parser.parse_args())
    except (ValueError, KeyError, OSError, subprocess.CalledProcessError) as error:
        sys.exit(str(error))
