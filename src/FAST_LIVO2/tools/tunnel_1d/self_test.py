#!/usr/bin/env python3
"""Run a truth-labelled synthetic tunnel replay without ROS, hardware or production inputs."""

import argparse
import csv
import json
import math
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import yaml


ROOT = Path(__file__).resolve().parent
DT = 0.1
ARM = np.array([0.29, -0.12, 0.17])
START = np.array([7., -3., 0.])
AXIS = np.array([0.8, 0.6, 0.])
BEND_AXIS = np.array([-0.6, 0.8, 0.])
END = 32.
BOUNDARY = 16.
SCALE = 1.045
STILL_S = 4.
RF_LIMITS = dict(min_fp_dbm=-90., max_rx_fp_gap_db=8.)
OSC_S = STILL_S + (BOUNDARY - STILL_S - .30) / SCALE


def write_csv(path, rows):
    with path.open('x', newline='') as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def read_csv(path):
    with path.open(newline='') as stream:
        return list(csv.DictReader(stream))


def along(t):
    # The oscillation is centered on the interval boundary in the LIO prediction.
    if 28. <= t <= 34.:
        return OSC_S + .10 * math.sin((t - 28.) * math.pi)
    return float(np.interp(t, [0, 4, 28, 34, 45, 50, 59, 84, 90, 99, 112],
                          [STILL_S, STILL_S, OSC_S, OSC_S, 22, 22, 27, 11, 10.88, 10.88, 5]))


def center(s, turn):
    if turn and s > BOUNDARY:
        return START + BOUNDARY * AXIS + (s - BOUNDARY) * BEND_AXIS, BEND_AXIS
    return START + s * AXIS, AXIS


def truth(t, turn):
    s = along(t)
    p, axis = center(s, turn)
    side = np.array([-axis[1], axis[0], 0.])
    lateral = 0. if turn else .3 + .10 * math.sin(s / 4.)
    p = p + side * lateral
    p[2] = .71 + .035 * math.sin(s / 5.)
    # The stop at 45--50 s includes an in-place heading change with nonzero lever arm.
    yaw = math.atan2(axis[1], axis[0]) + .18 * math.sin(s / 4.) + .5 * np.clip((t-45.)/5., 0., 1.)
    pitch = .09 * math.cos(s/3.)
    roll = .055 * math.sin(s/6.)
    cr, cp, cy = np.cos(np.array([roll, pitch, yaw]) / 2.)
    sr, sp, sy = np.sin(np.array([roll, pitch, yaw]) / 2.)
    q = np.array([sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
                  cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy])
    v = q[:3]
    # Quaternion-vector product, independent of the replay implementation.
    tag = p + ARM + 2. * np.cross(v, np.cross(v, ARM) + q[3]*ARM)
    return s, p, q, tag, axis


def scenario(folder, turn=False, faults=False):
    folder.mkdir()
    anchors = []
    for k, s in enumerate((0., BOUNDARY, END), 1):
        p, axis = center(s, turn)
        # Zero horizontal offset at the common vertex avoids ambiguous surveyed station.
        offset = 0. if turn and k == 2 else [0.45,-.55,.35][k-1]
        p = p + offset * np.array([-axis[1], axis[0], 0.])
        p[2] = [2.0, 2.23, 1.85][k-1]
        anchors.append(dict(id=k,s=s,position=p.tolist(),los_s=[[0., END]],rf_quality=RF_LIMITS.copy()))
    centerline = [center(0.,turn)[0].tolist(), center(END,turn)[0].tolist()]
    if turn:
        centerline.insert(1, center(BOUNDARY,turn)[0].tolist())
    config = dict(rtk_backend=dict(uwb_fusion_mode='tunnel_1d'),tunnel=dict(
        evidence=dict(source='SYNTHETIC',clock='SYNTHETIC_MEASUREMENT',geometry='SYNTHETIC_SURVEY',
                      lever_arm='SYNTHETIC_KNOWN',los='SYNTHETIC_SURVEY'),
        centerline=centerline, anchors=anchors, tag_arm_body_m=ARM.tolist()))
    config_path = folder/'config.yaml'
    config_path.write_text(yaml.safe_dump(config))
    poses, events, references, labels = [], [], [], []
    session = 'synthetic-1'
    for i in range(1+round(112./DT)):
        t = round(1. + i*DT, 6)
        elapsed = t-1.
        s,p,q,_,axis=truth(elapsed,turn)
        # Same scale error along each physical leg. On the bend the raw input
        # follows the path continuously, so never inject a pose jump there.
        raw_s = STILL_S+(s-STILL_S)*SCALE
        raw_center,_=center(raw_s,turn)
        true_center,_=center(s,turn)
        raw_p = p + raw_center-true_center
        poses.append(dict(t=t, **dict(zip(('x','y','z'), raw_p)), **dict(zip(('qx','qy','qz','qw'),q))))
        references.append(dict(t=t, s=s, x=p[0],y=p[1],z=p[2]))
        for a in anchors:
            aid = a['id']
            offset = (aid-2)*.014
            tm = t+offset
            _,_,_,tag,_ = truth(elapsed+offset,turn)
            noise = .003*math.sin(i*.43 + 1.3*aid)
            r = float(np.linalg.norm(tag-np.array(a['position'])))+noise
            valid = 1
            quality = 1
            fp_power = -78.
            delay = .055 + .023 * (-1)**(i+aid)
            label = ''
            # Truth labels belong only to the evaluator and never enter the replay.
            if faults:
                if (aid==1 and 8 <= elapsed < 11) or (12 <= elapsed < 15):
                    valid=0
                    label='one_station_invalid' if elapsed < 11 else 'all_stations_invalid'
                elif aid in (2,3) and 52 < elapsed < 56:
                    # A common fictitious forward displacement changes near/far ranges
                    # with opposite signs; each epoch is internally geometrically consistent.
                    false_s = .30*math.sin(math.pi*(elapsed-52.)/4.)**2
                    r = float(np.linalg.norm(tag+axis*false_s-np.array(a['position'])))+noise
                    label='coherent_false_displacement'
                elif aid==2 and 65 <= elapsed < 66:
                    quality=0
                    label='quality_nlos'
                elif aid==2 and i==670:
                    r+=.20
                    fp_power=-105.
                    label='weak_first_path_unflagged'
                elif aid==1 and i==176:
                    r+=4.
                    label='unflagged_spike'
                elif aid==2 and i==190:
                    delay=.75
                    label='late'
                elif aid==2 and i==194:
                    label='dropped'
                elif aid==1 and i==204:
                    delay=.235
                    label='reordered_timely'
            event=dict(protocol='SIMULATED',session=session,tag=0,anchor=aid,sequence=i+1,
                       t=round(tm,6),arrival_s=round(tm+delay,6),range_m=r,valid=valid,
                       los_quality_ok=quality, rx_power_dbm=-75., fp_power_dbm=fp_power, quality_valid=1)
            if faults and aid==1 and i==230:
                event['protocol']='FRAME7'
                label='untrusted_source'
            if label!='dropped':
                events.append(event)
            if label:
                labels.append(dict(anchor=aid,sequence=i+1,t=event['t'],label=label))
            if faults and aid==1 and i==220:
                events.append(dict(event,arrival_s=round(event['arrival_s']+.007,6)))
                labels.append(dict(anchor=aid,sequence=i+1,t=event['t'],label='duplicate'))
    events.sort(key=lambda e:e['arrival_s'])
    write_csv(folder/'poses.csv',poses)
    write_csv(folder/'events.csv',events)
    write_csv(folder/'truth.csv',references)
    if labels:
        write_csv(folder/'fault_labels.csv',labels)
    return poses,references,labels


def run(folder, mode, graph, config=None):
    args = [sys.executable, str(ROOT/'replay.py'), '--config', str(config or folder/'config.yaml'),
            '--poses', str(folder/'poses.csv'), '--events', str(folder/'events.csv'),
            '--graph', str(graph), '--out', str(folder/mode)]
    if mode=='lio_only':
        args.append('--lio-only')
    return subprocess.run(args, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)


def read_values(rows, fields):
    return np.array([[float(r[k]) for k in fields] for r in rows])


def survey_chainage(points, turn):
    """Score the published XYZ directly against the independent synthetic survey."""
    vertices = [center(0.,turn)[0]]
    if turn:
        vertices.append(center(BOUNDARY,turn)[0])
    vertices.append(center(END,turn)[0])
    stations = []
    tangents = []
    for p in points:
        feet = []
        cumulative = 0.
        for a,b in zip(vertices,vertices[1:]):
            length = np.linalg.norm(b-a)
            axis = (b-a)/length
            arc = np.clip((p-a)@axis,0.,length)
            feet.append((np.linalg.norm((a+arc*axis-p)[:2]),cumulative+arc,axis))
            cumulative += length
        _,s,axis = min(feet,key=lambda f:f[0])
        stations.append(s)
        tangents.append(axis)
    return np.array(stations),np.array(tangents)


def trial(folder, graph, turn, faults):
    poses, refs, labels = scenario(folder, turn, faults)
    wall_s = {}
    for mode in ('lio_only','active'):
        started = time.perf_counter()
        result = run(folder,mode,graph)
        wall_s[mode] = time.perf_counter()-started
        if result.returncode:
            raise RuntimeError(result.stdout)
    raw=read_csv(folder/'lio_only'/'trajectory.csv')
    uwb=read_csv(folder/'active'/'trajectory.csv')
    assert len(raw)==len(uwb)==len(refs)
    assert [r['t'] for r in raw]==[r['t'] for r in uwb]
    xyz=('x','y','z')
    qfields=('qx','qy','qz','qw')
    positions, raw_output, fused = [read_values(rows,xyz) for rows in (poses,raw,uwb)]
    np.testing.assert_allclose(raw_output,positions,rtol=0,atol=5e-13)
    np.testing.assert_array_equal(read_values(poses,qfields),read_values(uwb,qfields))
    assert int(raw[-1]['added_total'])==0
    raw_chainage, axes = survey_chainage(positions, turn)
    checked_chainage,_ = survey_chainage(fused, turn)
    np.testing.assert_allclose(axes,read_values(uwb,('ux','uy','uz')),rtol=0.,atol=1.e-12)
    np.testing.assert_allclose(np.linalg.norm(axes,axis=1),1.,atol=1.e-12)
    delta=fused-positions
    lateral=np.einsum('ij,ij->i',delta,np.column_stack((-axes[:,1],axes[:,0],axes[:,2])))
    transverse=float(np.max(np.abs(lateral)))
    zchange=float(np.max(np.abs(delta[:,2])))
    assert transverse<1.e-12 and zchange==0
    arcs=np.array([r['s'] for r in refs])
    lio_s=np.array([float(r['s_lio']) for r in raw])
    axial=np.einsum('ij,ij->i',delta,axes)
    assert np.max(np.abs(axial))>.005
    np.testing.assert_allclose(raw_chainage, lio_s, rtol=0., atol=1.e-11)
    ae=checked_chainage-arcs
    baseline=float(np.sqrt(np.mean((raw_chainage-arcs)**2)))
    corrected=float(np.sqrt(np.mean(ae**2)))
    if not turn:
        assert corrected < baseline, (corrected, baseline)
    times=np.array([float(r['t'])-1. for r in uwb])
    pairs=[r['pair'] for r in uwb]
    counts={p:pairs.count(p) for p in sorted(set(pairs))}
    assert counts.get('1/2',0)>10 and counts.get('2/3',0)>10, counts
    accepted=np.array([r['decision']=='ACCEPTED' for r in uwb])
    n_accepted=int(accepted.sum())
    assert n_accepted==int(uwb[-1]['added_total']) and n_accepted>10
    for lo,hi,pair in ((5,21,'1/2'),(51,58,'2/3'),(96,108,'1/2')):
        idx=np.where((times>lo)&(times<hi)&accepted)[0]
        assert len(idx)>0 and all(pairs[i]==pair for i in idx), (lo,hi,pair)
    static=(times>=91.)&(times<=98.)
    rotating=(times>=45.5)&(times<=49.5)
    lowspeed=(times>=85.)&(times<=89.)
    assert abs(np.ptp(axial[static]))<.03 and abs(np.ptp(axial[rotating]))<.03
    assert np.any(accepted[lowspeed])
    active=np.array([int(r['active_uwb']) for r in uwb])
    active_nodes=[int(r['active_nodes']) for r in uwb]
    assert 195 <= max(active_nodes) <= 202
    assert active[-1]<n_accepted
    changes=[]
    for i,pair in enumerate(pairs):
        if pair and (not changes or changes[-1][1]!=pair):
            changes.append((i,pair))
    assert [pair for _,pair in changes]==['1/2','2/3','1/2'], changes
    assert all(active[i]>0 for i,_ in changes[1:]), 'older UWB edges disappeared at switch'
    assert not any(p=='2/3' for t,p in zip(times,pairs) if 28.3<t<33.7), 'oscillation triggered a false switch'
    delta_steps=np.linalg.norm(np.diff(delta,axis=0),axis=1)
    switch_steps=[float(delta_steps[i-1]) for i,_ in changes[1:]]
    assert max(switch_steps)<.035, switch_steps
    output={'nodes':len(raw),'accepted_factors':n_accepted,'whole_replay_wall_s':wall_s,
            'lio_longitudinal_rmse_m':baseline,'tunnel_published_longitudinal_rmse_m':corrected,
            'max_abs_transverse_change_m':transverse,'max_abs_height_change_m':zchange,
            'max_abs_quaternion_component_change':0.,
            'max_abs_along_correction_m':float(np.max(np.abs(axial))),
            'max_switch_correction_step_m':max(switch_steps),
            'max_any_correction_step_m':float(max(delta_steps)),
            'pair_node_counts':counts,'accepted_nodes_fraction':n_accepted/len(raw),
            'switch_sequence':[(round(times[i],2),p) for i,p in changes],
            'max_active_nodes':max(active_nodes),'last_active_uwb':int(active[-1]),
            'update_ms_median':float(np.median([float(r['update_ms']) for r in uwb])),
            'update_ms_p95':float(np.percentile([float(r['update_ms']) for r in uwb],95))}
    if turn:
        assert len(set(r['segment'] for r in uwb))==2
        near=np.abs(lio_s-BOUNDARY)<.15
        assert np.any(near) and max(np.abs(axial[near]))<.02
        assert np.count_nonzero(accepted[near])==0
        output['max_applied_near_corner_m']=float(max(np.abs(axial[near])))
    ledger=read_csv(folder/'active'/'events.csv')
    assert len(ledger)==len(read_csv(folder/'events.csv'))
    used=[r for r in ledger if r['graph_decision']=='ACCEPTED']
    assert len(set(r['uid'] for r in used))==len(used)==4*n_accepted
    if faults:
        forbidden={'weak_first_path_unflagged','unflagged_spike','quality_nlos','one_station_invalid','all_stations_invalid','late','untrusted_source'}
        expected_bad={(e['anchor'],e['sequence']) for e in labels if e['label'] in forbidden}
        bad=[r for r in used if (int(r['anchor']),int(r['sequence'])) in expected_bad]
        assert not bad, bad
        for name in sorted(forbidden|{'duplicate','dropped','reordered_timely'}):
            target={(e['anchor'],e['sequence']) for e in labels if e['label']==name}
            matched=[r for r in ledger if (int(r['anchor']),int(r['sequence'])) in target]
            if name=='dropped':
                assert not matched
            elif name=='duplicate':
                assert len(matched)==2 and any('DUPLICATE' in r['decision'].upper() for r in matched)
            elif name=='weak_first_path_unflagged':
                assert len(matched)==1 and matched[0]['decision']=='RF_QUALITY_REJECT'
                assert matched[0]['valid']=='1' and matched[0]['los_quality_ok']=='1'
            elif name=='reordered_timely':
                assert len(matched)==1 and matched[0]['graph_decision']=='ACCEPTED'
            else:
                assert len(matched)==len(target)
            output.setdefault('labeled_event_decisions',{})[name]={
                k:sum(r['decision']==k for r in matched) for k in sorted({r['decision'] for r in matched})}
        for lo,hi in ((8.3,10.8),(12.3,14.8)):
            outage=(times>=lo)&(times<=hi)
            assert accepted[outage].sum()==0
            assert np.ptp(axial[outage])<1e-10, 'fallback did not propagate pure LIO increments'
        ambiguous={(e['anchor'],e['sequence']) for e in labels if e['label']=='coherent_false_displacement'}
        used_ambiguous=[r for r in used if (int(r['anchor']),int(r['sequence'])) in ambiguous]
        assert used_ambiguous, 'unobservable common-mode fault was never exercised'
        output['coherent_false_events']=len(ambiguous)
        output['coherent_false_events_in_accepted_factors']=len(used_ambiguous)
        output['coherent_false_acceptance_fraction']=len(used_ambiguous)/len(ambiguous)
        affected_uids={r['uid'] for r in ledger if (int(r['anchor']),int(r['sequence'])) in ambiguous}
        selection=[json.loads(line) for line in (folder/'active'/'selection.jsonl').read_text().splitlines()]
        output['accepted_factors_containing_coherent_false_event']=sum(
            bool(r['edge'] and affected_uids.intersection(r['edge']['event_uids'])) for r in selection if r['graph_decision']=='ACCEPTED')
        affected_proposals=[r for r in selection if r['edge'] and affected_uids.intersection(r['edge']['event_uids'])]
        output['proposed_factors_containing_coherent_false_event']=len(affected_proposals)
        output['fault_containing_proposal_acceptance_fraction']=output['accepted_factors_containing_coherent_false_event']/len(affected_proposals)
        output['fraction_of_accepted_factors_containing_fault']=output['accepted_factors_containing_coherent_false_event']/n_accepted
        output['labelled_fault_events']=len(expected_bad)
        output['labelled_fault_events_in_accepted_factors']=len(bad)
        output['labelled_fault_event_acceptance_fraction']=len(bad)/len(expected_bad)
    return output



def selector_contract(config_path):
    from selection import TunnelSelector

    config = yaml.safe_load(config_path.read_text())['tunnel']
    selector = TunnelSelector(config)
    p = center(5., False)[0] + np.array([0.,0.,.72])
    tag = p + ARM

    def observation(anchor, t, session):
        d = float(np.linalg.norm(tag-selector.anchor[anchor][1]))
        return dict(uid=f'{session}/{anchor}/{t}', session=session, anchor=anchor, t=t,
                    range_m=d, valid=True, los_quality_ok=True,
                    rx_power_dbm=-75., fp_power_dbm=-78., quality_valid=True)

    # Evaluate the actual inverse-range projection on both sign branches.
    derivative_errors = []
    for anchor in (1,2):
        e = observation(anchor,1.,'first')
        result, sample = selector._range(e,1.,tag,0,(1,2))
        assert result=='BUFFERED'
        offsets = []
        for dr in (-1.e-5,1.e-5):
            _, perturbed = selector._range(dict(e,range_m=e['range_m']+dr),1.,tag,0,(1,2))
            offsets.append(perturbed['offset'])
        expected = math.sqrt(sample['variance'])/.1 * (1. if anchor==1 else -1.)
        derivative_errors.append(abs((offsets[1]-offsets[0])/2.e-5-expected))
    assert max(derivative_errors) < 1.e-8
    clean = observation(1,1.,'first')
    for raw_fields in (dict(quality_valid=False), dict(fp_power_dbm=float('nan')),
                       dict(rx_power_dbm=-69., fp_power_dbm=-80.)):
        reason,sample=selector._range(dict(clean,**raw_fields),1.,tag,0,(1,2))
        assert reason=='RF_QUALITY_REJECT' and sample is None
    _,edge=selector.step(0,1.,p,np.eye(3),[observation(1,1.,'first')])
    assert edge is None
    a,edge=selector.step(1,1.1,p,np.eye(3),[observation(2,1.1,'new')])
    assert edge is None and not a['pair'] and a['retired'][0][1]=='SESSION_CHANGED'
    a,edge=selector.step(2,1.2,p,np.eye(3),[observation(1,1.2,'first')])
    assert edge is None and a['events'][0]['reason']=='INVALID_OR_OLD_SESSION'
    # LOS map rejection is independent of all device validity and quality bits.
    config['anchors'][1]['los_s']=[[17.,30.]]
    selector = TunnelSelector(config)
    events=[observation(k,1.,'new') for k in (1,2)]
    a,edge=selector.step(0,1.,p,np.eye(3),events)
    assert edge is None and not a['pair'] and a['reason']=='OUTSIDE_SURVEYED_LOS'
    # Alternate stations at distinct pose epochs. With constant geometry a stationary
    # body must have zero estimated axial displacement, despite the two arrival times.
    asynchronous=TunnelSelector(yaml.safe_load(config_path.read_text())['tunnel'])
    async_edges=[]
    for i in range(26):
        t=2.+.1*i
        k=1+i%2
        a,edge=asynchronous.step(i,t,p,np.eye(3),[observation(k,t,'async')])
        if edge:
            assert abs(edge['ds'])<1.e-10 and len(set(edge['event_uids']))==4
            async_edges.append(edge)
    assert async_edges
    off_track = TunnelSelector(yaml.safe_load(config_path.read_text())['tunnel'])
    a, edge = off_track.step(0, 1., p+3.*np.array([-AXIS[1],AXIS[0],0.]), np.eye(3), [])
    assert edge is None and a['reason']=='OUTSIDE_CORRIDOR'
    config.update(centerline=[[0,0,0],[10,0,0],[10,10,0]], anchors=[
        dict(id=k+1,s=float(10*k),position=pos,los_s=[[0,20]],rf_quality=RF_LIMITS.copy())
        for k,pos in enumerate(([0,0,1.55],[10,0,1.55],[10,10,1.55]))])
    corner = TunnelSelector(config)
    for i, lateral in enumerate((1.99,2.01)):
        a,_=corner.step(i,1.+i*.1,[8.,lateral,.72],np.eye(3),[])
        assert a['segment']==i and abs(a['projection_margin_m']-.01)<1.e-9
    return dict(rf_missing_nonfinite_and_excess_gap_rejected=True, off_center_corner_seam_checked=True,
                max_inverse_range_derivative_error=max(derivative_errors),
                alternating_station_edges=len(async_edges),
                session_restart_retires_pending=True, old_session_rejected=True,
                surveyed_los_required=True)


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--graph', type=Path, required=True)
    parser.add_argument('--out', type=Path, required=True)
    args=parser.parse_args()
    args.out.mkdir(parents=True,exist_ok=False)
    graph=args.graph.resolve()
    subprocess.run([str(graph),'--self-test'],check=True)
    summary={}
    for name,turn,faults in [('straight',False,False),('faults',False,True),('corner',True,False)]:
        summary[name]=trial(args.out/name,graph,turn,faults)
    summary['selector_contract']=selector_contract(args.out/'straight'/'config.yaml')
    cfg=yaml.safe_load((args.out/'straight'/'config.yaml').read_text())
    cfg['tunnel']['evidence']['clock']='UNKNOWN'
    missing=args.out/'unknown_clock.yaml'
    missing.write_text(yaml.safe_dump(cfg))
    result=run(args.out/'straight','missing_evidence',graph,missing)
    assert result.returncode!=0 and 'SYNTHETIC' in result.stdout and 'evidence' in result.stdout
    summary['unknown_clock_refused']=True
    summary['interpretation']='Synthetic controlled motion only; truth and fault labels are stored outside replay inputs.'
    (args.out/'metrics.json').write_text(json.dumps(summary,indent=2)+'\n')
    print(json.dumps(summary,indent=2))


if __name__=='__main__':
    main()
