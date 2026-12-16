"""Re-run the frozen suidao2 p93 experiment and the deterministic bend."""
import argparse
import gzip
import hashlib
import json
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import yaml

import replay
import self_test

MODES = dict(A='lio_only', B='short_baseline', d2='long_baseline_dist', t2='long_baseline_time')


def check_policy():
    from selection import OutputOffset, TunnelSelector
    from experiment_config import baseline_config

    for bad in (None, {'mode':'typo'}, {'fallback':'force'}, {'time_s':20.},
                {'rate_mps':0.}, {'distance_m':True}, {'deadband_m':float('nan')}, {'typo':1}):
        try:
            baseline_config(bad)
        except ValueError:
            continue
        raise AssertionError(bad)

    cfg = dict(centerline=[[0,0,0],[10,0,0],[10,2,0],[0,2,0]], tag_arm_body_m=[0,0,0],
               anchors=[dict(id=i+1,s=i*10,position=[i*10,0,0],los_s=[[0,10]]) for i in (0,1)])

    def step(i, x, active=True):
        events = [dict(uid=f'{i}/{k}',anchor=k,session='one',t=i*.1,valid=True,
                           los_quality_ok=True,range_m=abs(x-a)) for k,a in ((1,0),(2,10))]
        return selector.step(i,i*.1,[x,0,0],np.eye(3),events if active else [])[1]

    for fallback in ('coast','short_baseline'):
        cfg['baseline'] = dict(mode='long_baseline_dist',fallback=fallback)
        selector = TunnelSelector(cfg)
        # Reversal covers 3 m of travel but only 1 m net.
        assert not any(step(i,x) for i,x in ((0,5.),(5,6.),(10,4.)))
        assert step(21,4.,False) is None
        assert selector.baseline.counts['break_PAIR_INTERRUPTED']==1
        assert step(22,4.) is None and step(25,4.) is None
        edge = step(27,4.)
        if fallback=='short_baseline':
            assert edge['i']==25 and selector.baseline.counts['short_fallback']==1
        else:
            assert edge is None
            edge = step(32,2.)
            assert edge['i']==22 and abs(edge['ds']+2.) < 1e-10
        assert len(set(edge['event_uids']))==4
        for i in range(33,234):
            assert step(i,2.) is None
        assert selector.baseline.counts['break_LAG_EXPIRED']==1

    cfg['baseline'] = dict(mode='long_baseline_time', time_s=.6)
    selector = TunnelSelector(cfg)
    assert not any(step(i,5.) for i in range(6))
    assert step(6,5.)['i']==0

    # Two nearby, non-adjacent branches with opposite surveyed directions.
    selector = TunnelSelector(cfg)
    out = OutputOffset(selector)
    offsets = []
    for i,y in enumerate([0.]*15 + list(np.linspace(0.,2.,41)) + [2.]*15):
        audit, edge = selector.step(i,i*.1,[5.,y,0.],np.eye(3),[])
        assert not edge
        if i==35:
            assert audit['reason']=='AMBIGUOUS_SEGMENT'
        offset, _, _ = out.step(i*.1,.08 if i else 0.,i==1,audit)
        offsets.append(offset)
    assert offsets[12][0] > .01 and np.max(np.abs(np.array(offsets)[35:])) < 1e-10
    assert np.max(np.linalg.norm(np.diff(offsets,axis=0),axis=1)) <= .02500001
    # An abrupt branch jump still obeys the vector limit, including sign reversal.
    out = OutputOffset(selector)
    for i,y in enumerate([0.]*12+[2.]*12):
        audit,_ = selector.step(100+i,10.+i*.1,[5.,y,0.],np.eye(3),[])
        old = out.offset.copy()
        delta,_,_ = out.step(i*.1,.08 if i else 0.,i in (1,20),audit)
        assert delta[0]>=0. and np.linalg.norm(delta-old)<=.02500001
    assert np.allclose(delta,0.)
    out = OutputOffset(selector)
    out.step(0.,0.,False)
    assert out.step(.1,.001,True)[1]==0.
    print('PASS baseline validation, reversal, gap, fallback, lag, branch seam and deadband')


def evaluate(job):
    args, case, seed, rule = job
    name = MODES[rule]
    dest = args.out/case/f'{seed:02d}'/name
    dest.parent.mkdir(parents=True, exist_ok=True)
    if case == 'corner':
        folder = args.out/'bend'
        poses, events, config = folder/'poses.csv', folder/'events.csv', folder/'config.yaml'
    else:
        root = args.archive/'suidao2_uwb_semiphysical_20261128_9aSc0TM5'
        folder = root/'geometry/full'
        poses, config = folder/'poses_medium.csv', folder/'config_4.yaml'
        source = root/'experiment/tapes/full/4/normal'/f'{seed:02d}'
        data = gzip.decompress((source/'input.csv.gz').read_bytes())
        assert hashlib.sha256(data).hexdigest() == json.loads((source/'identity.json').read_text())['input_sha']
        events = dest.with_suffix('.csv')
        events.write_bytes(data)
    cfg = yaml.safe_load(config.read_text())
    if rule != 'A':
        cfg['tunnel']['baseline'] = dict(mode=name, output='legacy' if args.legacy else 'auto')
    path = dest.with_suffix('.yaml')
    path.write_text(yaml.safe_dump(cfg))
    replay.run(SimpleNamespace(config=path, poses=poses, events=events, out=dest,
                               graph=args.graph, lio_only=rule=='A'))
    # Only evaluation reads the reference, after the full graph has finished.
    raw, truth, rows = map(self_test.read_csv, (poses, folder/'truth.csv', dest/'trajectory.csv'))
    assert [float(r['t']) for r in rows] == [float(r['t']) for r in truth]
    xy = self_test.read_values(rows,'xy')
    offset = xy-self_test.read_values(raw,'xy')
    assert np.array_equal(self_test.read_values(rows, ['z','qx','qy','qz','qw']),
                          self_test.read_values(raw, ['z','qx','qy','qz','qw']))
    if case == 'corner':
        axis = np.array([self_test.center(float(r['s']), True)[1][:2] for r in truth])
    else:
        axis = self_test.read_values(truth,['ux','uy'])
    if rule in ('d2','t2'):
        with (dest/'selection.jsonl').open() as f:
            audits = [json.loads(line) for line in f]
        used = set()
        for a in audits:
            edge = a['edge']
            if edge:
                assert len(set(edge['event_uids']))==4 and used.isdisjoint(edge['event_uids'])
                used.update(edge['event_uids'])
                start = audits[edge['i']]
                assert 0. < a['t']-start['t'] < 20.
                assert start['segment']==a['segment'] and start['target_pair']==a['target_pair']
                span = a['t']-start['t'] if rule=='t2' else abs(a['s_lio']-start['s_lio'])
                assert span+1e-9 >= 2.
    error = ((xy-self_test.read_values(truth,'xy'))*axis).sum(axis=1)
    step = np.diff(offset,axis=0,prepend=offset[:1])
    side = np.column_stack((-axis[:,1],axis[:,0]))
    accepted = np.array([r['decision']=='ACCEPTED' for r in rows])
    if rule in ('d2','t2') and not args.legacy:
        if case == 'corner':
            assert accepted.any() and abs((offset*side).sum(axis=1)).max() < 1e-10
        assert np.all(np.linalg.norm(step[1:],axis=1) <= .25*np.diff([float(r['t']) for r in rows])+1e-10)
    return dict(case=case,seed=seed,mode=name,rmse_m=float(np.sqrt(np.mean(error**2))),
                factors=int(accepted.sum()), lateral_step_m=float(abs((step*side).sum(axis=1)).max()),
                lateral_peak_m=float(abs((offset*side).sum(axis=1)).max()),
                coast_step_m=float(np.linalg.norm(step[~accepted],axis=1).max()))


def benchmark(args):
    args.out.mkdir(parents=True,exist_ok=False)
    self_test.scenario(args.out/'bend', turn=True)
    cases = [('corner',1)]
    if args.archive:
        cases.append(('suidao2',20))
    jobs = [(args,c,i,r) for c,n in cases for i in range(n) for r in MODES if r!='A' or i==0]
    with ProcessPoolExecutor(max_workers=6) as pool:
        results = list(pool.map(evaluate,jobs))
    self_test.write_csv(args.out/'scores.csv', results)
    for case, _ in cases:
        rows = [r for r in results if r['case']==case]
        control = rows[0]['rmse_m']
        for mode in MODES.values():
            group = [r for r in rows if r['mode']==mode]
            print(case,mode,'rmse, factors, wins, max lateral step, lateral peak, coast step',
                  np.mean([r['rmse_m'] for r in group]), np.mean([r['factors'] for r in group]),
                  sum(r['rmse_m'] < control for r in group),
                  *(max(r[k] for r in group) for k in ('lateral_step_m','lateral_peak_m','coast_step_m')))


if __name__ == '__main__':
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--graph',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    p.add_argument('--archive',type=Path,help='optional fast_livo_ug_artifacts root')
    p.add_argument('--legacy',action='store_true',help='use the old output map on all spans')
    check_policy()
    benchmark(p.parse_args())
