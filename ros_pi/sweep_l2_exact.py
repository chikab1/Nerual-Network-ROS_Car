"""Run the exact-G grid and tagged baselines without initializing ROS or serial."""
import argparse
import csv
from concurrent.futures import ProcessPoolExecutor
from itertools import product
import json
from pathlib import Path
import subprocess
import sys
import types

import numpy as np
import sweep_l2_rbf as bench
import control_app as m

ROOT = Path(__file__).resolve().parents[1]
DEFAULT = (14., .05, .8, 1.2, .20, 15.)


def grid():
    for k, kb, pair, leak, k3 in product((10.,14.,18.,22.,26.),(.02,.05,.10),
            ((.5,.8),(.8,1.2),(1.,1.5),(1.2,1.8)),(.2,.25,.35),(15.,20.,25.)):
        yield k, kb, *pair, leak, k3


def factory(params, mode=0):
    if params is None:
        return bench.controller(None, mode)
    k, kb, gv, gw, leak, k3 = params[:6]
    weight = params[6] if len(params) == 7 else 1.
    c = m.ThreeStageController(m.ControllerConfig(controller_mode=mode, wheel_gain=k,
                               wheel_blf_gain=kb, current_gain=k3, auxiliary_weight2=weight))
    c.rbf.gamma, c.rbf.leak = np.array([gv, gw]), leak
    return c


def trial(params):
    row = dict(params=params, cases={}, passed=False)
    try:
        row['symmetry'] = bench.symmetry(params, factory)
    except m.ControlFault as exc:
        row['symmetry_fault'] = str(exc)
    for name in 'ABCD':
        diag = {}
        try:
            case, poses = bench.run(name, params, factory, diag)
            row['cases'][name] = case
            if name == 'A':
                nominal = poses
        except m.ControlFault as exc:
            last = diag.get('last', {})
            attempt = diag.get('attempt', {})
            row['cases'][name] = dict(fault=str(exc), frame=diag['frame'],
                z3=attempt.get('current_error',last.get('current_error')), amps=diag.get('amps'),
                rate=attempt.get('current_reference_rate_a_s'),
                last_pwm=last.get('pwm'), last_rate=last.get('current_reference_rate_a_s'),
                last_z2=last.get('wheel_error'), peak_rate=diag.get('peak_rate'))
    cases = row['cases']
    if all('fault' not in c for c in cases.values()):
        outside = np.flatnonzero(np.linalg.norm(poses[1300:,:2]-nominal[1300:,:2],axis=1) > .01)
        row['metrics'] = [float(np.mean([c[key] for c in cases.values()]))
                          for key in ('rmse','steady','pwm_rms')] + [.05*int(outside[-1]+1) if len(outside) else 0.]
        row['passed'] = bool(row.get('symmetry') == 0 and all(
            c['frames']==2000 and c['z3']<.25 and c['clips']==0 and c['rate_peak']<3.
            and c['hf_rms']<.10 and (n not in 'AD' or c['overshoot']<15.) for n,c in cases.items()))
    return row


def baseline(tag):
    source = subprocess.check_output(['git','show',tag+':ros_pi/control_app.py'], cwd=ROOT)
    module = types.ModuleType('tag_controller')
    sys.modules[module.__name__] = module
    exec(compile(source,tag,'exec'),module.__dict__)
    original = bench.m
    try:
        bench.m = module
        return trial(None)
    finally:
        bench.m = original


def trace_startup(docs):
    diag = {'trace': []}
    try:
        bench.run('A', DEFAULT, factory, diag)
    except m.ControlFault:
        if not diag.get('fault'):
            raise
    c = factory(DEFAULT)
    cfg = c.config
    with (docs/'l2_exact_startup.csv').open('w', newline='', encoding='utf8') as f:
        out = csv.writer(f, lineterminator='\n')
        out.writerow('frame side z2 p2 eta2 eta2_dot nu2_dot ref_rate z3 L3_cross L3_feedback target_rate pwm'.split())
        for k, d in enumerate(diag['trace']):
            if k < 3:
                continue
            z2, z3, eta, nu, alpha, rate, target = (np.asarray(d[key]) for key in (
                'wheel_error','current_error','eta2_before','nu2','current_reference',
                'current_reference_rate_a_s','current_target_rate_a_s'))
            p = c.G.T @ (z2 / (cfg.wheel_error_bound_mps**2-z2**2))
            b3 = cfg.current_error_bound_a**2-z3**2
            cross = -b3*p
            feedback = -cfg.current_gain*z3-cfg.current_blf_gain*z3/b3
            np.testing.assert_allclose(rate+cross+feedback, target, atol=1e-12)
            slope = m._sat_slope(nu+eta,cfg.current_reference_limit_a,c._saturation_mode(),cfg.saturation_gamma)
            for j in range(2):
                ed = m._auxiliary_rate_value(eta[j],p[j],nu[j],alpha[j],cfg.auxiliary_sigma2,
                                             cfg.auxiliary_damping2,cfg.auxiliary_kind)
                out.writerow([k,'RL'[j],z2[j],p[j],eta[j],ed,rate[j]/slope[j]-ed,
                              rate[j],z3[j],cross[j],feedback[j],target[j],d['pwm'][j]])


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--workers',type=int,default=1)
    parser.add_argument('--verify',action='store_true')
    args = parser.parse_args()
    if args.verify:
        result = trial(None)
        print(json.dumps(result,default=m.json_default))
        return int(not result['passed'])
    docs = ROOT / 'docs'
    trace_startup(docs)
    rows = []
    with ProcessPoolExecutor(args.workers) as pool:
        for row in pool.map(trial, grid(), chunksize=2):
            rows.append(row)
            if len(rows)%60 == 0:
                print(len(rows), 'passed', sum(r['passed'] for r in rows), flush=True)
    with (docs/'l2_exact_grid.csv').open('w',newline='',encoding='utf8') as f:
        out = csv.writer(f,lineterminator='\n')
        out.writerow('k2 kb2 gamma_v gamma_w leak k3 symmetry passed case fault frame last_peak_A peak_rate_before_fault abs_z3_at_event rmse hf_rms overshoot'.split())
        for row in rows:
            for case, d in row['cases'].items():
                z = d.get('z3')
                out.writerow([*row['params'],row.get('symmetry',row.get('symmetry_fault')),row['passed'],
                    case,d.get('fault',''),d.get('frame',2000),d.get('amps',d.get('peak_A')),d.get('peak_rate',d.get('rate_peak')),
                    np.max(np.abs(z)) if z is not None else '',d.get('rmse'),d.get('hf_rms'),d.get('overshoot')])
    summary = dict(n=len(rows),passed=[r for r in rows if r['passed']],
                   diagnostic=next(r for r in rows if r['params']==DEFAULT))
    for tag in ('v2.0-pure-whitebox','v2.1-l2-online-rbf'):
        summary[tag] = baseline(tag)
    (docs/'l2_exact_results.json').write_text(json.dumps(summary,indent=2,allow_nan=False,
        default=m.json_default)+'\n',encoding='utf8')


if __name__ == '__main__':
    sys.exit(main())
