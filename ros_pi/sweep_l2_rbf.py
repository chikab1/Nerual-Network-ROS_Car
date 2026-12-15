"""Deterministic 20 Hz software-only RBF benchmark. No ROS node or serial I/O."""
import argparse
import csv
import json
import time
from concurrent.futures import ProcessPoolExecutor
from functools import lru_cache
from pathlib import Path

import numpy as np
import control_app as m
from verify_whitebox import PLANT_CI, b5_step


@lru_cache(None)
def path():
    ghost = m.GhostReference(np.zeros(3), mode='figure8', speed=.2, figure8_a=3.5,
                             figure8_b=1.5, startup_accel_mps2=.40)
    return [ghost.sample_with_derivatives(k*.05) for k in range(2000)]


def controller(params, mode=0):
    c = m.ThreeStageController(m.ControllerConfig(controller_mode=mode))
    if params is not None:
        c.rbf.gamma = np.array(params[:2])
        c.rbf.leak = params[2]
        c.rbf.radius = np.array(params[3:5])
        c.rbf.widths = np.array(params[5:])
    return c


def symmetry(params, factory=controller):
    error = 0.
    for mode in range(5):
        l, r = factory(params, mode), factory(params, mode)
        for k in range(14):
            v = 0. if k < 2 else .12
            yaw = 0. if k < 6 else .16
            p = []
            for sign, ctl in ((1, l), (-1, r)):
                u, _ = ctl.step(np.zeros(3), ctl.A @ [.8*v, sign*yaw*.7], np.full(4, v*.25),
                                np.array([0., 0., 0., v, sign*yaw]), [], 12.)
                p.append(u)
            error = max(error, max(abs(p[0]-p[1][::-1])))
            if k < 2:
                error = max(error, max(abs(p[0])))
    return float(error)


def run(case, params, factory=controller, diagnostic=None):
    c = factory(params)
    state, i = np.zeros(5), np.zeros(4)
    resistance = dict(A=1., B=1.5, C=.6, D=1.)[case]
    dead = np.array([.25, .8, .25, .55]) if case in 'BC' else 0.
    a, b, coeff, g, bias = PLANT_CI.T
    rows, rates, pwms, times, poses = [], [], [], [], []
    for k, (ref, linear, angular) in enumerate(path()):
        wheel = c.A @ state[3:]
        tic = time.perf_counter()
        try:
            pwm, d = c.step(state[:3], wheel, i, ref, [], 12., linear_derivatives=linear,
                            angular_derivatives=angular)
        except m.ControlFault as exc:
            if diagnostic is not None:
                diagnostic.update(frame=k, fault=str(exc), attempt=c.attempt)
            raise
        times.append(1000*(time.perf_counter()-tic))
        rate = d['current_reference_rate_a_s']
        if k < 3 and ref[3] < .005:
            c.reset(wheel, np.zeros(2))
            if params is not None and factory is controller:
                assert (*c.rbf.gamma, c.rbf.leak, *c.rbf.radius, *c.rbf.widths) == tuple(params)
            pwm, rate = np.zeros(2), np.zeros(2)
        drive = np.repeat(pwm, 2)
        voltage = np.sign(drive)*np.maximum(0., abs(12.*drive/255.) - dead)
        i = a*i + b*voltage + coeff*np.repeat(wheel, 2) + g*np.sign(drive) + bias
        if diagnostic is not None:
            diagnostic.update(frame=k, last=d, amps=max(abs(i)),
                              peak_rate=max(diagnostic.get('peak_rate',0.),max(np.abs(rate))))
            if 'trace' in diagnostic:
                diagnostic['trace'].append(d)
        if not np.isfinite(i).all():
            raise m.ControlFault('nonfinite_current')
        if max(abs(i)) > .65:
            raise m.ControlFault('individual_current_over_0.65A')
        if min(d['barriers']) <= 0:
            raise m.ControlFault('nonpositive_barrier')
        rows.append([np.linalg.norm(state[:2]-ref[:2]), max(abs(i)), max(np.abs(d['current_error'])),
                     min(d['barriers']), d.get('rbf_step_clipped', False)])
        rates.append(rate)
        pwms.append(pwm)
        step = case == 'D' and 700 <= k < 1300
        state = b5_step(state, i, resistance, .5 if case == 'B' else 0.,
                        .8 if step else 0., .06 if step else 0.)
        poses.append(state)
    errors, amps, z3, bounds, clipped = np.array(rows).T
    poses = np.asarray(poses)
    hf = np.fft.rfft(np.asarray(rates), axis=0)[500:] / len(rows)
    result = dict(rmse=np.sqrt(np.mean(errors**2)), steady=np.mean(errors[-400:]),
                  ep_peak=max(errors), peak_A=max(amps), z3=max(z3), min_barrier=min(bounds),
                  clips=int(sum(clipped)), overshoot=max(0., 500*max(poses[:, 3])-100),
                  rate_peak=np.max(np.abs(rates)), hf_rms=np.sqrt(np.sum(abs(hf)**2)),
                  pwm_rms=np.sqrt(np.mean(np.diff(pwms, axis=0)**2)), pwm_peak=np.max(np.abs(pwms)),
                  ms=np.percentile(times, [50, 95]).tolist(), frames=len(rows))
    if not np.isfinite(poses).all() or not np.isfinite(rates).all():
        raise m.ControlFault('nonfinite')
    return result, poses


def evaluate(params):
    out = dict(params=params, cases={}, passed=False)
    try:
        out['symmetry'] = symmetry(params)
        for name in 'ABCD':
            case, poses = run(name, params)
            out['cases'][name] = case
            if name == 'A':
                nominal = poses
        diff = np.linalg.norm(poses[1300:, :2] - nominal[1300:, :2], axis=1)
        outside = np.flatnonzero(diff > .01)
        out['recovery'] = float(.05*(outside[-1]+1) if len(outside) else 0.)
        cases = list(out['cases'].values())
        out['metrics'] = [float(np.mean([v[key] for v in cases]))
                          for key in ('rmse', 'steady', 'pwm_rms')] + [out['recovery']]
        out['passed'] = bool(out['symmetry'] == 0 and all(
            c['frames'] == 2000 and c['z3'] < .25 and c['clips'] == 0 and
            c['rate_peak'] < 3. and c['hf_rms'] < .10 and
            (n not in 'AD' or c['overshoot'] < 15.) for n,c in out['cases'].items()))
    except (m.ControlFault, FloatingPointError) as exc:
        out['fault'] = str(exc)
    print(params, out['passed'], out.get('fault',out.get('metrics')),flush=True)
    return out


def grid():
    base = (4., .35, .2, .25)
    for i, v in enumerate((.8, 1.2, 1.5, 1.8, 2., 2.5)):
        for j, w in enumerate((.8, 1.2, 1.5, 2., 2.5)):
            yield (v, w, (.15, .2, .25, .35)[(i+j)%4], *base)
    for r in ((3., .25), (4., .35), (5., .45)):
        for width in ((.18, .22), (.2, .25), (.25, .30)):
            for v, w, leak in ((1.5, 1.2, .2), (2.5, 2.5, .15)):
                yield (v, w, leak, *r, *width)


def save(rows):
    valid = [r for r in rows if r['passed']]
    if valid:
        metrics = np.array([r['metrics'] for r in valid])
        scores = ((metrics - metrics.min(axis=0))/np.maximum(np.ptp(metrics,axis=0), 1e-12)) @ [.5,.2,.1,.2]
        for row, metric, score in zip(valid, metrics, scores):
            row['pareto'] = not np.any(np.all(metrics <= metric, axis=1) & np.any(metrics < metric, axis=1))
            row['score'] = float(score)
        valid.sort(key=lambda r: (not r['pareto'],r['score']))
    docs = Path(__file__).resolve().parents[1]/'docs'
    summary = dict(n=len(rows), passed=len(valid), objectives=['RMSE_m','steady_m','pwm_rms','recovery_s'],
                   top5=valid[:5], rows=rows)
    (docs/'l2_rbf_sweep_results.json').write_text(json.dumps(summary, indent=2, allow_nan=False)+'\n', encoding='utf8')
    with (docs/'l2_rbf_top5.csv').open('w', newline='', encoding='utf8') as f:
        writer = csv.writer(f,lineterminator='\n')
        writer.writerow('gamma_v gamma_w leak max_v max_w width_v width_w A B C D RMSE_m steady_m pwm_rms recovery_s pareto score'.split())
        for r in valid[:5]:
            writer.writerow([*r['params'],*[c['rmse'] for c in r['cases'].values()],*r['metrics'],r['pareto'],r['score']])
    print('Passed', len(valid), '/', len(rows))


if __name__ == '__main__':
    parser = argparse.ArgumentParser()
    parser.add_argument('--workers',type=int,default=1)
    parser.add_argument('--verify',action='store_true')
    args = parser.parse_args()
    if args.verify:
        result = evaluate(None)
        print(json.dumps(result))
        if not result['passed']:
            raise SystemExit(1)
    else:
        with ProcessPoolExecutor(args.workers) as pool:
            save(list(pool.map(evaluate, list(dict.fromkeys(grid())))))
