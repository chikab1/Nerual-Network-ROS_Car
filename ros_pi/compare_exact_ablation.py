"""Replay the pinned v2.2 software benchmark; no serial, ROS node or data files."""
import csv
from pathlib import Path
import subprocess
import sys
import types

import numpy as np
import control_app as white

ROOT = Path(__file__).resolve().parents[1]
OLD = 'v2.0-pure-whitebox'
BASE = 'v2.0.1-exact-whitebox'
FULL = 'v2.2-l2-rbf-exact-lyapunov'
COMMITS = {OLD: 'c78865ebe8e2addf424c2dd17b668125806aa69f',
           FULL: '45dc4229ada78d06b3b8835f4ede5abeb42c54ea'}


def tagged(tag, path, name):
    commit = COMMITS[tag]
    source = subprocess.check_output(['git', 'show', f'{commit}:ros_pi/{path}'], cwd=ROOT)
    mod = types.ModuleType(name)
    mod.__file__ = str(ROOT/'ros_pi'/path)
    sys.modules[name] = mod
    exec(compile(source, f'{tag}/{path}', 'exec'), mod.__dict__)
    return mod


def offset_check(model, simulator, mode):
    simulator.ThreeStageController = model.ThreeStageController
    simulator.ControllerConfig = model.ControllerConfig
    simulator.ControlFault = model.ControlFault
    return simulator.simulate(mode, 'line', offset=.30, duration_s=5.)


def compare():
    old = tagged(OLD, 'control_app.py', 'historical')
    full = tagged(FULL, 'control_app.py', 'complete')
    bench = tagged(FULL, 'sweep_l2_rbf.py', 'benchmark')
    sys.path.insert(0, str(ROOT/'ros_pi'/'tests'))
    sys.modules['blf_three_layer_1027'] = types.ModuleType('blf_three_layer_1027')
    sys.modules['blf_three_layer_1027.control_app'] = white
    simulator = tagged(FULL, 'tests/validate_controller_modes.py', 'startup')
    assert vars(white.ControllerConfig()) == vars(full.ControllerConfig())
    assert not hasattr(white, 'LoadRBF') and not hasattr(white.ThreeStageController(), 'rbf')
    checks, rows = [], []
    for version, model in ((OLD, old), (BASE, white), (FULL, full)):
        bench.m = model
        error = bench.symmetry(None)
        assert error == 0., (version, error)
        for mode in (0, 3):
            check = offset_check(model, simulator, mode)
            checks.append(dict(version=version, **check))
            print(version, mode, check, flush=True)
        for case in 'ABCD':
            diag = {'trace': []} if model is white else None
            metrics, poses = bench.run(case, None, diagnostic=diag)
            metrics.pop('ms')
            if case == 'A':
                nominal = poses
            if model is white:
                verify_zero_residual(bench, full, case, diag['trace'])
            recovery = ''
            if case == 'D':
                outside = np.flatnonzero(np.linalg.norm(poses[1300:, :2]-nominal[1300:, :2], axis=1) > .01)
                recovery = .05 * int(outside[-1]+1) if len(outside) else 0.
                if recovery >= 35.:
                    recovery = 'not_recovered'
            passed = (metrics['frames'] == 2000 and metrics['peak_A'] <= .65 and
                      metrics['min_barrier'] > 0 and metrics['z3'] < .25 and metrics['clips'] == 0
                      and metrics['rate_peak'] < 3 and metrics['hf_rms'] < .10
                      and (case not in 'AD' or metrics['overshoot'] < 15))
            rows.append(dict(version=version, case=case, **metrics, recovery_s=recovery,
                             symmetry_pwm=error, passed=passed))
            print(version, case, passed, metrics['rmse'], flush=True)
    return rows, checks


def verify_zero_residual(bench, full, case, reference):
    # Only this isolated v2.2 instance has a zero load and derivative.
    c = full.ThreeStageController()
    c.rbf.evaluate = lambda *_: (np.zeros(2), np.zeros(2), c.rbf.weights.copy(), False)
    diag = {'trace': []}
    bench.run(case, None, lambda _: c, diag)
    assert len(reference) == len(diag['trace']) == 2000
    for k, (a, b) in enumerate(zip(reference, diag['trace'])):
        for key in a:
            if key != 'l2_dynamics_mode' and a[key] != b[key]:
                raise AssertionError((case, k, key, a[key], b[key]))


if __name__ == '__main__':
    if not __debug__:
        raise RuntimeError('Assertions must be enabled')
    results, offsets = compare()
    for name, data in [('comparison', results), ('offsets', offsets)]:
        with (ROOT/'docs'/f'exact_ablation_{name}.csv').open('w', newline='', encoding='utf8') as f:
            writer = csv.DictWriter(f, fieldnames=list(data[0]), lineterminator='\n')
            writer.writeheader()
            writer.writerows(data)
