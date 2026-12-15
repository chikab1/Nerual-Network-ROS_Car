"""Apply the existing 0.30 m startup regression to all passing grid points."""
from concurrent.futures import ProcessPoolExecutor
import csv
import json
import sys
import types

from sweep_l2_exact import ROOT, factory, m
from sweep_l2_weighted import rank


def offset(params):
    sys.modules['blf_three_layer_1027'] = types.ModuleType('blf_three_layer_1027')
    sys.modules['blf_three_layer_1027.control_app'] = m
    sys.path.insert(0, str(ROOT/'ros_pi'/'tests'))
    from validate_controller_modes import simulate
    result = []
    for mode in (0, 3):
        c = factory(params, mode)
        result.append(simulate(mode, 'line', .30, 5., c.config, c))
    return result


if __name__ == '__main__':
    docs = ROOT/'docs'
    data = json.loads((docs/'l2_weighted_results.json').read_text(encoding='utf8'))
    rows = [r for r in data['rows'] if r['passed']]
    with ProcessPoolExecutor(10) as pool:
        for row, tests in zip(rows, pool.map(offset, [r['params'] for r in rows])):
            row['offset'] = tests
            row['passed'] = all(not r['fault'] and r['frames'] == 100 and r['max_abs_current_a'] < .65 for r in tests)
    ref = data['baselines']['v2.1-l2-online-rbf']
    ordered = rank(rows, ref)
    print('offset pass', len(ordered), 'of', len(rows), 'reference score', ref.get('score'))
    cfg = m.ControllerConfig()
    active = [cfg.wheel_gain, cfg.wheel_blf_gain, *m.LoadRBF.gamma, m.LoadRBF.leak,
              cfg.current_gain, cfg.auxiliary_weight2]
    selected = next(r for r in ordered if r['params'] == active)
    with (docs/'l2_weighted_comparison.csv').open('w', newline='', encoding='utf8') as f:
        out = csv.writer(f, lineterminator='\n')
        fields = list(selected['cases']['A'])
        out.writerow(['version', 'case', *fields, 'recovery_s'])
        for version, row in [*data['baselines'].items(), ('v2.2-l2-rbf-exact-lyapunov', selected)]:
            for name, case in row['cases'].items():
                out.writerow([version, name, *(case[k] for k in fields), row['metrics'][3] if name=='D' else ''])
    with (docs/'l2_weighted_screen.csv').open('w', newline='', encoding='utf8') as f:
        out = csv.writer(f, lineterminator='\n')
        out.writerow(data['params'] + data['metrics'] + ['mode0_A','mode3_A','fault0','fault3','passed','pareto','score'])
        for row in ordered + [r for r in rows if not r['passed']]:
            a, b = row['offset']
            out.writerow([*row['params'], *row['metrics'], a['max_abs_current_a'], b['max_abs_current_a'],
                          a['fault'], b['fault'], row['passed'], row['pareto'] if row['passed'] else '',
                          row['score'] if row['passed'] else ''])
