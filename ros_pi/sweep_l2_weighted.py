"""Rank the weighted auxiliary system on the exact-G offline benchmark."""
import argparse
from concurrent.futures import ProcessPoolExecutor
import csv
from itertools import product
import json

import numpy as np
from sweep_l2_exact import ROOT, baseline, m, trial


def grid():
    for weight, k, kb, rbf in product((6., 8., 10., 12., 15.), (12., 14., 16., 20.),
            (.02, .05), ((.8, 1.2, .20), (.8, 1.2, .25), (1., 1.5, .25), (.6, 1., .20))):
        yield k, kb, *rbf, 15., weight


def rank(rows, reference):
    good = [r for r in rows if r['passed']]
    if not good:
        return []
    metrics = np.array([r['metrics'] for r in good] + [reference['metrics']])
    scores = ((metrics - metrics.min(axis=0))/np.maximum(np.ptp(metrics, axis=0), 1e-12)) @ [.5, .2, .1, .2]
    for r, x, score in zip(good, metrics, scores):
        r['pareto'] = not np.any(np.all(metrics[:-1] <= x, axis=1) & np.any(metrics[:-1] < x, axis=1))
        r['score'] = float(score)
    reference['score'] = float(scores[-1])
    return sorted(good, key=lambda r: (not r['pareto'], r['score']))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--workers', type=int, default=1)
    args = parser.parse_args()
    docs = ROOT / 'docs'
    rows = []
    with ProcessPoolExecutor(args.workers) as pool:
        for row in pool.map(trial, grid()):
            rows.append(row)
            if len(rows) % 8 == 0:
                print(len(rows), 'passed', sum(r['passed'] for r in rows), row.get('metrics'), flush=True)
    tags = {tag: baseline(tag) for tag in ('v2.0-pure-whitebox', 'v2.1-l2-online-rbf')}
    reference = tags['v2.1-l2-online-rbf']
    good = rank(rows, reference)
    names = 'k2 kb2 gamma_v gamma_w leak k3 lambda2'.split()
    metrics = 'rmse_m steady_m pwm_diff_rms recovery_s'.split()
    for row in rows + list(tags.values()):
        for case in row['cases'].values():
            case.pop('ms', None)  # parallel timings do not measure deployment latency
    data = dict(params=names, metrics=metrics, n=len(rows), passed=len(good),
                top5=[r['params'] for r in good[:5]], baselines=tags, rows=rows)
    (docs/'l2_weighted_results.json').write_text(json.dumps(data, indent=2, allow_nan=False,
        default=m.json_default)+'\n', encoding='utf8')
    with (docs/'l2_weighted_top5.csv').open('w', newline='', encoding='utf8') as f:
        out = csv.writer(f, lineterminator='\n')
        out.writerow(names + list('ABCD') + metrics + ['max_z3', 'peak_rate', 'hf', 'pareto', 'score'])
        for row in good[:5]:
            cases = list(row['cases'].values())
            out.writerow([*row['params'], *(c['rmse'] for c in cases), *row['metrics'],
                          *(max(c[key] for c in cases) for key in ('z3', 'rate_peak', 'hf_rms')),
                          row['pareto'], row['score']])
    print('top5:', data['top5'], 'v2.1:', reference.get('score'))


if __name__ == '__main__':
    main()
