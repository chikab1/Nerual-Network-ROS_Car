"""Offline checks only: unequal BLF denominators and isolated startup ablations."""
import inspect
import json
from textwrap import dedent

import numpy as np

from sweep_l2_exact import DEFAULT, bench, factory, m


def identities():
    c = factory(DEFAULT)
    rng = np.random.default_rng(354)
    worst = np.zeros(3)
    for _ in range(1000):
        z = rng.uniform(-.55, .55, 2)
        b = .6**2 - z*z
        q = z/b
        h = rng.normal(size=2)
        z3 = rng.uniform(-.34, .34, 2)
        b3 = .35**2 - z3*z3
        k, kb = DEFAULT[:2]
        residual = [h@z - q@c.G@c.G_inv@(b*h),
                    q@c.G@z3 - (z3/b3)@(b3*(c.G.T@q)),
                    -q@c.G@c.G_inv@(k*z + kb*q) + k*(q@z) + kb*(q@q)]
        worst = np.maximum(worst, np.abs(residual))
    np.testing.assert_allclose(worst, 0., atol=1e-12)
    return worst.tolist()


def weighted_identity():
    rng = np.random.default_rng(20261215)
    maxima = {}
    for weight in (6., 8., 10., 12., 15.):
        c = factory((*DEFAULT, weight))
        cfg = c.config
        sigma, damping = cfg.auxiliary_sigma2, cfg.auxiliary_damping2
        worst = 0.
        for _ in range(1000):
            z = rng.uniform(-.4, .4, 2)
            p = c.G.T @ (z / (.36-z*z))
            nu = rng.uniform(-.55, .55, 2)
            eta = c.eta2 = rng.uniform(-.25, .25, 2)
            alpha = m._sat_map(nu+eta, .30, c._saturation_mode(), cfg.saturation_gamma)
            delta = nu + eta - alpha
            ed = np.array([m._auxiliary_rate_value(e, g/weight, n, a, sigma, damping, 2)
                           for e, g, n, a in zip(eta, p, nu, alpha)])
            lhs = p*(alpha-nu) + weight*eta*ed
            rhs = -weight*damping*eta**2 - p*delta*sigma**2/(eta**2+sigma**2)
            worst = max(worst, float(np.max(abs(lhs-rhs))))
            rate = c._saturated_current_rate(nu, np.zeros(2), alpha, p)
            slope = m._sat_slope(nu+eta, .30, c._saturation_mode(), cfg.saturation_gamma)
            np.testing.assert_allclose(rate, slope*ed, atol=1e-13, rtol=0.)
        if not worst < 1e-13:
            raise AssertionError((weight, worst))
        maxima[weight] = worst
    return maxima


def check_reference(mode):
    c = factory(DEFAULT, mode)
    c.rbf.weights[:] = np.random.default_rng(354).normal(scale=.02, size=(9, 2))
    wheel, wd = np.array([.23, .11]), np.array([.08, -.12])
    jet = np.array([[.16, .02, -.04], [.12, -.03, .07]])
    h, hd = np.array([.2, -.6]), np.array([-.4, .9])
    c._analytic_wheel_dot = wd
    c._analytic_q1_rate = c.A.T @ hd
    z = wheel - c.A @ jet[:, 0]
    b = np.full(2, .36) if mode == 3 else .36 - z*z
    nu, nd, _, _, next_w, clipped = c._newton_reference(m.NewtonNominal, wheel, jet, z, b, z/b, h)
    assert not clipped
    dw = (next_w - c.rbf.weights)/c.config.dt_s

    def solve(t):
        s = c.T @ (wheel + t*wd)
        e = wheel + t*wd - c.A @ (jet @ [1., t, t*t/2])
        denom = b if mode == 3 else .36 - e*e
        delta = (s - c.rbf.centers) / c.rbf.widths
        load = (c.rbf.weights + t*dw).T @ np.exp(-.5*np.sum(delta**2, axis=1))
        acc = jet[:, 1] + t*jet[:, 2] - c.T @ (
            c.config.wheel_gain*e + c.config.wheel_blf_gain*e/denom + denom*(h+t*hd))
        model = m.NewtonNominal
        return np.linalg.solve(model.P, model.inertia*acc + model.drag(s) + load)

    np.testing.assert_allclose(nu, solve(0.), atol=1e-13, rtol=0.)
    fd = (solve(1e-6) - solve(-1e-6))/2e-6
    np.testing.assert_allclose(nd, fd, atol=1e-8, rtol=0.)
    return float(np.max(abs(nd-fd)))


def ablate(old_eta, old_cross):
    # Bind a private copy of step to this simulated controller only. Fail closed
    # if the audited expressions change; no other module or class is patched.
    ctl = factory(DEFAULT)
    src = dedent(inspect.getsource(ctl.step))
    substitutions = []
    if old_eta:
        substitutions.append(('gradient2 = self.G.T @ q2', 'gradient2 = 3.5 * q2'))
    substitutions.append(('- b3 * gradient2', '- b3 * (' + ('3.5 * q2' if old_cross else 'self.G.T @ q2') + ')'))
    for before, after in substitutions:
        if src.count(before) != 1:
            raise RuntimeError('Unexpected step source: ' + before)
        src = src.replace(before, after)
    scope = {}
    exec(compile(src, '<offline-ablation>', 'exec'), vars(m), scope)
    ctl.step = scope['step'].__get__(ctl)
    diag = {}
    try:
        case, _ = bench.run('A', DEFAULT, lambda _: ctl, diag)
        case.pop('ms')
        return case
    except m.ControlFault as exc:
        return dict(fault=str(exc), frame=diag['frame'])


if __name__ == '__main__':
    print('weighted eta2 residuals:', weighted_identity())
    print('max cancellation errors:', identities())
    print('max reference rate errors:', [check_reference(mode) for mode in (0, 3)])
    for eta in (False, True):
        for cross in (False, True):
            print('old_eta:', eta, 'old_cross:', cross, json.dumps(ablate(eta, cross), default=m.json_default))
