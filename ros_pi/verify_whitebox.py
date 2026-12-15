"""Offline 20 Hz regression; no node initialization or hardware access."""
import json
import math
import time

import numpy as np

import control_app as m


# Frozen from ecce35c4, RF/RB/LF/LB. Never use the controller as its own plant.
PLANT_CI = np.array([
    [.3, .0784284173029266, -1.5949605486096976, 0., -.0015365850837352644],
    [.3, .07014553079678232, -1.433736262854871, 0., .0019995121339532406],
    [.3, .09019362154401678, -1.8265543920690404, 0., -.0005109081391071912],
    [.3, .07732897763918722, -1.5440194003866232, 0., .00755131570375167],
])


def check_output(pwm, debug):
    json.dumps(debug, default=m.json_default, allow_nan=False)
    assert debug['l2_dynamics_mode'] == 'l2_rbf_exact_g'
    assert np.max(np.abs(pwm)) <= 255 and min(debug['barriers']) > 0
    assert np.max(np.abs(debug['current_reference'])) <= .30


def single_steps():
    c = m.ThreeStageController()
    assert c.config.track_m == .2669 and c.config.dt_s == .05
    assert m.NewtonNominal.KF == 27.30
    np.testing.assert_allclose(c.ci, [[.3, .7/9, -.7*19.5/9, 0., 0.]]*4, rtol=1e-14)
    for speed in ([0., 0.], [.2, .25], [.6, 1.9], [2., 10.]):
        assert np.isfinite(m.NewtonNominal.rates(np.array(speed), np.zeros(4), .05)).all()
    cases = [('rest', 0, 0, 0), ('line', .2, 0, 0), ('left', .2, .25, 0),
             ('right', .2, -.25, 0), ('slow', .2, 0, .05), ('fast', .2, 0, -.05)]
    for battery in (11.5, 12., 12.6):
        refs = {}
        for label, v, w, lag in cases:
            wheel = c.A @ [v-lag, w]
            current = np.full(4, .063 if v else 0.)
            c.reset(np.zeros(2), np.zeros(2))
            window = np.tile(m.KVL42.row(current, np.repeat(wheel,2), np.zeros(4), battery),(8,1))
            start = time.perf_counter()
            pwm, d = c.step(np.zeros(3), wheel, current, np.array([0., 0., 0., v, w]), window, battery)
            ms = 1000 * (time.perf_counter() - start)
            check_output(pwm, d)
            refs[label] = np.asarray(d['current_reference'])
            assert d['l3_model']=='kvl42'
            recovered = (.3*window[-1,:4].reshape(2,2).mean(axis=1) + c.kvl.b*(
                np.asarray(d['nu3'])-c.kvl.ke*window[-1,4:8].reshape(2,2).mean(axis=1)
                -c.kvl.drop(window).reshape(2,2).mean(axis=1)))
            np.testing.assert_allclose(d['nominal_voltage_estimate'], battery*pwm/255.)
            np.testing.assert_allclose(recovered, d['current_step_target_a'], atol=1e-12)
            print(battery, label, 'ref_mA', np.round(refs[label]*1000, 3), 'PWM', pwm, 'ms', round(ms, 3))
        assert np.all(refs['slow'] > refs['line']) and np.all(refs['line'] > refs['fast'])
        assert refs['left'][0] > refs['left'][1]
        np.testing.assert_allclose(refs['left'], refs['right'][::-1], atol=1e-12)
        np.testing.assert_allclose(refs['rest'], 0., atol=1e-12)
    print('18/18 PASS', flush=True)


def b5_step(state, current, resistance=1., payload=0., drag=0., yaw=0.):
    x, y, th, v, w = state
    ir, il = current.reshape(2, 2).mean(axis=1)
    force, torque = 12.168*(ir+il), .095*12.168*(ir-il)
    for _ in range(50):
        dv = (force - resistance*(.05645*24.0345*math.tanh(v/.02) + .85588*v) - drag)/(2.45+payload)
        dw = (torque - resistance*(.05601*24.0345*.05*math.tanh(w/.05) + .41038*w) + yaw)/.016
        x += .001*v*math.cos(th)
        y += .001*v*math.sin(th)
        th += .001*w
        v += .001*dv
        w += .001*dw
    return np.array([x, y, th, v, w])


def simulate():
    controller = m.ThreeStageController()
    ghost = m.GhostReference(np.zeros(3), mode='figure8', speed=.2, figure8_a=3.5,
                             figure8_b=1.5, startup_accel_mps2=.40)
    state, current = np.zeros(5), np.zeros(4)
    stats, elapsed = [], []
    for k in range(2000):
        ref, linear, angular = ghost.sample_with_derivatives(k*.05)
        wheel = controller.A @ state[3:]
        start = time.perf_counter()
        try:
            pwm, d = controller.step(state[:3], wheel, current, ref, [], 12.,
                                     linear_derivatives=linear, angular_derivatives=angular)
        except m.ControlFault as error:
            raise AssertionError((k, controller.attempt)) from error
        elapsed.append(1000 * (time.perf_counter()-start))
        check_output(pwm, d)
        rate = max(np.abs(d['current_reference_rate_a_s']))
        # Preserve the baseline verify.py startup convention.
        if k < 3 and ref[3] < .005:
            controller.reset(wheel, np.zeros(2))
            pwm, rate = np.zeros(2), 0.
        a, b, c, g, e = PLANT_CI.T
        drive = np.repeat(pwm, 2)
        current = a*current + b*(12.*drive/255.) + c*np.repeat(wheel, 2) + g*np.sign(drive) + e
        assert max(abs(current)) <= .65, (k, current)
        stats.append([np.linalg.norm(state[:2]-ref[:2]), max(abs(pwm)), rate,
                      max(abs(current)), max(np.abs(d['current_reference'])),
                      max(np.abs(d['current_error'])), min(d['barriers'])])
        state = b5_step(state, current)
        assert np.isfinite(state).all()
    rows = np.array(stats)
    print('2000/2000 PASS, RMSE_m', np.sqrt(np.mean(rows[:, 0]**2)),
          'peaks [ep_m PWM rate_A_s current_A ref_A z3_A]', rows[:, :6].max(axis=0),
          'min_barrier', rows[:, 6].min(), 'step_ms median/p95', np.percentile(elapsed, [50, 95]))


if __name__ == '__main__':
    if not __debug__:
        raise RuntimeError('Assertions must be enabled')
    np.seterr(divide='raise', invalid='raise', over='raise')
    single_steps()
    from bench_engine import run
    result = run('A')
    print(result)
    assert result['frames']==2000 and result['kvl_frames']>=1997
