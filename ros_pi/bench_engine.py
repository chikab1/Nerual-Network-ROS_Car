"""Software telemetry -> ControlEngine -> independent electrical and B5 plant."""
import json
import math
import sys
import time
import numpy as np
import control_app as m
from verify_whitebox import PLANT_CI, b5_step


def sample(engine, k, state, current, pwm, battery):
    x, y, th, v, yaw = state
    f = [0.] * 29
    f[5], f[10], f[19] = -math.degrees(yaw), math.degrees(th), battery
    f[11:15] = np.repeat(engine.controller.A @ [v, yaw], 2)
    f[15:19] = current * 1000.
    f[20:22], f[23:27] = [x, y], np.repeat(pwm, 2)
    count = [0] * 19
    count[0] = count[14] = k
    count[1] = 50*k
    return m.Telemetry(tuple(f), tuple(count), k*.05)


def ready(model, offset=0., preheat=True):
    e = model.ControlEngine(model.ThreeStageController())
    e.settings['mode'] = 'figure8'
    for k in range(1, 93):
        frame = sample(e, k, [-offset if k>81 else 0.,0.,0.,0.,0.], np.zeros(4), np.zeros(2), 12.)
        e.ingest(frame, k*.05, rtk_quality=4)
        if k==81:
            assert e.capture_origin(k*.05)[0]
        if k==(82 if preheat else 92):
            assert e.start(k*.05)[0]
        if preheat and k>82:
            assert e.debug['control_mode']=='PREHEAT' and not e.pwm.any()
    return e


def run(case, model=m, baseline=None):
    offset = .30 if case=='offset' else 0.
    engine = ready(model, offset)
    state = np.array([-offset,0.,0.,0.,0.])
    amps, pwm, battery = np.zeros(4), np.zeros(2), 12.
    a,b,c,g,bias = PLANT_CI.T
    dead = np.array([.25,.80,.25,.55]) if case in ('B','C','nonlinear') else 0.
    rows, times, fault = [], [], ''
    for k in range(2000):
        frame = sample(engine, 93+k, state, amps, pwm, battery)
        tic = time.perf_counter()
        engine.ingest(frame, frame.received_s, rtk_quality=4)
        times.append(1000*(time.perf_counter()-tic))
        if engine.state != 'RUNNING':
            fault = engine.fault
            break
        d, pwm = engine.debug, engine.pwm.copy()
        if baseline is not None:
            old = sample(baseline,93+k,state,amps,baseline.pwm,battery)
            baseline.ingest(old,old.received_s,rtk_quality=4)
            assert baseline.state=='RUNNING' and np.array_equal(pwm,baseline.pwm), k
            for field in ('reference','current_step_target_a','current_reference','nu3'):
                if field in baseline.debug:
                    np.testing.assert_array_equal(d[field],baseline.debug[field])
        wheels = np.repeat(engine.controller.A @ state[3:],2)
        drive = np.repeat(pwm,2)
        volts = np.sign(drive)*np.maximum(0.,abs(battery*drive/255.)-dead)
        if case=='nonlinear':
            volts -= .28*np.tanh(volts/.65) + .12*np.tanh(amps/.09)
        amps = a*amps + b*volts + c*wheels + g*np.sign(drive) + bias
        if not np.isfinite(amps).all() or max(abs(amps))>.65:
            fault = 'invalid/overcurrent'
            break
        if case=='nonlinear':
            battery = 12. - .35*sum(abs(amps))
        rows.append([np.linalg.norm(state[:2]-np.asarray(d['reference'])[:2]),max(abs(pwm)),
                     max(abs(amps)),np.max(np.abs(d.get('current_error',0.))),
                     min(d.get('barriers',[1.])),d.get('l3_model')=='kvl42'])
        step = case=='D' and 700<=k<1300
        state = b5_step(state,amps,{'B':1.5,'C':.6}.get(case,1.),.5 if case=='B' else 0.,
                        .8 if step else 0.,.06 if step else 0.)
    r = np.array(rows or [[0.]*6])
    return dict(case=case,frames=len(rows),fault=fault,rmse_mm=1000*np.sqrt(np.mean(r[:,0]**2)),
                peak_pwm=max(r[:,1]),peak_A=max(r[:,2]),z3=max(r[:,3]),min_barrier=min(r[:,4]),
                kvl_frames=int(sum(r[:,5])),ms=np.percentile(times,[50,95,99,100]).tolist())


if __name__=='__main__':
    if not __debug__:
        raise RuntimeError('Enable assertions')
    ok = True
    for case in sys.argv[1:] or ['A','B','C','D','offset','nonlinear']:
        result = run(case)
        print(json.dumps(result,allow_nan=False),flush=True)
        ok &= result['frames']==2000 and result['min_barrier']>0
    sys.exit(not ok)
