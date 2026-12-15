"""Replay two development days only. The no-head model exists only in this script."""
import json
from pathlib import Path
import sys
from unittest.mock import patch
import numpy as np
import control_app as m
from bench_engine import run


def side(x):
    return x.reshape(-1,2,2).mean(axis=2)


def replay(path):
    net = m.KVL42()
    with np.load(path,allow_pickle=False) as data:
        i, w, pwm, vb, applied, x = (data[key] for key in (
            'i_4m','w_4m','u_telem_4m','v_bat','v_4m','features'))
        k = np.concatenate([np.arange(lo+7,hi-1) for lo,hi in zip(data['seg_start'],data['seg_end'])])
    rows = np.array([net.row(*args) for args in zip(i,w,pwm,vb)])
    np.testing.assert_allclose(rows,x,rtol=3e-7,atol=1e-6)
    np.testing.assert_allclose(applied,pwm*vb[:,None]/255,rtol=3e-7,atol=1e-6)
    windows = rows[k[:,None]+np.arange(-7,1)]
    drops = np.array([net.drop(window) for window in windows])
    b,ke = net.w['b0'],net.w['ke']
    target = side(i[k+1])
    result = dict(day=path.stem,n=len(k),feature_max=float(abs(rows-x).max()))
    for name,gain,emf,drop in [('A',.7/9,19.5,0.),('matched',b,ke,0.),('B',b,ke,drops)]:
        prediction = .3*i[k]+gain*(applied[k+1]-emf*w[k]-drop)
        inverse = side((np.repeat(target,2,axis=1)-.3*i[k])/gain+emf*w[k]+drop)
        if name=='B':
            np.testing.assert_allclose(inverse,np.array([net.inverse(win,t) for win,t in zip(windows,target)]),
                                       atol=4e-6,rtol=1e-6)
        error = prediction-i[k+1]
        result[name] = dict(motor_mA=float(1000*np.sqrt(np.mean(error**2))),
                            side_mA=float(1000*np.sqrt(np.mean(side(error)**2))),
                            inverse_V=float(np.sqrt(np.mean((inverse-side(applied[k+1]))**2))))
    print(json.dumps(result),flush=True)


if __name__=='__main__':
    if len(sys.argv)>1:
        for day in ('11.30','12.1'):
            replay(Path(sys.argv[1])/(day+'.npz'))
    else:
        with patch.object(m.KVL42,'drop',lambda self,window:np.zeros(4)):
            for case in ('A','B','C','D','offset','nonlinear'):
                print(json.dumps(run(case)),flush=True)
