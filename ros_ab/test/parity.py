"""Run with one variant per process. Never instantiate a ROS node."""
import argparse
import hashlib
import importlib
import json
from pathlib import Path
import subprocess
import sys
import types
import numpy as np

root = Path(__file__).resolve().parents[1]
cases = {'A': ('whitebox','v2.0.2-whitebox-hold05s','62880dd7a7940ebbf63e8acf2e3c134d0964f0efd7b65f36da452a583d8b7b5a'),
         'B': ('dual_nn','v2.3-l2-rbf-l3-kvl','ba2db25b22fae7f14d6fd28d1ba237b764563cc0de72b8cd2d23cac97c385110')}


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('variant',choices=cases)
    parser.add_argument('--baseline',type=Path)
    parser.add_argument('--core',action='store_true')
    parser.add_argument('--cases',default='ABCD')
    args = parser.parse_args()
    name,tag,digest = cases[args.variant]
    sys.path.insert(0,str(root/'src'))
    app = importlib.import_module('blf_three_layer_1027.'+name)
    base = args.baseline or root.parent/'ros_pi'
    sys.path.insert(0,str(base))
    if args.core:
        import unittest
        sys.path.insert(0,str(base/'tests'))
        import blf_three_layer_1027 as pkg
        sys.modules['control_app'] = sys.modules['blf_three_layer_1027.control_app'] = pkg.control_app = app
        if args.variant=='A' and not args.baseline:
            suite = unittest.defaultTestLoader.loadTestsFromModule(source(tag,'tests/test_core.py','whitebox_tests',base))
        else:
            suite = unittest.defaultTestLoader.discover(str(base/'tests'))
        raise SystemExit(not unittest.TextTestRunner().run(suite).wasSuccessful())
    old = types.ModuleType('baseline')
    old.__file__ = str(base/'control_app.py')
    sys.modules['baseline'] = old
    raw = ((base/'control_app.py').read_bytes() if args.baseline else
           subprocess.check_output(['git','show',tag+':ros_pi/control_app.py'],cwd=root))
    assert hashlib.sha256(raw).hexdigest()==digest
    exec(compile(raw,old.__file__,'exec'),vars(old))
    import bench_engine as bench
    for case in args.cases:
        ref = bench.ready(old)
        seen = []
        class Check(app.ControlEngine):
            def ingest(self,frame,now,rtk_quality=None):
                super().ingest(frame,now,rtk_quality)
                if frame.sequence<=82:
                    return
                status = self.status(now)
                assert status['version']==tag
                if frame.sequence<=92:
                    assert status['phase']=='PREHEAT' and not self.pwm.any()
                    return
                ref.ingest(frame,now,rtk_quality)
                assert self.state==ref.state=='RUNNING'
                for key in ref.debug:
                    v,a = ref.debug[key],self.debug[key]
                    assert json.dumps(v,default=old.json_default,allow_nan=False)==json.dumps(a,default=app.json_default,allow_nan=False),(case,frame.sequence,key)
                for key in ('eta1','eta2','eta3'):
                    assert np.array_equal(getattr(ref.controller,key),getattr(self.controller,key))
                if name=='dual_nn' and status['sample_valid']:
                    assert status['fifo_length']==8 and len(self.debug['v_nl'])==4
                    assert np.array_equal(ref.controller.rbf.weights,self.debug['rbf_weights_after'])
                seen.append(max(abs(self.pwm-ref.pwm)))
        model = types.SimpleNamespace(ControlEngine=Check,ThreeStageController=app.ThreeStageController)
        result = bench.run(case,model)
        assert result['frames']==len(seen)==2000 and max(seen)==0,(case,result)
        print(name,case,len(seen),'max PWM',max(seen),'all original debug fields identical',flush=True)


def source(tag,path,name,base):
    mod = types.ModuleType(name)
    mod.__file__ = str(base/path)
    sys.modules[name] = mod
    raw = subprocess.check_output(['git','show',tag+':ros_pi/'+path],cwd=root)
    exec(compile(raw,mod.__file__,'exec'),mod.__dict__)
    return mod


if __name__=='__main__':
    if not __debug__:
        raise RuntimeError('enable assertions')
    main()
