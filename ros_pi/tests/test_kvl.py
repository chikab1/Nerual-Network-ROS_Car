import unittest
from unittest.mock import patch
from pathlib import Path
import numpy as np
import control_app as m
from bench_engine import ready, sample


class KVLTests(unittest.TestCase):
    def test_feature_order(self):
        x = m.KVL42.row(np.array([.1,-.2,.3,-.4]),np.arange(1,5)*.1,[50,52,-101,-103],12.)
        np.testing.assert_allclose(x,[.1,-.2,.3,-.4,.1,.2,.3,.4,2.4,-4.8,.2,-.4,12.])

    def test_rest_and_launch(self):
        for voltage in (8.,9.,11.,12.,14.,16.,16.8):
            e = ready(m,.2,False)
            for k in range(93,103):
                f = sample(e,k,[-.2,0.,0.,0.,0.],np.zeros(4),np.zeros(2),voltage)
                e.ingest(f,f.received_s)
                np.testing.assert_array_equal(e.pwm,[0,0])
                self.assertEqual(e.debug['nu3'],[0.,0.])
            self.assertEqual(len(e.controller.fifo),8)
            f = sample(e,103,[-.2,0.,0.,0.,0.],np.zeros(4),np.zeros(2),voltage)
            e.ingest(f,f.received_s)
            self.assertEqual(e.debug['l3_model'],'kvl42')
            np.testing.assert_allclose(e.debug['l3_gain'],[1.485742,1.675222],atol=1e-6)
            self.assertTrue(e.pwm.any())
            e.stop()
            self.assertFalse(e.controller.fifo)
            self.assertFalse(e.pwm.any())
            self.assertTrue(e.start(f.received_s)[0])
            self.assertIsNone(e.motion_tick)

    def test_causal_commit(self):
        e = ready(m,.1)
        net = e.controller.kvl
        with patch.object(net,'inverse',wraps=net.inverse) as inv:
            f = sample(e,93,[-.1,0,0,.02,.1],np.arange(4)*.01,np.array([41,-27]),12.)
            e.ingest(f,f.received_s)
            x = inv.call_args[0][0]
            np.testing.assert_array_equal(x,np.array(e.controller.fifo))
            np.testing.assert_allclose(x[-1,:8],np.r_[f.current,f.wheel])
            np.testing.assert_allclose(x[-1,10:12],np.array([41,-27])/255)
            np.testing.assert_array_equal(x[:-1,:12],0.)

    def test_fault_discards_window(self):
        for pos,current in ((-1.,0.),(-.1,.66),(-.1,-.34)):
            e = ready(m,.1)
            f = sample(e,93,[pos,0,0,0,0],np.full(4,current),np.zeros(2),12.)
            e.ingest(f,f.received_s)
            self.assertEqual(e.state,'FAULT')
            self.assertFalse(e.controller.fifo)
            self.assertFalse(e.pwm.any())

    def test_short_window(self):
        e = ready(m,.1)
        e.controller.fifo.clear()
        f = sample(e,93,[-.1,0,0,0,0],np.zeros(4),np.zeros(2),12.)
        e.ingest(f,f.received_s)
        self.assertEqual(e.debug['l3_model'],'short_window_whitebox')
        np.testing.assert_allclose(e.debug['l3_gain'],[.7/9/.05]*2)

    def test_hash_interlock(self):
        read = Path.read_bytes
        for name in ('norm_clean12.json','KVL_seed42.npz'):
            with patch.object(Path,'read_bytes',lambda p:b'bad' if p.name==name else read(p)):
                with self.assertRaisesRegex(ValueError,'SHA-256'):
                    m.KVL42()

    def test_modes(self):
        for mode in range(5):
            c = m.ThreeStageController(m.ControllerConfig(controller_mode=mode))
            x = np.tile([0.]*12+[12.],(8,1))
            with patch.object(m.KVL42,'inverse',return_value=np.zeros(2)) as inv:
                c.step(np.zeros(3),np.zeros(2),np.zeros(4),np.zeros(5),x,12.)
                self.assertEqual(inv.call_count,int(mode!=4))
                if mode==4:
                    self.assertIsNone(c.kvl)
