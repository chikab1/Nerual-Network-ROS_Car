"""No ROS master, node initialization or device access required."""
import ast
import inspect
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import patch, Mock
import numpy as np

root = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(root/'src'),str(root/'scripts')]
from blf_three_layer_1027 import field_panel, whitebox, dual_nn, control_app
import record_field


def exercise(app):
    engine = app.ControlEngine(app.ThreeStageController())
    for k in range(1,97):
        values = [0.] * 29
        values[19] = 12.
        counters = [k,50*k]+[0]*17
        counters[14] = k
        engine.ingest(app.Telemetry(tuple(values),tuple(counters),k*.05),k*.05)
        if k==81:
            assert engine.capture_origin(k*.05)[0]
            assert engine.start(k*.05)[0]
        yield engine,engine.status(k*.05)


class Field(unittest.TestCase):
    def test_phases(self):
        for app in (whitebox,dual_nn):
            for k,(engine,status) in enumerate(exercise(app),1):
                self.assertEqual(status['version'],app.FIELD['version'])
                if 82<=k<=91:
                    self.assertEqual(status['phase'],'PREHEAT')
                    self.assertEqual(status['preheat_count'],k-81)
                    self.assertIn('0.5 s',field_panel.banner(status))
                if k==92:
                    self.assertEqual(status['phase'],'STARTUP_HOLD')
            self.assertEqual(status['phase'],'TRACKING')
            self.assertTrue(status['sample_valid'])
            engine.stop()
            self.assertFalse(engine.status(5.)['sample_valid'])

    def test_drop_and_weights(self):
        engine,status = list(exercise(dual_nn))[-1]
        self.assertEqual(status['fifo_length'],8)
        diag = json.loads(dual_nn.diagnostic_json(engine.debug))
        c = engine.controller
        np.testing.assert_array_equal(diag['v_nl'],c.kvl.drop(np.array(c.fifo)))
        np.testing.assert_array_equal(diag['rbf_weights_after'],c.rbf.weights)
        self.assertEqual(len(diag['rbf_load']),2)

    def test_recorder(self):
        for app in (whitebox,dual_nn):
            trees = ast.walk(ast.parse(inspect.getsource(app)))
            names = {node.args[0].value.replace('~',record_field.NS) for node in trees
                     if isinstance(node,ast.Call) and getattr(node.func,'attr','')=='Publisher'}
            self.assertTrue(len(names)>=19)
            self.assertFalse(names-set(record_field.TOPICS))
            self.assertIn(record_field.NS+'parameter_updates',record_field.TOPICS)

    @unittest.skipUnless(control_app.QT_AVAILABLE,'requires Noetic Qt')
    def test_panel(self):
        from python_qt_binding.QtWidgets import QApplication
        qt = QApplication.instance() or QApplication([])
        with patch.object(control_app.rospy,'Subscriber'), patch.object(field_panel.TrackingPanel,'background'):
            context = control_app.QObject()
            context.add_widget = Mock()
            panel = field_panel.TrackingPanel(context)
            for app in (whitebox,dual_nn):
                _,status = list(exercise(app))[-1]
                status.update(instance_id=app.FIELD['variant'],hardware_output=False)
                panel.show_status(app.diagnostic_json(status))
                self.assertIn(status['version'],panel.identity.text())
                self.assertIn('OFF',panel.status.text())
            panel.last_status_s = 0.
            panel.check_connection()
            self.assertFalse(panel.controls[2].isEnabled())
            self.assertIsNone(panel.instance)
            panel.shutdown_plugin()


if __name__=='__main__':
    unittest.main()
