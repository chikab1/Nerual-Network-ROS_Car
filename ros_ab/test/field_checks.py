"""No ROS master, node initialization or device access required."""
import ast
import importlib
import inspect
import json
from pathlib import Path
import sys
import threading
import types
import unittest
from unittest.mock import patch, Mock
import numpy as np

root = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(root/'src'),str(root/'scripts')]
from blf_three_layer_1027 import field_panel, field_entry, whitebox, dual_nn, control_app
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

    def _make_dummy_node(self, app):
        node = object.__new__(app.RosControllerNode)
        node.lock = threading.RLock()
        node.new_command = threading.Event()
        node.engine = app.ControlEngine(app.ThreeStageController())
        node.ghost_path = None
        node.ghost_last_sequence = None
        node.ghost_path_publish_counter = 0
        node.ghost_path_dirty = False
        node.controller_mode_pub = Mock()
        node.fault_pub = Mock()
        node.hardware_output = False
        node.recalibration = None
        node.calibration_status = {}
        node._reset_fault_locked = Mock(return_value=(True, 'ok'))
        return node

    def _base_config(self):
        return dict(
            active_version='tampered',
            path_mode=3,
            speed=0.20,
            radius=2.5,
            figure8_a=3.5,
            figure8_b=1.5,
            auxiliary_kind=2,
            controller_mode=0,
            saturation_mode='flattop',
            saturation_gamma=8.0,
            apply_parameters=False,
            set_ghost_origin=False,
            start_tracking=False,
            stop_tracking=False,
            reset_fault=False,
        )

    def test_active_version_and_stop_short_circuit(self):
        rospy_stub = types.SimpleNamespace(
            Time=types.SimpleNamespace(now=lambda: types.SimpleNamespace(to_sec=lambda: 123.0)),
            loginfo=lambda *a, **k: None,
            logwarn=lambda *a, **k: None,
        )
        for app in (whitebox, dual_nn, control_app):
            node = self._make_dummy_node(app)
            with patch.object(app, 'rospy', rospy_stub, create=True):
                cfg = self._base_config()
                out = node.configure(cfg, 0)
                self.assertEqual(out['active_version'], app.ACTIVE_VERSION)

                # Invalid gamma rejected via _restore_config still resets active_version
                bad = self._base_config()
                bad['saturation_gamma'] = -1.0
                out_bad = node.configure(bad, 0)
                self.assertEqual(out_bad['active_version'], app.ACTIVE_VERSION)

                # Simultaneous stop_tracking=True & start_tracking=True must stop and NOT start
                node.engine.state = 'RUNNING'
                if hasattr(node.engine.controller, 'fifo'):
                    node.engine.controller.fifo.append(np.zeros(13))
                conflict = self._base_config()
                conflict['stop_tracking'] = True
                conflict['start_tracking'] = True
                with patch.object(node.engine, 'start', side_effect=AssertionError('must not start when stop_tracking=True')):
                    out_stop = node.configure(conflict, 0)
                self.assertEqual(node.engine.state, 'DISARMED')
                self.assertEqual(out_stop['active_version'], app.ACTIVE_VERSION)
                self.assertFalse(out_stop['stop_tracking'])
                self.assertFalse(out_stop['start_tracking'])
                if hasattr(node.engine.controller, 'fifo'):
                    self.assertEqual(len(node.engine.controller.fifo), 0)

    def test_fault_event_carries_field_tags(self):
        for app in (whitebox, dual_nn):
            engine = app.ControlEngine(app.ThreeStageController())
            engine.fail('unit_test_fault')
            self.assertEqual(len(engine.fault_events), 1)
            ev = engine.fault_events[-1]
            self.assertEqual(ev['variant'], app.FIELD['variant'])
            self.assertEqual(ev['version'], app.FIELD['version'])
            self.assertTrue(ev['instance_id'])

    def test_field_entry_zombie_and_per_key_params(self):
        import tempfile
        written = {}
        class FakeMaster:
            def __init__(self, _id): pass
            def setParam(self, k, v): written[k] = v
        fake_rosgraph = types.SimpleNamespace(Master=FakeMaster)
        fake_rosnode_zombie = types.SimpleNamespace(
            get_node_names=lambda: ['/blf_three_layer_1027'],
            rosnode_ping=lambda name, max_count=1: False,
        )
        fake_rosnode_alive = types.SimpleNamespace(
            get_node_names=lambda: ['/blf_three_layer_1027'],
            rosnode_ping=lambda name, max_count=1: True,
        )
        fake_app = types.SimpleNamespace(ACTIVE_VERSION='B | v2.3_dual_nn (L2-RBF+L3-KVL)', main=Mock())
        with tempfile.TemporaryDirectory() as td:
            with patch.object(field_entry.Path, 'home', return_value=Path(td)), \
                 patch.object(sys, 'argv', ['blf_dual_nn.py', '__name:=blf_three_layer_1027']), \
                 patch.dict(sys.modules, {'rosnode': fake_rosnode_zombie, 'rosgraph': fake_rosgraph}):
                if field_entry.fcntl is None:
                    fake_fcntl = types.SimpleNamespace(flock=lambda *a: None, LOCK_EX=1, LOCK_NB=2)
                    with patch.object(field_entry, 'fcntl', fake_fcntl):
                        field_entry.run(fake_app)
                else:
                    field_entry.run(fake_app)
            fake_app.main.assert_called_once()
            self.assertIn('/blf_three_layer_1027/active_version', written)
            self.assertNotIn('/blf_three_layer_1027', written)
            self.assertEqual(written['/blf_three_layer_1027/hardware_output'], False)
            self.assertEqual(written['/blf_three_layer_1027/path_mode'], 3)

            with patch.object(field_entry.Path, 'home', return_value=Path(td)), \
                 patch.object(sys, 'argv', ['blf_dual_nn.py', 'true']), \
                 patch.dict(sys.modules, {'rosnode': fake_rosnode_alive, 'rosgraph': fake_rosgraph}):
                with self.assertRaises(SystemExit):
                    if field_entry.fcntl is None:
                        fake_fcntl = types.SimpleNamespace(flock=lambda *a: None, LOCK_EX=1, LOCK_NB=2)
                        with patch.object(field_entry, 'fcntl', fake_fcntl):
                            field_entry.run(fake_app)
                    else:
                        field_entry.run(fake_app)

    def test_real_path_sampling_cap_throttle_and_reset(self):
        class FakeHeader:
            def __init__(self):
                self.stamp = None
                self.frame_id = ""
        class FakePath:
            def __init__(self):
                self.header = FakeHeader()
                self.poses = []
        class FakePoseStamped:
            def __init__(self):
                self.header = FakeHeader()
                self.pose = types.SimpleNamespace(
                    position=types.SimpleNamespace(x=0.0, y=0.0, z=0.0),
                    orientation=types.SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0),
                )
        for app in (whitebox, dual_nn):
            node = self._make_dummy_node(app)
            node.engine.state = 'RUNNING'
            with patch.object(app, 'Path', FakePath, create=True), \
                 patch.object(app, 'PoseStamped', FakePoseStamped, create=True):
                node._reset_ghost_path()
                self.assertEqual(node.real_path.header.frame_id, 'map')
                self.assertEqual(node.ghost_path.header.frame_id, 'map')
                published = []
                # Feed 400 steps spaced 0.08 m apart (> REAL_PATH_MIN_DIST_M=0.065 m)
                for k in range(400):
                    p = FakePoseStamped()
                    p.header.frame_id = 'map'
                    p.pose.position.x = 0.08 * k
                    p.pose.position.y = 0.0
                    msg = node._prepare_real_path_publish_locked(float(k), k + 1, p)
                    if msg is not None:
                        published.append(msg)
                # 400 steps at divider 10 -> 40 publishes (1 Hz on 10 Hz timer), capped at 320
                self.assertEqual(len(published), 40)
                self.assertEqual(len(node.real_path.poses), app.REAL_PATH_MAX_POSES)
                self.assertEqual(len(published[-1].poses), app.REAL_PATH_MAX_POSES)
                self.assertIsNot(published[-1].poses, node.real_path.poses)
                # Stopping & resetting clears both paths cleanly
                node.engine.state = 'DISARMED'
                node._reset_ghost_path()
                clear_msg = node._prepare_real_path_publish_locked(999.0, None, None)
                self.assertIsNotNone(clear_msg)
                self.assertEqual(len(clear_msg.poses), 0)
                self.assertEqual(clear_msg.header.frame_id, 'map')


if __name__=='__main__':
    unittest.main()
