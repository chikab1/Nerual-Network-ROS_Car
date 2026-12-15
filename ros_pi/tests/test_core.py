"""Protocol, current calibration, ghost behavior and fail-stop regressions."""

import math
from pathlib import Path
import struct
import sys
import threading
import time
import unittest
from collections import deque
from types import SimpleNamespace
from unittest import mock

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))
from blf_three_layer_1027.control_app import (
    ControlEngine,
    ControlFault,
    ControllerConfig,
    CurrentZeroEstimator,
    FRAME_FORMAT,
    FRAME_SIZE,
    FrameParser,
    GhostReference,
    ThreeStageController,
    _auxiliary_rate_jet,
    _auxiliary_rate_value,
    _j,
    _jsat,
    _sat_map,
    _sat_slope,
    auxiliary_update,
    pack_pwm,
    CONTROLLER_MODES,
    controller_mode_snapshot,
    controller_mode_tags,
)
import blf_three_layer_1027.control_app as control_app


def frame(
    sequence=1,
    tick=50,
    time_s=1.0,
    x=0.0,
    y=0.0,
    yaw=0.0,
    current=(0, 0, 0, 0),
    wheel=(0, 0, 0, 0),
    pwm=(0, 0, 0, 0),
    age=0,
):
    values = [0.0] * 29
    values[5], values[10], values[19] = 10, yaw, 12.1
    values[11:15], values[15:19] = wheel, current
    values[20:22], values[23:27] = [x, y], pwm
    counters = [sequence, tick] + [0] * 16 + [age]
    # Current ControlEngine rejects repeated encoder sample counters while
    # RUNNING; advance the fixture's encoder sample counter with each frame.
    counters[14] = sequence
    wire = struct.pack(FRAME_FORMAT, 0xAA, 0x55, *values, *counters, 0x5A, 0xA5)
    return wire


def make_engine(hardware=False):
    # Current ControlEngine owns the state machine; hardware I/O is handled by
    # the ROS node, so the old hardware_enabled constructor flag is obsolete.
    return ControlEngine(ThreeStageController())


def ingest(engine, k, **kwargs):
    wire = frame(k, 50 * k, **kwargs)
    telemetry = FrameParser.decode(wire, k * 0.05)
    # Unit fixture stops gyro; protocol sign test separately uses 10 deg/s.
    f = list(telemetry.floats)
    f[5] = 0
    from blf_three_layer_1027.control_app import Telemetry

    telemetry = Telemetry(tuple(f), telemetry.counters, telemetry.received_s)
    engine.ingest(telemetry, k * 0.05)


class ProtocolTests(unittest.TestCase):
    def test_offsets_units_and_counters(self):
        self.assertEqual(FRAME_SIZE, 196)
        result = FrameParser.decode(
            frame(
                99,
                1234,
                x=2,
                y=3,
                yaw=90,
                current=(10, 20, -30, 40),
                wheel=(0.1, 0.2, -0.3, 0.4),
                pwm=(1, 2, 3, 4),
                age=7,
            ),
            1,
        )
        np.testing.assert_allclose(result.pose, [2, 3, math.pi / 2])
        np.testing.assert_allclose(result.current, [0.01, 0.02, -0.03, 0.04])
        np.testing.assert_allclose(result.pwm, [1, 2, 3, 4])
        self.assertEqual(
            (result.sequence, result.tick_ms, result.encoder_age_ms), (99, 1234, 7)
        )
        self.assertAlmostEqual(result.yaw_rate, -math.radians(10))

    def test_fragmentation_noise_and_resynchronization(self):
        parser = FrameParser()
        wire = b"noise" + frame() + frame(2)
        decoded = []
        for k in range(0, len(wire), 7):
            decoded.extend(parser.feed(wire[k : k + 7]))
        self.assertEqual([f.sequence for f in decoded], [1, 2])

    def test_nan_and_bad_tail_rejected(self):
        self.assertIsNone(FrameParser.decode(frame(x=float("nan")), 1))
        self.assertIsNone(FrameParser.decode(frame()[:-1] + b"x", 1))

    def test_pwm_bounds_and_stop_frame(self):
        command = pack_pwm([999, -999, 2.1, -4.2])
        self.assertEqual(len(command), 20)
        self.assertEqual(struct.unpack("<4f", command[2:18]), (255, -255, 2, -4))
        self.assertEqual(pack_pwm([1, 2, 3, 4], stop=True)[:2], b"\xaa\x58")
        self.assertRaises(ValueError, pack_pwm, [float("nan"), 0, 0, 0])


class CurrentTests(unittest.TestCase):
    def test_causal_stop_calibration_and_motion_freeze(self):
        estimate = CurrentZeroEstimator()
        for k in range(81):
            corrected, valid = estimate.update(
                k * 0.05, [0.010, 0.011, 0.012, 0.013], np.zeros(4), np.zeros(4), 0
            )
            if k < 60:
                self.assertFalse(valid)
        self.assertTrue(valid)
        np.testing.assert_allclose(corrected, np.zeros(4), atol=1e-12)
        saved = estimate.offset.copy()
        for k in range(81, 120):
            corrected, _ = estimate.update(
                k * 0.05, saved + 0.005, [0.1] * 4, [2] * 4, 0
            )
        np.testing.assert_allclose(estimate.offset, saved)
        np.testing.assert_allclose(corrected, [0.005] * 4)

    def test_future_cannot_change_prefix(self):
        a, b = CurrentZeroEstimator(), CurrentZeroEstimator()
        for k in range(101):
            x, _ = a.update(k * 0.05, [0.01] * 4, [0] * 4, [0] * 4, 0)
            y, _ = b.update(k * 0.05, [0.01] * 4, [0] * 4, [0] * 4, 0)
            np.testing.assert_array_equal(x, y)
        old = a.offset.copy()
        b.update(5.05, [0.05] * 4, [0.1] * 4, [10] * 4, 0)
        np.testing.assert_array_equal(a.offset, old)


class ReferenceTests(unittest.TestCase):
    def test_default_figure8_parameters_and_curvature(self):
        ghost = GhostReference([0, 0, 0], mode="figure8")
        engine = make_engine()
        self.assertEqual((ghost.figure8_a, ghost.figure8_b), (3.5, 1.5))
        self.assertEqual((engine.settings["figure8_a"], engine.settings["figure8_b"]), (3.5, 1.5))
        self.assertAlmostEqual(ghost.ramp_s, 0.9375)
        self.assertGreaterEqual(ghost.figure8_min_radius, 0.70)
        self.assertLessEqual(ghost.figure8_max_curvature*ghost.speed, 0.30)
        # Independent dense curvature grid agrees with the analytic extrema.
        p = np.linspace(0.0, 2.0*math.pi, 20001)
        a, b = ghost.figure8_a, ghost.figure8_b
        curvature = (-2*a*b*np.sin(p)*(1+2*np.cos(p)**2) /
                     (a*a*np.cos(p)**2+4*b*b*np.cos(2*p)**2)**1.5)
        self.assertLess(abs(max(abs(curvature))-ghost.figure8_max_curvature), 2e-7)

    def test_figure8_arc_inversion_and_constant_speed(self):
        ghost = GhostReference([0, 0, 0], mode="figure8")
        nodes, weights = np.polynomial.legendre.leggauss(48)
        for p in np.linspace(0.0, 2.0*math.pi, 41):
            # Independent higher-order integration, not the inverse's own table.
            edges = np.linspace(0.0, p, 17)
            distance = sum(0.5*(hi-lo)*float(weights @ ghost._figure8_metric(
                lo+0.5*(hi-lo)*(1+nodes))) for lo, hi in zip(edges[:-1], edges[1:]))
            self.assertLess(abs(ghost._figure8_arc(p)-distance), 1e-12)
            inverted = ghost._figure8_phase(distance)
            self.assertLess(abs(ghost._figure8_arc(inverted)-(distance % ghost.figure8_length)), 1e-12)
        for t in np.linspace(1.5, ghost.figure8_length/ghost.speed, 41):
            h = 1e-4
            ref = ghost.sample(t)
            dp = (ghost.sample(t+h)[:2]-ghost.sample(t-h)[:2])/(2*h)
            self.assertLess(abs(np.linalg.norm(dp)-ghost.speed), 1e-8)

    def test_figure8_origin_tangent_rotation_and_periodic_seam(self):
        ghost = GhostReference([0, 0, 0], mode="figure8")
        np.testing.assert_array_equal(ghost.sample(0), np.zeros(5))
        self.assertAlmostEqual(ghost._sample_figure8(0)[2], 0.0, places=14)
        duration = ghost.figure8_length/ghost.speed + ghost.ramp_s/2
        np.testing.assert_allclose(ghost.sample(duration)[:3], np.zeros(3), atol=1e-12)
        rotated = GhostReference([4, 5, 0.3], mode="figure8")
        c, sn = math.cos(0.3), math.sin(0.3)
        for t in (0.0, 0.2, 3.0, 35.0, duration):
            ref, other = ghost.sample(t), rotated.sample(t)
            np.testing.assert_allclose(other[:2], [4+c*ref[0]-sn*ref[1],
                                                   5+sn*ref[0]+c*ref[1]], atol=1e-12)
            self.assertLess(abs(control_app.wrap(other[2]-ref[2]-0.3)), 1e-12)
        left = ghost._sample_figure8(ghost.figure8_length-1e-7)
        right = ghost._sample_figure8(ghost.figure8_length+1e-7)
        np.testing.assert_allclose(left[3:], right[3:], atol=1e-7)

    def test_figure8_analytic_curvature_and_angular_derivatives(self):
        ghost = GhostReference([0, 0, 0], mode="figure8")
        offsets = np.arange(-3, 4)
        first = np.array([-1, 9, -45, 0, 45, -9, 1])/60.0
        second = np.array([2, -27, 270, -490, 270, -27, 2])/180.0
        h = 0.002
        for distance in np.linspace(0.0, ghost.figure8_length, 81):
            values = np.array([ghost._sample_figure8(distance+j*h)[3] for j in offsets])
            _, _, _, _, ks, kss = ghost._sample_figure8(distance)
            self.assertLess(abs(first @ values/h-ks), 1e-7)
            self.assertLess(abs(second @ values/h**2-kss), 1e-7)
        duration = ghost.figure8_length/ghost.speed + ghost.ramp_s/2
        for t in np.r_[np.linspace(0.05, ghost.ramp_s-0.05, 11),
                        np.linspace(1.0, duration+0.1, 61)]:
            values = np.array([ghost.sample(t+j*h)[4] for j in offsets])
            _, _, angular = ghost.sample_with_derivatives(t)
            self.assertLess(abs(first @ values/h-angular[0]), 1e-7)
            self.assertLess(abs(second @ values/h**2-angular[1]), 1e-7)

    def test_figure8_unsafe_parameters_rejected(self):
        for kwargs in (dict(figure8_a=1.49), dict(figure8_a=6.01),
                       dict(figure8_b=0.59), dict(figure8_b=3.01),
                       dict(figure8_a=1.5, figure8_b=3.0), dict(speed=0.4),
                       dict(figure8_a=float("nan")), dict(figure8_b=float("inf"))):
            with self.assertRaises(ValueError, msg=kwargs):
                GhostReference([0, 0, 0], mode="figure8", **kwargs)
        self.assertRaises(ValueError, GhostReference, [0, 0, 0], mode="sine")
        engine = make_engine()
        previous = engine.settings.copy()
        self.assertFalse(engine.configure(dict(previous, mode="figure8", speed=0.4))[0])
        self.assertEqual(engine.settings, previous)

    def test_ghost_speed_ramps_from_zero(self):
        reference = GhostReference(
            [0, 0, 0], mode="line", speed=0.2, startup_accel_mps2=0.4
        )
        speeds = [reference.sample(t)[3] for t in (0.0, 0.05, 0.10, 0.15, reference.ramp_s)]
        self.assertEqual(speeds[0], 0.0)
        self.assertTrue(all(a < b for a, b in zip(speeds, speeds[1:])))
        self.assertAlmostEqual(speeds[-1], 0.2)

    def test_line_and_circle_derivatives(self):
        for mode in ("line", "circle"):
            for cw in (False, True):
                reference = GhostReference([4, 5, 0.3], mode=mode)
                reference.direction = -1.0 if cw else 1.0
                expected_omega = 0.0 if mode == "line" else reference.direction * reference.speed / reference.radius
                np.testing.assert_allclose(
                    reference.sample(0), [4, 5, 0.3, reference.speed, expected_omega]
                )
                for t in (0.5, 2.0, 4.0):
                    eps = 1e-5
                    r = reference.sample(t)
                    derivative = (
                        reference.sample(t + eps)[:3] - reference.sample(t - eps)[:3]
                    ) / (2 * eps)
                    np.testing.assert_allclose(
                        derivative,
                        [r[3] * math.cos(r[2]), r[3] * math.sin(r[2]), r[4]],
                        atol=1e-7,
                    )


class EngineTests(unittest.TestCase):
    def ready(self, hardware=False):
        engine = make_engine(hardware)
        for k in range(1, 82):
            ingest(engine, k)
        self.assertTrue(engine.capture_origin(4.05)[0])
        return engine

    def test_ghost_origin_retained_after_moving_and_start(self):
        engine = self.ready()
        origin = engine.origin.copy()
        ingest(engine, 82, x=-0.2)
        self.assertTrue(engine.start(4.1)[0])
        np.testing.assert_array_equal(engine.origin, origin)
        np.testing.assert_array_equal(engine.reference.sample(0)[:3], origin)

    def test_stationary_startup_hold_ignores_current_jitter(self):
        engine = self.ready()
        self.assertTrue(engine.start(4.1)[0])
        self.assertTrue(engine.startup_hold)
        engine.reference.speed = 0.0
        for k in range(82, 150):
            current = (5, -5, 5, -5) if k % 2 == 0 else (-5, 5, -5, 5)
            ingest(engine, k, current=current)
            np.testing.assert_array_equal(engine.pwm, np.zeros(2))
            self.assertEqual(engine.state, "RUNNING")
            self.assertTrue(engine.startup_hold)
            np.testing.assert_array_equal(engine.pwm, np.zeros(2))

    def test_ghost_ramp_does_not_clip_motor_pwm(self):
        engine = self.ready()
        self.assertTrue(engine.start(4.05)[0])
        for k in range(82, 92):
            ingest(engine, k)
            self.assertEqual(engine.debug['control_mode'], 'PREHEAT')
            np.testing.assert_array_equal(engine.pwm, [0, 0])
        ingest(engine, 92)
        self.assertTrue(engine.startup_hold)
        np.testing.assert_array_equal(engine.pwm, np.zeros(2))
        ingest(engine, 93)
        self.assertTrue(engine.startup_hold)
        np.testing.assert_array_equal(engine.pwm, np.zeros(2))
        ingest(engine, 94)
        self.assertEqual(engine.state, "RUNNING")
        self.assertFalse(engine.startup_hold)
        self.assertGreaterEqual(engine.debug["reference"][3], 0.005)
        self.assertLess(engine.debug["reference"][3], 0.02)
        np.testing.assert_array_equal(engine.pwm, [5, 5])
        np.testing.assert_array_equal(engine.pwm, engine.debug["pwm"])
        for seq in (95, 96, 97):
            ingest(engine, seq)
            self.assertEqual(engine.state, "RUNNING")
            np.testing.assert_array_equal(engine.pwm, engine.debug["pwm"])
        self.assertGreaterEqual(np.min(engine.pwm), 15)

    def test_preheat_even_for_intentional_initial_lag(self):
        engine = self.ready()
        ingest(engine, 82, x=-0.2)
        self.assertTrue(engine.start(4.1)[0])
        self.assertFalse(engine.startup_hold)
        for k in range(83, 93):
            ingest(engine, k, x=-.2)
            np.testing.assert_array_equal(engine.pwm, [0, 0])
        ingest(engine, 93, x=-.2)
        self.assertGreater(max(engine.pwm), 0)

    def test_initial_domain_rejected(self):
        engine = self.ready()
        ingest(engine, 82, x=-0.7)
        self.assertFalse(engine.start(4.1)[0])
        self.assertEqual(engine.state, "DISARMED")

    def test_watchdog_latches_zero(self):
        engine = self.ready()
        self.assertTrue(engine.start(4.05)[0])
        engine.pwm[:] = 100
        engine.watchdog(4.3)
        self.assertEqual(engine.state, "FAULT")
        np.testing.assert_array_equal(engine.pwm, [0, 0])
        self.assertFalse(engine.start(4.3)[0])

    def test_current_protection_keeps_individual_channels(self):
        engine = self.ready()
        ingest(engine, 82, current=(700, 0, 0, 0))
        self.assertIn("individual", engine.fault)

    def test_frame_gap_fault(self):
        engine = self.ready()
        engine.start(4.05)
        ingest(engine, 84)
        self.assertEqual(engine.state, "FAULT")
        np.testing.assert_array_equal(engine.pwm, [0, 0])

    def test_stale_encoder_fault(self):
        engine = self.ready()
        engine.start(4.05)
        ingest(engine, 82, age=200)
        self.assertEqual(engine.fault, "encoder_stale")

    def test_hardware_output_remains_locked_until_model_validation(self):
        engine = self.ready(hardware=True)
        self.assertEqual(engine.state, "DISARMED")
        self.assertFalse(hasattr(engine, "hardware_enabled"))

    def test_config_frozen_during_run(self):
        engine = self.ready()
        engine.start(4.05)
        settings = dict(engine.settings, speed=0.3)
        self.assertFalse(engine.configure(settings)[0])
        self.assertEqual(engine.settings["speed"], 0.2)

    def test_barrier_violation_stops_instead_of_holding_pwm(self):
        engine = self.ready()
        engine.start(4.05)
        engine.pwm[:] = 90
        ingest(engine, 82, x=-1)
        self.assertEqual(engine.state, "FAULT")
        np.testing.assert_array_equal(engine.pwm, [0, 0])


class TransmitterRaceTests(unittest.TestCase):
    def make_node(self):
        node = control_app.RosControllerNode.__new__(control_app.RosControllerNode)
        node.lock = threading.RLock()
        node.port_lock = threading.Lock()
        node.write_lock = threading.Lock()
        node.done = threading.Event()
        node.new_command = threading.Event()
        node.new_frame = threading.Event()
        node.last_aa57_write_s = None
        node.telemetry_backlog_warnings = node.encoder_duplicate_warnings = 0
        node.pending_frames = deque()
        node.hardware_output = True
        node.link_health = {}
        node.calibration_status = {}
        node.calibration_log_key = None
        node.zero_log_valid = True
        node.imu_diagnostics_by_sequence = {}
        node.serial_write_count = 0
        node.serial_write_errors = 0
        node.serial_write_consecutive_errors = 0
        node.serial_write_max_ms = 0.0
        node.serial_write_last_error = ""
        node.writes = []
        node.tx_contexts = []

        class FakePort:
            is_open = True

            def write(self, data):
                node.writes.append((time.monotonic(), data))
                return len(data)

        node.port = FakePort()
        node.serial_write_pub = SimpleNamespace(publish=lambda msg: node.tx_contexts.append(
            control_app.json.loads(msg.data)))
        node.calibration_pub = SimpleNamespace(publish=lambda msg: None)
        node.trace_pub = SimpleNamespace(publish=lambda msg: None)
        node.yaw_feedback_pub = SimpleNamespace(publish=lambda msg: None)
        initial = FrameParser.decode(frame(), time.monotonic())
        node.engine = make_engine()
        node.engine.tx_event = node.new_command
        node.engine.state = "RUNNING"
        node.engine.zero.valid = True
        node.engine.latest = initial
        node.engine.pwm = np.array([30.0, 25.0])
        node._offer_pwm_locked(node.engine.run_generation, initial, time.monotonic())
        node.engine.watchdog = lambda now: None
        return node

    @staticmethod
    def ros_patches():
        ros = SimpleNamespace(
            is_shutdown=lambda: False,
            Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=time.time)),
            loginfo=lambda *args: None, logwarn=lambda *args: None,
            logerr=lambda *args: None, logerr_throttle=lambda *args: None,
        )
        return mock.patch.multiple(
            control_app, rospy=ros,
            serial=SimpleNamespace(SerialException=OSError),
            String=lambda data: SimpleNamespace(data=data),
            TriggerResponse=lambda *args: args,
            create=True,
        )

    def test_running_calibration_heartbeats_do_not_repeat_pwm(self):
        node = self.make_node()
        with self.ros_patches():
            worker = threading.Thread(target=node.transmitter)
            worker.start()
            try:
                deadline = time.monotonic() + 1.0
                while not node.writes and time.monotonic() < deadline:
                    time.sleep(0.001)
                self.assertTrue(node.writes)
                for k in range(3):
                    status = dict(f4_tick_ms=100 + 100 * k, state=6,
                                  state_name="ACTIVE", request_id=1, result=0,
                                  fault_reason=0)
                    node._receive_calibration(status)
                    self.assertFalse(node.new_command.is_set())
                    time.sleep(0.1)
                intervals = [b[0] - a[0] for a, b in zip(node.writes, node.writes[1:])]
                self.assertTrue(intervals)
                self.assertGreater(min(intervals), 0.035)
                self.assertTrue(all(data[:2] == b"\xaa\x57" for _, data in node.writes))
            finally:
                node.done.set()
                node.new_command.set()
                worker.join(1.0)
                self.assertFalse(worker.is_alive())

    def test_deadline_control_race_sends_once_and_stop_preempts(self):
        node = self.make_node()
        computed = threading.Event()
        traces = []

        def trace_published(msg):
            traces.append(control_app.json.loads(msg.data))
            computed.set()

        node.trace_pub = SimpleNamespace(publish=trace_published)

        def ingest_command(telemetry, now):
            node.engine.latest = telemetry
            node.engine.pwm = np.array([45.0, 35.0])

        node.engine.ingest = ingest_command
        control_worker = threading.Thread(target=node.control)

        class DeadlineEvent(threading.Event):
            triggered = False

            def wait(self, timeout=None):
                if not self.triggered:
                    self.triggered = True
                    node.pending_frames.append(FrameParser.decode(frame(2), time.monotonic()))
                    node.new_frame.set()
                    self_test.assertTrue(computed.wait(1.0))
                    return False
                return super().wait(timeout)

        self_test = self
        node.new_command = DeadlineEvent()
        node.engine.tx_event = node.new_command
        with self.ros_patches():
            control_worker.start()
            tx_worker = threading.Thread(target=node.transmitter)
            tx_worker.start()
            try:
                deadline = time.monotonic() + 1.0
                while len(node.tx_contexts) < 2 and time.monotonic() < deadline:
                    time.sleep(0.001)
                self.assertGreaterEqual(len(node.tx_contexts), 2)
                self.assertEqual([x["sequence"] for x in node.tx_contexts[:2]], [1, 2])
                self.assertEqual(len([x for x in node.tx_contexts if x["sequence"] == 2]), 1)
                self.assertEqual(traces[0]["controller_mode"], "proposed")
                self.assertEqual(traces[0]["controller_mode_id"], 0)
                node.new_command.set()
                time.sleep(0.005)
                self.assertEqual(len([x for x in node.tx_contexts if x["sequence"] == 2]), 1)
                stopped_at = time.monotonic()
                node.stop(None)
                while not any(data[:2] == b"\xaa\x58" for _, data in node.writes) and time.monotonic() - stopped_at < 0.1:
                    time.sleep(0.001)
                stops = [t for t, data in node.writes if data[:2] == b"\xaa\x58"]
                self.assertTrue(stops)
                self.assertLess(stops[0] - stopped_at, 0.05)
            finally:
                node.done.set()
                node.new_frame.set()
                node.new_command.set()
                tx_worker.join(1.0)
                control_worker.join(1.0)
                self.assertFalse(tx_worker.is_alive())
                self.assertFalse(control_worker.is_alive())


class ControllerModeTests(unittest.TestCase):
    def make_controller(self, mode):
        return ThreeStageController(
                                    ControllerConfig(controller_mode=mode))

    def test_proposed_040mps_limit_golden_frames(self):
        controller = self.make_controller(0)
        expected = (
            ([7, 7], [0.32994998353024485] * 2),
            ([14, 14], [0.6590599779943325] * 2),
            ([21, 21], [0.9878252205823604] * 2),
        )
        for speed, (golden_pwm, golden_nu3) in zip((0.02, 0.04, 0.06), expected):
            pwm, debug = controller.step(np.zeros(3), np.zeros(2), np.zeros(4),
                                         np.array([0.0, 0.0, 0.0, speed, 0.0]), [], 12.0)
            np.testing.assert_array_equal(pwm, golden_pwm)
            np.testing.assert_allclose(debug["nu3"], golden_nu3, rtol=0, atol=1e-12)

    def test_five_modes_step_and_no_auxiliary_drift(self):
        for mode in range(len(CONTROLLER_MODES)):
            controller = self.make_controller(mode)
            for speed in (0.02, 0.04, 0.06):
                pwm, debug = controller.step(np.zeros(3), np.zeros(2), np.zeros(4),
                                             np.array([0.0, 0.0, 0.0, speed, 0.0]), [], 12.0)
                self.assertTrue(np.isfinite(pwm).all(), mode)
                self.assertLessEqual(np.max(np.abs(pwm)), 255)
                if mode == 2:
                    for eta in (controller.eta1, controller.eta2, controller.eta3):
                        np.testing.assert_array_equal(eta, np.zeros(2))
                    for key in ("eta1", "eta2", "eta3"):
                        np.testing.assert_array_equal(debug[key], np.zeros(2))

    def test_no_blf_modes_allow_position_boundary_crossing(self):
        for mode in (3, 4):
            controller = self.make_controller(mode)
            pwm, debug = controller.step(np.array([-0.7, 0.0, 0.0]),
                                         np.zeros(2), np.zeros(4),
                                         np.array([0.0, 0.0, 0.0, 0.02, 0.0]), [], 12.0)
            self.assertTrue(np.isfinite(pwm).all())
            self.assertLess(debug["barriers"][0], 0.0)

    def test_no_blf_backstepping_records_negative_wheel_and_current_barriers(self):
        controller = self.make_controller(3)
        _, wheel_debug = controller.step(np.zeros(3), np.array([0.7, 0.7]),
                                         np.zeros(4), np.zeros(5), [], 12.0)
        self.assertLess(min(wheel_debug["barriers"][2:4]), 0.0)
        controller.reset(np.zeros(2), np.zeros(2))
        _, current_debug = controller.step(np.zeros(3), np.zeros(2),
                                           np.full(4, 0.5), np.zeros(5), [], 12.0)
        self.assertLess(min(current_debug["barriers"][4:6]), 0.0)

    def test_mode_switch_rejected_while_running_and_resets_on_stop(self):
        engine = make_engine()
        engine.state = "RUNNING"
        self.assertFalse(engine.set_controller_mode(4)[0])
        self.assertEqual(engine.controller.config.controller_mode, 0)
        engine.state = "DISARMED"
        engine.controller.eta2[:] = 0.1
        engine.controller.pi_integral[:] = 10
        self.assertTrue(engine.set_controller_mode(4)[0])
        np.testing.assert_array_equal(engine.controller.eta2, np.zeros(2))
        np.testing.assert_array_equal(engine.controller.pi_integral, np.zeros(2))

    def test_no_blf_modes_keep_individual_overcurrent_protection(self):
        for mode in (3, 4):
            engine = ControlEngine(self.make_controller(mode))
            engine.state = "RUNNING"
            telemetry = FrameParser.decode(frame(current=(700, 0, 0, 0)), 1.0)
            engine.ingest(telemetry, 1.0)
            self.assertEqual(engine.state, "FAULT")
            self.assertIn("individual_filtered_current_over_0.65A", engine.fault)

    def test_mode_tags_cover_status_snapshot_and_fault(self):
        for mode in range(5):
            engine = ControlEngine(self.make_controller(mode))
            expected = controller_mode_tags(engine.controller.config)
            self.assertEqual({key: engine.status(1.0)[key] for key in expected}, expected)
            snapshot = controller_mode_snapshot(engine.controller.config, 1.0)
            self.assertEqual({key: snapshot[key] for key in expected}, expected)
            self.assertIn("kanayama_pi_params", snapshot)
            self.assertEqual(snapshot["stamp_ros_s"], 1.0)
            engine.fail("test_fault")
            self.assertEqual({key: engine.fault_events[0][key] for key in expected}, expected)

    def test_ros_configuration_rejects_running_switch_and_publishes_accepted_mode(self):
        node = control_app.RosControllerNode.__new__(control_app.RosControllerNode)
        node.lock = threading.RLock()
        node.new_command = threading.Event()
        node.engine = make_engine()
        published = []
        node.controller_mode_pub = SimpleNamespace(publish=lambda msg: published.append(
            control_app.json.loads(msg.data)))
        config = dict(path_mode=2, speed=0.2, radius=2.5,
                      figure8_a=3.5, figure8_b=1.5,
                      auxiliary_kind=2, saturation_mode="flattop",
                      saturation_gamma=8.0, controller_mode=4,
                      apply_parameters=True)
        with TransmitterRaceTests.ros_patches():
            node.engine.state = "RUNNING"
            rejected = node.configure(dict(config), 0)
            self.assertEqual(rejected["controller_mode"], 0)
            self.assertEqual(node.engine.controller.config.controller_mode, 0)
            self.assertFalse(published)
            node.engine.state = "DISARMED"
            accepted = node.configure(dict(config), 0)
            self.assertEqual(accepted["controller_mode"], 4)
            self.assertEqual(node.engine.controller.config.controller_mode, 4)
            self.assertEqual(published[-1]["controller_mode"], "kanayama_pi")

    def test_all_modes_complete_nominal_closed_loops(self):
        from validate_controller_modes import simulate

        for mode in range(5):
            for path in ("line", "circle", "figure8"):
                result = simulate(mode, path, duration_s=5.0)
                self.assertEqual(result["fault"], "", result)
                self.assertEqual(result["frames"], 100)
                self.assertLess(result["max_abs_current_a"], 0.65)
        for mode in (3, 4):
            result = simulate(mode, "line", offset=0.30, duration_s=5.0)
            self.assertEqual(result["fault"], "", result)
            self.assertLess(result["max_abs_current_a"], 0.65)

    def test_proposed_longitudinal_030m_start_stays_within_current_limits(self):
        from validate_controller_modes import simulate

        result = simulate(0, "line", offset=0.30, duration_s=5.0)
        self.assertEqual(result["fault"], "", result)
        self.assertEqual(result["frames"], 100)
        self.assertLess(result["max_abs_current_a"], 0.65)


class ControllerTests(unittest.TestCase):
    def test_flattop_jet_matches_first_and_second_finite_difference(self):
        step = 1.0e-3
        for bound in (0.18, 0.35, 12.1):
            for x in (-1.2 * bound, -0.4 * bound, 0.0, 0.7 * bound, 1.3 * bound):
                slope, acceleration = 0.37 * bound, -0.21 * bound
                jet = _jsat(_j(x, slope, acceleration), bound, "flattop", 8.0)

                def mapped(t):
                    return _sat_map(x + slope * t + 0.5 * acceleration * t * t,
                                    bound, "flattop", 8.0)

                first = (mapped(-2 * step) - 8 * mapped(-step) +
                         8 * mapped(step) - mapped(2 * step)) / (12 * step)
                second = (-mapped(2 * step) + 16 * mapped(step) -
                          30 * mapped(0.0) + 16 * mapped(-step) -
                          mapped(-2 * step)) / (12 * step * step)
                self.assertLess(abs(jet[1] - first), 1.0e-7)
                self.assertLess(abs(jet[2] - second), 1.0e-7)

    def test_saturation_extremes_modes_and_unsaturated_mismatch(self):
        bound = 0.35
        values = np.array([-1.0e4, -bound, -0.5 * bound, 0.0,
                           0.5 * bound, bound, 1.0e4])
        flat = _sat_map(values, bound, "flattop", 8.0)
        self.assertTrue(np.isfinite(flat).all())
        self.assertTrue(np.all(np.abs(flat) <= bound))
        np.testing.assert_array_equal(
            _sat_map(values, bound, "tanh", 8.0),
            bound * np.tanh(values / bound),
        )
        self.assertLess(
            abs(_sat_map(0.5 * bound, bound, "flattop", 8.0) - 0.5 * bound),
            0.1 * abs(bound * np.tanh(0.5) - 0.5 * bound),
        )
        self.assertAlmostEqual(_sat_slope(0.0, bound, "flattop", 8.0),
                               np.tanh(8.0), places=12)

    def test_flattop_auxiliary_kind2_multiple_control_steps(self):
        controller = ThreeStageController()
        self.assertEqual(controller.config.saturation_mode, "flattop")
        for _ in range(5):
            pwm, debug = controller.step(
                np.array([-0.02, 0.01, -0.02]),
                np.array([0.02, 0.01]),
                np.zeros(4),
                np.array([0, 0, 0, 0.1, 0.04]),
                [(np.zeros(2), 12.1)] * 3,
                12.1,
            )
            self.assertTrue(np.isfinite(pwm).all())
            self.assertTrue(np.isfinite(debug["current_reference_rate_a_s"]).all())
            self.assertEqual(debug["saturation_mode"], "flattop")

    def test_auxiliary_kind2_is_finite_and_continuous_at_sigma(self):
        sigma, damping = 0.10, 6.0
        args = dict(gradient=0.37, nominal=0.21, output=-0.08,
                    sigma=sigma, damping=damping, kind=2)
        for state in (0.0, sigma, -sigma, 1.0e6, -1.0e6):
            value = _auxiliary_rate_value(state, **args)
            self.assertTrue(np.isfinite(value))
        eps = 1.0e-8
        left = _auxiliary_rate_value(sigma - eps, **args)
        right = _auxiliary_rate_value(sigma + eps, **args)
        self.assertLess(abs(left - right), 1.0e-6)

    def test_auxiliary_kind2_jet_matches_finite_difference(self):
        x, eps = 0.23, 1.0e-6
        gradient, nominal, output = 0.37, 0.21, -0.08
        gradient_rate, nominal_rate, output_rate = 0.17, -0.11, 0.13
        sigma, damping = 0.10, 6.0
        jet = _auxiliary_rate_jet(
            _j(x, 1.0),
            _j(gradient, gradient_rate),
            _j(nominal, nominal_rate),
            _j(output, output_rate),
            sigma, damping, 2,
        )
        plus = _auxiliary_rate_value(
            x + eps, gradient + eps * gradient_rate,
            nominal + eps * nominal_rate, output + eps * output_rate,
            sigma, damping, 2,
        )
        minus = _auxiliary_rate_value(
            x - eps, gradient - eps * gradient_rate,
            nominal - eps * nominal_rate, output - eps * output_rate,
            sigma, damping, 2,
        )
        finite_difference = (plus - minus) / (2.0 * eps)
        self.assertAlmostEqual(jet[0], _auxiliary_rate_value(
            x, gradient, nominal, output, sigma, damping, 2
        ), places=12)
        self.assertAlmostEqual(jet[1], finite_difference, places=7)

    def test_default_controller_uses_auxiliary_kind2_and_step_chain(self):
        controller = ThreeStageController()
        self.assertEqual(ControllerConfig().auxiliary_kind, 2)
        self.assertEqual(controller.config.auxiliary_damping2, 16.0)
        self.assertEqual(controller.config.current_reference_limit_a, 0.30)
        self.assertEqual(controller.config.current_gain, 15.0)
        self.assertEqual(controller.config.wheel_error_bound_mps, 0.60)
        self.assertEqual(controller.config.startup_accel_mps2, 0.40)
        pwm, debug = controller.step(
            np.array([-0.02, 0.01, -0.02]),
            np.array([0.02, 0.01]),
            np.zeros(4),
            np.array([0, 0, 0, 0.1, 0.04]),
            [(np.zeros(2), 12.1)] * 3,
            12.1,
            future_reference=np.array([0.015, 0, 0, 0.1, 0.04]),
        )
        self.assertTrue(np.isfinite(pwm).all())
        self.assertIn("reference_derivative_valid", debug)
        self.assertEqual(controller.attempt.get("stage"), "current")

    def test_all_auxiliary_states_are_updated(self):
        controller = ThreeStageController()
        controller.current_reference[:] = 0.01
        controller.step(
            np.array([-0.02, 0.01, -0.02]),
            np.array([0.02, 0.01]),
            np.zeros(4),
            np.array([0, 0, 0, 0.1, 0.04]),
            [(np.zeros(2), 12.1)] * 3,
            12.1,
            future_reference=np.array([0.015, 0, 0, 0.1, 0.04]),
        )
        for eta in (controller.eta1, controller.eta2, controller.eta3):
            self.assertTrue(np.isfinite(eta).all())
            self.assertGreater(np.max(abs(eta)), 0)

    def test_auxiliary_zero_equilibrium(self):
        np.testing.assert_array_equal(
            auxiliary_update(
                np.zeros(2), np.zeros(2), np.zeros(2), np.zeros(2), np.ones(2), 1, 0.05
            ),
            [0, 0],
        )

    def test_blf_domain_is_checked(self):
        controller = ThreeStageController()
        self.assertRaises(
            ControlFault, controller.outer, np.array([-1, 0, 0]), np.zeros(5)
        )


class GhostPathThrottleTests(unittest.TestCase):
    def _make_publish_node(self):
        class FakeHeader:
            def __init__(self):
                self.stamp = None
                self.frame_id = ""

        class FakePose:
            def __init__(self):
                self.position = SimpleNamespace(x=0.0, y=0.0, z=0.0)
                self.orientation = SimpleNamespace(x=0.0, y=0.0, z=0.0, w=1.0)

        class FakePoseStamped:
            def __init__(self):
                self.header = FakeHeader()
                self.pose = FakePose()

        class FakeTwistStamped:
            def __init__(self):
                self.header = FakeHeader()
                self.twist = SimpleNamespace(
                    linear=SimpleNamespace(x=0.0),
                    angular=SimpleNamespace(z=0.0),
                )

        class FakeJointState:
            def __init__(self):
                self.header = FakeHeader()
                self.name = []
                self.velocity = []
                self.position = []
                self.effort = []

        class FakePath:
            def __init__(self):
                self.header = FakeHeader()
                self.poses = []

        node = control_app.RosControllerNode.__new__(control_app.RosControllerNode)
        node.lock = threading.RLock()
        node.port_lock = threading.Lock()
        node.port = None
        node.hardware_output = False
        node.calibration_status = {}
        node.parser = SimpleNamespace(rejected=0)
        node.serial_write_count = 0
        node.serial_write_errors = 0
        node.serial_write_consecutive_errors = 0
        node.serial_write_max_ms = 0.0
        node.serial_write_last_error = ""
        node.ghost_path = FakePath()
        node.ghost_path.header.frame_id = "stm32_local"
        node.ghost_last_sequence = None
        node.ghost_path_publish_counter = 0
        node.ghost_path_dirty = False
        node.engine = make_engine()

        published_paths = []
        published_statuses = []
        published_debugs = []
        noop = SimpleNamespace(publish=lambda _msg: None)
        node.fault_pub = noop
        node.status_pub = SimpleNamespace(
            publish=lambda msg: published_statuses.append(control_app.json.loads(msg.data))
        )
        node.debug_pub = SimpleNamespace(
            publish=lambda msg: published_debugs.append(control_app.json.loads(msg.data))
        )
        node.motor_pub = noop
        node.pwm_pub = noop
        node.raw_current_pub = noop
        node.pose_pub = noop
        node.ghost_pose_pub = noop
        node.ghost_twist_pub = noop
        node.ghost_path_pub = SimpleNamespace(
            publish=lambda msg: published_paths.append(msg)
        )
        node._published_statuses = published_statuses
        node._published_debugs = published_debugs

        ros = SimpleNamespace(
            is_shutdown=lambda: False,
            Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=time.time)),
            loginfo=lambda *args: None,
            logwarn=lambda *args: None,
            logerr=lambda *args: None,
            logerr_throttle=lambda *args: None,
        )
        patches = mock.patch.multiple(
            control_app,
            rospy=ros,
            Path=FakePath,
            PoseStamped=FakePoseStamped,
            TwistStamped=FakeTwistStamped,
            JointState=FakeJointState,
            String=lambda data: SimpleNamespace(data=data),
            create=True,
        )
        return node, published_paths, patches

    def test_ghost_path_cap_200_and_1hz_throttle_and_immediate_clear(self):
        node, published_paths, patches = self._make_publish_node()
        engine = node.engine
        for k in range(1, 82):
            ingest(engine, k)
        self.assertTrue(engine.capture_origin(4.05)[0])
        self.assertTrue(engine.start(4.05)[0])
        with patches:
            node._reset_ghost_path()
            # Simulate 250 callbacks at 10 Hz while RUNNING (new frame each callback)
            for idx in range(250):
                seq = 82 + idx
                t_s = seq * 0.05
                wire = frame(seq, 50 * seq, x=0.01 * idx, y=0.0, yaw=0.0)
                tel = FrameParser.decode(wire, t_s)
                engine.latest = tel
                node.publish(None)
                self.assertLessEqual(
                    len(node.ghost_path.poses), control_app.GHOST_PATH_MAX_POSES
                )
            self.assertEqual(len(node.ghost_path.poses), 200)
            # 250 callbacks at 10 Hz with divider=10 -> exactly 25 publishes (1 Hz)
            self.assertEqual(len(published_paths), 25)
            self.assertTrue(all(len(p.poses) <= 200 for p in published_paths))
            self.assertEqual(len(published_paths[-1].poses), 200)
            # Published snapshot is decoupled from internal buffer
            self.assertIsNot(published_paths[-1].poses, node.ghost_path.poses)

            # Stop (non-RUNNING): next 3 ticks are throttled (counter=251..253 -> 1 publish at 250 already done? wait: 250 % 10 == 0!)
            engine.stop()
            before_stop_count = len(published_paths)
            node.publish(None)  # counter=250 -> publishes once
            self.assertEqual(len(published_paths), before_stop_count + 1)
            for _ in range(3):
                node.publish(None)  # counters 251, 252, 253 -> throttled
            self.assertEqual(len(published_paths), before_stop_count + 1)

            # Clearing while non-RUNNING must publish empty path immediately once
            node._reset_ghost_path()
            node.publish(None)
            self.assertEqual(len(published_paths), before_stop_count + 2)
            self.assertEqual(len(published_paths[-1].poses), 0)

            # Subsequent idle ticks with reference=None must not spam /ghost/path
            engine.reference = None
            for _ in range(15):
                node.publish(None)
            self.assertEqual(len(published_paths), before_stop_count + 2)
            # Confirm ~status and ~debug both carry all 5 yaw KF diagnostic keys
            kf_keys = (
                "raw_yaw_rad",
                "fused_yaw_rad",
                "yaw_kf_bias_deg",
                "yaw_kf_drift_dps",
                "yaw_kf_updates",
            )
            for key in kf_keys:
                self.assertIn(key, node._published_statuses[-1])
                self.assertIn(key, node._published_debugs[-1])


class HeadingBiasKalmanFilterTests(unittest.TestCase):
    def test_synthetic_drift_convergence_and_zero_jumps_under_sharp_turns(self):
        rng = np.random.default_rng(20261201)
        kf = control_app.HeadingBiasKalmanFilter()
        x, y, theta = 0.0, 0.0, 0.0
        bias_true = math.radians(4.0)  # post-calibration wait drift
        drift_true = math.radians(0.10)  # +0.10 deg/s IMU drift
        errs_after_5s = []
        drifts_after_20s = []
        max_step_deg = 0.0
        prev_bias = 0.0

        for k in range(1, 2001):
            t = k * 0.05
            omega = 0.25 * math.sin(2.0 * math.pi * t / 40.0)
            speed = 0.20
            theta = control_app.wrap(theta + omega * 0.05)
            x += speed * math.cos(theta) * 0.05
            y += speed * math.sin(theta) * 0.05
            bias_true += drift_true * 0.05
            raw_yaw = control_app.wrap(theta + bias_true)
            # RTK position noise + extra sharp-turn perturbation
            turn_jitter = 0.008 * abs(omega) / 0.25
            x_meas = x + float(rng.normal(0.0, 0.005 + turn_jitter))
            y_meas = y + float(rng.normal(0.0, 0.005 + turn_jitter))
            fused_yaw = kf.update(
                x_meas, y_meas, raw_yaw, speed, omega, 4, k * 50, k
            )
            step_deg = abs(math.degrees(control_app.wrap(kf.output_bias_rad - prev_bias)))
            max_step_deg = max(max_step_deg, step_deg)
            self.assertLessEqual(kf.last_step_deg, 0.20 + 1e-9)
            self.assertLessEqual(step_deg, 0.20 + 1e-9)
            self.assertLessEqual(abs(float(kf.x[1])), 0.02 + 1e-12)
            prev_bias = kf.output_bias_rad

            err_deg = math.degrees(control_app.wrap(fused_yaw - theta))
            if t >= 5.0:
                errs_after_5s.append(err_deg)
            if t >= 20.0:
                drifts_after_20s.append(math.degrees(float(kf.x[1])))

        rms_deg = float(np.sqrt(np.mean(np.square(errs_after_5s))))
        max_err_deg = float(np.max(np.abs(errs_after_5s)))
        mean_drift_dps = float(np.mean(drifts_after_20s))
        self.assertGreater(kf.updates, 1000)
        self.assertLess(rms_deg, 1.0)
        self.assertLess(max_err_deg, 2.5)
        self.assertAlmostEqual(mean_drift_dps, -0.10, delta=0.035)
        self.assertLessEqual(max_step_deg, 0.20 + 1e-9)

        # Duplicate sequence must not alter state or updates
        saved_updates = kf.updates
        saved_bias = kf.output_bias_rad
        kf.update(x, y, raw_yaw, 0.20, 0.0, 4, 2000 * 50, 2000)
        self.assertEqual(kf.updates, saved_updates)
        self.assertEqual(kf.output_bias_rad, saved_bias)

    def test_gates_block_stationary_reversing_non_rtk_fix_and_outliers(self):
        # 1. Stationary (v = 0, chord = 0)
        kf = control_app.HeadingBiasKalmanFilter()
        for k in range(1, 30):
            kf.update(0.0, 0.0, math.radians(10.0), 0.0, 0.0, 4, k * 50, k)
        self.assertEqual(kf.updates, 0)
        self.assertEqual(kf.output_bias_rad, 0.0)

        # 2. Reversing (v = -0.20 m/s, moving along -X while yaw = 0)
        kf = control_app.HeadingBiasKalmanFilter()
        for k in range(1, 30):
            kf.update(-0.01 * k, 0.0, 0.0, -0.20, 0.0, 4, k * 50, k)
        self.assertEqual(kf.updates, 0)
        self.assertEqual(kf.output_bias_rad, 0.0)

        # 3. Non-RTK-Fix (quality != 4: 0, 1, 2, 5)
        for bad_q in (0, 1, 2, 5):
            kf = control_app.HeadingBiasKalmanFilter()
            for k in range(1, 30):
                kf.update(0.01 * k, 0.0, math.radians(8.0), 0.20, 0.0, bad_q, k * 50, k)
            self.assertEqual(kf.updates, 0, msg=f"rtk_quality={bad_q}")
            self.assertEqual(kf.output_bias_rad, 0.0)

        # 4. Short chord (< 0.08 m over 0.5 s)
        kf = control_app.HeadingBiasKalmanFilter()
        for k in range(1, 30):
            kf.update(0.004 * k, 0.0, math.radians(8.0), 0.20, 0.0, 4, k * 50, k)
        self.assertEqual(kf.updates, 0)

        # 5. Excessive window turn (|d_yaw| > 25 deg in 0.5 s)
        kf = control_app.HeadingBiasKalmanFilter()
        for k in range(1, 30):
            yaw = math.radians(3.5 * k)  # 35 deg over 10 frames
            kf.update(0.01 * k, 0.0, yaw, 0.20, 1.2, 4, k * 50, k)
        self.assertEqual(kf.updates, 0)

        # 6. Innovation outlier (|y| > 20 deg)
        kf = control_app.HeadingBiasKalmanFilter()
        for k in range(1, 30):
            kf.update(0.01 * k, 0.0, math.radians(35.0), 0.20, 0.0, 4, k * 50, k)
        self.assertEqual(kf.updates, 0)

    def test_engine_kf_lifecycle_origin_fusion_and_resets(self):
        engine = make_engine()
        self.assertTrue(engine.controller.config.enable_yaw_kf)
        # Drive straight along +X with +6 deg raw IMU bias and rtk_quality=4
        for k in range(1, 45):
            wire = frame(
                k, 50 * k, x=0.01 * k, y=0.0, yaw=6.0, wheel=(0.2, 0.2, 0.2, 0.2)
            )
            tel = FrameParser.decode(wire, k * 0.05)
            f = list(tel.floats)
            f[5] = 0.0
            tel = control_app.Telemetry(tuple(f), tel.counters, tel.received_s)
            engine.ingest(tel, k * 0.05, rtk_quality=4)

        self.assertGreater(engine.yaw_kf.updates, 20)
        self.assertLess(math.degrees(engine.yaw_kf.output_bias_rad), -2.0)
        saved_bias = engine.yaw_kf.output_bias_rad
        saved_updates = engine.yaw_kf.updates

        # STOP keeps KF state continuous; set_ghost_origin uses fused_pose
        engine.stop()
        self.assertEqual(engine.yaw_kf.output_bias_rad, saved_bias)
        self.assertEqual(engine.yaw_kf.updates, saved_updates)

        # Bring vehicle to rest and capture origin
        for k in range(45, 130):
            wire = frame(k, 50 * k, x=0.44, y=0.0, yaw=6.0, wheel=(0, 0, 0, 0))
            tel = FrameParser.decode(wire, k * 0.05)
            f = list(tel.floats)
            f[5] = 0.0
            tel = control_app.Telemetry(tuple(f), tel.counters, tel.received_s)
            engine.ingest(tel, k * 0.05, rtk_quality=4)

        ok, _ = engine.capture_origin(129 * 0.05)
        self.assertTrue(ok)
        self.assertAlmostEqual(engine.origin[2], engine.fused_yaw_rad, places=12)
        self.assertNotAlmostEqual(engine.origin[2], engine.latest.pose[2], places=2)

        # Required diagnostic fields exist in status()
        st = engine.status(129 * 0.05)
        for key in (
            "raw_yaw_rad",
            "fused_yaw_rad",
            "yaw_kf_bias_deg",
            "yaw_kf_drift_dps",
            "yaw_kf_updates",
        ):
            self.assertIn(key, st)

        # reset_fault resets KF
        engine.reset_fault()
        self.assertEqual(engine.yaw_kf.updates, 0)
        self.assertEqual(engine.yaw_kf.output_bias_rad, 0.0)

        # Re-warm then finish_recalibration resets KF
        for k in range(130, 160):
            wire = frame(
                k, 50 * k, x=0.01 * k, y=0.0, yaw=6.0, wheel=(0.2, 0.2, 0.2, 0.2)
            )
            tel = FrameParser.decode(wire, k * 0.05)
            f = list(tel.floats)
            f[5] = 0.0
            tel = control_app.Telemetry(tuple(f), tel.counters, tel.received_s)
            engine.ingest(tel, k * 0.05, rtk_quality=4)
        self.assertGreater(engine.yaw_kf.updates, 0)
        engine.finish_recalibration({"f4_tick_ms": 160 * 50})
        self.assertEqual(engine.yaw_kf.updates, 0)
        self.assertEqual(engine.yaw_kf.output_bias_rad, 0.0)

        # Re-warm then sequence gap resets KF
        for k in range(161, 190):
            wire = frame(
                k, 50 * k, x=0.01 * k, y=0.0, yaw=6.0, wheel=(0.2, 0.2, 0.2, 0.2)
            )
            tel = FrameParser.decode(wire, k * 0.05)
            f = list(tel.floats)
            f[5] = 0.0
            tel = control_app.Telemetry(tuple(f), tel.counters, tel.received_s)
            engine.ingest(tel, k * 0.05, rtk_quality=4)
        self.assertGreater(engine.yaw_kf.updates, 0)
        gap_wire = frame(195, 50 * 195, x=1.95, y=0.0, yaw=6.0, wheel=(0.2, 0.2, 0.2, 0.2))
        gap_tel = FrameParser.decode(gap_wire, 195 * 0.05)
        engine.ingest(gap_tel, 195 * 0.05, rtk_quality=4)
        self.assertEqual(engine.yaw_kf.updates, 0)
        self.assertEqual(engine.yaw_kf.output_bias_rad, 0.0)

    def test_enable_yaw_kf_false_matches_baseline_7ca365c0_bit_for_bit(self):
        cfg_off = ControllerConfig(enable_yaw_kf=False)
        engine = ControlEngine(
            ThreeStageController(cfg_off)
        )
        ref_ctrl = ThreeStageController(
            ControllerConfig(enable_yaw_kf=False)
        )
        # Settle current zero with +7 deg yaw bias and rtk_quality=4
        for k in range(1, 82):
            wire = frame(k, 50 * k, x=0.0, y=0.0, yaw=7.0)
            tel = FrameParser.decode(wire, k * 0.05)
            f = list(tel.floats)
            f[5] = 0.0
            tel = control_app.Telemetry(tuple(f), tel.counters, tel.received_s)
            engine.ingest(tel, k * 0.05, rtk_quality=4)
        self.assertTrue(engine.capture_origin(81 * 0.05)[0])
        np.testing.assert_array_equal(engine.origin, engine.latest.pose)
        engine.configure(dict(mode="figure8", speed=0.20, figure8_a=3.5, figure8_b=1.5))
        self.assertTrue(engine.start(81 * 0.05)[0])

        ref_ghost = GhostReference(
            engine.origin,
            **engine.settings,
            startup_accel_mps2=ref_ctrl.config.startup_accel_mps2,
        )
        ref_ctrl.reset(np.zeros(2), np.zeros(2))
        ref_history = deque(maxlen=8)
        for k in range(82, 92):
            ingest(engine, k)
            ref_history.append(np.array([0.]*12 + [12.1], dtype=np.float32))
        start_tick = engine.motion_tick
        startup_hold = True

        # Feed 60 moving frames with rtk_quality=4 and non-zero heading offset
        for step in range(1, 61):
            k = 91 + step
            elapsed = ((50 * k - start_tick) & 0xFFFFFFFF) / 1000.0
            ref_pose, lin_d, ang_d = ref_ghost.sample_with_derivatives(elapsed)
            # Raw IMU yaw offset by +6 deg from reference; KF disabled -> must ignore RTK chord
            raw_x = float(ref_pose[0]) - 0.01
            raw_y = float(ref_pose[1]) + 0.005
            raw_yaw_deg = math.degrees(control_app.wrap(float(ref_pose[2]) + math.radians(6.0)))
            v = float(ref_pose[3])
            wire = frame(
                k,
                50 * k,
                x=raw_x,
                y=raw_y,
                yaw=raw_yaw_deg,
                wheel=(v, v, v, v),
                current=(20, 20, 20, 20),
            )
            tel = FrameParser.decode(wire, k * 0.05)
            f = list(tel.floats)
            f[5] = -math.degrees(float(ref_pose[4]))
            tel = control_app.Telemetry(tuple(f), tel.counters, tel.received_s)
            engine.ingest(tel, k * 0.05, rtk_quality=4)

            side_wheel = np.array([tel.wheel[:2].mean(), tel.wheel[2:].mean()])
            ref_history.append(np.r_[tel.current,tel.wheel,np.zeros(4),tel.battery].astype(np.float32))
            if startup_hold and not ControlEngine._reference_requests_motion(ref_pose):
                ref_ctrl.reset(
                    side_wheel,
                    np.array([tel.current[:2].mean(), tel.current[2:].mean()]),
                )
                expected_pwm = np.zeros(2)
                expected_debug = {}
            else:
                startup_hold = False
                expected_pwm, expected_debug = ref_ctrl.step(
                    tel.pose,
                    side_wheel,
                    tel.current,
                    ref_pose,
                    list(ref_history),
                    tel.battery,
                    yaw_rate=tel.yaw_rate,
                    angular_derivatives=ang_d,
                    linear_derivatives=lin_d,
                )
            self.assertEqual(engine.state, "RUNNING")
            self.assertEqual(engine.yaw_kf.updates, 0)
            self.assertEqual(engine.debug["yaw_kf_bias_deg"], 0.0)
            self.assertEqual(engine.debug["fused_yaw_rad"], engine.debug["raw_yaw_rad"])
            np.testing.assert_array_equal(engine.pwm, expected_pwm)
            if "nu3" in expected_debug:
                np.testing.assert_array_equal(engine.debug["nu3"], expected_debug["nu3"])

    def test_ros_control_thread_pipes_fresh_rtk_quality_and_trace_fields(self):
        node = control_app.RosControllerNode.__new__(control_app.RosControllerNode)
        node.lock = threading.RLock()
        node.done = threading.Event()
        node.new_frame = threading.Event()
        node.new_command = threading.Event()
        node.pending_frames = deque()
        node.telemetry_backlog_warnings = node.encoder_duplicate_warnings = 0
        node.link_health = {}
        node.imu_diagnostics_by_sequence = {}
        node.zero_log_valid = False
        node.processed_sequence = None
        node.engine = make_engine()
        traces = []
        done_trace = threading.Event()

        def on_trace(msg):
            traces.append(control_app.json.loads(msg.data))
            if len(traces) >= 15:
                done_trace.set()

        node.trace_pub = SimpleNamespace(publish=on_trace)
        node.yaw_feedback_pub = SimpleNamespace(publish=lambda _msg: None)
        now = time.monotonic()
        node.calibration_status = {"rtk_quality": 4, "received_monotonic_s": now}
        for k in range(1, 16):
            wire = frame(
                k, 50 * k, x=0.01 * k, y=0.0, yaw=6.0, wheel=(0.2, 0.2, 0.2, 0.2)
            )
            tel = FrameParser.decode(wire, now)
            f = list(tel.floats)
            f[5] = 0.0
            node.pending_frames.append(
                control_app.Telemetry(tuple(f), tel.counters, now)
            )
        node.new_frame.set()
        with TransmitterRaceTests.ros_patches():
            worker = threading.Thread(target=node.control)
            worker.start()
            try:
                self.assertTrue(done_trace.wait(2.0))
            finally:
                node.done.set()
                node.new_frame.set()
                worker.join(1.0)
                self.assertFalse(worker.is_alive())
        self.assertEqual(len(traces), 15)
        last = traces[-1]
        for key in (
            "raw_yaw_rad",
            "fused_yaw_rad",
            "yaw_kf_bias_deg",
            "yaw_kf_drift_dps",
            "yaw_kf_updates",
        ):
            self.assertIn(key, last)
        self.assertGreater(last["yaw_kf_updates"], 0)
        self.assertLess(last["yaw_kf_bias_deg"], 0.0)


class RBFTests(unittest.TestCase):
    def test_invalid_auxiliary_weight_rejected(self):
        for value in (0., -1., np.nan, np.inf):
            with self.assertRaisesRegex(ValueError, 'auxiliary_weight2'):
                ThreeStageController(ControllerConfig(auxiliary_weight2=value))

    def test_weight_scales_eta2_but_not_physical_l3_gradient(self):
        for weight in (6., 10., 15.):
            cfg = ControllerConfig(auxiliary_weight2=weight)
            c = ThreeStageController(cfg)
            c.eta2[:] = [.012, -.004]
            _, d = c.step(np.zeros(3), np.array([.08, .07]), np.full(4, .04),
                          np.array([0., 0., 0., .12, -.08]), [], 12.)
            z, i = np.array(d['wheel_error']), np.array(d['current_error'])
            p = c.G.T @ (z / (.60**2-z*z))
            expected = auxiliary_update(np.array(d['eta2_before']), p/weight, d['nu2'],
                d['current_reference'], np.full(2, cfg.auxiliary_sigma2), cfg.auxiliary_damping2, .05)
            np.testing.assert_allclose(c.eta2, expected, atol=1e-13, rtol=0.)
            b = .35**2 - i*i
            actual = np.array(d['current_target_rate_a_s']) - d['current_reference_rate_a_s']
            np.testing.assert_allclose(actual + cfg.current_gain*i + cfg.current_blf_gain*i/b,
                                       -b*p, atol=1e-13, rtol=0.)

    def test_directional_derivative(self):
        net = control_app.LoadRBF()
        net.weights[:] = np.arange(18).reshape(9, 2)*.002
        s, rate = np.array([.14, -.08]), np.array([-.1, .32])
        load, derivative, candidate, clipped = net.evaluate(s, rate, np.array([.1, -.04]), .05)
        self.assertFalse(clipped)
        def out(t):
            phi = np.exp(-.5*np.sum(((s+t*rate-net.centers)/net.widths)**2, axis=1))
            return (net.weights + t*(candidate-net.weights)/.05).T @ phi
        np.testing.assert_allclose(load, out(0))
        np.testing.assert_allclose(derivative, (out(1e-6)-out(-1e-6))/2e-6, atol=1e-9)

    def test_discrete_ball_near_boundary(self):
        net = control_app.LoadRBF()
        q = .599/(.6**2-.599**2)
        for sign in (1., -1.)*20:
            _, _, weights, clipped = net.evaluate(np.zeros(2), np.zeros(2),
                                                  sign*q*np.array([1., .13345]), .05)
            self.assertTrue(clipped)
            self.assertTrue(np.all(np.linalg.norm(weights, axis=0) <= net.radius+net.eps+1e-12))
            net.weights = weights
            projected = net.project(weights.copy())
            self.assertTrue(np.all(np.sum(projected*weights, axis=0) < 1e-10))

    def test_fault_and_reset(self):
        c = ThreeStageController()
        args = (np.zeros(3), np.zeros(2), np.zeros(4), np.array([0.,0.,0.,.05,0.]), [], 12.)
        c.step(*args)
        before = c.rbf.weights.copy()
        self.assertTrue(before.any())
        args[2][:] = .55
        with self.assertRaisesRegex(ControlFault, 'current_BLF_boundary'):
            c.step(*args)
        np.testing.assert_array_equal(before, c.rbf.weights)
        c.reset(np.zeros(2), np.zeros(2))
        self.assertFalse(c.rbf.weights.any())

    def test_five_modes_and_body_gradient(self):
        for mode in range(5):
            pair = [ThreeStageController(ControllerConfig(controller_mode=mode)) for _ in range(2)]
            for k in range(10):
                results = []
                for sign, c in zip((1,-1), pair):
                    ref = np.array([0.,0.,0.,.12 if k else 0.,sign*.16 if k>3 else 0.])
                    u, d = c.step(np.zeros(3), np.zeros(2), np.zeros(4),ref,[],12.)
                    results.append(u)
                    if k == 0:
                        np.testing.assert_array_equal(u, [0.,0.])
                    if k == 1 and mode < 4:
                        z = np.asarray(d['wheel_error'])
                        q = z/(.36 if mode==3 else .36-z*z)
                        np.testing.assert_allclose(c.rbf.weights[4], -.05*c.rbf.gamma*(c.A.T@q), atol=1e-14)
                    if mode == 4:
                        self.assertFalse(c.rbf.weights.any())
                np.testing.assert_array_equal(results[0], results[1][::-1])


if __name__ == "__main__":
    unittest.main(verbosity=2)
