"""Offline regression. No node initializer, ROS master, device or wall-clock sleeps."""
import json
import threading
from collections import deque
from types import SimpleNamespace as NS
from unittest.mock import Mock, patch

import numpy as np
import control_app as m


def frame(seq, received_s):
    values = [0.] * 27
    values[19] = 12.
    counters = [0] * 19
    counters[0] = counters[14] = seq
    counters[1] = seq * 50 & 0xffffffff
    return m.Telemetry(tuple(values), tuple(counters), received_s)


class Rig:
    def __init__(self):
        self.now = 1.0
        self.events, self.writes, self.traces = [], [], []
        self.short = False
        self.n = n = object.__new__(m.RosControllerNode)
        n.lock, n.write_lock, n.port_lock = threading.RLock(), threading.Lock(), threading.Lock()
        n.done, n.new_frame, n.new_command = threading.Event(), threading.Event(), threading.Event()
        n.new_command.wait = self.advance
        n.hardware_output = True  # Only the in-memory write below can be reached.
        n.port = NS(write=self.write, is_open=True, close=Mock())
        n.serial_write_pub = NS(publish=lambda msg: self.traces.append(json.loads(msg.data)))
        n.serial_write_count = n.serial_write_errors = n.serial_write_consecutive_errors = 0
        n.serial_write_max_ms = 0.
        n.telemetry_backlog_warnings = n.encoder_duplicate_warnings = 0
        n.last_aa57_write_s = None
        n.link_health, n.pending_frames = {}, deque()
        self.e = n.engine = m.ControlEngine(m.ThreeStageController(
            m.CURRENT_COEFFICIENTS, m.WHEEL_COEFFICIENTS, m.ControllerConfig()))
        self.e.tx_event = n.new_command
        self.e.origin = np.zeros(3)
        self.e.latest = frame(0, self.now)
        self.e.zero.valid = True
        assert self.e.start(self.now)[0]

    def offer(self, seq, value, age=0, rx_age=None):
        with self.n.lock:
            rx = self.now - (age if rx_age is None else rx_age) / 1000
            self.e.latest = frame(seq, rx)
            self.e.last_output_s = self.now - age / 1000
            self.e.pwm = np.full(2, float(value))
            assert self.n._offer_pwm_locked(self.e.run_generation, self.e.latest, self.e.last_output_s)
            self.n.new_command.set()

    def at(self, ms, callback):
        self.events.append((1 + ms / 1000, callback))

    def advance(self, timeout):
        assert not self.n.lock._is_owned() and not self.n.write_lock.locked()
        assert self.now < 1.5 and timeout > 0
        end = self.now + timeout
        if self.events and self.events[0][0] <= end:
            when, fn = self.events.pop(0)
            self.now = max(when, self.now)
            fn()
            assert self.n.new_command.is_set() or self.n.done.is_set()
        else:
            self.now = end

    def write(self, data):
        assert self.n.write_lock.locked() and not self.n.lock._is_owned()
        assert data[:1] == b'\xaa'
        self.writes.append((self.now, data[1], data))
        self.now += .001  # completion is distinct from start
        return len(data) - int(self.short)

    def run(self, until, kinds):
        self.at(until, self.n.done.set)
        clock = NS(monotonic=lambda: self.now, monotonic_ns=lambda: int(self.now * 1e9))
        with patch.object(m, 'time', clock):
            self.n.transmitter()
        assert [r[1] for r in self.writes] == kinds, self.writes
        assert len(self.traces) == len(kinds)
        last_end = None
        for (ts, kind, data), trace in zip(self.writes, self.traces):
            assert {'pwm_slot_coalesced_count', 'aa57_interval_ms', 'throttle_wait_ms'} <= trace.keys()
            if kind == 0x57:
                if last_end is not None:
                    assert ts - last_end >= .010 - 1e-12
                    assert abs(trace['aa57_interval_ms'] - 1000 * (ts - last_end)) < 1e-8
                last_end = ts + .001
            if kind == 0x58:
                assert data == m.pack_pwm(np.zeros(4), stop=True)


PWM, STOP, CAL = 0x57, 0x58, 0x59


def checks():
    r = Rig()
    r.offer(0xfffffffe, 0)
    r.at(2, lambda: r.offer(0xffffffff, 11))
    r.at(3, lambda: r.offer(0, 22))
    r.at(4, lambda: r.offer(1, 33))
    def older():
        for seq in (0, 1, 0xffffffff):
            assert not r.e.offer_pwm(r.e.run_generation, frame(seq, r.now), r.now)
        r.n.new_command.set()
    r.at(5, older)
    r.at(13, older)
    r.run(25, [PWM, PWM])
    assert r.writes[-1][2] == m.pack_pwm(np.full(4, 33))
    assert r.traces[-1]['pwm_slot_coalesced_count'] == 2
    assert 8.999 < r.traces[-1]['throttle_wait_ms'] < 9.001
    print('a PASS: burst 11/22/33 -> 33, 2 coalesced, gap %.3f ms' % r.traces[-1]['aa57_interval_ms'])

    r = Rig()
    r.offer(1, 15)
    r.at(53, lambda: r.offer(2, 30))
    r.run(75, [PWM, PWM, PWM])
    assert abs(r.traces[1]['aa57_interval_ms'] - 50) < 1e-8
    assert r.writes[0][2] == r.writes[1][2] != r.writes[2][2]
    print('b PASS: keepalive %.3f ms, next %.3f ms' % tuple(t['aa57_interval_ms'] for t in r.traces[1:]))

    for age in (49, 50, 51):
        r = Rig()
        r.offer(1, 15, age)
        r.run(5, [PWM if age <= 50 else STOP])
        assert r.e.fault == ('' if age <= 50 else 'host_PWM_queue_stale')
    r = Rig()
    r.offer(1, 15, 49)
    r.n.last_aa57_write_s = r.now - .006
    r.run(8, [STOP])
    assert r.e.fault == 'host_PWM_queue_stale'
    print('c PASS: 49/50 ms accepted, 51 ms and stale during throttle -> host_PWM_queue_stale')

    for action in ('stop', 'fail', 'recalibrate', 'shutdown'):
        r = Rig()
        r.n.threads, r.n.timer = [], Mock()
        r.offer(1, 11)
        r.at(2, lambda: r.offer(2, 22))
        callbacks = dict(stop=lambda: r.n.stop(None), fail=lambda: r.e.fail('forced'),
                         recalibrate=lambda: r.e.begin_recalibration(r.now, 1), shutdown=r.n.shutdown)
        r.at(4, callbacks[action])
        if action == 'shutdown':
            with patch.object(m, 'time', NS(monotonic=lambda: r.now)):
                r.n.transmitter()
            assert [row[1] for row in r.writes] == [PWM, STOP, STOP]
        else:
            r.run(15, [PWM, STOP])
        assert r.writes[1][0] == 1.004 and r.e.pending_command is None
    print('d PASS: STOP/FAULT/recalibration/shutdown preempt at 4 ms, 0 ms extra wait')

    r = Rig()
    r.offer(1, 15)
    gen = r.e.run_generation
    r.e.stop()
    assert r.e.start(r.now)[0]
    assert r.e.run_generation == gen + 2
    assert not r.e.offer_pwm(gen, frame(100, r.now), r.now)
    r.offer(2, 23)
    r.run(8, [STOP, PWM])
    assert r.writes[-1][2] == m.pack_pwm(np.full(4, 23))
    gen = r.e.run_generation
    r.e.fail('forced')
    r.e.reset_fault()
    r.e.begin_recalibration(r.now, 1)
    r.e.finish_recalibration({'f4_tick_ms': 500})
    assert r.e.run_generation == gen + 4
    print('e PASS: all six transitions invalidate prior generations; brake survives restart')

    r = Rig()
    for i in range(1, 5):
        r.n._accept_latest_frame([frame(i, r.now)])
        assert [f.sequence for f in r.n.pending_frames] == list(range(1, i + 1))
        assert r.e.fault == ('' if i <= 3 else 'host_telemetry_backlog')
    assert r.n.telemetry_backlog_warnings == 2
    r = Rig()
    r.n._accept_latest_frame([frame(i, r.now) for i in range(9)])
    assert r.e.fault == 'host_telemetry_queue_overflow'
    print('f PASS: FIFO preserved, 2/3 warn, 4 backlog fault, 9 overflow fault')

    hard = ('encoder_received_gaps', 'encoder_source_resets', 'encoder_queue_dropped',
            'encoder_bad_frames', 'telemetry_tx_errors', 'pwm_queue_overflow',
            'f1_uart_errors', 'pwm_ack_timeout_count')
    for key in hard:
        r = Rig()
        first = dict.fromkeys(hard + ('encoder_received_duplicates',), 0)
        r.n._receive_link_health(first)
        second = dict(first, encoder_received_duplicates=1)
        r.n._receive_link_health(second)
        assert r.n.encoder_duplicate_warnings == 1 and r.e.state == 'RUNNING'
        r.n._receive_link_health(dict(second, **{key: 1}))
        assert r.e.fault == 'link_error_counter_changed'
    print('g PASS: duplicate warning, 8/8 other counters still fault including pwm_queue_overflow')

    r = Rig()
    r.offer(1, 23, rx_age=121)
    r.run(5, [STOP])
    assert r.e.fault == 'host_feedback_or_control_timeout'
    r = Rig()
    r.short = True
    r.offer(1, 11)
    r.run(5, [PWM])
    assert r.n.last_aa57_write_s is None and 'short write' in r.e.fault
    r = Rig()
    r.e.begin_recalibration(.80, 1)
    session = r.e.recalibration
    session.stationary_status, session.stop_writes = True, 2
    r.n.last_aa57_write_s = r.now - .002
    r.run(60, [STOP, CAL, PWM])
    assert r.writes[1][0] < 1.01 and r.writes[2][2] == m.pack_pwm(np.zeros(4))
    print('extra PASS: telemetry timeout, short write, AA59 bypass, calibration zero')
    r = Rig()
    r.offer(1, 11)
    r.at(2, lambda: r.offer(2, 22))
    def reconnect():
        with r.n.port_lock:
            r.n.port = NS(write=r.write, is_open=True, close=Mock())
        r.n.new_command.set()
    r.at(4, reconnect)
    r.run(15, [PWM, STOP])
    assert r.e.fault.startswith('serial_disconnected') and r.e.pending_command is None
    print('extra PASS: port replacement during throttle -> brake, no PWM replay')


if __name__ == '__main__':
    if not __debug__:
        raise RuntimeError('Assertions must be enabled')
    ros = Mock()
    ros.is_shutdown.return_value = False
    ros.Time.now.return_value.to_sec.return_value = 0.
    with patch.multiple(m, create=True, rospy=ros, String=NS, TriggerResponse=Mock(),
                        serial=NS(SerialException=OSError)):
        checks()
