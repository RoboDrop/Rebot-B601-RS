import gc
import json
import os
import shutil
import tempfile
import subprocess
import sys
import unittest
from unittest.mock import Mock, patch

from rebot_planner.control_timing import ControlTiming, _DarwinActivity
from rebot_planner.model import ROOT
from tests import test_gravity_support as gravity


class ControlTimingTests(unittest.TestCase):
    def test_native_setup_is_lazy_and_failure_releases_partial_resources(self):
        native = Mock()
        native.start.side_effect = RuntimeError('activity unavailable')
        with patch('rebot_planner.control_timing._DarwinActivity', return_value=native) as factory:
            timing = ControlTiming()
            factory.assert_not_called()
            with patch('rebot_planner.control_timing.sys.platform', 'darwin'):
                with self.assertRaisesRegex(RuntimeError, 'activity unavailable'):
                    timing.start()
            native.close.assert_called_once()
            self.assertNotIn(timing._gc_event, gc.callbacks)
            self.assertFalse(timing.active)

    def test_switch_interval_is_lowered_for_the_session_and_restored(self):
        before = sys.getswitchinterval()
        try:
            sys.setswitchinterval(0.005)
            timing = ControlTiming()
            with patch('rebot_planner.control_timing.sys.platform', 'linux'):
                timing.start()
            try:
                self.assertLessEqual(sys.getswitchinterval(), 0.0006)
                self.assertAlmostEqual(timing.metadata['previous_gil_switch_interval_s'], 0.005)
            finally:
                timing.close()
            self.assertAlmostEqual(sys.getswitchinterval(), 0.005)
            timing.close()
            self.assertAlmostEqual(sys.getswitchinterval(), 0.005)
        finally:
            sys.setswitchinterval(before)

    def test_switch_interval_is_never_raised_and_a_later_change_is_kept(self):
        before = sys.getswitchinterval()
        try:
            sys.setswitchinterval(0.0002)
            timing = ControlTiming()
            with patch('rebot_planner.control_timing.sys.platform', 'linux'):
                timing.start()
            self.assertAlmostEqual(sys.getswitchinterval(), 0.0002)
            timing.close()
            self.assertAlmostEqual(sys.getswitchinterval(), 0.0002)
            sys.setswitchinterval(0.005)
            timing = ControlTiming()
            with patch('rebot_planner.control_timing.sys.platform', 'linux'):
                timing.start()
            sys.setswitchinterval(0.001)  # someone else changed it meanwhile
            timing.close()
            self.assertAlmostEqual(sys.getswitchinterval(), 0.001)
        finally:
            sys.setswitchinterval(before)

    def test_failed_start_restores_the_switch_interval(self):
        before = sys.getswitchinterval()
        native = Mock()
        native.start.side_effect = RuntimeError('activity unavailable')
        try:
            sys.setswitchinterval(0.005)
            with patch('rebot_planner.control_timing._DarwinActivity', return_value=native), \
                    patch('rebot_planner.control_timing.sys.platform', 'darwin'):
                with self.assertRaises(RuntimeError):
                    ControlTiming().start()
            self.assertAlmostEqual(sys.getswitchinterval(), 0.005)
        finally:
            sys.setswitchinterval(before)

    def test_gc_evidence_is_bounded_and_cleanup_keeps_existing_callbacks(self):
        observer = lambda phase, info: None
        gc.callbacks.append(observer)
        timing = ControlTiming()
        before = gc.isenabled(), gc.get_threshold()
        try:
            with patch('rebot_planner.control_timing.sys.platform', 'linux'):
                timing.start()
            # Inject deterministic GC events without real collections racing
            # the mock clock while unittest allocates patch objects.
            gc.callbacks.remove(timing._gc_event)
            for i in range(20):
                with patch('rebot_planner.control_timing.monotonic', side_effect=[100.+i, 100.25+i]):
                    timing._gc_event('start', {'generation': 2})
                    timing._gc_event('stop', {'generation': 2})
            evidence = timing.pause_evidence(100.)
            self.assertEqual(len(evidence['gc_pauses']), 16)
            self.assertEqual(evidence['gc_pauses'][-1]['start'], 19.)
            self.assertEqual(evidence['gc_pauses'][-1]['end'], 19.25)
            self.assertEqual(evidence['gc_pauses'][-1]['generation'], 2)
            self.assertGreater(evidence['process_cpu_s'], 0)
            gc.callbacks.append(timing._gc_event)
            timing.close()
            timing.close()
            self.assertNotIn(timing._gc_event, gc.callbacks)
            self.assertIn(observer, gc.callbacks)
            self.assertEqual((gc.isenabled(), gc.get_threshold()), before)
        finally:
            timing.close()
            gc.callbacks.remove(observer)

    def test_deadline_wait_evidence_distinguishes_requested_wait_from_late_return(self):
        timing = ControlTiming()
        timing.begin_wait(100.02, lambda: 100.003)
        timing.end_wait(lambda: 100.263)
        wait = timing.pause_evidence(100.)['deadline_wait']
        self.assertAlmostEqual(wait['deadline'], .02)
        self.assertAlmostEqual(wait['started'], .003)
        self.assertAlmostEqual(wait['returned'], .263)
        self.assertGreaterEqual(wait['cpu_returned'], wait['cpu_started'])
        self.assertGreaterEqual(wait['process_cpu_returned'], wait['process_cpu_started'])

    def test_wait_records_longest_sleep_without_mutating_exported_evidence(self):
        timing = ControlTiming()
        timing.native = Mock()
        timing.active = True
        timing.begin_wait(100.02, lambda: 100.)
        with patch('rebot_planner.control_timing.monotonic', side_effect=[100., 100.24, 100.24, 100.241]):
            timing.sleep(.001)
            first = timing.pause_evidence(100.)
            timing.sleep(.001)
        evidence = timing.pause_evidence(100.)['deadline_wait']
        self.assertEqual(evidence['sleep_count'], 2)
        self.assertEqual(first['deadline_wait']['sleep_count'], 1)
        self.assertAlmostEqual(evidence['longest_sleep']['elapsed_s'], .24)
        self.assertEqual(evidence['longest_sleep']['requested_s'], .001)
        self.assertEqual(evidence['longest_sleep']['started'], 0.)
        self.assertAlmostEqual(evidence['longest_sleep']['returned'], .24)
        self.assertEqual(timing.last_wait['longest_sleep']['started'], 100.)

    def test_native_wait_converts_ticks_and_handles_interrupt_and_failure(self):
        native = _DarwinActivity()
        native.system = Mock()
        native.ticks_per_second = 24_000_000
        native.system.mach_absolute_time.return_value = 100_000
        for result in (0, 14):
            native.system.mach_wait_until.return_value = result
            native.sleep(.001)
            native.system.mach_wait_until.assert_called_with(124_000)
        native.system.mach_wait_until.return_value = 5
        with self.assertRaisesRegex(RuntimeError, 'monotonic wait failed'):
            native.sleep(.001)

    @unittest.skipUnless(sys.platform == 'darwin', 'macOS native deadline wait')
    def test_powered_wait_uses_native_backend_at_both_rates_and_release_interrupts(self):
        code = '''
import json, threading, time
from unittest.mock import patch
from rebot_planner.control_timing import ControlTiming
from rebot_planner.hardware import Hardware
results = []
def check():
    hw = Hardware()
    timing = hw.control_timing = ControlTiming()
    timing.start()
    try:
        assert timing.metadata['wait_backend'] == 'mach_wait_until'
        # The actual powered-worker entry point must bypass Python sleep.
        with patch('rebot_planner.hardware.time.sleep', side_effect=AssertionError('Python sleep used')), patch('rebot_planner.control_timing.sleep', side_effect=AssertionError('fallback sleep used')):
            for hz in (50, 100):
                deadline = time.monotonic()
                for _ in range(10):
                    deadline += 1/hz
                    hw._wait_control_tick(deadline)
                    assert time.monotonic() >= deadline
                results.append(timing.pause_evidence(0)['deadline_wait'])
        setter = threading.Timer(.005, hw.abort.set)
        setter.start()
        began = time.monotonic()
        hw._wait_control_tick(began + 1)
        assert time.monotonic() - began < .1
        setter.join()
    finally:
        timing.close()
    results.append('released and closed')
worker = threading.Thread(target=check)
worker.start(); worker.join(5)
assert not worker.is_alive() and len(results) == 3
print(json.dumps(results[:2]))
'''
        result = subprocess.run([sys.executable, '-c', code], cwd=ROOT,
                                capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        for evidence in json.loads(result.stdout):
            self.assertGreater(evidence['sleep_count'], 0)
            self.assertLessEqual(evidence['longest_sleep']['requested_s'], .001)
            self.assertLess(evidence['returned'] - evidence['deadline'], .15)

    @unittest.skipUnless(sys.platform == 'darwin', 'macOS native scheduling lifecycle')
    def test_real_native_activity_and_qos_lifecycle_in_isolated_process(self):
        code = '''
import gc, json, threading
from rebot_planner.control_timing import ControlTiming
results = []
def check():
    for _ in range(3):
        timing = ControlTiming()
        try:
            metadata = dict(timing.start())
            assert timing.native.system.qos_class_self() == 0x21
            assert timing.native.token
            assert timing._gc_event in gc.callbacks
            previous = timing.native.previous_qos
        finally:
            timing.close()
        assert not timing.native.token
        assert timing.native.system.qos_class_self() == (previous or 0x15)
        assert timing._gc_event not in gc.callbacks
        assert not timing.active
        results.append(metadata)
worker = threading.Thread(target=check)
worker.start(); worker.join()
assert len(results) == 3
print(json.dumps(results))
'''
        result = subprocess.run([sys.executable, '-c', code], cwd=ROOT,
                                capture_output=True, text=True, timeout=10)
        self.assertEqual(result.returncode, 0, result.stderr)
        self.assertEqual(len(json.loads(result.stdout)), 3)


    @unittest.skipUnless(sys.platform == 'darwin' and shutil.which('clang'), 'macOS clock interposition fixture')
    def test_real_event_wall_clock_stall_is_reproduced_and_control_wait_avoids_it(self):
        # Inject only into a disposable subprocess. Never set the host clock,
        # load any CAN controller, or alter the active application's environment.
        with tempfile.TemporaryDirectory() as folder:
            from pathlib import Path
            library = Path(folder) / 'clock_skew.dylib'
            built = subprocess.run(['clang', '-dynamiclib', '-O2', '-o', str(library),
                                    str(ROOT / 'tests/native_clock_skew.c')], capture_output=True, text=True)
            self.assertEqual(built.returncode, 0, built.stderr)
            code = r'''import ctypes,json,threading,time
from rebot_planner.hardware import wait_control_deadline
from rebot_planner.control_timing import ControlTiming
import os
shim=ctypes.CDLL(os.environ['DYLD_INSERT_LIBRARIES'])
shim.offline_arm_clock_offset.argtypes=[ctypes.c_int]
results=[]
def exercise():
    activity=ControlTiming();activity.start()
    try:
        for legacy in (True,False,True,False):
            event=threading.Event();began=time.monotonic()
            shim.offline_arm_clock_offset(250000)
            if legacy: event.wait(.014)
            else: wait_control_deadline(event,began+.02)
            elapsed=time.monotonic()-began
            intercepted=shim.offline_clock_calls()
            shim.offline_arm_clock_offset(0)
            results.append({'legacy':legacy,'elapsed':elapsed,'intercepted':intercepted})
        event=threading.Event()
        setter=threading.Thread(target=lambda:(time.sleep(.005),event.set()))
        setter.start();began=time.monotonic()
        wait_control_deadline(event,began+1)
        results.append({'cancel_seconds':time.monotonic()-began})
        setter.join()
    finally:activity.close()
thread=threading.Thread(target=exercise);thread.start();thread.join(5)
assert not thread.is_alive()
print(json.dumps(results))
'''
            env = {**os.environ, 'DYLD_INSERT_LIBRARIES': str(library)}
            result = subprocess.run([sys.executable, '-c', code], cwd=ROOT,
                                    env=env, capture_output=True, text=True, timeout=10)
            self.assertEqual(result.returncode, 0, result.stderr)
            evidence = json.loads(result.stdout)
            for row in evidence[:-1]:
                if row['legacy']:
                    self.assertEqual(row['intercepted'], 1)
                    self.assertGreater(row['elapsed'], .2)
                else:
                    self.assertEqual(row['intercepted'], 0)
                    self.assertLess(row['elapsed'], .15)
            self.assertLess(evidence[-1]['cancel_seconds'], .1)


class ControlTimingStartupTests(unittest.TestCase):
    setUp = gravity.GravitySupportTests.setUp
    make = gravity.GravitySupportTests.make

    def test_scheduling_setup_failure_never_enables_motors(self):
        hw = self.make()
        self.assertIsNone(hw.control_timing)
        with patch('rebot_planner.hardware.CollisionMonitor', gravity.GravityMonitor), \
             patch('rebot_planner.hardware.ControlTiming.start', side_effect=RuntimeError('timing setup failed')):
            hw.teach([])
            hw.worker.join(3)
        self.assertFalse(hw.worker.is_alive())
        self.assertEqual(hw.phase, 'fault')
        self.assertIn('timing setup failed', hw.error)
        self.assertFalse(any(call[0] == 'enable' for call in hw.controller.calls))
        self.assertFalse(hw.control_timing.active)


if __name__ == '__main__':
    unittest.main()
