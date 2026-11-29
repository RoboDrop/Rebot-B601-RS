import gc
import json
import os
import shutil
import tempfile
import subprocess
import sys
import unittest
from unittest.mock import Mock, patch

from rebot_planner.control_timing import ControlTiming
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
