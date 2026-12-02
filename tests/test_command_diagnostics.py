import ctypes
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import tempfile
import unittest

import numpy as np

from tests.command_codec import encode_command, decode_command, limits
from rebot_planner.hardware import Hardware, wait_control_deadline, next_control_tick
from rebot_planner.model import ROOT
from rebot_planner.planning import plan_sequence, sample_plan_state
from rebot_planner.trace import MotionTrace
from tests.test_cartesian_motion import CurvedJointModel
from tests.test_hardware import FakeController


class DeadlineTests(unittest.TestCase):
    def test_cancellation_and_coalesced_waits(self):
        class Event:
            now = 0
            stopped = False
            waits = []
            def is_set(self): return self.stopped
            def wait(self, seconds):
                self.waits.append(seconds)
                self.now += seconds + min(.004, seconds * .2)
        e = Event()
        wait_control_deadline(e, .02, lambda: e.now, sleep=e.wait)
        self.assertGreaterEqual(e.now, .02)
        self.assertLess(e.now, .0202)
        self.assertLessEqual(max(e.waits[1:]), .001)
        e.stopped = True
        count = len(e.waits)
        wait_control_deadline(e, 99, lambda: e.now, sleep=e.wait)
        self.assertEqual(len(e.waits), count)
        self.assertEqual(next_control_tick(0, .061, .02), .08)
        with self.assertRaisesRegex(RuntimeError, 'overrun'):
            next_control_tick(0, .151, .02)


class CommandPathTests(unittest.TestCase):

    def test_snapshot_values_share_sequence_and_age_uses_common_time(self):
        hw = Hardware()
        hw.config = json.loads((ROOT/'config/hardware.rebot.json').read_text())
        # This is an inert feedback fixture, independent of whether the live
        # unit is temporarily disarmed for reference maintenance.
        hw.config['calibration_verified'] = True
        hw.controller = FakeController('inert')
        hw.motors = [hw.controller.add_robstride_motor(j+1, 253, 'inert') for j in range(7)]
        for m in hw.motors:
            m.reporting = True
            original = m.get_state_snapshot
            def snapshot(original=original):
                s = original(); s.feedback_sequence = 42; s.state.vel = .123
                return s
            m.get_state_snapshot = snapshot
        hw._feedback(check_limits=False)
        np.testing.assert_allclose(hw.actual_velocity[:6], .123)
        self.assertTrue(all(age >= 0 for age in hw.feedback_ages))
        for age, at, uncertainty in zip(hw.feedback_ages, hw.feedback_received_at, hw.feedback_timestamp_uncertainty):
            self.assertAlmostEqual(age, hw.feedback_sample_at - at + uncertainty)

    def test_trace_contains_curve_and_stays_bounded(self):
        plan = {'id': 'test', 'duration': 1., 'interpolation': 'septic-spline',
                'pieces': [{'start': 0, 'end': 1}], 'segments': [{'method': 'Linear XY'}]}
        trace = MotionTrace(plan, 50, capacity=2)
        for n in range(4): trace.append({'wall_time': n/50, 'phase': 'ramp'})
        trace.append({'wall_time': 99, 'phase': 'settling'})
        snap = trace.snapshot()
        self.assertEqual(snap['schema'], 2)
        self.assertEqual(snap['plan'], plan)
        self.assertEqual(snap['summary']['samples'], 2)
        self.assertEqual(snap['summary']['dropped_samples'], 2)

    def test_trace_storage_preserves_nested_rows_without_retaining_gc_graphs(self):
        import gc
        from unittest.mock import patch
        row = {'wall_time': .1, 'phase': 'ramp', 'motor_commands': [(1., 2., 3., 4., 0.)]*7,
               'feedback_sequence': [2**54 + 1, 2, 3, 4, 5, 6, None],
               'control_stages': [('cycle_done', .1, .2)]}
        trace = MotionTrace({'duration': 1}, 50)
        with patch('rebot_planner.trace.monotonic', return_value=10.125), \
             patch('rebot_planner.trace.thread_time', return_value=.22):
            trace.append(row, timing_origin=10)
        self.assertFalse(gc.is_tracked(trace.columns["motor_commands"]))
        first = trace.snapshot()['samples'][0]
        np.testing.assert_array_equal(first['motor_commands'], row['motor_commands'])
        self.assertEqual(first['control_stages'], row['control_stages'] + [('trace_done', .125, .22)])
        row['feedback_sequence'][0] = 99
        first['feedback_sequence'][1] = 99
        self.assertEqual(trace.snapshot()['samples'][0]['feedback_sequence'], [2**54 + 1, 2, 3, 4, 5, 6, None])

    def test_trace_summary_exposes_interruption_even_without_a_motion_sample(self):
        trace = MotionTrace({'duration': 1}, 50)
        trace.metadata['control_overruns'] = {'count': 1,
            'first': {'command_age_s': [.244, .243, None]}}
        summary = trace.snapshot()['summary']
        self.assertEqual(summary['motion_samples'], 0)
        self.assertEqual(summary['control_overruns'], 1)
        self.assertEqual(summary['max_interruption_command_age_ms'], 244.)
        trace.metadata['control_overruns']['max_command_age_s'] = .3
        self.assertEqual(trace.snapshot()['summary']['max_interruption_command_age_ms'], 300.)

    def test_settling_window_covers_five_seconds_for_initial_and_held_runs(self):
        for alignment, legacy in ((0., False), (1.4, False), (1., True)):
            trace = MotionTrace({'duration': 2.}, 50)
            if legacy:
                trace.append({'wall_time': .1, 'phase': 'ramp'})
            elif alignment:
                trace.metadata['startup_alignment'] = {'duration': alignment}
            end = 2. + alignment + 5.
            for t in (end - .02, end, end + .02):
                trace.append({'wall_time': t, 'phase': 'settling'})
            rows = [r for r in trace.snapshot()['samples'] if r['phase'] == 'settling']
            self.assertEqual([r['wall_time'] for r in rows], [end - .02, end])


@unittest.skipUnless(sys.platform == 'darwin' and shutil.which('clang'), 'native PCBUSB sink requires macOS/clang')
class NativeEncodingTests(unittest.TestCase):
    def test_native_endpoint_codes_stay_inside_limits_after_zero_and_sign_changes(self):
        from rebot_planner.model import LOWER, UPPER
        hw = Hardware()
        hw.config = json.loads((ROOT/'config/hardware.rebot.json').read_text())
        requests=[];expected=[]
        for signs in ([1]*7, [-1,1,-1,1,-1,1,-1]):
            hw.config['model_sign'] = signs
            for q in (LOWER, UPPER, (LOWER+UPPER)/2):
                commands=hw.position_commands(q,np.zeros(7))
                for j,c in enumerate(commands):
                    requests.append([j,c]);expected.append(encode_command(j,c))
                decoded=np.array([decode_command(j,encode_command(j,c))[0] for j,c in enumerate(commands)])
                model=hw.to_model(decoded,check_limits=False)
                self.assertTrue(np.all(model>=LOWER))
                self.assertTrue(np.all(model<=UPPER))
                self.assertLess(np.max(abs(model[:6]-q[:6])),.0006)
        with tempfile.TemporaryDirectory() as directory:
            subprocess.run(['clang','-dynamiclib',str(ROOT/'tests/pcbusb_capture.c'),'-o',str(Path(directory)/'libPCBUSB.dylib')],check=True,capture_output=True)
            env=dict(os.environ,DYLD_LIBRARY_PATH=directory,DYLD_FALLBACK_LIBRARY_PATH=directory)
            capture=subprocess.run([sys.executable,str(ROOT/'tests/native_command_capture.py')],
                input=''.join(json.dumps(r)+'\n' for r in requests),text=True,capture_output=True,env=env,check=True,timeout=30)
        frames=[json.loads(line) for line in capture.stdout.splitlines()]
        self.assertEqual(len(frames),len(expected))
        for actual,predicted in zip(frames,expected):
            self.assertEqual(actual['data_hex'],predicted['data_hex'])
            self.assertEqual(actual['arbitration_id'],predicted['arbitration_id'])

    def test_actual_sampler_conversion_and_installed_native_encoder(self):
        model = CurvedJointModel()
        start = [.02, .2, .3, -.02, .1, .1, .025]
        plan = json.loads(json.dumps(plan_sequence({'start': start, 'speed': 18.15, 'ramp': .25,
            'steps': [{'kind': 'move', 'q': [.04, .21, .31, -.04, .1, .1, .025]},
                      {'kind': 'delta_xyz', 'delta_xyz': [.08, .01, 0]},
                      {'kind': 'delta_xyz', 'delta_xyz': [-.08, -.01, 0]},
                      {'kind': 'wait', 'seconds': .2},
                      {'kind': 'gripper', 'opening': .03},
                      {'kind': 'move', 'q': start}]}, model)))
        hw = Hardware()
        hw.config = json.loads((ROOT/'config/hardware.rebot.json').read_text())
        hw.config['model_sign'] = [-1, 1, -1, 1, 1, -1, -1]
        hw.config['model_offset'] = [.1, -.05, .2, 0, .1, 0, .037]
        rng = np.random.default_rng(17)
        times = np.arange(0, plan['duration'], .02) + rng.uniform(0, .0047, int(np.ceil(plan['duration']/.02)))
        times = np.r_[0, times, [p['end'] for p in plan['pieces']], plan['duration']+.2]
        requests, expected = [], []
        for t in times:
            q, v = sample_plan_state(plan, t)
            for j, command in enumerate(hw.position_commands(q, v)):
                requests.append([j, command]); expected.append(encode_command(j, command))
        # Saturation and float32 boundaries are checked separately from a valid run.
        for j in (0, 3):
            for command in ([0, 0, 0, 0, 0], [99, -99, 9999, 999, 99], [-.1, -.2, 50, 3, -.5]):
                requests.append([j, command]); expected.append(encode_command(j, command))
        with tempfile.TemporaryDirectory() as directory:
            library = str(Path(directory)/'libPCBUSB.dylib')
            subprocess.run(['clang', '-dynamiclib', str(ROOT/'tests/pcbusb_capture.c'), '-o', library], check=True, capture_output=True)
            env = dict(os.environ, DYLD_LIBRARY_PATH=directory, DYLD_FALLBACK_LIBRARY_PATH=directory)
            captured = subprocess.run([sys.executable, str(ROOT/'tests/native_command_capture.py')],
                input=''.join(json.dumps(r)+'\n' for r in requests), text=True, capture_output=True,
                env=env, cwd=ROOT, timeout=30, check=True)
        frames = [json.loads(line) for line in captured.stdout.splitlines()]
        self.assertEqual(len(frames), len(expected))
        for frame, prediction in zip(frames, expected):
            self.assertEqual(frame['data_hex'], prediction['data_hex'])
            self.assertEqual(frame['arbitration_id'], prediction['arbitration_id'])
            self.assertEqual(frame['dlc'], 8);self.assertTrue(frame['extended'])
        # Check command units and geometric error after the REAL native serializer.
        for n, t in enumerate(times):
            q, v = sample_plan_state(plan, t)
            actual = np.array([decode_command(j, frames[n*7+j]) for j in range(7)])
            decoded_q = hw.to_model(actual[:, 0], check_limits=False)
            decoded_v = actual[:, 1] * hw.config['model_sign']; decoded_v[6] *= hw.config['gripper_m_per_rad']
            self.assertLess(np.max(np.abs(decoded_q-q)), .0006)
            self.assertLess(np.max(np.abs(decoded_v-v)), .0024)
            for j in range(7): self.assertFalse(any(expected[n*7+j]['saturated']))
            self.assertLess(np.linalg.norm(np.array(model.tcp(decoded_q))-model.tcp(q)), .001)


if __name__ == '__main__': unittest.main()
