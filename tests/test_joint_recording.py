import json
import tempfile
import time
import unittest
from pathlib import Path
from unittest.mock import patch

from rebot_planner.hardware import Hardware
from rebot_planner.joint_recording import JointRecording
from rebot_planner.model import ROOT
from rebot_planner.server import Application
from test_hardware import FakeController


class PassiveRecordingTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.config = json.loads((ROOT/'config/hardware.example.json').read_text())
        self.config.update(calibration_verified=False, profile_verified=False)
        path = Path(self.temp.name)/'config.json'
        path.write_text(json.dumps(self.config))
        self.hw = Hardware(path, False, FakeController)
        self.hw.survey_directory = Path(self.temp.name)/'records'
        self.hw.connect()
        # Any write or synchronous bus query during recording fails this test.
        self.guards = []
        for motor in self.hw.motors:
            for method in ('enable','disable','send_mit','ensure_mode','robstride_write_param_u32',
                           'robstride_set_active_report','robstride_get_param_f32',
                           'robstride_get_param_i8','robstride_get_param_u32'):
                guard=patch.object(motor,method,side_effect=AssertionError('Recorder must not call '+method))
                mock=guard.start()
                self.guards.append((guard,mock))

    def tearDown(self):
        self.hw.stop_recording()
        for guard,_ in self.guards: guard.stop()
        self.hw.shutdown()
        self.temp.cleanup()

    def wait(self, count):
        deadline=time.monotonic()+2
        while time.monotonic()<deadline:
            if self.hw.survey.count>=count: return
            if self.hw.phase=='fault': self.fail(self.hw.error)
            time.sleep(.01)
        self.fail('No samples recorded')

    def assert_read_only(self):
        for _,mock in self.guards: mock.assert_not_called()
        self.assertEqual(self.hw.controller.calls,[])

    def test_manual_extremes_keep_recording_without_motor_writes_or_heartbeat(self):
        self.hw.start_recording()
        self.wait(2)
        self.hw.motors[1].pos=-.5
        self.hw.motors[3].pos=2.8
        self.hw.last_heartbeat=0
        self.wait(5)
        self.hw.mark_recording(2,'minimum')
        self.hw.motors[1].pos=4.2
        self.wait(8)
        self.hw.mark_recording(2,'maximum')
        self.assertEqual(self.hw.phase,'recording')
        self.hw.stop_recording()
        summary=self.hw.survey_snapshot()
        self.assertEqual(summary['raw_min_rad'][1],-.5)
        self.assertEqual(summary['raw_max_rad'][1],4.2)
        self.assertEqual(len(summary['markers']),2)
        rows=[json.loads(line) for line in self.hw.survey.path.read_text().splitlines()]
        self.assertEqual(len([r for r in rows if r['type']=='sample']),summary['samples'])
        self.assertTrue(summary['finished'])
        self.assert_read_only()

    def test_stale_missing_and_faulted_telemetry_is_logged_and_recovers(self):
        self.hw.start_recording()
        self.wait(2)
        self.hw.controller.age=1
        self.hw.motors[1].pos=-10
        self.wait(5)
        self.assertNotEqual(self.hw.survey.minimum[1],-10)
        self.assertTrue(self.hw.recording_warning)
        with patch.object(self.hw.motors[0],'get_state',side_effect=RuntimeError('offline')):
            self.wait(8)
            self.assertEqual(self.hw.phase,'recording')
        self.hw.controller.age=0
        self.hw.controller.fault=8
        self.hw.controller.temperature=90
        self.hw.motors[1].pos=-.3
        self.wait(12)
        self.assertEqual(self.hw.phase,'recording')
        self.assertEqual(self.hw.survey.minimum[1],-.3)
        self.assertEqual(self.hw.survey.last['motor_faults'],[8]*7)
        self.assertGreater(self.hw.survey.gap_count,0)
        self.hw.stop_recording()
        self.assert_read_only()

    def test_recording_survives_read_refresh_and_blocks_execution(self):
        self.hw.start_recording()
        self.wait(2)
        self.assertEqual(self.hw.read()['phase'],'recording')
        self.assertEqual(self.hw.refresh()['phase'],'recording')
        self.hw.allow_execution=True
        self.hw.config.update(calibration_verified=True,profile_verified=True)
        with self.assertRaisesRegex(ValueError,'already active'):
            self.hw.execute({'start':[0]*7})
        with self.assertRaises(ValueError): self.hw.start_recording()
        self.hw.stop()  # stop during passive capture must not disable motors
        self.assert_read_only()

    def test_samples_are_on_disk_before_finish_and_old_gravity_api_removed(self):
        app=Application(self.hw)
        with self.assertRaisesRegex(ValueError,'Unknown API'):
            app.post('/api/guide/start',{'confirm':'SUPPORTED UNLOADED ARM ON UPRIGHT BASE'})
        app.post('/api/recording/start',{})
        self.wait(3)
        self.assertIn('"type": "sample"',self.hw.survey.path.read_text())
        app.post('/api/recording/stop',{})
        self.assert_read_only()

    def test_sample_stream_does_not_truncate_and_freshness_gates_marks_only(self):
        record=JointRecording(self.config,self.hw.survey_directory)
        try:
            for i in range(30005):
                record.append({'raw_rad':[float(i)]*7,'measured':[float(i)]*7,'fresh':[True]*7})
            record.mark(1,'maximum')
            self.assertEqual(record.count,30005)
            record.append({'raw_rad':[None]*7,'measured':[None]*7,'fresh':[False]*7})
            with self.assertRaisesRegex(ValueError,'No fresh'): record.mark(1,'minimum')
        finally: record.finish('test')
        with record.path.open() as stream:
            count=sum(json.loads(line)['type']=='sample' for line in stream)
        self.assertEqual(count,30006)
