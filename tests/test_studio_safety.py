"""Regression tests for stale telemetry."""
import unittest
from unittest.mock import patch

from rebot_planner.hardware import Hardware
from tests import test_hardware


class FeedbackFreshnessTests(unittest.TestCase):
    def setUp(self):
        fixture = test_hardware.HardwareTests()
        fixture.setUp()
        self.make = fixture.make
        self.addCleanup(fixture.tearDown)

    def test_failed_refresh_invalidates_all_live_fields(self):
        hw = self.make()
        hw.connect()
        self.assertTrue(hw.status()['feedback_valid'])
        hw.controller.age = 2
        status = hw.refresh()
        self.assertIsNone(status['actual'])
        self.assertIsNone(status['measured'])
        self.assertIsNone(status['actual_velocity'])
        self.assertEqual(status['motor_states'], [])
        self.assertEqual(status['feedback_ages_ms'], [])
        self.assertFalse(status['feedback_valid'])
        self.assertIn('stale', status['error'])
        hw.shutdown()

    def test_cached_feedback_ages_increase_between_samples(self):
        hw = self.make()
        hw.connect()
        with patch('rebot_planner.hardware.time.monotonic', return_value=hw.feedback_sample_at + 1):
            status = hw.status()
        self.assertFalse(status['feedback_valid'])
        self.assertTrue(all(age >= 1000 for age in status['feedback_ages_ms']))
        self.assertEqual(status['motor_states'], [])
        hw.shutdown()




if __name__ == '__main__':
    unittest.main()
