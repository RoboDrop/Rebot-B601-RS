import hashlib
import json
import unittest

import numpy as np
from scipy.spatial.transform import Rotation

from rebot_planner.hardware import Hardware
from rebot_planner.model import HOME, LOWER, UPPER, PROFILE, ROOT, RobotModel, vector


class RecordedProfileTests(unittest.TestCase):
    def test_limits_are_recorded_extrema_in_the_saved_encoder_reference(self):
        path = ROOT / 'docs/hardware/recordings' / f"joint-recording-{PROFILE['recording_id']}.jsonl"
        self.assertEqual(hashlib.sha256(path.read_bytes()).hexdigest(), PROFILE['recording_sha256'])
        rows = [json.loads(line) for line in path.read_text().splitlines()]
        raw = np.array([r['raw_rad'] for r in rows if r['type'] == 'sample'])
        self.assertEqual(len(raw), PROFILE['samples'])
        np.testing.assert_array_equal(raw.min(axis=0), PROFILE['raw_lower_rad'])
        np.testing.assert_array_equal(raw.max(axis=0), PROFILE['raw_upper_rad'])
        expected_lower = raw.min(axis=0)[:6]
        update = PROFILE.get('joint3_reference_update')
        if update:
            self.assertEqual(expected_lower[2], update['old_model_lower_rad'])
            expected_lower[2] = update['new_model_lower_rad']
        np.testing.assert_array_equal(LOWER[:6], expected_lower)
        np.testing.assert_array_equal(UPPER[:6], raw.max(axis=0)[:6])
        hw = Hardware(ROOT / 'config/hardware.rebot.json')
        for reading in raw:
            # The immutable recording predates the J3 motor-zero update.
            current = reading.copy()
            if update:
                current[2] -= update['raw_coordinate_shift_rad']
                self.assertAlmostEqual(hw.to_model(current)[2], reading[2], places=12)
            np.testing.assert_allclose(hw.to_motor(hw.to_model(current)), current, atol=1e-14)
        for i in range(6):
            for bound, delta in ((LOWER, -1e-5), (UPPER, 1e-5)):
                q = HOME.copy()
                q[i] = bound[i] + delta
                with self.assertRaises(ValueError):
                    vector(q)

    def test_corrected_hulls_preserve_historical_geometry_checks(self):
        from tesseract_robotics.tesseract_common import CollisionMarginData

        before = json.loads((ROOT / 'docs/hardware/collision-before-recorded-profile.json').read_text())
        evidence = json.loads((ROOT / PROFILE['home_reference']['evidence']).read_text())
        correction = np.radians(evidence['effective_model_angle_corrections_deg'][:3])
        model = RobotModel()
        # Audit the original geometry at zero tolerance. The application's
        # operator-selected 0.5 mm tolerance is tested in test_collision_queries.
        model.manager.setCollisionMarginData(CollisionMarginData(0.0))
        for pair in ('link3 / link5', 'link2 / link4', 'link4 / link6',
                     'gripper_end / link4', 'floor / link4', 'link2 / link5'):
            with self.subTest(pair=pair):
                # Reproduce the old CAD configuration, not a new physical pose.
                # These geometry fixtures intentionally bypass travel validation.
                q = np.array(before['pairs'][pair]['worst_pose'])
                q[1:4] -= correction
                self.assertIsNone(model.collision(q))
        # The same historical encoder pose now has a small wrist intersection.
        # Preserve the geometric intersection even when the default tolerance
        # accepts it; the threshold change must not change the underlying CAD.
        q = before['pairs']['link3 / link5']['worst_pose']
        self.assertIn('link3 / link5', model.collision(q))
        from rebot_planner.planning import plan_sequence
        with self.assertRaisesRegex(ValueError, 'Start collides'):
            plan_sequence({'start': q, 'steps': [{'kind': 'wait'}]}, model)
        obstacle = {'center': [0.383, 0, 0.634], 'size': [0.1, 0.1, 0.1]}
        self.assertIn('obstacle_1', RobotModel([obstacle]).collision(HOME))

    def test_folded_datum_does_not_shift_encoder_commands(self):
        model = RobotModel()
        q = HOME.copy()
        q[2] = LOWER[2]
        state = model.state(q)
        relative = np.linalg.inv(state.link_transforms['link2'].matrix()) @ state.link_transforms['link3'].matrix()
        # The measured bracket fit changed the CAD rest angle by 0.368919°;
        # it did not move the encoder's existing mechanical zero.
        expected = Rotation.from_euler('z', -0.36891948159219723, degrees=True).as_matrix()
        np.testing.assert_allclose(relative[:3, :3], expected, atol=1e-12)
        hw = Hardware(ROOT / 'config/hardware.rebot.json')
        raw = hw.to_motor(q)
        np.testing.assert_allclose(hw.to_model(raw), q, atol=1e-14)
        if PROFILE.get('joint3_reference_update'):
            self.assertAlmostEqual(raw[2], 0., places=12)
        else:
            np.testing.assert_array_equal(raw[:6], q[:6])

    def test_reported_live_failure_and_historical_poses_are_clear(self):
        audit = json.loads((ROOT / 'docs/hardware/link2-link5-alignment.json').read_text())
        model = RobotModel()
        for name, entry in audit['validation_poses'].items():
            with self.subTest(pose=name):
                self.assertIsNone(model.collision(vector(entry['q'])))
        probe = list(audit['retained_collision_probe']['q'])
        if PROFILE.get('joint3_reference_update'):
            # Preserve the same relative CAD transforms for this deliberately
            # intersecting fixture after the folded datum was remeasured.
            probe[2] += (PROFILE['cad_joint_origins']['joint3']['rpy'][2]
                         - audit['alignment']['joint3']['rpy'][2])
        self.assertIsNotNone(model.collision(vector(probe)))
