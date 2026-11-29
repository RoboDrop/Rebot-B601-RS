"""Measured geometry checks; no hardware is connected or zeroed."""
import json
import unittest
import xml.etree.ElementTree as ET

import numpy as np

from rebot_planner.model import PROFILE, ROOT, RobotModel, model_xml


class MeasuredHomeTests(unittest.TestCase):
    def test_home_heights_and_docked_normal_match_measured_fit(self):
        evidence = json.loads((ROOT / PROFILE['home_reference']['evidence']).read_text())
        model = RobotModel(tool='wingman')
        q = PROFILE['home_reference']['q']
        np.testing.assert_array_equal(q, evidence['reference_q_rad'])
        frame = model.state(q).link_transforms['link4']
        points = np.array([[.05600297, -.055, .0105], [.00173205, -.055, .0105]])
        height = (points @ frame.rotation().T + frame.translation())[:, 2] - .010
        self.assertAlmostEqual(frame.translation()[2] - .010, .20955, places=9)
        self.assertAlmostEqual(height[0], .26035, places=9)
        self.assertGreaterEqual(height[1], 10.375 * .0254)
        self.assertLessEqual(height[1], 10.4375 * .0254)
        self.assertIsNone(model.collision(q))
        docked = evidence['docked_q_rad']
        n = model.state(docked).link_transforms['link6'].rotation()[:, 2]
        tilt = np.degrees(np.arctan2(np.linalg.norm(n[:2]), abs(n[2])))
        self.assertAlmostEqual(tilt, .738677383, places=7)
        self.assertIsNone(model.collision(docked))
        xml, _ = model_xml([], 'wingman')
        base_origin = ET.fromstring(xml).find("joint[@name='joint1']/origin")
        self.assertEqual(float(base_origin.get('xyz').split()[2]), .075)
        # Do not turn a fitting residual into a claim of physical contact.
        self.assertGreater(PROFILE['home_reference']['unresolved_J4_J2_gap_mm'], 2)
