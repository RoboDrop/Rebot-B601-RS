import unittest
from unittest.mock import patch

import cv2
import numpy as np

from analyze import analyze, detect, detect_lines, fit_points, joint_angles, line_angle


class GeometryTests(unittest.TestCase):
    def test_automatic_lines_and_roi_offsets(self):
        image = np.zeros((400,500,3), dtype=np.uint8)
        cv2.line(image, (210,220), (390,310), (255,255,255), 3)
        lines = detect_lines(image, [180,180,250,160], 100)
        self.assertTrue(lines)
        self.assertAlmostEqual(lines[0]["orientation_deg"], np.degrees(np.arctan(.5)), delta=1)
        self.assertGreater(lines[0]["point_px"][0], 200)
        self.assertEqual(detect_lines(np.zeros_like(image), [0,0,500,400]), [])

    def test_angles_ignore_endpoint_order_and_far_background(self):
        a = fit_points([[120,100],[250,100]], "line")
        b = fit_points([[110,120],[180,240]], "line")
        reverse = fit_points([[250,100],[120,100]], "line")
        self.assertAlmostEqual(line_angle(a,b), line_angle(reverse,b), places=5)
        fits = {"pivot": {"kind": "circle", "center_px": [100,100], "radius_px": 30},
                "a": a, "b": b, "background": fit_points([[500,500],[600,600]], "line")}
        rows = joint_angles(fits)
        self.assertEqual(len(rows), 1)
        self.assertEqual(set(rows[0]["line_features"]), {"a", "b"})
        self.assertAlmostEqual(rows[0]["acute_axis_angle_deg"], np.degrees(np.arctan2(120,70)), places=4)
        self.assertEqual(joint_angles({"pivot": fits["pivot"], "background": fits["background"]}), [])
        self.assertEqual(joint_angles(fits, []), [])

    def test_default_detection_does_not_run_ellipse_fitter(self):
        image = np.zeros((300, 400, 3), dtype=np.uint8)
        cv2.circle(image, (200, 150), 60, (255, 255, 255), 2)
        with patch("analyze.cv2.fitEllipse", side_effect=AssertionError("Ellipses disabled")):
            candidates = detect(image, [0, 0, 400, 300])
        self.assertTrue(candidates)
        self.assertTrue(all(fit["kind"] == "circle" for fit, _ in candidates))
        np.testing.assert_allclose(candidates[0][0]["center_px"], [200,150], atol=1)

    def test_ellipse_spec_enabled_unless_explicitly_disabled(self):
        t = np.linspace(0, 2*np.pi, 50, endpoint=False)
        points = np.column_stack((40*np.cos(t)+100, 20*np.sin(t)+100))
        spec = {"features": [{"name": "pivot", "kind": "ellipse", "points": points.tolist()}]}
        image = np.zeros((200,200,3), dtype=np.uint8)
        with self.assertRaisesRegex(ValueError, "disabled"):
            analyze(image, spec, enable_ellipses=False)
        self.assertEqual(analyze(image, spec)["features"]["pivot"]["kind"], "ellipse")

    def test_rotated_ellipse_with_noise(self):
        rng = np.random.default_rng(8)
        t = np.linspace(0, 2*np.pi, 300, endpoint=False)
        rotation = np.array([[.8, -.6], [.6, .8]])
        points = np.column_stack((70*np.cos(t), 35*np.sin(t))) @ rotation.T + [200, 140]
        result = fit_points(points + rng.normal(0, .25, points.shape), "ellipse")
        np.testing.assert_allclose(result["center_px"], [200, 140], atol=.15)
        np.testing.assert_allclose(sorted(result["diameters_px"]), [70,140], atol=.3)
        self.assertLess(result["residual_rms_px"], .4)

    def test_circle(self):
        t = np.linspace(0, 2*np.pi, 100, endpoint=False)
        points = np.column_stack((23*np.cos(t)+1000, 23*np.sin(t)+2000))
        result = fit_points(points, "circle")
        self.assertAlmostEqual(result["radius_px"], 23, places=4)

    def test_robust_line_with_outliers(self):
        points = [[x, 2*x+10] for x in range(100)] + [[20,150], [70,10], [90,40]]
        result = fit_points(points, "line")
        vx, vy = result["direction"]
        self.assertAlmostEqual(vy/vx, 2, delta=.03)

    def test_roi_offsets(self):
        image = np.zeros((400, 500, 3), dtype=np.uint8)
        cv2.ellipse(image, (300, 250), (60, 35), 20, 0, 360, (255,255,255), 2)
        candidates = detect(image, [200,180,200,150], kind="ellipse")
        self.assertTrue(candidates)
        np.testing.assert_allclose(candidates[0][0]["center_px"], [300,250], atol=1)

    def test_scale_is_explicit(self):
        t = np.linspace(0, 2*np.pi, 20, endpoint=False)
        points = np.column_stack((10*np.cos(t), 10*np.sin(t)))
        spec = {"features": [{"name": name, "kind": "circle", "points": (points+offset).tolist()}
                              for name, offset in [("a", [20,20]), ("b", [50,60])]], "distances": [["a","b"]]}
        image = np.zeros((100,100,3), dtype=np.uint8)
        result = analyze(image, spec)
        self.assertAlmostEqual(result["distances"][0]["image_center_distance_px"], 50, places=4)
        self.assertNotIn("approximate_planar_distance_mm", result["distances"][0])
        spec["scale"] = {"points": [[0,0],[100,0]], "length_mm": 20, "assumption": "Frontoparallel coplanar test"}
        result = analyze(image, spec)
        self.assertAlmostEqual(result["distances"][0]["approximate_planar_distance_mm"], 10, places=4)
        spec["scale"]["length_mm"] = -1
        with self.assertRaises(ValueError):
            analyze(image, spec)

    def test_degenerate_inputs(self):
        for kind in ("circle", "ellipse", "line"):
            with self.assertRaises(ValueError):
                fit_points([[1,1]]*6, kind)
        with self.assertRaises(ValueError):
            detect(np.zeros((100,100,3), dtype=np.uint8), [-1,0,50,50])


if __name__ == "__main__":
    unittest.main()
