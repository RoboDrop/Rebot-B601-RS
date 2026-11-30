import unittest
import cv2
import numpy as np
from fit_partial_drives import search_edges


class PartialDriveTests(unittest.TestCase):
    def test_blank_is_unresolved(self):
        self.assertIsNone(search_edges(np.zeros((80, 80), np.uint8), np.array([40, 40]), np.eye(2)*30))

    def test_three_sides_do_not_require_a_closed_contour(self):
        edge = np.zeros((100, 100), np.uint8)
        t = np.arange(6)*np.pi/3
        vertices = np.rint(50+20*np.c_[np.cos(t), np.sin(t)]).astype(int)
        for i in [0, 2, 4]:
            cv2.line(edge, tuple(vertices[i]), tuple(vertices[(i+1)%6]), 255, 1)
        fit = search_edges(edge, np.array([50, 50]), np.eye(2)*40)
        self.assertIsNotNone(fit)
        self.assertGreaterEqual(len(fit['supported_sides']), 3)
        self.assertLess(np.linalg.norm(np.array(fit['center_px'])-[50, 50]), 3)
        self.assertIn('excluded', fit['status'])


if __name__ == '__main__':
    unittest.main()
