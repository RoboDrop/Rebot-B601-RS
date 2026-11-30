"""Run with the shared CAD interpreter (NumPy/SciPy); no controller imports."""
import unittest
import numpy as np
from rectify_joint_plane import fit_shared,project,pattern_error,measure


class SharedPlaneTests(unittest.TestCase):
    def patterns(self,h):
        t=np.arange(6)*np.pi/3;x=np.c_[np.cos(t),np.sin(t)]
        return [dict(ideal=x,points=project(np.linalg.inv(h),x*.08+c)) for c in [[-.5,-.3],[.55,-.2],[.35,.35],[-.4,.4]]]

    def test_known_projective_recovery_and_withheld_pattern(self):
        h=np.array([[1.08,.07,0],[0,1/1.08,0],[.13,-.09,1]])
        patterns=self.patterns(h);f,info=fit_shared(patterns[:-1],True)
        np.testing.assert_allclose(f,h,atol=1e-6)
        self.assertLess(pattern_error(f,patterns[-1]),1e-7)
        self.assertFalse(info['at_bound'])

    def test_rectification_precedes_alignment_and_restores_angles(self):
        h=np.array([[1.08,.07,0],[0,1/1.08,0],[.13,-.09,1]])
        true=np.array([[-.5,.2],[.5,.2],[.25,-.25],[-.5,-.25]])
        observed=project(np.linalg.inv(h),true)
        expected=measure(true,1);actual=measure(project(h,observed),1)
        np.testing.assert_allclose(actual['centers'],expected['centers'],atol=1e-10)
        self.assertAlmostEqual(actual['J3'],expected['J3'],places=9)
        self.assertGreater(abs(measure(observed,1)['J3']-expected['J3']),.1)


if __name__=='__main__':unittest.main()
