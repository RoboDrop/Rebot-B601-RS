import unittest
from calibration import report
class TestWater(unittest.TestCase):
    def test_repeatability(self):
        def row(net):return dict(method='synthetic',target_uL=100,rate_uL_s=50,net_mg=net,uL_per_mg=1)
        r=list(report([row(99),row(101)]))[0]
        self.assertEqual(r[3:7],[2,100,0,0])
        self.assertAlmostEqual(r[8],2**.5)
        for x in (float('nan'),-1,0):
            with self.assertRaises(ValueError):list(report([row(x)]))
