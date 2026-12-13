import unittest
from flow import CURVES,prepare,batch_total

class Timing(unittest.TestCase):
    def example(self,v=500,p=500,r='rush',low=False):
        return prepare(v,p,r,capacity=1000,rate_limit=500,accel_limit=20000,experimental=low)
    def test_area_and_crossings(self):
        for name in CURVES:
            s=self.example(r=name)
            samples=[s.at(s.duration*(i/5000)) for i in range(5001)]
            self.assertEqual(samples[0],(0,0))
            self.assertEqual(samples[-1],(500,0))
            self.assertAlmostEqual(sum(v*s.duration/5000 for _,v in samples),500,places=6)
            self.assertTrue(all(-1e-7<=v<=500+1e-7 for q,v in samples))
            self.assertTrue(all(a[0]<=b[0]+1e-8 for a,b in zip(samples,samples[1:])))
            for q in (1,15,200,490):self.assertAlmostEqual(s.at(s.arrival(q))[0],q)
    def test_no_silent_substitution(self):
        for args in [(0,), (float('nan'),), (float('inf'),),(20,20),(500,501),(10,500,'snap',True),(500,500,'unknown'),(1001,)]:
            with self.assertRaises(ValueError):self.example(*args)
        self.assertEqual(self.example(10,10,'gentle',True).volume,10)
    def test_air_and_reserve(self):
        self.assertEqual(batch_total([400,500],50,50),1000)
        with self.assertRaises(ValueError):batch_total([500,500],1,0)
        with self.assertRaises(ValueError):batch_total([450,450],0,101)
        with self.assertRaises(ValueError):batch_total([450,450],-1,0)
if __name__=='__main__':unittest.main()
