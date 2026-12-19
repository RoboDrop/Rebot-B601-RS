import unittest
from disposal import Disposal,Stage
seq=['blowout_held','clear_over_waste','eject_tip','ejector_returned','absence_verified','release_blowout']
def through(n):
    s=Disposal(12)
    for name in seq[:n]:s=s.observe(name,s.tip_epoch,hold_confirmed=True)
    return s
class TestDisposal(unittest.TestCase):
    def test_hold(self):
        for i in range(1,6): self.assertIn('hold_P',through(i).permitted_action)
        self.assertEqual(through(3).tip_epoch,13)
        self.assertEqual(through(6).stage,Stage.RELEASED)
    def test_cannot_skip_tip_evidence(self):
        for i in range(5):
            s=through(i)
            self.assertEqual(s.observe(seq[-1],s.tip_epoch,hold_confirmed=True).stage,Stage.BLOCKED)
    def test_fault_epoch_replay_and_hold_loss(self):
        for i in range(6):
            s=through(i)
            for event,epoch,held in [('jam',s.tip_epoch,True),('reset',s.tip_epoch,False),(seq[i],0,True),(seq[i],s.tip_epoch,False),(seq[i-1],s.tip_epoch,True)]:
                b=s.observe(event,epoch,hold_confirmed=held)
                self.assertEqual(b.stage,Stage.BLOCKED)
                with self.assertRaises(RuntimeError):b.observe(seq[i],b.tip_epoch,hold_confirmed=True)
if __name__=='__main__':unittest.main()
