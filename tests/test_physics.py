import importlib.util
import unittest
import numpy as np

from rebot_planner.physics import ArmPhysics, PhysicsParameters, build_xml
from rebot_planner.model import LOWER, UPPER


@unittest.skipUnless(importlib.util.find_spec('mujoco'), 'Optional isolated physics environment required')
class PhysicsTests(unittest.TestCase):
    def test_mass_gravity_units_and_coupled_finger_inertia(self):
        m=ArmPhysics();q=(LOWER+UPPER)/2;mass,g=m.dynamics(q)
        np.testing.assert_allclose(mass,mass.T,atol=1e-12)
        self.assertGreater(min(np.linalg.eigvalsh(mass)),0)
        self.assertAlmostEqual(g[0],0,places=9)
        # Both fingers contribute their mass; J7 armature reflects through ds/dtheta squared.
        s=m.parameters.finger_m_per_rad
        self.assertAlmostEqual(mass[6,6],.1504+m.parameters.armature[6]/s**2,places=9)
        for j in range(7):
            e=np.eye(7)[j]*1e-6
            self.assertAlmostEqual((m.energy(q+e)-m.energy(q-e))/2e-6,g[j],places=6)

    def test_payload_increases_gravity_and_preserves_geometry(self):
        a=ArmPhysics();b=ArmPhysics(PhysicsParameters(payload_kg=.25,payload_com_m=(.02,0,.01)))
        q=(LOWER+UPPER)/2;ma,ga=a.dynamics(q);mb,gb=b.dynamics(q)
        np.testing.assert_allclose(a.tcp()[0],b.tcp()[0],atol=1e-12)
        self.assertGreater(np.max(abs(gb-ga)),.1)
        self.assertGreaterEqual(min(np.linalg.eigvalsh(mb-ma)),-1e-12)



    def test_calculator_uses_si_units_and_samples_trajectory_without_hardware(self):
        from scripts.calculate_physics import calculate, trajectory_summary
        from rebot_planner.model import HOME
        arm = ArmPhysics()
        pose = calculate(arm, HOME, [0.] * 7, [0.] * 7)
        np.testing.assert_allclose(pose["inverse_dynamics_effort"], pose["bias_effort"])
        end = list(HOME); end[0] += .1
        plan = {"duration": 2., "interpolation": "septic", "pieces": [
            {"start": 0., "end": 2., "q0": HOME, "q1": end}]}
        result = trajectory_summary(arm, plan, .02)
        self.assertGreater(result["sampled_peak_velocity"][0], 0)
        self.assertGreater(result["sampled_peak_jerk"][0], 0)
        self.assertEqual(result["samples"], 101)
        with self.assertRaises(ValueError):
            trajectory_summary(arm, plan, 0)
        with self.assertRaises(ValueError):
            calculate(arm, HOME, [0.] * 7, [float("nan")] * 7)

    def test_wingman_export_cannot_silently_use_gripper_inertials(self):
        from scripts.calculate_physics import require_gripper_inertials, trajectory_summary
        require_gripper_inertials("gripper")
        with self.assertRaisesRegex(ValueError, "Wingman inertials"):
            require_gripper_inertials("wingman")
        with self.assertRaisesRegex(ValueError, "Wingman inertials"):
            trajectory_summary(ArmPhysics(), {"tool": "wingman"}, .02)

    def test_reject_invalid_physical_parameters(self):
        for p in [PhysicsParameters(payload_kg=-1),PhysicsParameters(armature=(0,)*7),PhysicsParameters(timestep=.1)]:
            with self.assertRaises(ValueError):build_xml(p)



if __name__=='__main__':unittest.main()
