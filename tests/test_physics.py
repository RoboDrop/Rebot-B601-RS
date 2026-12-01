import importlib.util
import unittest
import numpy as np

from rebot_planner.physics import ArmPhysics, PhysicsParameters, build_xml
from rebot_planner.model import LOWER, UPPER


@unittest.skipUnless(importlib.util.find_spec('mujoco'), 'Optional isolated physics environment required')
class PhysicsTests(unittest.TestCase):
    def test_trajectory_effort_follows_each_tool_state(self):
        from scripts.calculate_physics import trajectory_summary
        from tests.test_removable_tools import scene, DOCK
        empty, loaded = scene(attachment='docked'), scene('pipette', mass=.45)
        base = ArmPhysics(tool='wingman', tool_scene=empty)
        carried = ArmPhysics(tool='wingman', tool_scene=loaded)
        expected = np.maximum(abs(base.inverse(DOCK, [0]*7, [0]*7)),
                              abs(carried.inverse(DOCK, [0]*7, [0]*7)))
        plan = {'tool': 'wingman', 'tool_scene': empty, 'duration': 2., 'interpolation': 'septic',
                'pieces': [{'start': 0., 'end': 2., 'q0': DOCK, 'q1': DOCK}],
                'tool_changes': [{'start': .5, 'end': 1.5, 'tool_scene': loaded}]}
        result = trajectory_summary(base, plan, .1)
        np.testing.assert_allclose(result['sampled_peak_effort'], expected, atol=1e-10)
        # A later load's envelope must also be enforced.
        loaded['effort_envelope'] = {'limit_nm': [.0001]*6, 'source': 'Synthetic test envelope'}
        with self.assertRaisesRegex(ValueError, 'Static gravity'):
            trajectory_summary(base, plan, .1)

    def test_wingman_assembly_changes_effort_without_gripper_inertials(self):
        from tests.test_removable_tools import scene, DOCK
        a = ArmPhysics(tool='wingman', tool_scene=scene())
        b = ArmPhysics(tool='wingman', tool_scene=scene('pipette', mass=.45))
        self.assertEqual(a.model.nv, 6)
        self.assertEqual(b.model.nv, 6)
        ma, ga = a.dynamics(DOCK); mb, gb = b.dynamics(DOCK)
        self.assertGreater(np.max(abs(gb-ga)), .1)
        self.assertGreaterEqual(min(np.linalg.eigvalsh(mb[:6,:6]-ma[:6,:6])), -1e-10)
        self.assertEqual(ga[6], 0)
        for j in range(6):
            e = np.eye(7)[j]*1e-6
            self.assertAlmostEqual((b.energy(np.array(DOCK)+e)-b.energy(np.array(DOCK)-e))/2e-6, gb[j], places=6)
        # Independent production FK / virtual-work gravity agreement.
        from rebot_planner.model import ROOT
        import json, subprocess
        reference = subprocess.run([str(ROOT/'scripts/python.sh'), '-c', '''
import json
from tests.test_removable_tools import scene, DOCK
from rebot_planner.model import ROOT, RobotModel
from rebot_planner.gravity import GravityModel
model = RobotModel(tool='wingman', tool_scene=scene('pipette', mass=.45))
profile = json.loads((ROOT/'config/gravity.wingman.json').read_text())
print(json.dumps({'gravity': GravityModel(model, profile).evaluate(DOCK)[0], 'tcp': model.tcp(DOCK)}))
'''], capture_output=True, text=True, check=True, timeout=30)
        expected = json.loads(reference.stdout)
        np.testing.assert_allclose(gb[:6], expected['gravity'], atol=1e-9)
        b.set_state(DOCK)
        np.testing.assert_allclose(b.tcp()[0], expected['tcp'], atol=1e-10)
        with self.assertRaisesRegex(ValueError, 'unknown'):
            ArmPhysics(tool='wingman', tool_scene={**scene(), 'loads': {}})

    def test_load_can_cross_declared_feasibility_boundary(self):
        from tests.test_removable_tools import scene, DOCK
        from scripts.calculate_physics import trajectory_summary
        small = scene(); large = scene('pipette', mass=.45)
        ga = abs(ArmPhysics(tool='wingman', tool_scene=small).inverse(DOCK, [0]*7, [0]*7)[:6])
        gb = abs(ArmPhysics(tool='wingman', tool_scene=large).inverse(DOCK, [0]*7, [0]*7)[:6])
        joint = int(np.argmax(gb-ga))
        limits = np.maximum(ga, gb)+1; limits[joint] = (ga[joint]+gb[joint])/2
        for s in (small, large):
            s['effort_envelope'] = {'limit_nm': limits.tolist(), 'source': 'Synthetic software boundary, not a robot rating'}
        def plan(s):
            return {'tool':'wingman', 'tool_scene':s, 'duration':1, 'interpolation':'septic',
                    'pieces':[{'start':0,'end':1,'q0':DOCK,'q1':DOCK}]}
        trajectory_summary(ArmPhysics(tool='wingman',tool_scene=small), plan(small), .1)
        with self.assertRaisesRegex(ValueError, 'slowing cannot'):
            trajectory_summary(ArmPhysics(tool='wingman',tool_scene=large), plan(large), .1)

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
        from scripts.calculate_physics import trajectory_summary
        with self.assertRaisesRegex(ValueError, "Wingman inertials"):
            trajectory_summary(ArmPhysics(), {"tool": "wingman"}, .02)

    def test_offline_subprocess_preserves_declared_joint_limits(self):
        import json, subprocess, sys
        from rebot_planner.model import ROOT, active_limits
        from tests.test_removable_tools import scene, DOCK
        limits = active_limits()
        # A synthetic override outside the baseline range; never a hardware change.
        q = list(DOCK); q[0] = limits['upper'][0] + .1
        limits['upper'][0] = q[0] + .1
        plan = {'tool':'wingman', 'tool_scene':scene(), 'joint_limits':limits,
                'duration':1, 'interpolation':'septic',
                'pieces':[{'start':0,'end':1,'q0':q,'q1':q}]}
        result = subprocess.run([sys.executable, str(ROOT/'scripts/calculate_physics.py'),
            '--stdin-trajectory', '--interval', '.5'], input=json.dumps(plan),
            capture_output=True, text=True, check=True, timeout=30)
        self.assertEqual(json.loads(result.stdout)['model']['joint_limits'], limits)
        arm = ArmPhysics(tool='wingman', tool_scene=scene())
        with self.assertRaisesRegex(ValueError, 'J7 acceleration'):
            arm.inverse(DOCK, [0]*7, [0]*6+[1])

    def test_reject_invalid_physical_parameters(self):
        for p in [PhysicsParameters(payload_kg=-1),PhysicsParameters(armature=(0,)*7),PhysicsParameters(timestep=.1)]:
            with self.assertRaises(ValueError):build_xml(p)



if __name__=='__main__':unittest.main()
