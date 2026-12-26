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

    def dock_fixture(self, q, direction, scene=None):
        """Linearized loaded arm, MIT servo and a synthetic 20 N/mm lateral guide."""
        from scipy.spatial.transform import Rotation
        from rebot_planner.model import coupling_transform
        from rebot_planner.force_guard import RATED_NM
        from tests.test_docking import KP, KD
        arm = ArmPhysics(tool='wingman', tool_scene=scene)
        mass, bias = arm.dynamics(q)
        inv = np.linalg.inv(mass[:6,:6])
        g = bias[:6]
        j = np.empty((6,6))
        for i, delta in enumerate(np.eye(7)[:6]*1e-6):
            a, b = coupling_transform(q+delta), coupling_transform(q-delta)
            j[:,i] = np.r_[a[:3,3]-b[:3,3], Rotation.from_matrix(a[:3,:3]@b[:3,:3].T).as_rotvec()]/2e-6
        d = coupling_transform(q)[:3,:3] @ direction
        d /= np.linalg.norm(d)
        u = j[:3].T @ d
        projector = np.eye(3) - np.outer(d,d)
        move = dict(kind='dock', dock={'guard':False}, times=[0.,1.], start=0., end=1.,
                    direction=d, normal=coupling_transform(q)[:3,2], unit=[u,u], jacobian=[j,j],
                    flange_map=[np.linalg.inv(j.T)[:3]]*2, support_nm=[g,g], limits_nm=RATED_NM,
                    progress_m=[0.,.012])
        A = np.zeros((18,18))
        A[:6,6:12] = np.eye(6)
        A[6:12,:6] = -inv @ (np.diag(KP) + 20000*j[:3].T@projector@j[:3])
        A[6:12,6:12] = -inv @ np.diag(KD)
        A[6:12,12:] = inv
        return move, A, j, g, d, u, projector

    def test_dock_delayed_response_against_linear_fixture(self):
        from scipy.linalg import expm
        from rebot_planner.planning import ForceMoveSchedule
        from tests.test_docking import W2, KP, KD
        for sign in (1.,-1.):
            move, A, j, g, d, u, projector = self.dock_fixture(np.array(W2), [0.,sign,0.])
            dt = .005
            tick = expm(A*dt)[:12]
            control = ForceMoveSchedule(dict(force_moves=[move]), kp=KP, kd=KD)
            history = [np.zeros(12)]*3
            for step in range(320):
                dq, dv = np.split(history[-3],2)  # 10 ms delay
                tau = control.effort(.5, dq, np.zeros(6), g, dt, pd=-KP*dq-KD*dv,
                                     gravity=g, velocity_error=-dv, age=2*dt)
                load = -30*u + 3*j[2] if 20 < step < 180 else np.zeros(6)
                history.append(tick @ np.r_[history[-1],tau+load])
            held = np.array(history[135:180])[:,:6] @ j[:3].T
            self.assertLess(np.ptp(held@d), .0001)
            self.assertLess(max(np.linalg.norm(held@projector,axis=1)), .0003)
            self.assertLess(np.linalg.norm(j[:3]@history[-1][:6]), .0001)

    def test_loaded_prelock_under_resistance_then_sudden_release(self):
        from scipy.linalg import expm
        from rebot_planner.command_limits import POSITION_BIN_RAD
        from rebot_planner.planning import ForceMoveSchedule
        from tests.test_docking import PRELOCK, KP, KD
        from tests.test_tool_teaching import estimated_scene
        q = np.array(PRELOCK['desired_position'])
        move, A, j, g, d, u, projector = self.dock_fixture(
            q, PRELOCK['incoming_tool_delta_mm'], estimated_scene('adapter'))
        for hz, noisy in ((50,False), (100,False), (200,False), (400,False), (200,True)):
            with self.subTest(hz=hz, noisy=noisy):
                dt = 1/hz
                delay = max(1, round(.01*hz))
                tick = expm(A*dt)[:12]
                control = ForceMoveSchedule(dict(force_moves=[move]), kp=KP, kd=KD)
                initial = np.array(PRELOCK['actual_position'])[:6] - q[:6]
                history = [np.r_[initial,np.zeros(6)]] * (delay+1)
                for step in range(4*hz):
                    dq, dv = np.split(history[-delay-1],2)
                    if noisy:
                        dq = np.round((dq-initial)/POSITION_BIN_RAD)*POSITION_BIN_RAD + initial
                        dv = dv + (-1)**step*np.array(PRELOCK['actual_velocity'][:6])
                    tau = control.effort(1., dq, np.zeros(6), g, dt, pd=-KP*dq-KD*dv,
                                         gravity=g, velocity_error=-dv, age=delay*dt,
                                         dock_event={'dock_move':0})
                    load = -40*u + 3*j[2] if step < 3*hz else np.zeros(6)
                    history.append(tick @ np.r_[history[-1],tau+load])
                xyz = np.array(history[-4*hz:])[:,:6] @ j[:3].T
                held = xyz[2*hz:3*hz]
                self.assertLess(max(np.linalg.norm(held,axis=1)), .001)
                if not noisy:
                    self.assertLess(np.ptp(held@d), .0001)
                self.assertLess(np.linalg.norm(xyz[-1]), .0001)
                self.assertEqual(control.dock_sample['dock_integral_n'], 0.)

    def test_redock_lateral_load_arrival_and_stationary_transfer(self):
        """Linearized guide with a constant disturbance balancing the recorded W2 miss."""
        from scipy.linalg import expm
        from rebot_planner import docking
        from rebot_planner.command_limits import POSITION_BIN_RAD
        from rebot_planner.hardware import _HoldPositionWindow, HOLD_TARGET_TOLERANCE
        from rebot_planner.planning import (ForceMoveSchedule, DOCK_AXIS_TOLERANCE_M,
                                            CARTESIAN_ANGULAR_TOLERANCE_RAD)
        from rebot_planner.tool_loads import DOCK_SETTLE_TIMEOUT_S
        from tests.test_docking import REDOCK, KP, KD
        q = np.array(REDOCK['target'])
        expected = docking.waypoint(q)
        initial = (np.array(REDOCK['timeout_position']) - q)[:6]
        move, A, j, g, _, u, projector = self.dock_fixture(q, [0., 1., 0.])
        # Undo the fixture's own restoring force at the measured offset.
        load = 20000*j[:3].T@projector@j[:3]@initial - REDOCK['estimated_static_nm']
        for hz in (50, 100, 200, 400):
            for noisy in (False, True):
                with self.subTest(hz=hz, noisy=noisy):
                    dt = 1/hz
                    delay = max(1, round(.01*hz))
                    tick = expm(A*dt)[:12]
                    control = ForceMoveSchedule(dict(force_moves=[move]), kp=KP, kd=KD)
                    window = _HoldPositionWindow(6)
                    history = [np.r_[initial,np.zeros(6)]] * (delay+1)
                    arrived = None
                    for step in range(int((DOCK_SETTLE_TIMEOUT_S+1)*hz)):
                        dq, dv = np.split(history[-delay-1], 2)
                        if noisy:
                            dq = np.round((dq-initial)/POSITION_BIN_RAD)*POSITION_BIN_RAD + initial
                            dv = dv + (-1)**step*np.array(REDOCK['samples'][-1]['actual_velocity'][:6])
                        rest = window.update([step]*6, [dt*delay]*6, dq, step*dt)
                        if arrived is None or step == arrived+hz:
                            ok = (rest['settled'] and np.all(abs(dq) <= HOLD_TARGET_TOLERANCE[:6])
                                  and abs(u@dq) <= DOCK_AXIS_TOLERANCE_M
                                  and docking.aligned(expected, docking.waypoint(q+np.r_[dq,0]), {},
                                                      DOCK_AXIS_TOLERANCE_M, CARTESIAN_ANGULAR_TOLERANCE_RAD))
                            if arrived is not None:
                                self.assertTrue(ok, 'lost alignment during transfer')
                                break
                            if ok:
                                arrived = step
                                self.assertLess(step*dt, DOCK_SETTLE_TIMEOUT_S)
                        tau = control.effort(1., dq, np.zeros(6), g, dt, pd=-KP*dq-KD*dv,
                                             gravity=g, velocity_error=-dv, age=delay*dt,
                                             dock_event={'dock_move':0}, arrived=arrived is not None)
                        if arrived is not None:
                            self.assertGreater(control.dock_sample['dock_delivered_n'], 0.)
                        history.append(tick @ np.r_[history[-1], tau+load])
                    else:
                        self.fail('W2 arrival and transfer never completed')

    def test_reject_invalid_physical_parameters(self):
        for p in [PhysicsParameters(payload_kg=-1),PhysicsParameters(armature=(0,)*7),PhysicsParameters(timestep=.1)]:
            with self.assertRaises(ValueError):build_xml(p)



if __name__=='__main__':unittest.main()
