"""Removable-tool evidence and guards; no hardware connection or motor traffic."""
from copy import deepcopy
from pathlib import Path
import json
import unittest
import xml.etree.ElementTree as ET
from collections import Counter
from unittest.mock import Mock
import numpy as np
from rebot_planner.model import ROOT, RobotModel, robot_root, coupling_transform, model_xml
from rebot_planner.tool_loads import tool_scene, identity, load_properties, require_carried_load
from rebot_planner.server import Application
from rebot_planner.hardware import Hardware
from rebot_planner.gravity import GravityModel

DOCK = json.loads((ROOT / 'docs/hardware/wingman-dock-reference-2026-11-30.json').read_text())['q']


def scene(configuration='adapter', attachment='attached', mass=.156):
    # Synthetic load for software checks only. No asserted measured mass.
    return tool_scene({'configuration': configuration, 'attachment': attachment,
        'dock': {'name': 'docked', 'q': DOCK}, 'loads': {configuration: {
            'mass_kg': mass, 'com_m': [.01, -.02, .025],
            'inertia_kg_m2': (np.eye(3)*mass*.001).tolist(), 'source': 'Synthetic test fixture'}}})


class RemovableToolTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.bare = RobotModel(tool='wingman')
        cls.attached = RobotModel(tool='wingman', tool_scene=scene())
        cls.docked = RobotModel(tool='wingman', tool_scene=scene(attachment='docked'))

    def test_saved_reference_fk_and_transfer_preserve_world_transform(self):
        expected = self.bare.state(DOCK).link_transforms['wingman_tcp'].matrix()
        np.testing.assert_allclose(coupling_transform(DOCK), expected, atol=1e-12)
        a = self.attached.state(DOCK).link_transforms
        b = self.docked.state(DOCK).link_transforms
        np.testing.assert_allclose(a['wingman_payload'].matrix(), b['docked_tool'].matrix(), atol=1e-12)
        moved = list(DOCK); moved[0] -= .8
        later = self.attached.state(moved).link_transforms
        np.testing.assert_allclose(later['tool_holder'].matrix(), a['tool_holder'].matrix(), atol=1e-12)
        self.assertGreater(np.linalg.norm(later['wingman_payload'].translation()-a['wingman_payload'].translation()), .05)

    def test_tool_geometry_is_counted_once_and_mating_contact_is_allowed(self):
        root = robot_root('wingman', scene('pipette'))
        self.assertIsNone(root.find("link[@name='docked_tool']"))
        self.assertEqual(len(root.find("link[@name='wingman_payload']").findall('visual')), 4)
        self.assertIsNone(root.find("joint[@name='gripper_joint1']"))
        for model in (self.docked, self.attached):
            self.assertIsNone(model.collision(DOCK))
            self.assertIsNone(model.collision_report(DOCK))
        moved = list(DOCK); moved[0] -= .8
        self.assertIsNone(self.attached.collision(moved))

    def test_mating_allowance_keeps_arm_payload_and_obstacle_checks(self):
        for attachment in ('attached', 'docked'):
            selected = scene('pipette', attachment)
            original = robot_root('wingman', selected)
            xml, semantic = model_xml([], 'wingman', selected)
            root = ET.fromstring(xml)
            # Moving meshes to collision-only links must neither omit nor duplicate them.
            meshes = lambda tree: Counter(Path(c.find('geometry/mesh').get('filename')).name
                for link in tree.findall('link') for c in link.findall('collision')
                if '/tools/wingman/' in c.find('geometry/mesh').get('filename'))
            self.assertEqual(meshes(root), meshes(original))
            disabled = {frozenset((p.get('link1'), p.get('link2')))
                        for p in ET.fromstring(semantic).findall('disable_collisions')}
            for pair in (('tool_holder', 'wingman_changer'), ('tool_holder', 'wingman_tool_side'),
                         ('wingman_changer', 'wingman_tool_side')):
                self.assertIn(frozenset(pair), disabled)
            payload = 'wingman_payload' if attachment == 'attached' else 'docked_tool'
            for pair in (('tool_holder', 'link6'), ('tool_holder', payload),
                         ('tool_holder', 'link3'), ('wingman_changer', 'link3'),
                         ('wingman_tool_side', 'link3')):
                self.assertNotIn(frozenset(pair), disabled)
            rotor = root.find("link[@name='link6']")
            self.assertEqual([Path(c.find('geometry/mesh').get('filename')).name
                              for c in rotor.findall('collision')], ['rotor_collision.stl'])
        # A real box intersecting the changer still blocks, even at the dock.
        box = {'center': self.attached.tcp(DOCK), 'size': [.04]*3}
        blocked = RobotModel([box], tool='wingman', tool_scene=scene())
        self.assertIn('obstacle_1', blocked.collision(DOCK))

    def test_current_docked_reference_passes_in_planner_and_isolated_worker(self):
        from rebot_planner.collision_monitor import CollisionMonitor
        reference = json.loads((ROOT / 'docs/hardware/wingman-dock-reference-2026-12-01.json').read_text())
        for attachment in ('attached', 'docked'):
            selected = scene(attachment=attachment)
            selected['dock'] = {'name': reference['name'], 'q': reference['q']}
            model = RobotModel(tool='wingman', tool_scene=selected)
            self.assertIsNone(model.collision(reference['q']))
            self.assertIsNone(model.collision_report(reference['q']))
            monitor = CollisionMonitor([], lambda: None, tool='wingman', tool_scene=selected)
            try:
                monitor.initial(reference['q'], lambda: None)
            finally:
                monitor.close()

    def test_payload_gravity_matches_independent_moment(self):
        profile = json.loads((ROOT / 'config/gravity.wingman.json').read_text())
        unloaded = GravityModel(self.bare, profile)
        loaded = GravityModel(self.attached, profile)
        base_effort, _ = unloaded.evaluate(DOCK)
        effort, _ = loaded.evaluate(DOCK)
        frame = self.attached.state(DOCK).link_transforms['wingman_payload']
        point = frame.translation() + frame.rotation() @ [.01, -.02, .025]
        frames = self.bare.state(DOCK).link_transforms
        root = robot_root('wingman')
        independent = []
        for i in range(6):
            joint = root.find(f"joint[@name='joint{i+1}']")
            joint_frame = frames[joint.find('child').get('link')]
            axis = joint_frame.rotation() @ np.fromstring(joint.find('axis').get('xyz'), sep=' ')
            independent.append(axis @ np.cross(point-joint_frame.translation(), [0, 0, .156*9.81]))
        np.testing.assert_allclose(np.array(effort)-base_effort, independent, atol=1e-10)
        dock_effort, _ = GravityModel(self.docked, profile).evaluate(DOCK)
        np.testing.assert_allclose(dock_effort, base_effort, atol=1e-12)

    def test_completed_pipette_lower_section_participates_in_collision(self):
        selected = scene('pipette')
        q = np.array(DOCK); q[0] -= .8
        model = RobotModel(tool='wingman', tool_scene=selected)
        self.assertIsNone(model.collision(q))
        # This lies in the new nozzle, well beyond the previous housing end.
        tip = np.array(selected['tcp_m']); tip[0] += .010
        self.assertLess(tip[0], -.1)
        frame = model.state(q).link_transforms['wingman_payload'].matrix()
        center = frame[:3, :3] @ tip + frame[:3, 3]
        box = {'name': 'Nozzle obstacle', 'center': center.tolist(),
               'size': [.008]*3, 'enabled': True}
        blocked = RobotModel([box], tool='wingman', tool_scene=selected)
        self.assertIn('wingman_payload', blocked.collision(q))

    def test_unknown_or_nonphysical_inertia_is_rejected(self):
        missing = scene(); missing['loads'] = {}
        with self.assertRaisesRegex(ValueError, 'unknown'):
            require_carried_load(missing)
        load = scene()['loads']['adapter']
        for tensor in (np.diag([1., 1., 3.]), np.diag([1., 0., 1.]), np.diag([1., float('nan'), 1.])):
            with self.assertRaises(ValueError):
                load_properties({**load, 'inertia_kg_m2': tensor.tolist()})
        self.assertNotEqual(identity(scene()), identity(scene(mass=.2)))
        self.assertNotEqual(identity(scene()), identity(scene(attachment='docked')))

    def test_preview_transfer_invalidates_plans_without_changing_installation(self):
        hw = Hardware(); hw.set_tool('wingman')
        app = Application(hw)
        self.addCleanup(app.held_planner.close)
        app.plans['old'] = {'id': 'old'}
        app.held_planner.close = Mock()
        request = {'tool': 'wingman', 'tool_scene': scene(attachment='docked'),
            'q': DOCK, 'attachment': 'attached', 'confirm': 'TRANSFER IN PREVIEW'}
        result = app.post('/api/tool-scene/transition', request)
        self.assertEqual(result['tool_scene']['attachment'], 'attached')
        self.assertFalse(app.plans)
        app.held_planner.close.assert_called_once()
        wrong = list(DOCK); wrong[0] += .01
        with self.assertRaisesRegex(ValueError, 'must not jump'):
            app.post('/api/tool-scene/transition', {**request, 'q': wrong})
        self.assertIsNone(hw.tool_scene)
        with self.assertRaisesRegex(ValueError, 'installed tool/load'):
            hw._check_plan_tool({'tool': 'wingman', 'tool_scene': scene()})
        hw.phase = 'ready'
        with self.assertRaisesRegex(ValueError, 'disconnected'):
            app.post('/api/tool-scene/transition', request)
