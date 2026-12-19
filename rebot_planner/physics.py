"""Offline SI rigid-body dynamics. No Hardware/MotorBridge/CAN import or I/O.

URDF inertials and production link frames are preserved. Collision certification
remains the production Tesseract planner's responsibility; this is free-space
dynamics, not a substitute workcell/contact model.
"""
from dataclasses import asdict, dataclass
import hashlib
import json
import xml.etree.ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from .gravity import up_vector
from .model import URDF, PROFILE, LOWER, UPPER, NAMES, ROOT, robot_root, tool_name, active_limits
from .tool_loads import tool_scene as validate_tool_scene, require_carried_load, identity as tool_identity


def digest(value):
    return hashlib.sha256(json.dumps(value, sort_keys=True, allow_nan=False).encode()).hexdigest()


def numbers(values):
    return " ".join(format(float(v), ".17g") for v in values)


def xyz(element, key="xyz"):
    return np.fromstring(element.get(key, "0 0 0"), sep=" ") if element is not None else np.zeros(3)


def quaternion(rpy):
    return numbers(np.roll(Rotation.from_euler("xyz", rpy).as_quat(), 1))


@dataclass(frozen=True)
class PhysicsParameters:
    # Assumptions, not fitted motor properties. Output-shaft kg m², including J7.
    armature: tuple = (.02, .03, .015, .002, .001, .001, .00003)
    mass_scale: float = 1.
    payload_kg: float = 0.
    payload_com_m: tuple = (0., 0., 0.)
    payload_radius_m: float = .025
    finger_m_per_rad: float = float(PROFILE["gripper"]["meters_per_motor_rad"])
    viscous: tuple = (.03, .05, .05, .01, .01, .01, .001)
    coulomb: tuple = (.05, .10, .10, .02, .02, .02, .001)
    timestep: float = .001

    def validate(self):
        scalars = (self.mass_scale, self.payload_kg, self.payload_radius_m,
                   self.finger_m_per_rad, self.timestep)
        if not np.all(np.isfinite(scalars)) or not .5 <= self.mass_scale <= 1.5:
            raise ValueError("Invalid mass scale")
        if not 0 <= self.payload_kg <= 1 or not 0 < self.payload_radius_m <= .2:
            raise ValueError("Invalid payload")
        if not .0001 <= self.finger_m_per_rad <= .05 or not .0001 <= self.timestep <= .002:
            raise ValueError("Invalid transmission or timestep")
        for name, length in (("armature", 7), ("viscous", 7), ("coulomb", 7)):
            a = np.asarray(getattr(self, name))
            if a.shape != (length,) or not np.isfinite(a).all() or np.any(a < 0):
                raise ValueError(f"Invalid {name}")
        if np.any(np.asarray(self.armature) <= 0):
            raise ValueError("Positive armature required")
        c = np.asarray(self.payload_com_m)
        if c.shape != (3,) or not np.isfinite(c).all() or np.linalg.norm(c) > .5:
            raise ValueError("Invalid payload COM")


def _gravity_profile(tool):
    return json.loads((ROOT / 'config/gravity.wingman.json').read_text()) if tool == 'wingman' else {}


def build_xml(parameters=PhysicsParameters(), *, tool="gripper", tool_scene=None, gravity_profile=None):
    parameters.validate()
    p = parameters
    tool = tool_name(tool)
    if gravity_profile is None:
        gravity_profile = _gravity_profile(tool)
    scene = validate_tool_scene(tool_scene, tool)
    require_carried_load(scene)
    if tool == 'wingman' and p.payload_kg:
        raise ValueError('Wingman uses the explicit attached assembly; generic payload would double-count it')
    source = robot_root(tool, scene)
    if tool == 'wingman':
        # The existing estimated robot-side mass/COM is retained. Its inertia
        # is an explicit uniform-box approximation, not removed gripper data.
        load = gravity_profile['loads']['link6']
        manifest = json.loads((ROOT / 'public/robot/tools/wingman/manifest.json').read_text())
        bounds = np.array([p['bounds_m'] for p in manifest['parts'].values()])
        size = bounds[:, 1].max(0) - bounds[:, 0].min(0)
        diagonal = load['mass_kg'] / 12 * (sum(size**2) - size**2)
        inertia = ET.SubElement(source.find("link[@name='link6']"), 'inertial')
        ET.SubElement(inertia, 'origin', xyz=numbers(load['com_m']))
        ET.SubElement(inertia, 'mass', value=str(load['mass_kg']))
        ET.SubElement(inertia, 'inertia', ixx=str(diagonal[0]), iyy=str(diagonal[1]), izz=str(diagonal[2]), ixy='0', ixz='0', iyz='0')
    root = ET.Element("mujoco", model="rebot_whole_arm_v1")
    ET.SubElement(root, "compiler", angle="radian", inertiafromgeom="false", fusestatic="false")
    option = ET.SubElement(root, "option", timestep=str(p.timestep), gravity=numbers(-9.81 * up_vector(gravity_profile)),
                           integrator="implicitfast", tolerance="1e-12", iterations="100")
    ET.SubElement(option, "flag", energy="enable")
    world = ET.SubElement(root, "worldbody")
    bodies = {}
    joints = {j.find("child").get("link"): j for j in source.findall("joint")}
    links = {l.get("name"): l for l in source.findall("link")}
    tendon = ET.SubElement(root, "tendon")
    for name, link in links.items():
        joint = joints.get(name)
        parent = world if joint is None else bodies[joint.find("parent").get("link")]
        attributes = {"name": name}
        if joint is not None:
            origin = joint.find("origin")
            rpy = PROFILE.get("cad_joint_origins", {}).get(joint.get("name"), {}).get("rpy", xyz(origin, "rpy"))
            attributes.update(pos=numbers(xyz(origin)), quat=quaternion(rpy))
        body = ET.SubElement(parent, "body", **attributes)
        bodies[name] = body
        inertial = link.find("inertial")
        if inertial is not None:
            origin = inertial.find("origin")
            tensor = inertial.find("inertia")
            inertia = np.array([[float(tensor.get("i"+a+b if a <= b else "i"+b+a))
                                 for b in "xyz"] for a in "xyz"])
            rotation = Rotation.from_euler("xyz", xyz(origin, "rpy")).as_matrix()
            inertia = rotation @ inertia @ rotation.T * p.mass_scale
            eigen = np.linalg.eigvalsh(inertia)
            if np.min(eigen) <= 0 or 2 * max(eigen) > sum(eigen) + 1e-12:
                raise ValueError(f"Invalid URDF inertia for {name}; never silently rebalance")
            ET.SubElement(body, "inertial", pos=numbers(xyz(origin)),
                          mass=str(float(inertial.find("mass").get("value")) * p.mass_scale),
                          fullinertia=numbers([*np.diag(inertia), inertia[0, 1], inertia[0, 2], inertia[1, 2]]))
        if joint is not None and joint.get("type") != "fixed":
            index = NAMES.index(joint.get("name")); motor = min(index, 6)
            armature = (p.armature[motor] if index < 6 else p.armature[6] / p.finger_m_per_rad**2 / 2)
            scale = 1 if index < 6 else 1 / p.finger_m_per_rad**2 / 2
            ET.SubElement(body, "joint", name=joint.get("name"),
                          type="hinge" if index < 6 else "slide", axis=joint.find("axis").get("xyz"),
                          range=numbers([LOWER[motor], UPPER[motor]]), limited="true",
                          solreflimit="0.002 1", solimplimit="0.9999 0.9999 0.001",
                          armature=str(armature), damping=str(p.viscous[motor] * scale),
                          frictionloss=str(p.coulomb[motor] * (1 if index < 6 else 1/p.finger_m_per_rad/2)))
    tcp_link = 'tool_tcp' if scene and scene['attachment'] == 'attached' else ('wingman_tcp' if tool == 'wingman' else 'gripper_end')
    ET.SubElement(bodies[tcp_link], "site", name="tcp", pos="0 0 0", size="0.003")
    if p.payload_kg:
        payload = ET.SubElement(bodies["gripper_end"], "body", name="payload", pos=numbers(p.payload_com_m))
        ET.SubElement(payload, "inertial", pos="0 0 0", mass=str(p.payload_kg),
                      diaginertia=numbers([.4*p.payload_kg*p.payload_radius_m**2]*3))
    if tool == 'gripper':
        fingers = ET.SubElement(tendon, "fixed", name="finger_mean")
        for name in NAMES[6:]:
            ET.SubElement(fingers, "joint", joint=name, coef="0.5")
        equality = ET.SubElement(root, "equality")
        ET.SubElement(equality, "joint", joint1=NAMES[7], joint2=NAMES[6], polycoef="0 1 0 0 0",
                      solref="0.002 1", solimp="0.9999 0.9999 0.001")
    actuators = ET.SubElement(root, "actuator")
    for i in range(6 if tool == "wingman" else 7):
        transmission = {"joint": NAMES[i]} if i < 6 else {"tendon": "finger_mean"}
        maximum = (36 if i < 3 else 14) / (1 if i < 6 else p.finger_m_per_rad)
        ET.SubElement(actuators, "general", name=f"servo{i+1}", **transmission,
                      gaintype="fixed", biastype="affine", gainprm="1", biasprm="0 0 0",
                      forcelimited="true", forcerange=numbers([-maximum, maximum]))
    return ET.tostring(root, encoding="unicode")


class ArmPhysics:
    """Offline rigid-body kinematics, inertia, gravity and inverse dynamics."""
    def __init__(self, parameters=PhysicsParameters(), *, tool="gripper", tool_scene=None):
        import mujoco
        self.mj = mujoco
        self.parameters = parameters
        self.tool = tool_name(tool)
        self.tool_scene = validate_tool_scene(tool_scene, tool)
        profile = _gravity_profile(self.tool)
        self.xml = build_xml(parameters, tool=tool, tool_scene=self.tool_scene, gravity_profile=profile)
        self.model = mujoco.MjModel.from_xml_string(self.xml)
        self.data = mujoco.MjData(self.model)
        corrections = profile.get('link_moment_corrections', {})
        self.moments = [(self.model.body(name).id, np.asarray(moment) * parameters.mass_scale)
                        for name, moment in corrections.items()]
        self.link_indices = np.array([self.model.joint(n).qposadr[0] for n in (NAMES[:6] if tool == "wingman" else NAMES)])
        self.B = np.zeros((self.model.nv, 7))
        self.B[self.link_indices[:6], np.arange(6)] = 1
        if tool == "gripper":
            self.B[self.link_indices[6:], 6] = 1
        self.identity = {"tool": tool, "tool_scene": self.tool_scene,
                         "link_moment_corrections": corrections,
                         "tool_identity": tool_identity(self.tool_scene),
                         "wingman_wrist_inertia": 'Estimated mass/COM from gravity profile; uniform bounding-box inertia surrogate, not measured' if tool == 'wingman' else None,
                         "version": "rebot-physics-v1", "mujoco": mujoco.__version__,
                         "urdf_sha256": hashlib.sha256(URDF.read_bytes()).hexdigest(),
                         "profile": digest(PROFILE), "joint_limits": active_limits(), "parameters": asdict(parameters),
                         "mjcf_sha256": hashlib.sha256(self.xml.encode()).hexdigest()}

    def set_state(self, q, velocity=None):
        q = np.asarray(q, dtype=float)
        velocity = np.zeros(7) if velocity is None else np.asarray(velocity, dtype=float)
        if q.shape != (7,) or velocity.shape != (7,) or not np.isfinite([q, velocity]).all():
            raise ValueError("Finite seven-coordinate state required")
        if self.tool == 'wingman' and (q[6] != 0 or velocity[6] != 0):
            raise ValueError('Wingman legacy J7 slot must be zero')
        self.data.qpos[:] = self.B @ q
        self.data.qvel[:] = self.B @ velocity
        self.mj.mj_forward(self.model, self.data)


    def tcp(self, offset=None):
        site = self.data.site("tcp")
        rotation = site.xmat.reshape(3, 3)
        return site.xpos.copy() + rotation @ (np.zeros(3) if offset is None else offset), rotation.copy()

    def _world_moments(self):
        # Static fits correct potential energy and its gradient only. They
        # provide no evidence for changing inertia or adding drive offsets.
        for body, moment in self.moments:
            yield body, self.data.xmat[body].reshape(3, 3) @ moment

    def dynamics(self, q, velocity=None):
        self.set_state(q, velocity)
        full = np.empty((self.model.nv, self.model.nv))
        self.mj.mj_fullM(self.model, full, self.data.qM)
        bias = self.data.qfrc_bias.copy()
        for body, moment in self._world_moments():
            torque = np.cross(moment, -self.model.opt.gravity)
            self.mj.mj_applyFT(self.model, self.data, np.zeros(3), torque, self.data.xpos[body], body, bias)
        return self.B.T @ full @ self.B, self.B.T @ bias

    def inverse(self, q, velocity, acceleration):
        mass, bias = self.dynamics(q, velocity)
        acceleration = np.asarray(acceleration, dtype=float)
        if acceleration.shape != (7,) or not np.isfinite(acceleration).all():
            raise ValueError("Finite seven-coordinate acceleration required")
        if self.tool == 'wingman' and acceleration[6] != 0:
            raise ValueError('Wingman legacy J7 acceleration must be zero')
        # Rigid inertia + Coriolis/centrifugal + gravity. No invented friction cancellation.
        return mass @ acceleration + bias


    def energy(self, q):
        self.set_state(q)
        self.mj.mj_energyPos(self.model, self.data)
        correction = sum(moment @ -self.model.opt.gravity for _, moment in self._world_moments())
        return float(self.data.energy[0] + correction)
