from pathlib import Path
import copy
import json
import time
import xml.etree.ElementTree as ET
import numpy as np
from scipy.spatial.transform import Rotation
from .tool_loads import tool_scene as validate_tool_scene, CATALOGUE, carried_load

ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / "public/robot/urdf/ReBot_Arm_RS.urdf"
NAMES = [f"joint{i}" for i in range(1, 7)] + ["gripper_joint1", "gripper_joint2"]
PROFILE = json.loads((ROOT / "public/robot/joint_profile.json").read_text())
LOWER = np.array(PROFILE["lower"], dtype=float)
UPPER = np.array(PROFILE["upper"], dtype=float)
VELOCITY = np.array([0.25] * 6 + [0.01])
ACCELERATION = np.array([0.5] * 6 + [0.02])
HOME = [0, 1.2, 1.6, 0, 0, 0, 0.025]
SELF_COLLISION_TOLERANCE_M = 0.0005
# Released at folded Home, the wrist settles at J4 = -0.0030 rad with the J4 motor
# resting on J2; the CAD reports that physical contact as 0.504 mm link2/link5
# overlap (0.063 mm per mrad of J4). Operator directed 2026-12-03 that this rest
# is not a self-collision. 0.7 mm covers the rest plus ~3 mrad of settling.
LINK2_LINK5_REST_CONTACT_M = 0.0007
REST_CONTACT_EVIDENCE = "docs/hardware/folded-home-rest-contact-2026-12-03.json"
TOOLS = {"gripper": {"name": "Parallel gripper", "motor_count": 7, "tcp": "gripper_end"},
         "wingman": {"name": "Wingman · adapter v2 + robot side", "motor_count": 6, "tcp": "wingman_tcp"}}


def tool_name(value="gripper"):
    if not isinstance(value, str) or value not in TOOLS:
        raise ValueError("Choose gripper or wingman tool configuration")
    return value


def tool_pose(q, tool):
    """Keep the legacy pose slot for saved projects; absent J7 has no motion."""
    q = vector(q).copy()
    if tool_name(tool) == "wingman":
        q[6] = 0.
    return q


def robot_root(tool="gripper", tool_scene=None):
    scene = validate_tool_scene(tool_scene, tool)
    root = ET.parse(URDF).getroot()
    if tool_name(tool) == "wingman":
        for element in list(root):
            if element.get("name") in ("gripper_end", "gripper_left", "gripper_right",
                    "j_gripper_end", "gripper_joint1", "gripper_joint2"):
                root.remove(element)
        link = root.find("link[@name='link6']")
        root.remove(link)
        # Complete rigid output assembly, including the retained J6 rotor.
        assembly = ET.parse(ROOT / "public/robot/tools/wingman/assembly.urdf").getroot()
        root.extend(list(assembly))
        if scene:
            add_tool_scene(root, scene)
    return root


def coupling_transform(q):
    """Pure FK of the commissioned chain, also used to freeze the rack datum.

    Deliberately does not bound or clip saved evidence to active travel limits.
    """
    root = robot_root('wingman')
    frames = {'base_link': np.eye(4)}
    for joint in root.findall('joint'):
        parent = joint.find('parent').get('link')
        origin = joint.find('origin')
        transform = np.eye(4)
        transform[:3, 3] = np.fromstring(origin.get('xyz', '0 0 0'), sep=' ')
        rpy = PROFILE.get('cad_joint_origins', {}).get(joint.get('name'), {}).get('rpy')
        rpy = rpy if rpy is not None else np.fromstring(origin.get('rpy', '0 0 0'), sep=' ')
        transform[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
        if joint.get('name') in NAMES[:6]:
            axis = np.fromstring(joint.find('axis').get('xyz'), sep=' ')
            transform[:3, :3] = transform[:3, :3] @ Rotation.from_rotvec(axis * q[NAMES.index(joint.get('name'))]).as_matrix()
        frames[joint.find('child').get('link')] = frames[parent] @ transform
    return frames['wingman_tcp']


def add_tool_scene(root, scene):
    dock = coupling_transform(scene['dock']['q'])
    colors = {'holder': '.35 .42 .48 1', 'tool_side': '.65 .68 .72 1',
              'saddle': '.725 .835 .118 1', 'cradle': '.725 .835 .118 1', 'pipette': '.92 .93 .95 1'}
    def part_link(name, parts, parent, frame):
        link = ET.SubElement(root, 'link', name=name)
        for part in parts:
            geometries = [('visual', part+'.stl')] + [('collision', filename) for filename in CATALOGUE['parts'][part]['collision_files']]
            for kind, filename in geometries:
                item = ET.SubElement(link, kind)
                mesh = ET.SubElement(ET.SubElement(item, 'geometry'), 'mesh',
                                     filename=f'../tools/wingman/attachments/{filename}')
                if kind == 'visual':
                    ET.SubElement(ET.SubElement(item, 'material', name=part), 'color', rgba=colors[part])
        joint = ET.SubElement(root, 'joint', name=name+'_fixed', type='fixed')
        ET.SubElement(joint, 'parent', link=parent)
        ET.SubElement(joint, 'child', link=name)
        ET.SubElement(joint, 'origin', xyz=' '.join(map(str, frame[:3, 3])),
                      rpy=' '.join(map(str, Rotation.from_matrix(frame[:3, :3]).as_euler('xyz'))))
        return link
    part_link('tool_holder', ['holder'], 'base_link', dock)
    attached = scene['attachment'] == 'attached'
    coupling = root.find("joint[@name='wingman_tcp_fixed']/origin")
    wrist = np.eye(4)
    wrist[:3, 3] = np.fromstring(coupling.get('xyz'), sep=' ')
    wrist[:3, :3] = Rotation.from_euler('xyz', np.fromstring(coupling.get('rpy'), sep=' ')).as_matrix()
    link = part_link('wingman_payload' if attached else 'docked_tool',
                    CATALOGUE['configurations'][scene['configuration']]['parts'],
                    'link6' if attached else 'base_link', wrist if attached else dock)
    load = carried_load(scene)
    if load:
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass', value=str(load['mass_kg']))
        ET.SubElement(inertial, 'origin', xyz=' '.join(map(str, load['com_m'])), rpy='0 0 0')
        tensor = np.array(load['inertia_kg_m2'])
        ET.SubElement(inertial, 'inertia', **{'i'+a+b: str(tensor[i, j]) for i, a in enumerate('xyz') for j, b in enumerate('xyz') if i <= j})
    if attached:
        part_link('tool_tcp', [], 'wingman_payload', np.eye(4))
        root.find("joint[@name='tool_tcp_fixed']/origin").set('xyz', ' '.join(map(str, scene['tcp_m'])))
    root.set('xmlns:tesseract', 'http://wiki.ros.org/tesseract')


def validate_limits(limits):
    """Local measured travel overrides; CAD origins remain commissioned."""
    try:
        lower, upper = np.asarray(limits["lower"], dtype=float), np.asarray(limits["upper"], dtype=float)
    except (KeyError, TypeError, ValueError):
        raise ValueError("Joint limits need seven lower and upper values") from None
    if (lower.shape != (7,) or upper.shape != (7,) or not np.all(np.isfinite([lower, upper]))
            or np.any(lower >= upper) or np.any(np.abs([lower[:6], upper[:6]]) > 8 * np.pi)
            or lower[6] != 0 or upper[6] != .05):
        raise ValueError("Invalid measured joint limits; J7 is nominal 0–50 mm finger travel")
    return lower, upper


def active_limits():
    return {"lower": LOWER.tolist(), "upper": UPPER.tolist()}


def configure_limits(limits=None):
    # Update in place: planner modules hold references to these arrays. The
    # application owns the planning lock and rebuilds geometry after changes.
    lower, upper = validate_limits(PROFILE if limits is None else limits)
    LOWER[:], UPPER[:] = lower, upper


def vector(raw):
    try:
        q = np.asarray(raw, dtype=float)
    except (ValueError, TypeError):
        raise ValueError("Pose must contain seven numeric values") from None
    if q.shape != (7,) or not np.all(np.isfinite(q)):
        raise ValueError(
            "Pose must contain seven finite values: J1–J6 radians and finger travel meters"
        )
    if np.any(q < LOWER - 1e-9) or np.any(q > UPPER + 1e-9):
        raise ValueError("Pose exceeds this Rebot's measured joint limits")
    return q


def bounded(value, low, high, label):
    try:
        n = float(value)
    except (ValueError, TypeError):
        raise ValueError(f"{label} must be numeric") from None
    if not np.isfinite(n) or not low <= n <= high:
        raise ValueError(f"{label} must be between {low} and {high}")
    return n


def tool_offset_vector(raw):
    """Offset in meters along the selected TCP frame's local axes."""
    if raw is None:
        return np.zeros(3)
    try:
        offset = np.asarray(raw, dtype=float)
    except (TypeError, ValueError, OverflowError):
        raise ValueError("Tool offset needs three finite meter values within 0.5 m") from None
    if (
        offset.shape != (3,) or not np.all(np.isfinite(offset))
        or np.any(np.abs(offset) > 0.5) or np.linalg.norm(offset) > 0.5
    ):
        raise ValueError("Tool offset needs three finite meter values within 0.5 m")
    return offset


def cartesian_target(target):
    """Parse a robot-base pose with a unit XYZW quaternion."""
    if not isinstance(target, dict):
        raise ValueError("Cartesian target requires xyz and quaternion")
    try:
        xyz = np.asarray(target.get("xyz"), dtype=float)
        quaternion = np.asarray(target.get("quaternion"), dtype=float)
    except (TypeError, ValueError, OverflowError):
        raise ValueError("Cartesian target requires numeric xyz and quaternion") from None
    if (
        xyz.shape != (3,) or not np.all(np.isfinite(xyz))
        or np.any(np.abs(xyz) > 2) or np.linalg.norm(xyz) > 2
    ):
        raise ValueError("Cartesian target xyz needs three finite meter values within 2 m")
    if (
        quaternion.shape != (4,) or not np.all(np.isfinite(quaternion))
        or np.any(np.abs(quaternion) > 1.001)
        or not np.isclose(np.linalg.norm(quaternion), 1, rtol=0, atol=0.001)
    ):
        raise ValueError("Cartesian target quaternion must be unit length in xyzw order")
    return xyz, Rotation.from_quat(quaternion)


def model_xml(obstacles, tool="gripper", tool_scene=None):
    root = robot_root(tool, tool_scene)
    # Keep motor/encoder and saved-pose coordinates unchanged. Apply the
    # measured model references in the joints' fixed parent transforms.
    for name, alignment in PROFILE.get("cad_joint_origins", {}).items():
        origin = root.find(f"joint[@name='{name}']/origin")
        origin.set("rpy", " ".join(map(str, alignment["rpy"])))
    for i, name in enumerate(NAMES):
        limit = root.find(f"joint[@name='{name}']/limit")
        if limit is None:
            continue
        index = min(i, 6)
        limit.set("lower", str(LOWER[index]))
        limit.set("upper", str(UPPER[index]))
    for link in root.findall("link"):
        for visual in link.findall("visual"):
            link.remove(visual)
    for mesh in root.iter("mesh"):
        mesh.set(
            "filename", "file://" + str((URDF.parent / mesh.get("filename")).resolve())
        )
    # One hull for an entire CAD assembly fills its recesses. Split the CAD's
    # disconnected shells and enclose each shell in its own convex hull instead.
    parts_dir = ROOT / "public/robot/collision_parts"
    for name, record in json.loads((parts_dir / "manifest.json").read_text()).items():
        link = root.find(f"link[@name='{name}']")
        if link is None or (tool == "wingman" and name == "link6"):
            continue
        original = link.find("collision")
        link.remove(original)
        for filename in record["parts"]:
            collision = copy.deepcopy(original)
            mesh = collision.find("geometry/mesh")
            mesh.set("filename", "file://" + str(parts_dir / filename))
            if filename.endswith("_exact.stl"):
                mesh.set("tesseract:make_convex", "false")
            link.append(collision)
    # CAD collision meshes are convexified by the Tesseract Bullet manager.
    # Preserve connected-assembly exclusions when separating mating geometry.
    pairs = [
        (j.find("parent").get("link"), j.find("child").get("link"))
        for j in root.findall("joint")
    ]
    pairs += [] if tool == "wingman" else [
        ("link6", "gripper_left"),
        ("link6", "gripper_right"),
    ]
    mating_pairs = []
    if tool == "wingman" and tool_scene:
        # Collision-only children keep the original visual, load and TCP frames.
        # Never waive a whole payload or wrist just to allow changer contact.
        split_links = {}
        def separate(parent, name, filenames):
            source = root.find(f"link[@name='{parent}']")
            child = ET.SubElement(root, "link", name=name)
            for collision in list(source.findall("collision")):
                filename = Path(collision.find("geometry/mesh").get("filename")).name
                if filename in filenames:
                    source.remove(collision)
                    child.append(collision)
            if not child.findall("collision"):
                raise ValueError(f"Missing tool-changer collision geometry for {name}")
            joint = ET.SubElement(root, "joint", name=name+"_fixed", type="fixed")
            ET.SubElement(joint, "parent", link=parent)
            ET.SubElement(joint, "child", link=name)
            ET.SubElement(joint, "origin", xyz="0 0 0", rpy="0 0 0")
            split_links[parent] = [parent, name]

        separate("link6", "wingman_changer", {"adapter_collision.stl", "robot_side_collision.stl"})
        payload = "wingman_payload" if tool_scene["attachment"] == "attached" else "docked_tool"
        separate(payload, "wingman_tool_side", set(CATALOGUE["parts"]["tool_side"]["collision_files"]))
        pairs = [(first, second) for a, b in pairs
                 for first in split_links.get(a, [a]) for second in split_links.get(b, [b])]
        pairs += [(parent, children[1]) for parent, children in split_links.items()]
        mating = ["tool_holder", "wingman_changer", "wingman_tool_side"]
        mating_pairs = [(first, second) for i, first in enumerate(mating) for second in mating[i+1:]]

    root.set("name", "rebot_rs")
    root.set("xmlns:tesseract", "http://wiki.ros.org/tesseract")
    root.set("tesseract:make_convex", "true")
    srdf = ET.Element("robot", name="rebot_rs")
    ET.SubElement(
        srdf,
        "contact_managers_plugin_config",
        filename="package://tesseract_support/urdf/contact_manager_plugins.yaml",
    )
    for a, b in pairs:
        ET.SubElement(
            srdf, "disable_collisions", link1=a, link2=b, reason="Connected assembly"
        )
    for a, b in mating_pairs:
        ET.SubElement(srdf, "disable_collisions", link1=a, link2=b,
                      reason="Tool-changer mating contact")
    # The reference grid is not a measured table/ground obstacle.
    items = []
    if not isinstance(obstacles, list) or len(obstacles) > 20:
        raise ValueError("Use at most 20 box obstacles")
    for i, obstacle in enumerate(obstacles):
        if not isinstance(obstacle, dict):
            raise ValueError("Invalid obstacle")
        if not obstacle.get("enabled", True):
            continue
        center = np.asarray(obstacle.get("center"), dtype=float)
        size = np.asarray(obstacle.get("size"), dtype=float)
        if (
            center.shape != (3,)
            or size.shape != (3,)
            or not np.all(np.isfinite([center, size]))
        ):
            raise ValueError("Box center and size must have three finite values")
        if np.any(size < 0.005) or np.any(size > 3) or np.any(np.abs(center) > 3):
            raise ValueError("Box sizes must be 5–3000 mm and positions within 3 m")
        items.append(
            {
                "name": f"obstacle_{i + 1}",
                "center": center.tolist(),
                "size": size.tolist(),
            }
        )
    for box in items:
        link = ET.SubElement(root, "link", name=box["name"])
        col = ET.SubElement(link, "collision")
        geo = ET.SubElement(col, "geometry")
        ET.SubElement(geo, "box", size=" ".join(map(str, box["size"])))
        joint = ET.SubElement(root, "joint", name=box["name"] + "_fixed", type="fixed")
        ET.SubElement(joint, "parent", link="base_link")
        ET.SubElement(joint, "child", link=box["name"])
        ET.SubElement(joint, "origin", xyz=" ".join(map(str, box["center"])))
    return ET.tostring(root, encoding="unicode"), ET.tostring(srdf, encoding="unicode")


class RobotModel:
    def __init__(self, obstacles=None, tool="gripper", tool_scene=None):
        from tesseract_robotics import ensure_configured
        from tesseract_robotics.tesseract_common import (
            GeneralResourceLocator,
            CollisionMarginData,
        )
        from tesseract_robotics.tesseract_environment import Environment
        from tesseract_robotics.tesseract_urdf import parseURDFString
        from tesseract_robotics.tesseract_srdf import SRDFModel
        from tesseract_robotics.tesseract_collision import (
            ContactRequest,
            ContactTestType_ALL,
            ContactTestType_FIRST,
        )

        ensure_configured()
        self.locator = GeneralResourceLocator()
        self.tool = tool_name(tool)
        self.tool_scene = validate_tool_scene(tool_scene, self.tool)
        attached = self.tool_scene and self.tool_scene['attachment'] == 'attached'
        self.tcp_link = 'tool_tcp' if attached else TOOLS[self.tool]["tcp"]
        xml, semantic = model_xml(obstacles or [], self.tool, self.tool_scene)
        graph = parseURDFString(xml, self.locator)
        srdf = SRDFModel()
        srdf.initString(graph, semantic, self.locator)
        self.env = Environment()
        if not self.env.init(graph, srdf):
            raise RuntimeError("Unable to load the B601-RS collision model")
        self.manager = self.env.getDiscreteContactManager()
        if self.manager is None:
            raise RuntimeError("Tesseract collision manager unavailable")
        self.manager.setActiveCollisionObjects(
            ["link" + str(i) for i in range(1, 7)]
            + (["gripper_end", "gripper_left", "gripper_right"] if self.tool == "gripper" else [])
            + (["wingman_changer"] if self.tool_scene else [])
            + (["wingman_payload", "wingman_tool_side"] if attached else [])
        )
        margins = CollisionMarginData(0.002)
        # Operator-selected tolerance for shallow modeled self-contact. Apply
        # it in the native query so FIRST and ALL contacts, including isolated
        # workers, use the same threshold. Workcell obstacles retain 2 mm clearance.
        robot_links = ["base_link", *[f"link{i}" for i in range(1, 7)],
                       *(["gripper_end", "gripper_left", "gripper_right"] if self.tool == "gripper" else [])]
        if self.tool_scene:
            robot_links.append("wingman_changer")
        for i, first in enumerate(robot_links):
            for second in robot_links[i + 1:]:
                margins.setPairCollisionMargin(first, second, -SELF_COLLISION_TOLERANCE_M)
        # Measured folded-Home rest: the J4 motor physically rests on J2 (see
        # REST_CONTACT_EVIDENCE). Only this pair gets the wider allowance.
        margins.setPairCollisionMargin("link2", "link5", -LINK2_LINK5_REST_CONTACT_M)
        self.manager.setCollisionMarginData(margins)
        self.request = ContactRequest(ContactTestType_ALL)
        self.request.calculate_distance = True
        self.request.calculate_penetration = True
        self.collision_request = ContactRequest(ContactTestType_FIRST)
        # Every robot/robot pair has a negative penetration margin. With no workcell objects,
        # computing distances between separated CAD shells cannot affect the
        # collision decision and dominates dense Cartesian validation time.
        # Positive workcell margins DO require distance queries, even when the
        # objects do not touch. Keep the full signed query for diagnostics.
        self.collision_request.calculate_distance = any(
            name not in robot_links for name in self.manager.getCollisionObjects()
        )
        self.collision_request.calculate_penetration = True

    def state(self, q):
        return self.env.getStateByNamesAndValues(
            NAMES if self.tool == "gripper" else NAMES[:6],
            np.array([*q[:6], q[6], q[6]] if self.tool == "gripper" else q[:6], dtype=np.float64)
        )

    def tcp(self, q):
        return self.state(q).link_transforms[self.tcp_link].translation().tolist()

    def _tcp_transform(self, q, offset):
        frame = self.state(q).link_transforms[self.tcp_link]
        rotation = frame.rotation()
        return frame.translation() + rotation @ offset, Rotation.from_matrix(rotation)

    def tcp_pose(self, q, tool_offset=None):
        """Return position and orientation in the robot base frame."""
        xyz, rotation = self._tcp_transform(q, tool_offset_vector(tool_offset))
        return {"xyz": xyz.tolist(), "quaternion": rotation.as_quat().tolist()}

    def ik_pose(
        self, target, seed, tool_offset=None, *, position_tolerance=0.001,
        angular_tolerance=0.01, max_joint_delta=0.5, deadline=None, check_collision=True,
    ):
        """Solve a local, collision-free full pose with the gripper held fixed.

        Live sessions (operator decision 2026-12-03) pass check_collision=False.
        """
        from scipy.optimize import least_squares

        target_xyz, target_rotation = cartesian_target(target)
        inverse_target_rotation = target_rotation.inv()
        offset = tool_offset_vector(tool_offset)
        seed = tool_pose(seed, self.tool)
        position_tolerance = bounded(position_tolerance, 1e-7, 0.005, "Position tolerance")
        angular_tolerance = bounded(angular_tolerance, 1e-6, 0.05, "Angular tolerance")
        max_joint_delta = bounded(max_joint_delta, 1e-5, 0.5, "Maximum joint step")
        lower = np.maximum(LOWER[:6], seed[:6] - max_joint_delta)
        upper = np.minimum(UPPER[:6], seed[:6] + max_joint_delta)

        def residual(arm):
            if deadline is not None and time.monotonic() > deadline:
                raise ValueError("Cartesian planning exceeded its time budget")
            xyz, rotation = self._tcp_transform([*arm, seed[6]], offset)
            return np.concatenate((
                (xyz - target_xyz) / position_tolerance,
                (inverse_target_rotation * rotation).as_rotvec() / angular_tolerance,
            ))

        fit = least_squares(
            residual, np.clip(seed[:6], lower, upper), bounds=(lower, upper), max_nfev=60,
        )
        if np.linalg.norm(fit.fun[:3]) > 1 or np.linalg.norm(fit.fun[3:]) > 1:
            raise ValueError("Cartesian pose is unreachable near the seed within pose tolerances")
        q = [*fit.x.tolist(), float(seed[6])]
        hit = self.collision(q) if check_collision else None
        if hit:
            raise ValueError("Cartesian pose collides: " + hit)
        return q

    def collision(self, q):
        from tesseract_robotics.tesseract_collision import ContactResultMap

        self.manager.setCollisionObjectsTransform(self.state(q).link_transforms)
        result = ContactResultMap()
        self.manager.contactTest(result, self.collision_request)
        if result.empty():
            return None
        # Re-query only blocked states to preserve the deepest signed contact
        # and existing diagnostic text. Never accept a hit if reports disagree.
        report = self.collision_report(q)
        if report is None:
            raise RuntimeError("Collision detected but signed contact report is unavailable")
        return report["detail"]

    def collision_report(self, q):
        """Blocking contact with its full signed depth, after the self-contact tolerance."""
        from tesseract_robotics.tesseract_collision import (
            ContactResultMap,
            ContactResultVector,
        )

        self.manager.setCollisionObjectsTransform(self.state(q).link_transforms)
        result = ContactResultMap()
        self.manager.contactTest(result, self.request)
        contacts = ContactResultVector()
        result.flattenMoveResults(contacts)
        if len(contacts):
            # Bullet's contact order is not a severity order. The first contact
            # can round to -0.0 mm even when another part overlaps substantially.
            c = min(contacts, key=lambda contact: contact.distance)
            millimeters = abs(c.distance) * 1000
            amount = "<0.001" if 0 < millimeters < 0.001 else f"{millimeters:.3f}"
            if c.distance < 0:
                detail = f"{amount} mm overlap"
            elif c.distance == 0:
                detail = "touching"
            else:
                detail = f"{amount} mm clearance, inside collision margin"
            return {"detail": f"{c.link_names[0]} / {c.link_names[1]} ({detail})",
                    "distance_m": float(c.distance)}
        return None

    def ik(self, target, seed, *, check_collision=True):
        from scipy.optimize import least_squares

        target = np.asarray(target, dtype=float)
        if (
            target.shape != (3,)
            or not np.all(np.isfinite(target))
            or np.linalg.norm(target) > 2
        ):
            raise ValueError("Enter a finite XYZ target within 2 meters")
        seed = tool_pose(seed, self.tool)
        rng = np.random.default_rng(42)
        # Search outward from the current pose: the seed itself, then nearby
        # starts, then the whole range. Within a ring, keep the solution
        # closest to the seed so small XYZ edits do not flip the elbow or wrist.
        rings = [[seed[:6]],
                 [np.clip(seed[:6] + rng.normal(0, 0.15, 6), LOWER[:6], UPPER[:6]) for _ in range(4)],
                 [rng.uniform(LOWER[:6], UPPER[:6]) for _ in range(11)]]
        for starts in rings:
            found = []
            for start in starts:
                fit = least_squares(
                    lambda x: np.array(self.tcp([*x, seed[6]])) - target,
                    start,
                    bounds=(LOWER[:6], UPPER[:6]),
                    max_nfev=180,
                    diff_step=1e-5,
                )
                q = np.array([*fit.x, seed[6]])
                if np.linalg.norm(fit.fun) < 0.002 and not (check_collision and self.collision(q)):
                    found.append(q)
            if found:
                return min(found, key=lambda q: float(np.max(np.abs(q[:6] - seed[:6])))).tolist()
        raise ValueError(
            "No collision-free position IK solution found; change the target or seed pose"
        )
