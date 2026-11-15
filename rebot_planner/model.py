from pathlib import Path
import copy
import json
import xml.etree.ElementTree as ET
import numpy as np

ROOT = Path(__file__).resolve().parents[1]
URDF = ROOT / "public/robot/urdf/ReBot_Arm_RS.urdf"
NAMES = [f"joint{i}" for i in range(1, 7)] + ["gripper_joint1", "gripper_joint2"]
LOWER = np.array([-2.8, 0, 0, -1.57, -1.57, -3.14, 0.0])
UPPER = np.array([2.8, 3.14, 3.14, 1.57, 1.57, 3.14, 0.05])
VELOCITY = np.array([0.25] * 6 + [0.01])
ACCELERATION = np.array([0.5] * 6 + [0.02])
HOME = [0, 1.2, 1.6, 0, 0, 0, 0.025]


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
        raise ValueError("Pose exceeds the B601-RS URDF joint limits")
    return q


def bounded(value, low, high, label):
    try:
        n = float(value)
    except (ValueError, TypeError):
        raise ValueError(f"{label} must be numeric") from None
    if not np.isfinite(n) or not low <= n <= high:
        raise ValueError(f"{label} must be between {low} and {high}")
    return n


def model_xml(obstacles):
    tree = ET.parse(URDF)
    root = tree.getroot()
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
    # Exclude only actual connected parts, plus the fixed gripper assembly.
    pairs = [
        (j.find("parent").get("link"), j.find("child").get("link"))
        for j in root.findall("joint")
    ]
    pairs += [
        ("link6", "gripper_left"),
        ("link6", "gripper_right"),
        ("base_link", "floor"),
    ]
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
    items = [{"name": "floor", "center": [0, 0, -0.055], "size": [4, 4, 0.1]}]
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
    def __init__(self, obstacles=None):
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
        )

        ensure_configured()
        self.locator = GeneralResourceLocator()
        xml, semantic = model_xml(obstacles or [])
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
            + ["gripper_end", "gripper_left", "gripper_right"]
        )
        margins = CollisionMarginData(0.002)
        # The factory folded pose and fully closed fingers have sub-mm CAD
        # clearances. Use zero extra margin only for these assembly pairs;
        # actual intersections remain checked. Other pairs keep 2 mm.
        margins.setPairCollisionMargin("link2", "link5", 0.0)
        margins.setPairCollisionMargin("gripper_left", "gripper_right", 0.0)
        self.manager.setCollisionMarginData(margins)
        self.request = ContactRequest(ContactTestType_ALL)
        self.request.calculate_distance = True
        self.request.calculate_penetration = True

    def state(self, q):
        return self.env.getStateByNamesAndValues(
            NAMES, np.array([*q[:6], q[6], q[6]], dtype=np.float64)
        )

    def tcp(self, q):
        return self.state(q).link_transforms["gripper_end"].translation().tolist()

    def collision(self, q):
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
            return f"{c.link_names[0]} / {c.link_names[1]} ({detail})"
        return None

    def ik(self, target, seed):
        from scipy.optimize import least_squares

        target = np.asarray(target, dtype=float)
        if (
            target.shape != (3,)
            or not np.all(np.isfinite(target))
            or np.linalg.norm(target) > 2
        ):
            raise ValueError("Enter a finite XYZ target within 2 meters")
        seed = vector(seed)
        rng = np.random.default_rng(42)
        for attempt in range(12):
            start = seed[:6] if attempt == 0 else rng.uniform(LOWER[:6], UPPER[:6])
            fit = least_squares(
                lambda x: np.array(self.tcp([*x, seed[6]])) - target,
                start,
                bounds=(LOWER[:6], UPPER[:6]),
                max_nfev=180,
                diff_step=1e-5,
            )
            q = np.array([*fit.x, seed[6]])
            if np.linalg.norm(fit.fun) < 0.002 and not self.collision(q):
                return q.tolist()
        raise ValueError(
            "No collision-free position IK solution found; change the target or seed pose"
        )
