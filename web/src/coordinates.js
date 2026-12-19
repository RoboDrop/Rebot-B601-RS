import { Euler, Matrix4, Vector3 } from "three";
import urdf from "../../public/robot/urdf/ReBot_Arm_RS.urdf?raw";
import profile from "../../public/robot/joint_profile.json" with { type: "json" };
import wingman from "../../public/robot/tools/wingman/manifest.json" with { type: "json" };

// Read only the fixed transforms and axes of the bundled arm. No mesh loading,
// scene mutation, or travel-limit clamping when comparing two recorded poses.
function fixedFrame(xyz, rpy) {
  return new Matrix4().makeRotationFromEuler(new Euler(...rpy, "ZYX")).setPosition(...xyz);
}

const joints = new Map();
for (const [, name, body] of urdf.matchAll(/<joint\s+name="([^"]+)"[^>]*>([\s\S]*?)<\/joint>/g)) {
  const numbers = text => text.trim().split(/\s+/).map(Number);
  const [, xyz, rpy] = /<origin\s+xyz="([^"]+)"\s+rpy="([^"]+)"/.exec(body);
  const axis = /<axis\s+xyz="([^"]+)"/.exec(body);
  joints.set(name, {
    origin: fixedFrame(numbers(xyz), profile.cad_joint_origins?.[name]?.rpy ?? numbers(rpy)),
    axis: axis && new Vector3(...numbers(axis[1])).normalize(),
  });
}
const chain = Array.from({ length: 6 }, (_, i) => joints.get(`joint${i + 1}`));
const ends = {
  gripper: joints.get("j_gripper_end").origin,
  wingman: fixedFrame(wingman.tcp.xyz, wingman.tcp.rpy),
};

function poseTransform(q, tool) {
  const pose = new Matrix4(), rotation = new Matrix4();
  chain.forEach(({ origin, axis }, i) => pose.multiply(origin).multiply(rotation.makeRotationAxis(axis, q[i])));
  return pose.multiply(ends[tool]);
}

// Coordinates refer to the Wingman coupling or gripper TCP, in meters.
// A move holds orientation, even if the two measured poses differ in rotation.
export function posePosition(q, tool) {
  return new Vector3().setFromMatrixPosition(poseTransform(q, tool)).toArray();
}

export function poseDelta(fromQ, toQ, tool, frame = "tool") {
  const from = poseTransform(fromQ, tool);
  const point = new Vector3(...posePosition(toQ, tool));
  if (frame === "tool") return point.applyMatrix4(from.invert()).toArray();
  if (frame === "base") return point.sub(new Vector3().setFromMatrixPosition(from)).toArray();
  throw Error("Move frame must be tool or base");
}
