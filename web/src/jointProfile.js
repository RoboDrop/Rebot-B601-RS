import { LOW, HIGH } from "./document.js";
import * as THREE from "three";
import profile from "../../public/robot/joint_profile.json" with { type: "json" };

// Apply before posing: encoder angles stay unchanged, including saved projects.
// The same fixed URDF origins are applied by model_xml in the planner.
export function applyJointLimits(robot) {
  const names = [...Array.from({ length: 6 }, (_, i) => `joint${i + 1}`),
    "gripper_joint1", "gripper_joint2"];
  names.forEach((name, i) => {
    const joint = robot.joints[name];
    if (!joint) return;
    joint.limit.lower = LOW[Math.min(i, 6)];
    joint.limit.upper = HIGH[Math.min(i, 6)];
  });
}

export function applyJointProfile(robot) {
  applyJointLimits(robot);
  for (const [name, alignment] of Object.entries(profile.cad_joint_origins ?? {})) {
    const joint = robot.joints[name];
    joint.quaternion.setFromEuler(new THREE.Euler(...alignment.rpy, "ZYX"));
    joint.origQuaternion = joint.quaternion.clone();
    joint.origPosition = joint.position.clone();
    joint.matrixWorldNeedsUpdate = true;
  }
}
