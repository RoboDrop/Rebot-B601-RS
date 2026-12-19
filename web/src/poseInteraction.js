import * as THREE from "three";
import { LOW, HIGH } from "./document.js";

export function applyPose(robot, q, measured = false) {
  const set = (name, value) => {
    const joint = robot.joints[name];
    if (!joint) return;
    const previous = joint.ignoreLimits;
    // Display encoder feedback faithfully without changing editable limits.
    if (measured) joint.ignoreLimits = true;
    try { robot.setJointValue(name, value); }
    finally { joint.ignoreLimits = previous; }
  };
  q.slice(0, 6).forEach((v, i) => set(`joint${i + 1}`, v));
  set("gripper_joint1", q[6]);
  set("gripper_joint2", q[6]);
  robot.updateMatrixWorld(true);
}

// Quaternion log gives a continuous, world-space rotation error, including near ±π.
export function rotationError(current, target) {
  const delta = target.clone().multiply(current.clone().invert()).normalize();
  if (delta.w < 0) delta.set(-delta.x, -delta.y, -delta.z, -delta.w);
  const length = Math.hypot(delta.x, delta.y, delta.z);
  const scale = length < 1e-9 ? 2 : 2 * Math.atan2(length, delta.w) / length;
  return [delta.x * scale, delta.y * scale, delta.z * scale];
}

function linearSolve(matrix, rhs) {
  const a = matrix.map((row, i) => [...row, rhs[i]]);
  for (let i = 0; i < rhs.length; i++) {
    let pivot = i;
    for (let j = i + 1; j < rhs.length; j++) if (Math.abs(a[j][i]) > Math.abs(a[pivot][i])) pivot = j;
    [a[i], a[pivot]] = [a[pivot], a[i]];
    const divisor = a[i][i];
    if (Math.abs(divisor) < 1e-12) return rhs.map(() => 0);
    for (let k = i; k <= rhs.length; k++) a[i][k] /= divisor;
    for (let j = 0; j < rhs.length; j++) if (j !== i) {
      const factor = a[j][i];
      for (let k = i; k <= rhs.length; k++) a[j][k] -= factor * a[i][k];
    }
  }
  return a.map(row => row.at(-1));
}

// Damped least squares with bounded steps. Locks take priority over the drag goal.
export function solvePose(robot, seed, locks, goal = {}) {
  let q = [...seed];
  const residual = (values) => {
    applyPose(robot, values);
    const result = [];
    for (const [index, target] of locks) {
      result.push(...rotationError(robot.joints[`joint${index + 1}`].getWorldQuaternion(new THREE.Quaternion()), target).map(v => v * 8));
    }
    if (goal.position) result.push(...goal.position.clone().sub((goal.link ? robot.links[goal.link] : robot.joints[`joint${goal.index + 1}`]).getWorldPosition(new THREE.Vector3())).toArray());
    if (goal.angle !== undefined) result.push((goal.angle - values[goal.index]) * 0.25);
    return result;
  };
  let r = residual(q), cost = r.reduce((s, v) => s + v * v, 0);
  for (let iteration = 0; iteration < 45 && cost > 1e-12; iteration++) {
    const columns = Array.from({ length: 6 }, (_, i) => {
      const offset = [...q];
      const step = q[i] + 1e-5 <= HIGH[i] ? 1e-5 : -1e-5;
      offset[i] += step;
      return residual(offset).map((v, j) => (v - r[j]) / step);
    });
    const matrix = columns.map((a, i) => columns.map((b, j) => a.reduce((s, v, k) => s + v * b[k], 0) + (i === j ? 1e-5 : 0)));
    const delta = linearSolve(matrix, columns.map(a => -a.reduce((s, v, k) => s + v * r[k], 0)));
    let improved = false;
    for (const scale of [1, 0.5, 0.25, 0.1]) {
      const next = q.map((v, i) => i === 6 ? v : THREE.MathUtils.clamp(v + scale * THREE.MathUtils.clamp(delta[i], -0.15, 0.15), LOW[i], HIGH[i]));
      const nextR = residual(next), nextCost = nextR.reduce((s, v) => s + v * v, 0);
      if (nextCost < cost) { q = next; r = nextR; cost = nextCost; improved = true; break; }
    }
    if (!improved) break;
  }
  applyPose(robot, q);
  const valid = [...locks].every(([index, target]) => robot.joints[`joint${index + 1}`].getWorldQuaternion(new THREE.Quaternion()).angleTo(target) < 0.001);
  if (!valid) { applyPose(robot, seed); return [...seed]; }
  return q;
}

// Sample the same bounded solver used for editing, so guides omit angles that
// orientation locks cannot satisfy. These are kinematic guides, not collision checks.
export function gripperPose(q, travel) {
  const next = [...q];
  next[6] = THREE.MathUtils.clamp(travel, LOW[6], HIGH[6]);
  return next;
}

export function jointGuide(robot, q, locks, index, count = 49, finger = "gripper_joint1", anchor = new THREE.Vector3()) {
  if (index === 6) {
    const samples = [LOW[6], HIGH[6]].map(angle => {
      applyPose(robot, gripperPose(q, angle));
      return { angle, position: robot.joints[finger].localToWorld(anchor.clone()) };
    });
    applyPose(robot, q);
    return samples;
  }
  const joint = robot.joints[`joint${index + 1}`];
  const axis = joint.axis.clone().normalize();
  const radial = new THREE.Vector3(Math.abs(axis.x) < 0.8 ? 1 : 0, Math.abs(axis.x) < 0.8 ? 0 : 1, 0)
    .cross(axis).normalize().multiplyScalar(0.1);
  const samples = [];
  for (let n = 0; n < count; n++) {
    const angle = LOW[index] + (HIGH[index] - LOW[index]) * n / (count - 1);
    let values = [...q];
    if (locks.size) values = solvePose(robot, q, locks, { index, angle });
    else { values[index] = angle; applyPose(robot, values); }
    if (Math.abs(values[index] - angle) > 0.01) { samples.push(null); continue; }
    const position = index === 1 || index === 2
      ? robot.joints[`joint${index + 2}`].getWorldPosition(new THREE.Vector3())
      : radial.clone().applyQuaternion(joint.getWorldQuaternion(new THREE.Quaternion()))
        .add(joint.getWorldPosition(new THREE.Vector3()));
    samples.push({ angle, position });
  }
  applyPose(robot, q);
  return samples;
}

// A fixed-orientation offset translates the changer and any carried tip equally.
export function translateTool(robot, seed, locks, link, deltaMeters, frame = "tool") {
  if (!Array.isArray(deltaMeters) || deltaMeters.length !== 3 || !deltaMeters.every(Number.isFinite) ||
      !["tool", "base"].includes(frame) ||
      seed.some((v, i) => v < LOW[i] || v > HIGH[i])) return null;
  applyPose(robot, seed);
  const tcp = robot.links[link];
  const delta = new THREE.Vector3(...deltaMeters);
  if (frame === "tool") delta.applyQuaternion(tcp.getWorldQuaternion(new THREE.Quaternion()));
  const position = tcp.getWorldPosition(new THREE.Vector3()).add(delta);
  const orientation = robot.joints.joint6.getWorldQuaternion(new THREE.Quaternion());
  const fixed = new Map(locks);
  fixed.set(5, orientation);
  const result = solvePose(robot, seed, fixed, { link, position });
  const reached = tcp.getWorldPosition(new THREE.Vector3()).distanceTo(position) < 0.0001;
  applyPose(robot, seed);
  return reached ? result : null;
}
