import test from 'node:test';
import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import * as THREE from 'three';
import { createServer } from 'vite';
import { URDFRobot, URDFJoint } from 'urdf-loader/src/URDFClasses.js';
import { applyPose, solvePose, rotationError, jointGuide, gripperPose, translateTool } from '../web/src/poseInteraction.js';
import { applyJointProfile, applyJointLimits } from '../web/src/jointProfile.js';
import { HOME, HOME_REFERENCE, LOW, HIGH, setJointLimits } from '../web/src/document.js';

// Use the real model's joint transforms and Three/URDF kinematics without loading meshes.
function robotModel() {
  const xml = readFileSync(new URL('../public/robot/urdf/ReBot_Arm_RS.urdf', import.meta.url), 'utf8');
  const robot = new URDFRobot();
  robot.joints = {};
  const links = {};
  for (const [, name] of xml.matchAll(/<link\s+name="([^"]+)"/g)) links[name] = new THREE.Object3D();
  const numbers = text => text.split(/\s+/).map(Number);
  const children = new Set();
  for (const [, name, type, body] of xml.matchAll(/<joint\s+name="([^"]+)"\s+type="([^"]+)"[^>]*>([\s\S]*?)<\/joint>/g)) {
    const joint = new URDFJoint(); joint.name = name; joint.jointType = type;
    const parent = /<parent\s+link="([^"]+)"/.exec(body)[1];
    const child = /<child\s+link="([^"]+)"/.exec(body)[1];
    const origin = /<origin\s+xyz="([^"]+)"\s+rpy="([^"]+)"/.exec(body);
    joint.position.fromArray(numbers(origin[1]));
    joint.quaternion.setFromEuler(new THREE.Euler(...numbers(origin[2]), 'ZYX'));
    const axis = /<axis\s+xyz="([^"]+)"/.exec(body);
    if (axis) joint.axis.fromArray(numbers(axis[1]));
    joint.ignoreLimits = true;
    links[parent].add(joint); joint.add(links[child]); children.add(child);
    robot.joints[name] = joint;
  }
  for (const [name, link] of Object.entries(links)) if (!children.has(name)) robot.add(link);
  robot.links = links;
  applyJointProfile(robot);
  applyPose(robot, HOME);
  return robot;
}
const orientation = (robot, i) => robot.joints[`joint${i + 1}`].getWorldQuaternion(new THREE.Quaternion());

test('dragging an elbow reaches a nearby feasible position', () => {
  const robot = robotModel();
  const targetQ = [...HOME]; targetQ[0] += 0.1; targetQ[1] += 0.08;
  applyPose(robot, targetQ);
  const position = robot.joints.joint3.getWorldPosition(new THREE.Vector3());
  solvePose(robot, HOME, new Map(), { index: 2, position });
  assert.ok(robot.joints.joint3.getWorldPosition(new THREE.Vector3()).distanceTo(position) < 0.001);
});
test('tool world orientation stays fixed while the base rotates', () => {
  const robot = robotModel();
  const target = orientation(robot, 5);
  const result = solvePose(robot, HOME, new Map([[5, target]]), { index: 0, angle: 0.15 });
  assert.ok(result[0] > 0.1, 'base actually moves');
  assert.ok(orientation(robot, 5).angleTo(target) < 0.001);
  assert.equal(result[6], HOME[6]);
});
test('unreachable targets and conflicting locks respect limits and orientation', () => {
  const robot = robotModel();
  const locks = new Map([[0, orientation(robot, 0)], [5, orientation(robot, 5)]]);
  const result = solvePose(robot, HOME, locks, { index: 0, angle: 20 });
  result.forEach((n, i) => assert.ok(Number.isFinite(n) && n >= LOW[i] && n <= HIGH[i]));
  for (const [i, target] of locks) assert.ok(orientation(robot, i).angleTo(target) < 0.001);
});
test('quaternion error is invariant to quaternion sign', () => {
  const q = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(0, 0, 1), 3.13);
  const negative = new THREE.Quaternion(-q.x, -q.y, -q.z, -q.w);
  assert.ok(Math.hypot(...rotationError(q, negative)) < 1e-9);
});

test('wrist rotation changes the selected axis without changing finger travel', () => {
  const robot = robotModel();
  const result = solvePose(robot, HOME, new Map(), { index: 5, angle: 0.5 });
  assert.ok(Math.abs(result[5] - 0.5) < 0.001);
  for (let i = 0; i < 5; i++) assert.ok(Math.abs(result[i] - HOME[i]) < 1e-9);
  assert.equal(result[6], HOME[6]);
});
test('elbow dragging can move its downstream wrist pivot', () => {
  const robot = robotModel();
  const targetQ = [...HOME]; targetQ[2] -= 0.1;
  applyPose(robot, targetQ);
  const position = robot.joints.joint4.getWorldPosition(new THREE.Vector3());
  const result = solvePose(robot, HOME, new Map(), { index: 3, position });
  assert.ok(Math.abs(result[2] - HOME[2]) > 0.01);
  assert.ok(robot.joints.joint4.getWorldPosition(new THREE.Vector3()).distanceTo(position) < 0.001);
});

test('movement guides span joint limits and restore the displayed pose', () => {
  const robot = robotModel();
  const guide = jointGuide(robot, HOME, new Map(), 2);
  assert.equal(guide[0].angle, LOW[2]);
  assert.equal(guide.at(-1).angle, HIGH[2]);
  const first = guide[0].position;
  assert.ok(first.distanceTo(guide.at(-1).position) > 0.01);
  assert.ok(Math.abs(robot.joints.joint3.jointValue[0] - HOME[2]) < 1e-9);
});
test('locked base does not advertise a rotation it cannot perform', () => {
  const robot = robotModel();
  const locks = new Map([[0, orientation(robot, 0)]]);
  const guide = jointGuide(robot, HOME, locks, 0);
  assert.ok(guide.filter(Boolean).every(sample => Math.abs(sample.angle) < 0.01));
});

test('gripper width edits clamp finger travel without changing any arm joint', () => {
  for (const [travel, expected] of [[-0.2, 0], [0.04, 0.04], [0.2, 0.05]]) {
    const next = gripperPose(HOME, travel);
    assert.deepEqual(next.slice(0, 6), HOME.slice(0, 6));
    assert.equal(next[6], expected);
    assert.equal(HOME[6], 0.025);
  }
});
test('both finger guides follow their opposite opening axes and restore the pose', () => {
  const robot = robotModel();
  const left = jointGuide(robot, HOME, new Map(), 6, 49, 'gripper_joint1');
  const right = jointGuide(robot, HOME, new Map(), 6, 49, 'gripper_joint2');
  const a = left[1].position.clone().sub(left[0].position);
  const b = right[1].position.clone().sub(right[0].position);
  assert.ok(Math.abs(a.length() - 0.05) < 1e-8);
  assert.ok(a.clone().add(b).length() < 1e-6);
  assert.equal(robot.joints.gripper_joint1.jointValue[0], HOME[6]);
  assert.equal(robot.joints.gripper_joint2.jointValue[0], HOME[6]);
});

test('measured poses display outside planner bounds without relaxing editable limits', () => {
  const robot = robotModel();
  const joint = robot.joints.joint2;
  joint.ignoreLimits = false;
  joint.limit = { lower: 0, upper: Math.PI };
  const measured = [...HOME]; measured[1] = -0.15;
  applyPose(robot, measured, true);
  assert.equal(joint.jointValue[0], -0.15);
  assert.equal(joint.ignoreLimits, false);
  applyPose(robot, [...HOME]);
  applyPose(robot, measured);
  assert.equal(joint.jointValue[0], 0);
});

 test('measured home matches physical heights while retaining recorded angles', () => {
  const robot = robotModel(), q = [...HOME_REFERENCE.q];
  applyPose(robot, q, true);
  q.slice(0,6).forEach((value,index)=>assert.equal(robot.joints[`joint${index+1}`].jointValue[0],value));
  const link=robot.links.link4;
  const center=link.getWorldPosition(new THREE.Vector3());
  const left=link.localToWorld(new THREE.Vector3(.05600297,-.055,.0105));
  const right=link.localToWorld(new THREE.Vector3(.00173205,-.055,.0105));
  assert.ok(Math.abs(center.z-.010-.20955)<1e-9);
  assert.ok(Math.abs(left.z-.010-.26035)<1e-9);
  assert.ok(right.z-.010>=10.375*.0254 && right.z-.010<=10.4375*.0254);
  assert.equal(robot.joints.joint1.position.z,.075);
 });

test('editor and pose-difference calculator match the calibrated planner FK', async () => {
  const robot = robotModel();
  const tcp = robot.links.gripper_end.getWorldPosition(new THREE.Vector3());
  // Independent Python/Tesseract FK with the measured home angle references.
  const expected = new THREE.Vector3(.4113905344070474, .00000170309767617122, .6103727214882496);
  assert.ok(tcp.distanceTo(expected) < 1e-10);
  const server = await createServer({configFile: false, server: {middlewareMode: true, hmr: false}, appType: 'custom'});
  try {
    const { posePosition, poseDelta } = await server.ssrLoadModule('/web/src/coordinates.js');
    assert.ok(new THREE.Vector3(...posePosition(HOME, 'gripper')).distanceTo(expected) < 1e-10);
    // rebot_planner.model.coupling_transform at the two rotations, in meters.
    const a = [0, 1.2, 1.6, 0, 0, 0, 0], b = [.06, 1.2, 1.6, .08, .22, .05, 0];
    const start = new THREE.Vector3(.29757758611249246, .0000015609730651337564, .571680901933197);
    const end = new THREE.Vector3(.2914938398790987, .0005085433486194798, .5835425857051443);
    const local = new THREE.Vector3(-.010655134811091194, .007788768938101813, -.001942092133104435);
    assert.ok(new THREE.Vector3(...posePosition(a, 'wingman')).distanceTo(start) < 1e-10);
    assert.ok(new THREE.Vector3(...poseDelta(a, b, 'wingman', 'base')).add(start).distanceTo(end) < 1e-10);
    assert.ok(new THREE.Vector3(...poseDelta(a, b, 'wingman', 'tool')).distanceTo(local) < 1e-10);
  } finally { await server.close(); }
});


test('new recorded limits reach existing 3D joints without changing CAD transforms', () => {
 const robot=robotModel(), before={lower:[...LOW],upper:[...HIGH]};
 const rotation=robot.joints.joint3.quaternion.clone();
 try {
  const limits={lower:[...LOW],upper:[...HIGH]};limits.upper[0]=.2;
  setJointLimits(limits);applyJointLimits(robot);
  assert.equal(robot.joints.joint1.limit.upper,.2);
  assert.ok(robot.joints.joint3.quaternion.angleTo(rotation)<1e-8);
  robot.joints.joint1.ignoreLimits=false;
  applyPose(robot,[.5,...HOME.slice(1)]);
  assert.equal(robot.joints.joint1.jointValue[0],.2);
  applyPose(robot,[.5,...HOME.slice(1)],true);
  assert.equal(robot.joints.joint1.jointValue[0],.5);
 } finally {setJointLimits(before);}
});


test('XYZ edits preserve TCP orientation and finger travel in both frames', () => {
  for (const frame of ['base', 'tool']) {
    const robot = robotModel();
    const tcp = robot.links.gripper_end;
    const start = tcp.getWorldPosition(new THREE.Vector3());
    const rotation = tcp.getWorldQuaternion(new THREE.Quaternion());
    const delta = [.003, -.002, .001];
    const offset = new THREE.Vector3(...delta);
    if (frame === 'tool') offset.applyQuaternion(rotation);
    const target = start.clone().add(offset);
    const result = translateTool(robot, HOME, new Map(), 'gripper_end', delta, frame);
    assert.ok(result, `${frame} translation should reach a nearby target`);
    assert.ok(tcp.getWorldPosition(new THREE.Vector3()).distanceTo(start) < 1e-9, 'solver restores the displayed pose');
    applyPose(robot, result);
    assert.ok(tcp.getWorldPosition(new THREE.Vector3()).distanceTo(target) < 0.0001);
    assert.ok(tcp.getWorldQuaternion(new THREE.Quaternion()).angleTo(rotation) < 0.001);
    assert.equal(result[6], HOME[6]);
    result.forEach((value, i) => assert.ok(value >= LOW[i] && value <= HIGH[i]));
  }
});

test('XYZ edits reject unreachable targets and preserve the original pose', () => {
  const robot = robotModel();
  assert.equal(translateTool(robot, HOME, new Map(), 'gripper_end', [0, 0, 3]), null);
  HOME.forEach((value, i) => {
    if (i < 6) assert.equal(robot.joints[`joint${i + 1}`].jointValue[0], value);
  });
});
