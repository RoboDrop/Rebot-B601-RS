import jointProfile from "../../public/robot/joint_profile.json" with { type: "json" };
import { validateToolScene, initialToolScene, toolSceneAt, validateToolContext } from './toolScene.js';
import { MAX_SEQUENCE_STEPS, MAX_LOOP_COUNT, inheritTools, migrateTransfers } from './sequence.js';
import { defaultLiveTape, validateLiveTape, legacySteps, validBaseline } from './live.js';
export const TOOLS = { gripper: "Parallel gripper · 7 motors", wingman: "Wingman v2 + robot side · 6 motors" };
export const poseForTool = (q, tool) => tool === "wingman" ? [...q.slice(0, 6), 0] : [...q];
export const MAX_SPEED = 60;
export const speedPercent = speed => 100 * speed / MAX_SPEED;
export const HOME = [0, 1.2, 1.6, 0, 0, 0, 0.025];
// UI zero only. Project/API angles keep their commissioned coordinates.
export const HOME_REFERENCE = jointProfile.home_reference;
export const homePose = tool => [...(tool === HOME_REFERENCE?.tool ? HOME_REFERENCE.q : HOME)];
// A separate, non-deletable project home for each installed tool. Never rebase
// the measured display reference when the operator replaces a shutdown pose.
export const defaultHomes = () => Object.fromEntries(Object.keys(TOOLS).map(tool => [tool, homePose(tool)]));
export const projectHome = doc => [...(doc.homes?.[doc.tool] ?? homePose(doc.tool))];
export const projectHomeTool = doc => structuredClone(doc.home_tool_contexts?.[doc.tool] ?? null);
export function withProjectHomeTool(doc, context) {
  const saved = validateToolContext(context);
  if (saved && saved.tool !== doc.tool) throw Error('Default Home tool must match the project robot configuration');
  return { ...doc, home_tool_contexts: { ...doc.home_tool_contexts, [doc.tool]: saved } };
}
export const withProjectHome = (doc, q, context = projectHomeTool(doc)) => ({ ...withProjectHomeTool(doc, context),
  homes: { ...defaultHomes(), ...doc.homes, [doc.tool]: poseForTool(q, doc.tool) } });
export const displayJointAngle = (value, index, tool) =>
  value - (tool === HOME_REFERENCE?.tool && index < 6 ? HOME_REFERENCE.q[index] : 0);
export const storedJointAngle = (value, index, tool) =>
  value + (tool === HOME_REFERENCE?.tool && index < 6 ? HOME_REFERENCE.q[index] : 0);
export const isReferenceHome = (q, tool) => tool === HOME_REFERENCE?.tool &&
  q.every((value, index) => Math.abs(value - HOME_REFERENCE.q[index]) < 1e-12);
export const LOW = [...jointProfile.lower], HIGH = [...jointProfile.upper];
export function setJointLimits(limits) {
  if (!limits || !Array.isArray(limits.lower) || !Array.isArray(limits.upper) ||
      limits.lower.length !== 7 || limits.upper.length !== 7 ||
      limits.lower.some((v, i) => !Number.isFinite(v) || !Number.isFinite(limits.upper[i]) || v >= limits.upper[i]))
    throw Error("Invalid joint limits from Motion Studio");
  LOW.splice(0, 7, ...limits.lower);
  HIGH.splice(0, 7, ...limits.upper);
}
// A holder is part of the workcell. Take one independent snapshot for each
// place a tool scene can be restored from, without retargeting any movements.
export function withProjectDock(doc, pose) {
  if (doc.tool !== 'wingman' || !pose || (pose.kind && pose.kind !== 'move') ||
      (pose.tool_context && pose.tool_context.tool !== 'wingman') ||
      !pose.name?.trim() || pose.name.length > 80)
    throw Error('Choose a named Wingman pose or Go to pose step.');
  if (!Array.isArray(pose.q) || pose.q.length !== 7 || pose.q[6] !== 0 ||
      !pose.q.slice(0, 6).every((v, i) => Number.isFinite(v) && v >= LOW[i] && v <= HIGH[i]))
    throw Error('Choose a Wingman pose within the recorded joint limits. The holder has not moved.');
  const dock = { name: pose.name.trim(), q: [...pose.q] };
  const scene = doc.tool_scene ? { ...doc.tool_scene, dock } : toolSceneAt(dock);
  function relocate(context) {
    if (context?.tool !== 'wingman') return context;
    // Legacy bare wrists have no scene. Keep the wrist empty and include
    // the stationary holder when loading those poses or starting from Home.
    const saved = context.tool_scene ?? { ...structuredClone(scene), attachment: 'docked', loads: {} };
    return { ...context, tool_scene: { ...saved, dock: structuredClone(dock) } };
  }
  function update(item) {
    if (item.kind === 'loop') return { ...item, steps: item.steps.map(update) };
    return item.tool_context ? { ...item, tool_context: relocate(item.tool_context) } : item;
  }
  const homes = doc.home_tool_contexts;
  return { ...doc, start_tool: relocate(doc.start_tool), tool_scene: scene, poses: doc.poses.map(update), steps: doc.steps.map(update),
    ...(homes?.wingman && { home_tool_contexts: { ...homes, wingman: relocate(homes.wingman) } }) };
}
// Retain saved poses even when a new recording narrows travel. Active limits
// are enforced when editing/planning, never by silently dropping user projects.
export const uid = () => crypto.randomUUID();
export function planStartSource(hardware) {
  return hardware.calibrated && hardware.phase !== "disconnected" ? "live" : "editor";
}
export function matchesPlanStart(plan, actual) {
  return Boolean(plan && Array.isArray(actual) && actual.length === 7 &&
    actual.every((n, i) => Number.isFinite(n) &&
      Math.abs(n - plan.start[i]) <= (i === 6 ? 0.001 : 0.035)));
}
export function capturedRobotPose(hardware, tool) {
  const teachingPhase = ["teaching", "support_hold"].includes(hardware.phase) && hardware.teaching === true;
  const teaching = teachingPhase &&
    hardware.gravity?.active === true && hardware.teaching_capture_ready === true;
  // A live session is a jog session; only the server's live_capture_ready
  // (settled hold, or a guide-mode capture-ready pause) admits its pose.
  const liveSession = hardware.live != null;
  const live = liveSession && hardware.live_capture_ready === true &&
    !["disconnected", "ready", "fault", "recording"].includes(hardware.phase);
  const jogging = !liveSession && hardware.jog === true && hardware.phase === "holding" && hardware.hold_settled === true &&
    hardware.continuation_pending === false;
  // A click reads /api/read first. Never substitute the editor pose or the
  // bounded planning representation for measured encoder coordinates.
  if (hardware.phase === "disconnected" || !hardware.phase)
    throw Error("Connect the robot before saving a robot pose.");
  if (teachingPhase && !teaching)
    throw Error("Pause your hand and wait for stable encoder readings before saving.");
  if (liveSession && !live && hardware.phase !== "ready")
    throw Error("Wait for the live session to settle in a hold (or pause your hand while guiding) before capturing.");
  const powered = teaching || jogging || live;
  if ((!powered && hardware.phase !== "ready") || hardware.error)
    throw Error("Finish the active run or recording and resolve any robot fault before saving a robot pose.");
  if (!hardware.calibrated)
    throw Error("Apply the robot’s joint setup before saving a robot pose.");
  if (!Object.hasOwn(TOOLS, tool) || hardware.tool !== tool)
    throw Error("Match the project and installed tool in Settings before saving a robot pose.");
  const count = tool === "wingman" ? 6 : 7;
  if (hardware.motor_count !== count || hardware.feedback_valid !== true ||
      !Array.isArray(hardware.feedback_ages_ms) || hardware.feedback_ages_ms.length !== count ||
      hardware.feedback_ages_ms.some(age => !Number.isFinite(age) || age < 0 || age > (powered ? 100 : 300)))
    throw Error("Fresh feedback from every installed motor is required to save a robot pose.");
  if (!Array.isArray(hardware.motor_states) || hardware.motor_states.length !== count ||
      hardware.motor_states.some(state => state !== (powered ? 2 : 0)))
    throw Error("Support the arm and stop the motors before positioning it by hand and saving.");
  const q = hardware.measured;
  if (!Array.isArray(q) || q.length !== 7 || q.some(value => !Number.isFinite(value)) ||
      (tool === "wingman" && q[6] !== 0))
    throw Error("A complete measured robot pose is required; nothing was saved.");
  const { lower, upper } = hardware.joint_limits ?? { lower: LOW, upper: HIGH };
  if (!Array.isArray(lower) || !Array.isArray(upper) || lower.length !== 7 || upper.length !== 7 ||
      q.some((value, i) => !Number.isFinite(lower[i]) || !Number.isFinite(upper[i]) ||
        lower[i] >= upper[i] || value < lower[i] || value > upper[i]))
    throw Error("Measured pose is outside the planning limits. Move within the recorded travel before saving; the pose is not clipped.");
  return [...q];
}
export const defaultDocument = () => ({
  schema: 1,
  model: "B601-RS",
  tool: "gripper",
  name: "My first sequence",
  homes: defaultHomes(),
  speed: 0.5,
  ramp: 1,
  blend: false,
  program_version: 2,
  q: [...HOME],
  poses: [
    { id: uid(), name: "Ready", q: [...HOME] },
    { id: uid(), name: "Look left", q: [0.55, 1.2, 1.6, 0, 0, 0, 0.025] },
    { id: uid(), name: "Look right", q: [-0.55, 1.2, 1.6, 0, 0, 0, 0.025] },
  ],
  steps: [],
  obstacles: [],
  live: defaultLiveTape(),
});
export function validateDocument(d) {
  const qOk = (q) =>
    Array.isArray(q) &&
    q.length === 7 &&
    q.every((n, i) => Number.isFinite(n) && (i === 6 ? n >= 0 && n <= .05 : Math.abs(n) <= 8 * Math.PI));
  const name = (n) => typeof n === "string" && n.length <= 80;
  if (
    !d ||
    d.schema !== 1 ||
    d.model !== "B601-RS" ||
    !Object.hasOwn(TOOLS, d.tool ?? "gripper") ||
    typeof d.name !== "string" ||
    !qOk(d.q) ||
    !Number.isFinite(d.speed) ||
    d.speed < 0.05 ||
    d.speed > MAX_SPEED ||
    (d.ramp !== undefined && (!Number.isFinite(d.ramp) || d.ramp < 0.1 || d.ramp > 1)) ||
    (d.blend !== undefined && typeof d.blend !== "boolean")
  )
    throw Error("Invalid B601-RS project or version");
  if (d.homes !== undefined && (!d.homes || typeof d.homes !== "object" || Array.isArray(d.homes) ||
      Object.entries(d.homes).some(([tool, q]) => !Object.hasOwn(TOOLS, tool) || !qOk(q) || (tool === "wingman" && q[6] !== 0))))
    throw Error("Invalid default Home");
  const homeTools = d.home_tool_contexts;
  if (homeTools !== undefined && (!homeTools || typeof homeTools !== 'object' || Array.isArray(homeTools) ||
      Object.entries(homeTools).some(([tool, context]) => !Object.hasOwn(TOOLS, tool) ||
        (context != null && validateToolContext(context)?.tool !== tool))))
    throw Error('Invalid default Home tool');
  if (
    !Array.isArray(d.poses) ||
    d.poses.length > 200 ||
    !d.poses.every((p) => name(p.name) && qOk(p.q))
  )
    throw Error("Invalid pose library");
  let stepCount = 0, changes = 0;
  function validStep(s, inLoop = false) {
    if (!s || !name(s.name)) return false;
    if (s.dock_line !== undefined && (s.dock_line !== true || d.program_version !== 2 ||
        d.tool !== "wingman" || s.kind !== "force_xyz" || s.force_n !== undefined || s.torque_nm !== undefined))
      return false;
    if (s.slot_tilt_rad !== undefined && (s.dock_line !== true || !Number.isFinite(s.slot_tilt_rad))) return false;
    if (s.seat_overtravel_m !== undefined && (s.dock_line !== true || !Number.isFinite(s.seat_overtravel_m) || s.seat_overtravel_m < 0)) return false;
    if (s.seat_force_n !== undefined && (s.dock_line !== true || !Number.isFinite(s.seat_force_n) || s.seat_force_n <= 0 || s.seat_force_n > 100)) return false;
    if (s.peak_effort !== undefined && (s.dock_line !== true || s.peak_effort !== true)) return false;
    if (s.seat_push_m !== undefined && (s.dock_line !== true || !Number.isFinite(s.seat_push_m) || s.seat_push_m < 0)) return false;
    // Legacy programs may gain explicit transfer rows during migration.
    if ((s.kind === "tool_change" ? ++changes : ++stepCount) > MAX_SEQUENCE_STEPS) return false;
    if (s.kind === 'loop') return !inLoop && s.speed === undefined &&
      Number.isInteger(s.count) && s.count >= 2 && s.count <= MAX_LOOP_COUNT &&
      Array.isArray(s.steps) && s.steps.every(child => validStep(child, true));
    if (s.kind === "tool_change") return validateToolContext(s.tool_context)?.tool === "wingman";
    if (s.frame !== undefined && !["base", "tool"].includes(s.frame)) return false;
    if (s.live != null && (typeof s.live !== "object" ||
        (s.live.speed != null && !(Number.isFinite(s.live.speed) && s.live.speed >= .05 && s.live.speed <= 1)) ||
        (s.live.force_n != null && !(Number.isFinite(s.live.force_n) && s.live.force_n > 0)) ||
        (s.live.mode != null && !["joint", "line"].includes(s.live.mode)))) return false;
    const push = s.torque_nm ?? s.force_n;
    return ["move", "wait", "gripper", "delta_xyz", "force_xyz"].includes(s.kind) &&
        (s.speed === undefined || (["move", "delta_xyz", "force_xyz"].includes(s.kind) &&
          Number.isFinite(s.speed) && s.speed >= 0.05 && s.speed <= MAX_SPEED)) &&
        (["delta_xyz", "force_xyz"].includes(s.kind) ? Array.isArray(s.delta_xyz) && s.delta_xyz.length === 3 &&
          s.delta_xyz.every(n => Number.isFinite(n) && Math.abs(n) <= 1) &&
          (s.kind !== "force_xyz" || s.dock_line || (Number.isFinite(push) && push > 0 &&
            (s.force_n === undefined || s.torque_nm === undefined))) :
          s.kind === "move" ? qOk(s.q) :
          s.kind === "wait" ? Number.isFinite(s.seconds) && s.seconds > 0 && s.seconds <= 30 :
          Number.isFinite(s.opening) && s.opening >= 0 && s.opening <= 0.05);
  }
  if (!Array.isArray(d.steps) || !d.steps.every(s => validStep(s)))
    throw Error("Invalid sequence steps");
  function restoreStep({ press, press_force_n, stiff, slide_down, ...s }) {
    if (s.live?.baseline && (stiff || !validBaseline(s.live.baseline))) s.live = { ...s.live, baseline: null };
    return s.kind === 'loop' ? { ...s, id: uid(), steps: s.steps.map(restoreStep) } :
      { ...s, tool_context: validateToolContext(s.tool_context), id: uid() };
  }
  if (
    !Array.isArray(d.obstacles) ||
    d.obstacles.length > 20 ||
    !d.obstacles.every(
      (b) =>
        name(b.name) &&
        Array.isArray(b.center) &&
        b.center.length === 3 &&
        b.center.every((n) => Number.isFinite(n) && Math.abs(n) <= 3) &&
        Array.isArray(b.size) &&
        b.size.length === 3 &&
        b.size.every((n) => Number.isFinite(n) && n >= 0.005 && n <= 3),
    )
  )
    throw Error("Invalid scene obstacles");
  const { soft_wrist, ...source } = d;
  const project = {
    ...source, program_version: 2, start_tool: validateToolContext(d.start_tool),
    tool: d.tool ?? "gripper",
    tool_scene: validateToolScene(d.tool_scene === undefined && d.tool === 'wingman' ? initialToolScene(d.poses) : d.tool_scene, d.tool ?? 'gripper'),
    homes: { ...defaultHomes(), ...d.homes },
    home_tool_contexts: Object.fromEntries(Object.keys(TOOLS).map(tool => [tool, validateToolContext(homeTools?.[tool])])),
    ramp: d.ramp ?? 1,
    blend: d.blend ?? false,
    poses: d.poses.map((p) => ({ ...p, tool_context: validateToolContext(p.tool_context), id: uid() })),
    steps: d.steps.map(restoreStep),
    // Live tape: <= 60 steps, bounded settings, fresh ids, malformed baselines dropped.
    live: validateLiveTape(d.live, uid),
    obstacles: d.obstacles.map((b) => ({
      ...b,
      id: uid(),
      enabled: b.enabled !== false,
    })),
  };
  if (d.program_version !== 2 && !project.steps.length && project.live.steps.length) {
    const steps = legacySteps(project.live);
    if (steps.length <= MAX_SEQUENCE_STEPS) {
      project.steps = steps;
      project.live.steps = [];
    }
  }
  const restored = d.program_version === 2 ? project : migrateTransfers(project, uid);
  return inheritTools(restored);
}
export function loadDocument() {
  try {
    const text = localStorage.getItem("rebot-project-v1");
    if (!text) return defaultDocument();
    const saved = JSON.parse(text);
    const project = validateDocument(saved);
    if (saved.program_version !== 2) localStorage.setItem("rebot-before-program-v2", text);
    return project;
  } catch {
    // Do not autosave an empty default over an unrecognized project.
    return { ...defaultDocument(), recovery: true };
  }
}
// Constant speed between smooth ramps (rebot_planner/motion.py cruise).
function cruise(u, a) {
  const x = Math.min(u, 1 - u) / a;
  if (x >= 1) return .5 + (u - .5) / (1 - a);
  const s = a / (1 - a) * x ** 4 * (2.5 + x * (-3 + x));
  return u <= .5 ? s : 1 - s;
}
// A Dock line that runs through W3 at speed uses half of that law (cartesian_motion.path_progress).
function cruiseProgress(u, p) {
  if (p.cruise_moving === "end") return 2 * cruise(u / 2, p.cruise_ramp);
  if (p.cruise_moving === "start") return 2 * cruise((1 + u) / 2, p.cruise_ramp) - 1;
  return cruise(u, p.cruise_ramp);
}
export function sample(plan, t) {
  if (["quintic", "septic", "septic-spline"].includes(plan.interpolation) && plan.pieces?.length) {
    const pieces = plan.pieces;
    let low = 0, high = pieces.length - 1;
    while (low < high) {
      const mid = Math.floor((low + high) / 2);
      if (pieces[mid].end < t) low = mid + 1;
      else high = mid;
    }
    const p = pieces[low];
    const u = Math.max(0, Math.min(1, (t - p.start) / (p.end - p.start)));
    const x = Math.min(u, 1 - u);
    const s = x ** 4 * (35 + x * (-84 + x * (70 - 20 * x)));
    const blend = p.cruise_ramp ? cruiseProgress(u, p) : plan.interpolation !== "quintic" ? (u <= 0.5 ? s : 1 - s)
      : u * u * u * (10 + u * (-15 + 6 * u));
    if (p.cartesian_spline) {
      if (u <= 0) return [...p.q0];
      if (u >= 1) return [...p.q1];
      let left = 0, right = p.cartesian_spline.length - 1;
      while (left < right) {
        const mid = Math.floor((left + right) / 2);
        if (p.cartesian_spline[mid].end < blend) left = mid + 1;
        else right = mid;
      }
      const section = p.cartesian_spline[left];
      const x = Math.max(0, Math.min(1, (blend - section.start) / (section.end - section.start)));
      return p.q0.map((_, joint) => section.coefficients.reduce((q, c) => q * x + c[joint], 0));
    }
    if (p.v0 && plan.interpolation !== "quintic") {
      // Pass-through septic (rebot_planner/motion.py blended_septic): the same
      // septic plus end-velocity terms, ascending powers of u.
      const T = p.end - p.start;
      const poly = (c) => c.reduceRight((acc, k) => acc * u + k, 0);
      const h0 = poly([0, 1, 0, 0, -20, 45, -36, 10]), h1 = poly([0, 0, 0, 0, -15, 39, -34, 10]);
      return p.q0.map((v, i) => v + (p.q1[i] - v) * blend + p.v0[i] * T * h0 + p.v1[i] * T * h1);
    }
    return p.q0.map((v, i) => v + (p.q1[i] - v) * blend);
  }
  const f = plan.frames;
  let low = 0,
    high = f.length - 1;
  while (low < high) {
    const mid = Math.floor((low + high) / 2);
    if (f[mid].t < t) low = mid + 1;
    else high = mid;
  }
  const b = f[low],
    a = f[Math.max(0, low - 1)],
    u = Math.max(0, Math.min(1, (t - a.t) / (b.t - a.t || 1)));
  return a.q.map((v, i) => v + (b.q[i] - v) * u);
}
