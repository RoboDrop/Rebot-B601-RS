import jointProfile from "../../public/robot/joint_profile.json" with { type: "json" };
export const MAX_SPEED = 60;
export const speedPercent = speed => 100 * speed / MAX_SPEED;
export const HOME = [0, 1.2, 1.6, 0, 0, 0, 0.025];
export const LOW = jointProfile.lower, HIGH = jointProfile.upper;
// Preserve existing projects authored against earlier bounds. Planning still
// validates against the active measured profile; never silently discard a library.
const LEGACY_LOW = [-2.8, 0, 0, -1.57, -1.57, -3.14, 0];
const LEGACY_HIGH = [2.8, 3.14, 3.14, 1.57, 1.57, 3.14, .05];
export const uid = () => crypto.randomUUID();
export const linearXYStep = (delta = [0.02, 0], name = "Linear XY move") => ({
  id: uid(), kind: "linear_xy", name, delta_xy: [...delta],
});
export const linearXYExample = () => [
  linearXYStep([0.02, 0.01], "XY out · +20 X / +10 Y"),
  linearXYStep([-0.02, -0.01], "XY back · −20 X / −10 Y"),
];
export const validXYDelta = delta => Array.isArray(delta) && delta.length === 2 &&
  delta.every(n => Number.isFinite(n) && Math.abs(n) <= 1);
export function planStartSource(hardware) {
  return hardware.calibrated && hardware.phase !== "disconnected" ? "live" : "editor";
}
export function matchesPlanStart(plan, actual) {
  return Boolean(plan && Array.isArray(actual) && actual.length === 7 &&
    actual.every((n, i) => Number.isFinite(n) &&
      Math.abs(n - plan.start[i]) <= (i === 6 ? 0.001 : 0.035)));
}
export const defaultDocument = () => ({
  schema: 1,
  model: "B601-RS",
  name: "My first sequence",
  speed: 0.5,
  ramp: 1,
  q: [...HOME],
  poses: [
    { id: uid(), name: "Ready", q: [...HOME] },
    { id: uid(), name: "Look left", q: [0.55, 1.2, 1.6, 0, 0, 0, 0.025] },
    { id: uid(), name: "Look right", q: [-0.55, 1.2, 1.6, 0, 0, 0, 0.025] },
  ],
  steps: [],
  obstacles: [],
});
export function validateDocument(d) {
  const qOk = (q) =>
    Array.isArray(q) &&
    q.length === 7 &&
    q.every((n, i) => Number.isFinite(n) && n >= Math.min(LOW[i], LEGACY_LOW[i]) && n <= Math.max(HIGH[i], LEGACY_HIGH[i]));
  const name = (n) => typeof n === "string" && n.length <= 80;
  if (
    !d ||
    d.schema !== 1 ||
    d.model !== "B601-RS" ||
    !name(d.name) ||
    !qOk(d.q) ||
    !Number.isFinite(d.speed) ||
    d.speed < 0.05 ||
    d.speed > MAX_SPEED ||
    (d.ramp !== undefined && (!Number.isFinite(d.ramp) || d.ramp < 0.1 || d.ramp > 1))
  )
    throw Error("Invalid B601-RS project or version");
  if (
    !Array.isArray(d.poses) ||
    d.poses.length > 200 ||
    !d.poses.every((p) => name(p.name) && qOk(p.q))
  )
    throw Error("Invalid pose library");
  if (
    !Array.isArray(d.steps) ||
    d.steps.length > 60 ||
    !d.steps.every(
      (s) =>
        name(s.name) &&
        ["move", "wait", "gripper", "linear_xy"].includes(s.kind) &&
        (s.speed === undefined || (["move", "linear_xy"].includes(s.kind) &&
          Number.isFinite(s.speed) && s.speed >= 0.05 && s.speed <= MAX_SPEED)) &&
        (s.kind === "linear_xy"
          ? validXYDelta(s.delta_xy)
          : s.kind === "move"
          ? qOk(s.q)
          : s.kind === "wait"
            ? Number.isFinite(s.seconds) && s.seconds >= 0.05 && s.seconds <= 30
            : Number.isFinite(s.opening) &&
              s.opening >= 0 &&
              s.opening <= 0.05),
    )
  )
    throw Error("Invalid sequence steps");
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
  return {
    ...d,
    ramp: d.ramp ?? 1,
    poses: d.poses.map((p) => ({ ...p, id: uid() })),
    steps: d.steps.map((s) => ({ ...s, id: uid() })),
    obstacles: d.obstacles.map((b) => ({
      ...b,
      id: uid(),
      enabled: b.enabled !== false,
    })),
  };
}
export function loadDocument() {
  try {
    const text = localStorage.getItem("rebot-project-v1");
    return text ? validateDocument(JSON.parse(text)) : defaultDocument();
  } catch {
    return defaultDocument();
  }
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
    const blend = plan.interpolation !== "quintic" ? (u <= 0.5 ? s : 1 - s)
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
