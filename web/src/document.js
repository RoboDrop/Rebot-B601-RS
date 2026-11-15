export const HOME = [0, 1.2, 1.6, 0, 0, 0, 0.025];
export const LOW = [-2.8, 0, 0, -1.57, -1.57, -3.14, 0],
  HIGH = [2.8, 3.14, 3.14, 1.57, 1.57, 3.14, 0.05];
export const uid = () => crypto.randomUUID();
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
    q.every((n, i) => Number.isFinite(n) && n >= LOW[i] && n <= HIGH[i]);
  const name = (n) => typeof n === "string" && n.length <= 80;
  if (
    !d ||
    d.schema !== 1 ||
    d.model !== "B601-RS" ||
    !name(d.name) ||
    !qOk(d.q) ||
    !Number.isFinite(d.speed) ||
    d.speed < 0.05 ||
    d.speed > 10 ||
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
        ["move", "wait", "gripper"].includes(s.kind) &&
        (s.kind === "move"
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
  if (["quintic", "septic"].includes(plan.interpolation) && plan.pieces?.length) {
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
    const blend = plan.interpolation === "septic" ? (u <= 0.5 ? s : 1 - s)
      : u * u * u * (10 + u * (-15 + 6 * u));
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
