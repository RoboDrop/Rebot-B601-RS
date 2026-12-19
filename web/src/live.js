// The live queue is a projection of the program. It is never a second editor.
import { sameInstalledTool } from "./toolScene.js";

export const LIVE_PROTOCOL = 2;
export const LIVE_MAX_STEPS = 60;
export const LIVE_NAME_MAX = 80;
export const LIVE_SPEED = { min: .05, max: 1 };

export const LIVE_DWELL_S = { min: 0, max: 30 };
export const LIVE_BACKOFF_MM = { min: 1, max: 20 };
export const LIVE_NUDGE_MM = { min: .1, max: 20 };
export const NUDGE_STEPS_MM = [.1, 1, 5];
export const LIVE_MOVE_M = 1; // per axis, as Sequence moves and the server (jog.MOVE_LIMIT_M)
export const DEFAULT_FORCE_N = 15; // model baseline default (design)

export const BASELINE_BINS = 64;
const BASELINE_MAX_NM = 50;
const ID_MAX = 64;
const newId = () => globalThis.crypto.randomUUID();
const finite = n => typeof n === "number" && Number.isFinite(n);
const within = (n, { min, max }) => finite(n) && n >= min && n <= max;
// Same bounds as document.js pose validation.
const qOk = q => Array.isArray(q) && q.length === 7 &&
  q.every((n, i) => finite(n) && (i === 6 ? n >= 0 && n <= .05 : Math.abs(n) <= 8 * Math.PI));
export const deltaOk = d => Array.isArray(d) && d.length === 3 &&
  d.every(n => finite(n) && Math.abs(n) <= LIVE_MOVE_M) && d.some(n => n !== 0);
export const isMove = step => step?.kind === "move";
const mm = v => { const n = Math.round(v * 10000) / 10; return Object.is(n, -0) ? "0" : String(n); };
// "Δ 0 / 0 / −35 mm" in robot-base X / Y / Z.
export const deltaText = delta => `Δ ${delta.map(v => mm(v).replace("-", "−")).join(" / ")} mm`;

export const defaultLiveTape = () => ({ steps: [], backoff_mm: 5, nudge_mm: 1, speed: .3 });

const matrix = (rows, bins, test) => Array.isArray(rows) && rows.length === bins &&
  rows.every(row => Array.isArray(row) && row.length === 6 && row.every(test));
// A recorded-pass baseline as returned by POST /api/live/recording. Anything
// else is dropped; the server re-validates the key and bounds on every goto.
export function validBaseline(b) {
  if (!b || typeof b !== "object" || Array.isArray(b) || b.version !== 1 || b.bins !== BASELINE_BINS) return false;
  const key = b.key;
  if (!key || typeof key !== "object" || Array.isArray(key) || !qOk(key.q0) || !qOk(key.q1) ||
      !["joint", "line"].includes(key.mode) || !within(key.speed, LIVE_SPEED) || key.direction !== "forward" ||
      key.tool_identity === undefined || typeof key.gravity_sha !== "string") return false;
  return matrix(b.residual_nm, b.bins, n => finite(n) && Math.abs(n) <= BASELINE_MAX_NM) &&
    matrix(b.spread_nm, b.bins, n => finite(n) && n >= 0 && n <= BASELINE_MAX_NM) &&
    (b.source === undefined || (typeof b.source === "string" && b.source.length <= 200));
}
// Keep projects small enough to autosave/export: 0.1 mN·m is far below every
// guard floor (>= 0.3 N·m). The key is kept exact because the server matches it.
const round4 = n => Math.round(n * 1e4) / 1e4;
export const compactBaseline = b => ({ ...structuredClone(b),
  residual_nm: b.residual_nm.map(row => row.map(round4)), spread_nm: b.spread_nm.map(row => row.map(round4)) });

export function validateLiveTape(live, makeId = newId) {
  if (live === undefined || live === null) return defaultLiveTape();
  const fail = () => { throw Error("Invalid live tape"); };
  if (typeof live !== "object" || Array.isArray(live)) fail();
  const tape = { ...defaultLiveTape(), ...live };
  if (!["tool", "base"].includes(tape.frame ?? "tool")) fail();
  if (!within(tape.backoff_mm, LIVE_BACKOFF_MM) || !within(tape.nudge_mm, LIVE_NUDGE_MM) ||
      !within(tape.speed, LIVE_SPEED) || !Array.isArray(tape.steps) || tape.steps.length > LIVE_MAX_STEPS) fail();
  const steps = tape.steps.map(s => {
    if (!s || typeof s !== "object" || Array.isArray(s) || typeof s.name !== "string" ||
        s.name.length > LIVE_NAME_MAX) fail();
    const kind = s.kind ?? "pose"; // tapes saved before moves existed hold poses only
    const step = { speed: tape.speed, force_n: DEFAULT_FORCE_N, dwell_s: 0, ...s };
    if (!within(step.speed, LIVE_SPEED) || (!finite(step.force_n) || step.force_n <= 0) || !within(step.dwell_s, LIVE_DWELL_S)) fail();
    if (!["tool", "base"].includes(step.frame ?? "base")) fail();
    const baseline = !step.stiff && validBaseline(step.baseline) ? compactBaseline(step.baseline) : null;
    if (kind === "move") {
      if (!deltaOk(s.delta_m)) fail();
      return { id: makeId(), kind, name: step.name, delta_m: [...s.delta_m], speed: step.speed, force_n: step.force_n,
        dwell_s: step.dwell_s, baseline, frame: step.frame ?? "base" };
    }
    if (kind !== "pose" || !qOk(s.q)) fail();
    const mode = step.mode ?? "joint";
    if (!["joint", "line"].includes(mode)) fail();
    return { kind, mode, name: step.name, id: makeId(), q: [...step.q], baseline,
      speed: step.speed, force_n: step.force_n, dwell_s: step.dwell_s };
  });
  return { ...tape, steps };
}

export const liveStepIndex = (tape, id) => id == null ? -1 : tape.steps.findIndex(s => s.id === id);
export function nextLiveStepName(tape) {
  const names = new Set(tape.steps.map(s => s.name));
  let n = tape.steps.length + 1;
  while (names.has(`Step ${n}`)) n++;
  return `Step ${n}`;
}
function qDiffers(a, b, tolerance, joints = 6) {
  if (!Array.isArray(a) || !Array.isArray(b)) return true;
  for (let i = 0; i < joints; i++) if (!(Math.abs(a[i] - b[i]) <= tolerance)) return true;
  return false;
}
// A recording belongs to the step's current target, mode and speed. J7 is
// ignored: it is not part of the Wingman move and is held for the gripper. A
// move has no fixed end: its key holds the start and end of the pass that was
// recorded, and the server uses it only when the move runs from that start again
// (otherwise the model baseline); editing the distances drops it.
export const baselineFitsStep = (b, step) => Boolean(b && step && b.key && b.key.speed === step.speed &&
  (isMove(step) ? b.key.mode === "line" : !qDiffers(b.key.q1, step.q, 1e-6) && b.key.mode === step.mode));
// Canonical approach to a pose: from the preceding pose (server matches q0 to
// 1e-4 rad). After a move, or for a move, any start is as canonical as another.
const canonicalStart = (b, step, previous) => isMove(step) || !previous || isMove(previous) ||
  Boolean(b?.key && !qDiffers(b.key.q0, previous.q, 1e-4));
// The session's recorded-baseline identity (status.live.baseline_identity, the
// server's _live_key context). null when unknown (no session): never call a
// baseline stale without it. The server re-checks every field on each goto.
export function liveBaselineIdentity(hardware) {
  const identity = hardware?.live?.baseline_identity;
  return identity && typeof identity === "object" && !Array.isArray(identity) ? identity : null;
}
const sameField = (a, b) => (a ?? null) === (b ?? null);
export const baselineCurrent = (b, identity) => !identity || Boolean(b?.key &&
  typeof b.key.gravity_sha === "string" && sameField(b.key.gravity_sha, identity.gravity_sha) &&
  sameField(b.key.tool_identity, identity.tool_identity) && sameField(b.key.hardware_sha, identity.hardware_sha));
export function needsBaseline(tape, id, identity = null) {
  const i = liveStepIndex(tape, id);
  if (i < 0 || tape.steps[i].blocked) return false;
  const step = tape.steps[i];
  return !baselineFitsStep(step.baseline, step) || !baselineCurrent(step.baseline, identity) ||
    !canonicalStart(step.baseline, step, tape.steps[i - 1]);
}
// Steps whose recorded pass the server holds (status.live.recorded_ids) and
// whose stored baseline is missing, stale (target/mode/speed changed, or from
// another gravity profile, tool or hardware setup) or not from the preceding step.
export const baselineRequests = (tape, recordedIds = [], identity = null) =>
  [...new Set(recordedIds)].filter(id => needsBaseline(tape, id, identity));
export function storeBaseline(tape, id, baseline, identity = null) {
  const i = liveStepIndex(tape, id);
  if (i < 0 || tape.steps[i].blocked || !validBaseline(baseline)) return tape;
  const step = tape.steps[i];
  if (!baselineFitsStep(baseline, step) || !baselineCurrent(baseline, identity)) return tape;
  const replace = !baselineFitsStep(step.baseline, step) || !baselineCurrent(step.baseline, identity) ||
    canonicalStart(baseline, step, tape.steps[i - 1]);
  return replace ? { ...tape, steps: tape.steps.map(s => s.id === id ? { ...s, baseline: compactBaseline(baseline) } : s) } : tape;
}

// Convert legacy live-only files without silently concatenating two programs.
// When both exist the original take remains available for explicit import.
export function legacySteps(tape, makeId = newId) {
  return tape.steps.flatMap(({ name, q, mode, speed, force_n, baseline, delta_m, frame, dwell_s }) => {
    const step = { name, id: makeId(), live: { mode, speed, force_n, baseline } };
    const motion = q ? { ...step, kind: "move", q } : { ...step, kind: "delta_xyz", delta_xyz: delta_m, frame };
    return dwell_s ? [motion, { id: makeId(), kind: "wait", name: "Pause", seconds: dwell_s }] : [motion];
  });
}

export function liveProgram(doc, installed) {
  const tape = doc.live ?? defaultLiveTape(), steps = [];
  function append(s, iteration = 0) {
    if (s.kind === "loop") {
      for (let i = 0; i < s.count; i++) for (const child of s.steps) append(child, i);
      if (s.steps.length) return;
    }
    const prev = steps.at(-1);
    if (s.kind === "wait" && prev && !prev.blocked && prev.dwell_s + s.seconds <= LIVE_DWELL_S.max) {
      prev.dwell_s += s.seconds;
      return;
    }
    const id = iteration ? s.id + "-" + iteration : s.id;
    const shared = { id, sourceId: s.id, name: s.name, dwell_s: 0, speed: s.live?.speed ?? tape.speed,
      force_n: s.live?.force_n ?? DEFAULT_FORCE_N, baseline: s.live?.baseline ?? null };
    // Unsupported operations stay in the queue as boundaries. Never silently
    // skip a tool transfer or turn a commanded push into an ordinary live move.
    let blocked = "";
    if (!["move", "delta_xyz"].includes(s.kind)) blocked = "Use Plan for " + s.name;
    else if (installed && s.tool_context && !sameInstalledTool(s.tool_context, installed)) blocked = "Different carried tool";
    else if (s.kind === "delta_xyz" && !deltaOk(s.delta_xyz)) blocked = "Enter a nonzero move";
    steps.push(blocked ? { ...shared, kind: "boundary", blocked } : s.kind === "move"
      ? { ...shared, kind: "pose", q: doc.tool === "wingman" ? [...s.q.slice(0, 6), 0] : s.q, mode: s.live?.mode ?? "joint" }
      : { ...shared, kind: "move", delta_m: s.delta_xyz, frame: s.frame ?? "base" });
  }
  for (const step of doc.steps) append(step);
  return { ...tape, steps };
}

export const gotoItem = step => ({ kind: "goto", id: step.id, q: [...step.q], mode: step.mode, speed: step.speed,
  force_n: step.force_n, dwell_s: step.dwell_s, baseline: step.baseline ?? null });
export const moveItem = step => ({ kind: "move", id: step.id, delta_m: [...step.delta_m], ...(step.frame && { frame: step.frame }), speed: step.speed,
  force_n: step.force_n, dwell_s: step.dwell_s, baseline: step.baseline ?? null });
export const stepItem = step => step.blocked ? null : isMove(step) ? moveItem(step) : gotoItem(step);
export const NUDGE_AXES = { x: 0, y: 1, z: 2 };
export function nudgeItem(axis, sign, mm, { speed = .3, force_n = DEFAULT_FORCE_N, frame, id = `nudge-${newId().slice(0, 8)}` } = {}) {
  if (!Object.hasOwn(NUDGE_AXES, axis) || ![1, -1].includes(sign) || !within(mm, LIVE_NUDGE_MM)) throw Error("Invalid nudge");
  const delta_m = [0, 0, 0];
  delta_m[NUDGE_AXES[axis]] = sign * mm / 1000;
  return { kind: "nudge", id: String(id).slice(0, ID_MAX), delta_m, speed, force_n, ...(frame && { frame }) };
}

// Session tracking. The cursor is the last tape step the arm reached cleanly
// (or a step marked/selected by the operator). `at` says the arm is still
// there. `origin` is the step where the next recorded move starts (unlike `at`
// it survives the "moving" snapshots of that move). `stack` mirrors the
// server's jog history (one entry per executed goto/nudge/partial move) so
// Back/Retry rewind only when the last recorded move provably ended at the cursor.
export const initialLiveTrack = () => ({ cursor: null, at: false, origin: null, stack: [], undo: null, serial: null,
  mode: null, trip: null });
// jog_stream.HISTORY_MOVES: at this depth every new move evicts the oldest one.
export const LIVE_HISTORY_MOVES = 32;
// status.live.completions: [{serial, item_id, kind}] clean goto/nudge
// completions with a monotonic serial (repeats included). A status without it
// reports no completions: moves then count as unexplained (off any step).
function completionEvents(live) {
  if (!Array.isArray(live.completions)) return [];
  return live.completions.filter(e => e && Number.isInteger(e.serial) && typeof e.item_id === "string")
    .sort((a, b) => a.serial - b.serial);
}
// The server's jog history depth. status.live.undo_count is read under the
// same lock as the completions, so the two always agree.
export function liveUndoCount(hardware) {
  const live = hardware?.live?.undo_count, stream = hardware?.jog_stream?.undo_count;
  return Number.isInteger(live) ? live : Number.isInteger(stream) ? stream : 0;
}
const tripKey = trip => trip ? JSON.stringify([trip.item_id, trip.reason, trip.force_n, trip.at_q]) : null;
export function advanceLiveTrack(track, hardware, stepIds = []) {
  const live = hardware?.live;
  if (!live) return track;
  const events = completionEvents(live), undo = liveUndoCount(hardware);
  const mode = live.mode ?? null, trip = tripKey(live.trip);
  const latest = events.reduce((m, e) => Math.max(m, e.serial), 0);
  if (track.undo === null || latest < (track.serial ?? 0)) // first sync or a new stream
    return { ...track, undo, serial: latest, mode, trip, stack: [], at: false, origin: null };
  const added = events.filter(e => e.serial > (track.serial ?? 0)).map(e => e.item_id);
  const delta = undo - track.undo, newTrip = Boolean(trip && trip !== track.trip);
  if (!added.length && undo === track.undo && mode === track.mode && trip === track.trip) return track;
  let { cursor, at } = track, origin = at ? cursor : track.origin ?? null, stack = [...track.stack];
  const ids = new Set(stepIds);
  if (mode === "guide" || mode === "guide_transition") {
    // Hand guidance moves the arm off any step and the server clears history.
    stack = []; at = false; origin = null;
  } else {
    // Guiding just ended (hold, halt or timeout): the arm is wherever the hand
    // left it, even if a step was marked while guiding.
    if (track.mode === "guide" || track.mode === "guide_transition") { at = false; origin = null; }
    const rewinds = Math.max(0, added.length - delta), unexplained = Math.max(0, delta - added.length);
    if (rewinds > 0 && added.length && track.undo >= LIVE_HISTORY_MOVES) {
      // Full history: each new move evicted the oldest entry; nothing was retraced.
      stack.splice(0, rewinds);
    } else if (rewinds > 0) {
      // A single clean retrace returns to where its move started; anything more
      // (history cleared, halted/failed retrace, a trip) is not trusted.
      const popped = stack.splice(Math.max(0, stack.length - rewinds));
      at = rewinds === 1 && popped.length === 1 && popped[0].from != null && mode !== "halted" && !live.error && !newTrip;
      if (at) cursor = popped[0].from;
      origin = at ? cursor : null;
    }
    for (const id of added) {
      const reached = ids.has(id);
      stack.push({ from: origin, to: reached ? id : null });
      if (reached) { cursor = id; at = true; origin = id; } else { at = false; origin = null; }
    }
    for (let k = 0; k < unexplained; k++) { stack.push({ from: origin, to: null }); at = false; origin = null; }
    if (stack.length > undo) stack = stack.slice(stack.length - undo);
    // Unrecorded or unknown motion (back-off, a halt off the step): no known start.
    if (newTrip || mode === "backoff" || (mode === "halted" && !at)) origin = null;
    if (["moving", "backoff"].includes(mode) || newTrip) at = false;
  }
  return { ...track, cursor, at, origin, stack, undo, serial: latest, mode, trip };
}

// Rewind only a move that provably ended at the cursor and started at a known
// step: retracing a move from an unknown start (after a trip, nudge or halt)
// would lead back toward that unknown pose, e.g. a contact.
const confidentRewind = (track, undoCount, id) => track.at && track.cursor === id && undoCount > 0 &&
  track.stack.length > 0 && track.stack.length <= undoCount && track.stack.at(-1).to === id &&
  track.stack.at(-1).from != null;
// Queue builders. Each returns run items or null when unavailable.
// A cursor naming a step that no longer exists (deleted) makes Next and Run
// unavailable: the operator picks a step explicitly. Only a null cursor (a new
// session or nothing selected) means "from the first step".
export const liveCursorMissing = (tape, track) => track.cursor != null && liveStepIndex(tape, track.cursor) < 0;
export function nextQueue(tape, track) {
  if (liveCursorMissing(tape, track)) return null;
  const step = tape.steps[liveStepIndex(tape, track.cursor) + 1];
  return step && !step.blocked ? [stepItem(step)] : null;
}
export function runQueue(tape, track) {
  if (liveCursorMissing(tape, track)) return null;
  const steps = tape.steps.slice(liveStepIndex(tape, track.cursor) + 1);
  return steps.length && steps.length <= LIVE_MAX_STEPS && !steps.some(s => s.blocked) ? steps.map(stepItem) : null;
}
// Items that bring the arm to the end of step `index` from anywhere: poses are
// the only fixed places, so go to the nearest pose at or before it, then run the
// moves after that pose. null when no pose precedes it.
export function reachQueue(tape, index) {
  let anchor = index;
  while (anchor >= 0 && isMove(tape.steps[anchor])) anchor--;
  if (anchor < 0 || index >= tape.steps.length || tape.steps[anchor].blocked) return null;
  return [gotoItem(tape.steps[anchor]), ...tape.steps.slice(anchor + 1, index + 1).map(moveItem)];
}
// Track update when a step is deleted: a deleted cursor moves to its
// predecessor (not "at" it), so Next goes to the deleted step's successor and
// Back to the predecessor, both explicit and labelled.
export function trackAfterDelete(track, tape, id) {
  if (track.cursor !== id) return track;
  const i = liveStepIndex(tape, id);
  return { ...track, cursor: i > 0 ? tape.steps[i - 1].id : null, at: false };
}
export function backQueue(tape, track, undoCount = 0) {
  const i = liveStepIndex(tape, track.cursor);
  if (i < 0 || tape.steps[i].blocked) return null;
  if (confidentRewind(track, undoCount, track.cursor)) return [{ kind: "rewind" }];
  const step = tape.steps[i];
  if (!track.at) return reachQueue(tape, i); // off the step (nudge, trip, halt): return to it
  if (i === 0) return null;
  // At the end of a move: the same distances reversed lead back to where it began,
  // the end of the step before (named so the tracker lands there).
  if (isMove(step) && !tape.steps[i - 1].blocked) return [{ ...moveItem(step), id: tape.steps[i - 1].id, delta_m: step.delta_m.map(v => -v),
    dwell_s: 0, baseline: null }];
  return reachQueue(tape, i - 1);
}
export function retryTarget(tape, track, trip) {
  const tripped = trip?.item_id != null && liveStepIndex(tape, trip.item_id) >= 0 ? trip.item_id : null;
  return tripped ?? (liveStepIndex(tape, track.cursor) >= 0 ? track.cursor : null);
}
export function retryQueue(tape, track, undoCount = 0, trip = null) {
  const id = retryTarget(tape, track, trip);
  if (id == null) return null;
  const i = liveStepIndex(tape, id), step = tape.steps[i];
  if (step.blocked) return null;
  if (!trip && confidentRewind(track, undoCount, id)) return [{ kind: "rewind" }, stepItem(step)];
  // Retry repeats the approach: back to where the step starts, then the step. A
  // move with no pose before it has no known start to return to.
  const lead = i > 0 ? reachQueue(tape, i - 1) : null;
  if (lead) return [...lead, stepItem(step)];
  return isMove(step) ? null : [gotoItem(step)];
}
// A short description of a queue for button titles and status messages.
export function queueSummary(items, tape) {
  if (!items?.length) return "";
  return items.map(item => {
    if (item.kind === "rewind") return "retrace the last movement";
    const step = tape.steps.find(s => s.id === item.id);
    if (item.kind === "goto") return `go to “${step?.name ?? "pose"}”`;
    return isMove(step) && !qDiffers(step.delta_m, item.delta_m, 0, 3) ? `move “${step.name}” ${deltaText(item.delta_m)}`
      : `move ${deltaText(item.delta_m)}`;
  }).join(", then ");
}
export function liveQueues(tape, track, hardware) {
  const undo = liveUndoCount(hardware), trip = hardware?.live?.trip ?? null;
  return { next: nextQueue(tape, track), run: runQueue(tape, track), back: backQueue(tape, track, undo),
    retry: retryQueue(tape, track, undo, trip) };
}

export const LIVE_SUPPORT_REQUIRED = "Live sessions need Wingman gravity support: the force guard uses the gravity model.";
// Live session readiness, mirroring /api/jog/prepare and the controller dialog.
export function liveStartProblem(hardware, tool, { online = true, locked = false } = {}) {
  if (!online) return "Motion Studio is offline.";
  if (!hardware || hardware.phase === "disconnected") return "Connect the robot to start a live session.";
  if (hardware.live_protocol !== LIVE_PROTOCOL) return "Live sessions need an updated Motion Studio backend.";
  if (locked) return "Wait for the current task, preview or session to finish.";
  if (hardware.control_hz > 200) return "Select 200 Hz or lower in Settings for Live.";
  if (hardware.phase !== "ready") return "Finish the active robot session first.";
  if (!hardware.calibrated) return "Apply the robot’s joint setup first.";
  if (!hardware.allowed) return "Physical execution is disabled on this server.";
  if (hardware.tool !== tool) return "Match the project and installed tool in Settings.";
  // The server refuses too: with no collision checking, the force guard is the
  // only contact protection and it needs the Wingman gravity model.
  if (hardware.tool !== "wingman" || hardware.gravity?.ready !== true) return LIVE_SUPPORT_REQUIRED;
  const count = hardware.motor_count;
  if (!Array.isArray(hardware.motor_states) || hardware.motor_states.length !== count ||
      hardware.motor_states.some(state => state !== 0)) return "All motors must report off before a live session starts.";
  return "";
}
// Arrow-key autorepeat after a force trip: a key held through the trip must
// not resume nudging toward the contact once the trip is cleared (Acknowledge,
// Retry, Back, Guide). Only a fresh press clears it; a real press always starts
// with a non-repeat keydown. Returns { drop, needsPress }.
export function liveNudgeGate(needsPress, repeat, tripped) {
  if (!repeat) return { drop: false, needsPress: false };
  return { drop: Boolean(needsPress || tripped), needsPress: Boolean(needsPress || tripped) };
}
// Whether a step marked from the measured pose leaves the arm
// "at" it: only in a live session that is not hand-guiding (while guiding the
// hand keeps moving the arm).
export const liveAtMeasured = hardware => hardware?.live != null &&
  !["guide", "guide_transition"].includes(hardware.live.mode);
export const LIVE_IDLE_MODES = ["hold", "halted"];
// Whether operator motion commands may be sent now (server refuses otherwise).
export function liveCommandProblem(hardware, { owned = false, pending = false } = {}) {
  const live = hardware?.live;
  if (!live) return "No live session.";
  if (!owned) return "This live session belongs to another browser tab.";
  if (hardware.phase === "support_hold")
    return "Stopped in a supported hold. Live motion cannot resume; support the arm, then Release motors.";
  if (!["running", "holding"].includes(hardware.phase)) return "Wait for the live session to settle.";
  if (pending || live.guide_pending) return "Switching mode…";
  if (live.trip && !live.trip.backoff_done) return "Backing off after a force trip…";
  if (!LIVE_IDLE_MODES.includes(live.mode)) return live.mode === "guide" || live.mode === "guide_transition"
    ? "Turn gravity mode off first." : "Moving. Halt (Esc) to stop.";
  return "";
}

// Keyboard map for the Program tab. Never c, e, l, 1, 2, 3 or ?.
// `session`: needs an active live session; `repeat`: honoured while held.
export const LIVE_KEYS = [
  { keys: "Space", action: "next", description: "Live · next step" },
  { keys: "Shift + Space", action: "run", description: "Live · run to end" },
  { keys: "Backspace", action: "back", description: "Live · back" },
  { keys: "R", action: "retry", description: "Live · retry current step" },
  { keys: "M", action: "mark", description: "Live · record in library and program" },
  { keys: "G", action: "guide", description: "Live · gravity mode (hand-guiding) on / off" },
  { keys: "← / →", action: "nudge", description: "Live · nudge −X / +X" },
  { keys: "↓ / ↑", action: "nudge", description: "Live · nudge −Y / +Y" },
  { keys: "Page Down / Page Up", action: "nudge", description: "Live · nudge −Z / +Z" },
];
const NUDGE_KEYS = { ArrowRight: ["x", 1], ArrowLeft: ["x", -1], ArrowUp: ["y", 1], ArrowDown: ["y", -1],
  PageUp: ["z", 1], PageDown: ["z", -1] };
// Space on a focused control activates that control, never live Next/Run.
const ownsSpace = target => Boolean(target?.closest?.("button, summary, a[href], [role=button]"));
export function liveKeyAction(event) {
  if (!event || event.metaKey || event.ctrlKey || event.altKey) return null;
  if (event.key === " " || event.code === "Space") return ownsSpace(event.target) ? null :
    { action: event.shiftKey ? "run" : "next", session: true, repeat: false };
  if (event.shiftKey) return null;
  if (Object.hasOwn(NUDGE_KEYS, event.key)) {
    const [axis, sign] = NUDGE_KEYS[event.key];
    return { action: "nudge", axis, sign, session: true, repeat: true };
  }
  const action = { Backspace: "back", r: "retry", m: "mark", g: "guide" }[
    event.key === "Backspace" ? "Backspace" : String(event.key).toLowerCase()];
  return action ? { action, session: action !== "mark", repeat: false } : null;
}

// Back-off outcome from the trip latch (jog_stream backoff_result):
// pending | done | not_done. Anything but an explicit 'done' is not done:
// never claim a retreat the server did not report.
export function liveBackoffOutcome(trip) {
  if (!trip || !trip.backoff_done) return { state: "pending", kind: "", reason: "" };
  const result = String(trip.backoff_result ?? "");
  // backoff_moved_mm: the distance the server actually retraced (it can be
  // shorter than requested when the executed path was short); else the request.
  if (result === "done") return Number.isFinite(trip.backoff_moved_mm)
    ? { state: "done", kind: "done", reason: "", mm: trip.backoff_moved_mm, digits: 1 }
    : { state: "done", kind: "done", reason: "", mm: trip.backoff_mm, digits: 0 };
  const [kind, ...rest] = result.split(": ");
  return { state: "not_done", kind: kind || "unknown", reason: rest.join(": ") || (kind ? "" : "outcome not reported") };
}
export const liveBackoffFact = outcome => outcome.state === "pending" ? "in progress"
  : outcome.state === "done" ? `${fixed(outcome.mm, outcome.digits)} mm done`
  : `${outcome.kind}${outcome.reason ? `: ${outcome.reason}` : ""}`;
// Status line for the live session (never claims motors are off while powered).
export function liveStatusText(hardware) {
  const live = hardware?.live;
  if (!live) return "";
  // A support hold ends live motion; the stream's last mode/trip are stale there.
  if (hardware.phase === "support_hold")
    return "Live session stopped · fixed powered hold. Live motion cannot resume; support the arm, then Release motors.";
  if (live.error) return live.error;
  const trip = live.trip;
  if (trip) {
    const outcome = liveBackoffOutcome(trip);
    return outcome.state === "pending" ? "Force trip · backing off along the executed path…"
      : outcome.state === "done" ? "Force trip · backed off and holding. Choose Retry, Back or Acknowledge."
      : `Force trip · back-off ${liveBackoffFact(outcome)}; holding at the contact pose. Choose Retry, Back or Acknowledge.`;
  }
  const queue = live.queue;
  const item = queue && queue.length ? ` (${Math.min(queue.index + 1, queue.length)}/${queue.length})` : "";
  const note = live.guard?.note;
  // The server reports a guard baseline only while the guard is armed (a move
  // is executing); between steps (dwell, planning) only the rated ceiling runs.
  const armed = live.guard?.baseline === "model" || live.guard?.baseline === "recorded";
  return {
    moving: armed ? `Moving${item} · force guard armed${note ? ` (${note})` : ""}. Esc halts.`
      : `Between steps${item} (dwell or planning) · rated joint-torque ceiling only${note ? ` (${note})` : ""}. Esc halts.`,
    dwell: `Dwelling${item} · holding at the step before the next one; rated joint-torque ceiling only. Esc halts.`,
    backoff: "Backing off along the executed path…",
    guide: `Gravity mode · hand-guiding, gravity support on, force guard off except rated torque${Number.isFinite(live.guide_remaining_s) ? ` · ${Math.ceil(live.guide_remaining_s)} s left` : ""}.`,
    guide_transition: "Switching gravity mode… keep a hand near the arm.",
    halted: "Halted · motors holding the commanded pose.",
    hold: "Holding · motors on. Ready for the next instruction.",
  }[live.mode] ?? "Live session active · motors on.";
}
function fixed(n, digits = 1) { return Number.isFinite(n) ? n.toFixed(digits) : "—"; }
export function liveTripSummary(trip, tape) {
  if (!trip) return "";
  const step = tape?.steps?.find(s => s.id === trip.item_id);
  const where = step ? ` on “${step.name}”` : trip.item_id ? ` on ${String(trip.item_id).startsWith("nudge") ? "a nudge" : "an off-tape step"}` : "";
  const limit = Number.isFinite(trip.threshold_n) ? ` (limit ${fixed(trip.threshold_n)} N, ${trip.baseline === "recorded" ? "recorded" : "model"} baseline)` : "";
  const reason = trip.reason ? ` · ${trip.reason}` : "";
  const outcome = liveBackoffOutcome(trip);
  return `Force trip${where}: ${fixed(trip.force_n)} N${limit}${reason}. ` + (outcome.state === "pending" ? "Backing off…"
    : outcome.state === "done" ? `Backed off ${fixed(outcome.mm, outcome.digits)} mm along the executed path; holding.`
    : `Back-off ${liveBackoffFact(outcome)}. Holding at the contact pose.`);
}

// Session ownership: this tab started the session the server reports.
export const liveOwnedBy = (hardware, lease, sessionId) => hardware?.live != null && Boolean(lease) &&
  sessionId != null && hardware.plan_id === sessionId;
// The automatic page-hidden halt: only while motion this tab owns is running,
// never at rest, during a back-off or with a trip latched (halting would clear
// the latch; the input deadman stops motion once keepalives stop).
export const liveHiddenHalt = hardware => hardware?.live != null && hardware.live.trip == null &&
  !["hold", "halted", "backoff"].includes(hardware.live.mode);

// Controller jogging in a live session (liveController.js). The stick moves
// the arm only while the session is idle or already jogging (no live run,
// back-off, trip back-off or hand-guiding) and the Program tab is showing;
// otherwise the tick still sends {} as the keepalive.
export const LIVE_JOG_SPEED = { min: .05, max: 1, initial: .3 };
export const liveControllerSpeed = value =>
  Math.round(Math.max(LIVE_JOG_SPEED.min, Math.min(LIVE_JOG_SPEED.max, Number(value) || LIVE_JOG_SPEED.initial)) * 100) / 100;
export function liveControllerDirection(direction, { commandProblem = "", visible = true, waiting = false } = {}) {
  const wanted = direction && typeof direction === "object" && Object.keys(direction).length > 0;
  if (!wanted || waiting) return { direction: {}, ignored: "" };
  if (!visible) return { direction: {}, ignored: "Controller jogging works while the Program tab is open." };
  if (commandProblem) return { direction: {}, ignored: `Stick ignored: ${commandProblem}` };
  return { direction: { ...direction }, ignored: "" };
}
