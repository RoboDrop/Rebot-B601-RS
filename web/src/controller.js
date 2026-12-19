export const AXES = { x: "X", y: "Y", z: "Z",
  j1: "J1 · base", j2: "J2 · shoulder", j3: "J3 · elbow", j4: "J4 · wrist",
  j5: "J5 · tilt", j6: "J6 · tool rotation", gripper: "Finger travel", none: "Unassigned" };
export const BUTTONS = { A: "A", B: "B", X: "X", Y: "Y", L: "L1 · L", R: "R1 · R", ZL: "L2 · ZL", ZR: "R2 · ZR",
  GL: "GL · back left", GR: "GR · back right", up: "D-pad ↑", down: "D-pad ↓",
  left: "D-pad ←", right: "D-pad →", minus: "−", plus: "+", LS: "Left stick press", RS: "Right stick press",
  capture: "Capture", home: "Home" };
export const ACTIONS = { none: "Unassigned", save: "Save point", rename: "Rename selected point",
  pause: "Pause jogging", rewind: "Rewind motion", redo: "Redo motion", slower: "Speed −10%", faster: "Speed +10%", reset_speed: "Speed 30%",
  release: "Release motors · double press",
  // Live session only; the controller jog dialog ignores them.
  guide: "Live · gravity mode on/off", next: "Live · next step", ...Object.fromEntries(Object.entries(AXES).filter(([k]) => k !== "none")
    .flatMap(([key, title]) => [[`${key}-`, `${title} −`], [`${key}+`, `${title} +`]])) };
export const DEFAULT_MAPPING = {
  axes: { lx: { command: "none", invert: false }, ly: { command: "z", invert: true },
    rx: { command: "j5", invert: true }, ry: { command: "j4", invert: true } },
  buttons: { A: "save", X: "rename", B: "pause", Y: "reset_speed", L: "j6-", R: "j6+",
    ZL: "j1-", ZR: "j1+", GL: "slower", GR: "faster", minus: "rewind", plus: "redo",
    up: "x+", down: "x-", left: "y+", right: "y-", LS: "guide", RS: "next",
    capture: "save", home: "pause" }, deadzone: .15,
};
export function sanitizeMapping(value) {
  const result = structuredClone(DEFAULT_MAPPING);
  for (const key of Object.keys(result.axes)) {
    const source = value?.axes?.[key];
    if (source && Object.hasOwn(AXES, source.command))
      result.axes[key] = { command: source.command, invert: source.invert === true };
  }
  for (const key of Object.keys(BUTTONS))
    if (Object.hasOwn(ACTIONS, value?.buttons?.[key])) result.buttons[key] = value.buttons[key];
  if (Number.isFinite(value?.deadzone) && value.deadzone >= .1 && value.deadzone <= .4) result.deadzone = value.deadzone;
  return result;
}
export const MAPPING_KEY = "rebot-switch2-v2";
export function loadMapping() {
  try {
    const current = localStorage.getItem(MAPPING_KEY);
    if (current) return sanitizeMapping(JSON.parse(current));
    const previous = JSON.parse(localStorage.getItem('rebot-switch2-v1'));
    const buttons = Object.fromEntries(['A','B','X','Y','GL','GR','LS','RS','capture','home']
      .filter(key => previous?.buttons?.[key]).map(key => [key, previous.buttons[key]]));
    return sanitizeMapping({ buttons, deadzone: previous?.deadzone });
  }
  catch { return sanitizeMapping(null); }
}
export function deadzone(value, zone) {
  if (!Number.isFinite(value) || Math.abs(value) <= zone) return 0;
  return Math.sign(value) * Math.min(1, (Math.abs(value) - zone) / (1 - zone));
}
export function stickVelocity(value, zone) {
  const normalized = deadzone(value, zone);
  return Math.sign(normalized) * normalized * normalized;
}
export function controllerDirection(sample, mapping, tool) {
  if (!sample?.connected) return {};
  const values = {};
  const add = (key, value) => { if (key !== "none" && (key !== "gripper" || tool === "gripper")) values[key] = (values[key] || 0) + value; };
  for (const [axis, binding] of Object.entries(mapping.axes))
    add(binding.command, stickVelocity(sample.axes?.[axis] ?? 0, mapping.deadzone) * (binding.invert ? -1 : 1));
  for (const button of sample.buttons || []) {
    const command = mapping.buttons[button] || "none";
    if (/[+-]$/.test(command)) add(command.slice(0, -1), command.endsWith("+") ? 1 : -1);
  }
  // Do not blend Cartesian translation with joint rotation or finger travel.
  // The strongest group wins; X/Y/Z can be combined for diagonal translation.
  const groups = [["x", "y", "z"], ["j1", "j2", "j3", "j4", "j5", "j6"], ["gripper"]];
  const group = groups.sort((a, b) => Math.max(...b.map(k => Math.abs(values[k] || 0))) - Math.max(...a.map(k => Math.abs(values[k] || 0))))[0];
  return Object.fromEntries(group.filter(k => Math.abs(values[k] || 0) > .001).map(k => [k, Math.max(-1, Math.min(1, values[k]))]));
}
// Keep controller mappings frame-independent. Only translation commands
// acquire a prefix on the wire, so a neutral poll is always an empty object.
export function jogDirection(direction, frame) {
  if (frame !== "tool" || !(direction.x || direction.y || direction.z)) return direction;
  return Object.fromEntries(Object.entries(direction).map(([axis, value]) =>
    [["x", "y", "z"].includes(axis) ? "tool_" + axis : axis, value]));
}
export function jogFeedback(stream) {
  if (stream?.error) return { pause: true, bad: true,
    text: `${stream.error} Let go of both sticks and all direction buttons, then press Resume robot jogging.` };
  if (stream?.blocked_reason) return { pause: false, bad: true,
    text: `${stream.blocked_reason} You can choose another direction without pressing Resume.` };
  if (stream?.notice) return { pause: false, bad: false, text: stream.notice };
  if (stream?.planning && stream.stopped) return { pause: false, bad: false, text: 'Checking this movement…' };
  return null;
}
// Input interlock: reconnects and UI focus changes always need a neutral sample.
export class ControllerInput {
  constructor() { this.reset(); }
  reset() { this.neutral = false; this.previous = new Set(); this.releaseAt = null; this.releaseButton = null; }
  read(sample, mapping, tool, now) {
    if (!sample?.connected) { this.reset(); return { direction: {}, actions: [] }; }
    const pressed = new Set(sample.buttons || []);
    const direction = controllerDirection(sample, mapping, tool);
    if (!this.neutral) {
      this.neutral = !Object.keys(direction).length && !pressed.size;
      this.previous = pressed;
      return { direction: {}, actions: [] };
    }
    const actions = [];
    for (const button of pressed) {
      if (this.previous.has(button)) continue;
      const action = mapping.buttons[button];
      if (!action || action === "none" || /[+-]$/.test(action)) continue;
      if (action === "release") {
        if (this.releaseAt !== null && this.releaseButton === button && now - this.releaseAt < 700) {
          actions.push("release"); this.releaseAt = null; this.releaseButton = null;
        } else { this.releaseAt = now; this.releaseButton = button; actions.push("release_hint"); }
      } else actions.push(action);
    }
    this.previous = pressed;
    return { direction, actions: [...new Set(actions)] };
  }
}
