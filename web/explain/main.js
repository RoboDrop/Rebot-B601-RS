// Explain page: replays recorded runs (web/explain/runs.json, made by scripts/export_explainer_data.py)
// on the real 3D arm and shows commanded vs reported torque per joint. Read-only: never calls the
// hardware API, only loads the robot model.
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import URDFLoader from "urdf-loader";
import { applyJointProfile } from "../src/jointProfile.js";
import { applyPose } from "../src/poseInteraction.js";
import runs from "./runs.json" with { type: "json" };
import "./style.css";

// Half-second trailing average of one joint's series (single 50 ms frames are noisy in stiff modes).
function smooth(F, key, j, hz) {
  const n = Math.max(1, Math.round(hz / 2)), out = new Array(F.length); let sum = 0;
  for (let i = 0; i < F.length; i++) {
    sum += F[i][key][j]; if (i >= n) sum -= F[i - n][key][j];
    out[i] = sum / Math.min(i + 1, n);
  }
  return out;
}

for (const run of runs) {
  const F = run.frames, k = Math.round(run.hz / 4);
  // The recorder labels planned holds as "motion": call a stiff frame "holding" when no joint
  // moved more than 0.05 deg over the surrounding half second.
  F.forEach((f, i) => {
    if (f.mode !== "stiff_move") return;
    const a = F[Math.max(0, i - k)], b = F[Math.min(F.length - 1, i + k)];
    if (a.q.every((v, j) => Math.abs(b.q[j] - v) < 0.05 * Math.PI / 180)) f.mode = "stiff_hold";
  });
  // Panel, arcs and graph all show half-second averages, centred on each frame.
  const keys = ["cmd", "rep", "ff", "spring", "damper"];
  const avg = keys.map(key => [0, 1, 2, 3, 4, 5].map(j => smooth(F, key, j, run.hz)));
  F.forEach((f, i) => {
    const c = Math.min(F.length - 1, i + k);
    keys.forEach((key, n) => { f[key] = avg[n].map(series => series[c]); });
  });
}

const TOLD = "#4ea8ff", SAYS = "#ff9a3c", GRAV = "#9aa6ad", SPRING = "#c58cff", DAMP = "#5fd1b5", ANGLE = "#7ddc6f";
const MODES = {
  stiff_move: ["Moving · stiff", "Each motor is a strong spring dragged along the planned path, plus a gravity push. The arm goes where it is told even if the gravity push is a bit off."],
  stiff_hold: ["Holding still · stiff", "Strong spring toward a fixed target, plus a gravity push. If the gravity push is slightly wrong, the spring quietly makes up the difference and the arm barely moves."],
  to_guide: ["Switching to gravity mode", "The spring is being weakened from 150 to 15 over half a second. Whatever the spring was correcting is now left to the gravity push."],
  guide: ["Gravity mode · hand-guiding", "Weak spring whose target follows the arm, so it holds nothing. Only the gravity push keeps the arm up. If that push is wrong, the arm drifts, unless the motor's magnetic notches or friction catch it."],
  starting: ["Starting up", "Motors are switching on and holding where the arm already is."],
  other: ["Other", ""],
};
const MODE_COLOR = { stiff_move: "#3a6ea5", stiff_hold: "#2f5d50", to_guide: "#a5843a", guide: "#a55a3a", starting: "#555", other: "#444" };
const FINDINGS = [
  { title: "1. J2 and J3 say they push about 5–7 % harder than they were told",
    body: "Compare the blue and orange arcs on J3 while the arm holds still: the orange one is always a little longer (about +0.2 N·m here). The motor's own torque report runs high. J2 does the same, by about 7 %. J1 doesn't.",
    run: "holds", joint: 2, at: f => f.mode === "stiff_hold" && f.q[2] > 0.2 },
  { title: "2. Gravity was modelled from the 'says' numbers, so J3 got too much gravity push",
    body: "The weight model was fitted to the motor's reports, which run high, so the gravity push sent to J3 came out too big. In stiff modes the spring hides this. In gravity mode there is no spring, so when gravity mode starts J3 lifts 1.8° by itself. Watch the J3 angle (green) jump right after the yellow 'switching' band.",
    run: "guide_old", joint: 2, at: f => f.mode === "to_guide", lead: 1.5 },
  { title: "3. Fixed on 6 Dec: gravity rebuilt from the 'told' numbers",
    body: "Same test, same pose, new weight model fitted to what the motors are told. J3 now moves 0.04° when gravity mode starts instead of 1.8°.",
    run: "guide_new", joint: 2, at: f => f.mode === "to_guide", lead: 1.5 },
  { title: "4. Still open: J5 (wrist) sinks about 1° in gravity mode",
    body: "At every pose the wrist tips about 1° when gravity mode starts and then stays there. Its gravity push is about 0.3 N·m off. The cause isn't known yet; the wrist motors' notches have never been measured.",
    run: "guide_new", joint: 4, at: f => f.mode === "to_guide", lead: 1.5 },
  { title: "5. Why it once ran away: the notches were holding J3",
    body: "J3's magnetic notches (cogging) catch small pushes. An experiment cancelled them in gravity mode, and the extra J3 gravity push from #2 then lifted the forearm from 14° to 109° untouched until the safety limit stopped it. Fix #3 removes the extra push.",
    run: "runaway", joint: 2, at: f => f.mode === "guide" },
];

const state = { run: runs[0], i: 0, t: 0, playing: false, speed: 2, joint: 2, robot: null, scale: [] };
const $ = id => document.getElementById(id);

// ---------- 3D view ----------
const view = $("view");
const renderer = new THREE.WebGLRenderer({ antialias: true });
renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
view.appendChild(renderer.domElement);
const scene = new THREE.Scene();
scene.background = new THREE.Color("#171c20");
const camera = new THREE.PerspectiveCamera(38, 1, 0.005, 20);
camera.up.set(0, 0, 1);
camera.position.set(0.75, -0.95, 0.6);
const controls = new OrbitControls(camera, renderer.domElement);
controls.target.set(0.05, 0, 0.22);
controls.enableDamping = true;
scene.add(new THREE.HemisphereLight(0xdce9f4, 0x707b65, 2.8));
const sun = new THREE.DirectionalLight(0xffffff, 3.0); sun.position.set(1, -1, 2); scene.add(sun);
const grid = new THREE.GridHelper(2, 40, 0x52605e, 0x343f42); grid.rotation.x = Math.PI / 2; scene.add(grid);
const arcs = new THREE.Group(); scene.add(arcs);

const loader = new URDFLoader(new THREE.LoadingManager(() => {
  if (!state.robot) return;
  applyJointProfile(state.robot);
  scene.add(state.robot);
  showFrame();
}));
loader.workingPath = "/robot/urdf/";
loader.load("/api/robot/wingman.urdf", robot => { state.robot = robot; }, undefined,
  err => { $("mode").innerHTML = `<b>Could not load the arm model.</b> Is Motion Studio running? (${err})`; });

function torqueArc(joint, value, scale, radius, color, emphasis) {
  const frac = Math.min(Math.abs(value) / scale, 1) * 0.85;
  if (frac < 0.01) return;
  const geo = new THREE.TorusGeometry(radius, emphasis ? 0.0045 : 0.0028, 8, 48, frac * Math.PI * 2);
  const mesh = new THREE.Mesh(geo, new THREE.MeshBasicMaterial({ color, transparent: true, opacity: emphasis ? 1 : 0.6, depthTest: false }));
  mesh.renderOrder = 10;
  const axis = joint.axis.clone().applyQuaternion(joint.getWorldQuaternion(new THREE.Quaternion())).normalize();
  mesh.position.copy(joint.getWorldPosition(new THREE.Vector3()));
  mesh.quaternion.setFromUnitVectors(new THREE.Vector3(0, 0, 1), value < 0 ? axis.clone().negate() : axis);
  arcs.add(mesh);
}

function drawArcs(f) {
  for (const m of [...arcs.children]) { m.geometry.dispose(); m.material.dispose(); arcs.remove(m); }
  if (!state.robot) return;
  for (let j = 0; j < 6; j++) {
    const joint = state.robot.joints[`joint${j + 1}`];
    if (!joint) continue;
    const big = j === state.joint, r = j < 3 ? 0.075 : 0.05;
    torqueArc(joint, f.cmd[j], state.scale[j], r, TOLD, big);
    torqueArc(joint, f.rep[j], state.scale[j], r + (j < 3 ? 0.016 : 0.012), SAYS, big);
  }
}

function resize() {
  const w = view.clientWidth, h = view.clientHeight;
  renderer.setSize(w, h); camera.aspect = w / h; camera.updateProjectionMatrix();
  drawChart();
}
new ResizeObserver(resize).observe(view);

// ---------- panels ----------
function selectRun(id, t = 0, joint) {
  state.run = runs.find(r => r.id === id);
  state.scale = [0, 1, 2, 3, 4, 5].map(j => Math.max(0.5, ...state.run.frames.map(f => Math.max(Math.abs(f.cmd[j]), Math.abs(f.rep[j])))));
  if (joint !== undefined) state.joint = joint;
  state.t = t;
  renderRuns();
  showFrame();
}

function renderRuns() {
  $("runs").innerHTML = runs.map(r => `<button class="run ${r === state.run ? "on" : ""}" data-id="${r.id}">
    <b>${r.title}</b><span>${r.story}</span></button>`).join("");
  for (const b of $("runs").querySelectorAll(".run")) b.onclick = () => selectRun(b.dataset.id);
}

function bar(parts, scale) {
  // signed, stacked from zero; centre line at 50 %
  let x = 0, html = "";
  for (const [v, cls] of parts) {
    const a = x, b = x + v; x = b;
    const lo = Math.min(a, b), hi = Math.max(a, b);
    html += `<i class="${cls}" style="left:${50 + 50 * lo / scale}%;width:${50 * (hi - lo) / scale}%"></i>`;
  }
  return html;
}

function renderJoints(f) {
  $("joints").innerHTML = [0, 1, 2, 3, 4, 5].map(j => {
    const s = state.scale[j], gap = f.rep[j] - f.cmd[j];
    return `<div class="joint ${j === state.joint ? "on" : ""}" data-j="${j}">
      <div class="jh"><b>J${j + 1}</b><span>${(f.q[j] * 180 / Math.PI).toFixed(1)}°</span>
        <span>told <b class="told">${f.cmd[j].toFixed(2)}</b></span><span>says <b class="says">${f.rep[j].toFixed(2)}</b></span>
        <span class="gap ${Math.abs(gap) > 0.15 ? "big" : ""}">diff ${gap >= 0 ? "+" : ""}${gap.toFixed(2)} N·m</span></div>
      <div class="bars"><div class="track">${bar([[f.ff[j], "grav"], [f.spring[j], "spring"], [f.damper[j], "damp"]], s)}<em></em></div>
        <div class="track thin">${bar([[f.rep[j], "says"]], s)}<em></em></div></div>
      <div class="jf">gravity push ${f.ff[j].toFixed(2)} · spring ${f.spring[j].toFixed(2)} · damper ${f.damper[j].toFixed(2)} · stiffness ${f.kp[j]}</div>
    </div>`;
  }).join("");
  for (const d of $("joints").querySelectorAll(".joint")) d.onclick = () => { state.joint = +d.dataset.j; showFrame(); };
}

function renderFindings() {
  $("findings").innerHTML = FINDINGS.map((c, k) => `<div class="card"><h3>${c.title}</h3><p>${c.body}</p>
    <button data-k="${k}">Show me →</button></div>`).join("");
  for (const b of $("findings").querySelectorAll("button")) b.onclick = () => {
    const c = FINDINGS[+b.dataset.k], run = runs.find(r => r.id === c.run);
    const f = run.frames.find(c.at) || run.frames[0];
    selectRun(c.run, Math.max(0, f.t - (c.lead ?? 0.5)), c.joint);
    state.playing = true; state.speed = 1; $("speed").value = "1"; $("play").textContent = "❚❚ Pause";
    $("view").scrollIntoView({ behavior: "smooth", block: "nearest" });
  };
}

// ---------- timeline chart ----------
const chart = $("chart");
function drawChart() {
  const run = state.run, F = run.frames, j = state.joint;
  const W = chart.clientWidth, H = chart.clientHeight, dpr = Math.min(devicePixelRatio, 2);
  chart.width = W * dpr; chart.height = H * dpr;
  const g = chart.getContext("2d"); g.scale(dpr, dpr); g.clearRect(0, 0, W, H);
  const L = 48, R = 48, T = 16, B = 22, w = W - L - R, h = H - T - B, tEnd = F[F.length - 1].t || 1;
  const X = t => L + w * t / tEnd;
  // mode band
  for (let k = 0; k < F.length; k++) {
    g.fillStyle = MODE_COLOR[F[k].mode]; g.fillRect(X(F[k].t), 2, Math.max(1, X(F[Math.min(k + 1, F.length - 1)].t) - X(F[k].t)), 8);
  }
  const vals = F.flatMap(f => [f.cmd[j], f.rep[j], f.ff[j]]);
  let lo = Math.min(...vals), hi = Math.max(...vals); const pad = 0.08 * (hi - lo || 1); lo -= pad; hi += pad;
  const Y = v => T + h * (1 - (v - lo) / (hi - lo));
  const ang = F.map(f => f.q[j] * 180 / Math.PI); let alo = Math.min(...ang), ahi = Math.max(...ang);
  if (ahi - alo < 2) { const m = (ahi + alo) / 2; alo = m - 1; ahi = m + 1; }
  const YA = v => T + h * (1 - (v - alo) / (ahi - alo));
  g.font = "11px system-ui"; g.fillStyle = "#8a979e"; g.strokeStyle = "#2b3439";
  for (let k = 0; k <= 4; k++) {
    const v = lo + (hi - lo) * k / 4, y = Y(v);
    g.beginPath(); g.moveTo(L, y); g.lineTo(L + w, y); g.stroke();
    g.fillText(v.toFixed(2), 4, y + 4);
    g.fillStyle = ANGLE; g.fillText((alo + (ahi - alo) * k / 4).toFixed(1) + "°", L + w + 6, YA(alo + (ahi - alo) * k / 4) + 4); g.fillStyle = "#8a979e";
  }
  g.fillText("N·m", 4, T - 4);
  for (let s = 0; s <= tEnd; s += tEnd > 60 ? 10 : 2) g.fillText(`${s}s`, X(s) - 6, H - 6);
  const line = (get, color, Yf, dash = []) => {
    g.beginPath(); g.setLineDash(dash); g.strokeStyle = color; g.lineWidth = 1.4;
    F.forEach((f, k) => { const x = X(f.t), y = Yf(get(f, k)); k ? g.lineTo(x, y) : g.moveTo(x, y); });
    g.stroke(); g.setLineDash([]);
  };
  line(f => f.ff[j], GRAV, Y, [4, 3]);
  line(f => f.cmd[j], TOLD, Y);
  line(f => f.rep[j], SAYS, Y);
  line((f, k) => ang[k], ANGLE, YA);
  g.fillStyle = "#e6edf0"; g.font = "bold 12px system-ui"; g.fillText(`J${j + 1} · ${run.title}`, L + 6, T + 14);
  const x = X(state.t); g.strokeStyle = "#fff"; g.lineWidth = 1.5; g.beginPath(); g.moveTo(x, 0); g.lineTo(x, H); g.stroke();
  chart.onpointerdown = e => {
    const seek = ev => { const r = chart.getBoundingClientRect(); state.t = Math.min(tEnd, Math.max(0, (ev.clientX - r.left - L) / w * tEnd)); showFrame(); };
    seek(e); chart.setPointerCapture(e.pointerId); chart.onpointermove = seek;
    chart.onpointerup = () => { chart.onpointermove = null; };
  };
}

// ---------- frame / playback ----------
function showFrame() {
  const F = state.run.frames;
  state.i = Math.min(F.length - 1, Math.max(0, Math.round(state.t * state.run.hz)));
  const f = F[state.i];
  if (state.robot) { applyPose(state.robot, [...f.q, 0], true); drawArcs(f); }
  const [name, text] = MODES[f.mode] || MODES.other;
  $("mode").innerHTML = `<span class="pill" style="background:${MODE_COLOR[f.mode]}">${name}</span>${text}`;
  $("clock").textContent = `${f.t.toFixed(1)} s / ${F[F.length - 1].t.toFixed(0)} s`;
  renderJoints(f);
  drawChart();
}

$("play").onclick = () => { state.playing = !state.playing; $("play").textContent = state.playing ? "❚❚ Pause" : "▶ Play"; };
$("speed").onchange = e => { state.speed = +e.target.value; };
let last = performance.now();
function tick(now) {
  const dt = (now - last) / 1000; last = now;
  if (state.playing) {
    const end = state.run.frames[state.run.frames.length - 1].t;
    state.t += dt * state.speed;
    if (state.t >= end) { state.t = end; state.playing = false; $("play").textContent = "▶ Play"; }
    const i = Math.round(state.t * state.run.hz);
    if (i !== state.i) showFrame();
  }
  controls.update();
  renderer.render(scene, camera);
  requestAnimationFrame(tick);
}
renderFindings();
// Open on a clean stiff hold, not the start-up frame resting on the Home bumper.
selectRun(runs[0].id, (runs[0].frames.find(f => f.mode === "stiff_hold" && f.q[2] > 0.2) || runs[0].frames[0]).t, 2);
requestAnimationFrame(tick);
