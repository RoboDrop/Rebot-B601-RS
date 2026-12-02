import React, { useState, useEffect, useRef, useMemo } from "react";
import { createRoot } from "react-dom/client";
import Scene from "./Scene.jsx";
import { createHistory } from "./history.js";
import {
  HOME,
  projectHome,
  projectHomeTool,
  withProjectHome,
  isReferenceHome,
  TOOLS,
  poseForTool,
  LOW,
  HIGH,
  setJointLimits,
  uid,
  loadDocument,
  validateDocument,
  sample,
  planStartSource,
  matchesPlanStart,
  capturedRobotPose,
} from "./document.js";
import { api, download, isPlannerBusy } from "./utils.js";
import PosePanel from "./panels/PosePanel.jsx";
import SequencePanel from "./panels/SequencePanel.jsx";
import { sequenceStartContext, sequenceProblem, sequenceSize, executedStepCount, MAX_SEQUENCE_STEPS } from "./sequence.js";
import ScenePanel from "./panels/ScenePanel.jsx";
import { toolContext, sameInstalledTool, planToolScene } from './toolScene.js';
import ToolPanel from './panels/ToolPanel.jsx';
import ConnectionControls from "./panels/ConnectionControls.jsx";
import Help from "./Help.jsx";
import HardwarePanel from "./panels/HardwarePanel.jsx";
import RobotStopControls from "./RobotStopControls.jsx";
import ControllerJogDialog from "./panels/ControllerJogDialog.jsx";
import "./style.css";

function App() {
  const [doc, setDoc] = useState(loadDocument),
    [plan, setPlan] = useState(null),
    [time, setTime] = useState(0),
    [playing, setPlaying] = useState(false),
    [speed, setSpeed] = useState(1);
  const [tcp, setTcp] = useState(null);
  const [busy, setBusy] = useState(false),
    [notice, setNotice] = useState(
      "Ready.",
    ),
    [error, setError] = useState(false);
  const [tab, setTab] = useState("sequence"),
    [ready, setReady] = useState(false),
    [check, setCheck] = useState(null),
    [showPoseEditor, setShowPoseEditor] = useState(false);
  const [hardware, updateHardware] = useState({ phase: "disconnected" }),
    [online, setOnline] = useState(false),
    [cameraView, setCameraView] = useState({ view: "iso" });
  const [cameraLocked, setCameraLocked] = useState(false),
    [showJointLocks, setShowJointLocks] = useState(true),
    [showHotkeys, setShowHotkeys] = useState(false),
    [showJog, setShowJog] = useState(false);
  const history = useRef(createHistory()), docRef = useRef(doc), hotkeyDialog = useRef(null);
  const [preview, setPreview] = useState(false),
    [recordingPreview, setRecordingPreview] = useState(null),
    [storageError, setStorageError] = useState(""),
    [otherTab, setOtherTab] = useState(false);
  const poseEditor = useRef(null),
    revision = useRef(0),
    file = useRef(),
    clock = useRef(0),
    executionLease = useRef(null),
    executionPending = useRef(false),
    capturePending = useRef(false),
    jogInputSequence = useRef(0);
  const active = ["preparing", "running", "holding", "stopping", "teaching", "teaching_transition", "support_hold"].includes(hardware.phase),
    recording = hardware.phase === "recording",
    locked = busy || playing || active || recording || showJog,
    startSource = planStartSource(hardware),
    startMatches = matchesPlanStart(plan, hardware.actual);
  const displayTool = active || recording || recordingPreview ? (hardware.tool ?? doc.tool) : doc.tool;
  const rawQ =
    (active || recording) && hardware.actual
      ? (hardware.measured || hardware.actual)
      : recordingPreview || (preview && plan
        ? sample(plan, time)
        : doc.q);
  const q = useMemo(() => poseForTool(rawQ, displayTool), [rawQ, displayTool]);
  useEffect(() => {
    if (preview) poseEditor.current?.clearLocks();
  }, [preview, time]);
  const setupRevision = useRef(undefined), toolRevision = useRef(undefined);
  function setHardware(state) {
    if (state.joint_limits) setJointLimits(state.joint_limits);
    if (setupRevision.current !== state.setup_revision || toolRevision.current !== state.tool) {
      invalidatePlan();
      setupRevision.current = state.setup_revision;
      toolRevision.current = state.tool;
    }
    updateHardware(state);
  }
  function message(text, bad = false) {
    setNotice(text);
    setError(bad);
  }
  function invalidatePlan() {
    revision.current++;
    setPlan(null);
    setPreview(false);
    setTime(0);
    setPlaying(false);
    setCheck(null);
    setRecordingPreview(null);
  }
  function edit(fn) {
    const previous = docRef.current;
    const next = fn(previous);
    if (JSON.stringify(next) === JSON.stringify(previous)) return;
    history.current.record(previous);
    docRef.current = next;
    setDoc(next);
    invalidatePlan();
  }
  function restoreHistory(direction) {
    if (locked) return;
    const next = history.current[direction](docRef.current);
    if (!next) return;
    poseEditor.current?.clearLocks();
    docRef.current = next;
    setDoc(next);
    invalidatePlan();
    message(direction === "undo" ? "Undone." : "Redone.");
  }
  useEffect(() => {
    const end = () => history.current.end();
    window.addEventListener("pointerup", end);
    window.addEventListener("pointercancel", end);
    window.addEventListener("blur", end);
    return () => {
      window.removeEventListener("pointerup", end);
      window.removeEventListener("pointercancel", end);
      window.removeEventListener("blur", end);
    };
  }, []);
  useEffect(() => {
    if (showHotkeys) hotkeyDialog.current?.showModal();
    else hotkeyDialog.current?.close();
  }, [showHotkeys]);
  async function task(fn) {
    setBusy(true);
    try {
      await fn();
    } catch (e) {
      message(e.message, true);
    } finally {
      setBusy(false);
    }
  }
  async function executePlan() {
    if (executionPending.current || locked || !online || !plan || plan.simulation_only || !startMatches ||
      !hardware.allowed || !hardware.calibrated || hardware.phase !== "ready") return;
    executionPending.current = true;
    try {
      await task(async () => {
        const result = await api("execute", {
          plan_id: plan.id,
          confirm: "EXECUTE ON REBOT",
        });
        executionLease.current = result.lease;
        setHardware(result);
        message("Physical run started. Keep this page active.");
      });
    } finally {
      executionPending.current = false;
    }
  }
  useEffect(() => {
    try {
      localStorage.setItem("rebot-project-v1", JSON.stringify(doc));
      setStorageError("");
    } catch {
      setStorageError(
        "Local save failed. Export a project file to keep your work.",
      );
    }
  }, [doc]);
  useEffect(() => {
    // Each tab autosaves its own copy of the project to the same browser
    // storage, so the last tab to change overwrites the other tab's edits.
    if (typeof BroadcastChannel === "undefined") return;
    const channel = new BroadcastChannel("rebot-motion-studio");
    const id = Math.random().toString(36).slice(2), seen = new Map();
    const announce = () => channel.postMessage({ id, type: "here" });
    channel.onmessage = ({ data }) => {
      if (!data || data.id === id) return;
      if (data.type === "bye") seen.delete(data.id);
      else seen.set(data.id, performance.now());
      if (data.type === "hello") announce();
      setOtherTab(seen.size > 0);
    };
    channel.postMessage({ id, type: "hello" });
    const timer = setInterval(() => {
      announce();
      for (const [other, at] of seen) if (performance.now() - at > 5000) seen.delete(other);
      setOtherTab(seen.size > 0);
    }, 2000);
    const bye = () => channel.postMessage({ id, type: "bye" });
    window.addEventListener("pagehide", bye);
    return () => {
      bye();
      clearInterval(timer);
      window.removeEventListener("pagehide", bye);
      channel.close();
    };
  }, []);
  useEffect(() => {
    let alive = true;
    let pending = false;
    async function tick() {
      if (pending) return;
      pending = true;
      try {
        const h = await api("status", undefined, { signal: AbortSignal.timeout?.(10000) });
        if (alive) {
          setHardware(h);
          setOnline(true);
        }
      } catch {
        if (alive) setOnline(false);
      } finally {
        pending = false;
      }
    }
    tick();
    const id = setInterval(tick, 1000);
    return () => {
      alive = false;
      clearInterval(id);
    };
  }, []);
  useEffect(() => {
    if (!active || !executionLease.current) return;
    const controller = new AbortController();
    let pending = false;
    async function heartbeat() {
      if (pending) return;
      pending = true;
      try {
        const state = await api("heartbeat", { lease: executionLease.current }, { signal: controller.signal });
        if (!controller.signal.aborted) setHardware(state);
      } catch (e) {
        if (!controller.signal.aborted) message(e.message, true);
      } finally {
        pending = false;
      }
    }
    const id = setInterval(heartbeat, 400);
    return () => {
      controller.abort();
      clearInterval(id);
    };
  }, [active]);
  useEffect(() => {
    if (active) {
      setPlaying(false);
      setTime(hardware.elapsed || 0);
    }
  }, [active, hardware.elapsed]);
  useEffect(() => {
    if (hardware.phase === "support_hold")
      message(hardware.teaching
        ? "Arm is holding. Save robot pose in the Pose library, then Resume gravity mode to continue teaching."
        : `${hardware.support_reason || hardware.error} Arm is holding position; use Release motors to turn motors off.`, true);
    else if (hardware.phase === "teaching") message("Hand guidance active. Pause before saving a robot pose.");
  }, [hardware.phase, hardware.error, hardware.support_reason]);
  useEffect(() => {
    if (active || !executionLease.current ||
      !["ready", "fault"].includes(hardware.phase)) return;
    executionLease.current = null;
    setTime(hardware.elapsed || 0);
    if (hardware.error) message(hardware.error, true);
    else message(hardware.elapsed >= (plan?.duration ?? Infinity)
      ? "Sequence completed. All motors disabled."
      : "Stopped. All motors disabled.");
  }, [active, hardware.phase, hardware.error, hardware.elapsed, plan?.duration]);
  useEffect(() => {
    function key(e) {
      if (e.key === "Escape") {
        setShowHotkeys(false);
        setPlaying(false);
        if (active && !showJog) api("stop", {}).catch(() => {});
        return;
      }
      if (e.target.closest?.("input, textarea, select, [contenteditable=true]") || e.repeat) return;
      const key = e.key.toLowerCase();
      if ((e.metaKey || e.ctrlKey) && key === "z") {
        e.preventDefault();
        restoreHistory(e.shiftKey ? "redo" : "undo");
        return;
      }
      if (e.metaKey || e.ctrlKey || e.altKey || showHotkeys || showJog) return;
      if (key === "c") { e.preventDefault(); setCameraLocked(v => !v); }
      if (key === "e") { e.preventDefault(); setShowPoseEditor(v => !v); }
      if (key === "l" && !locked) { e.preventDefault(); poseEditor.current?.toggleLock(); }
      if (["1", "2", "3"].includes(key) && !cameraLocked) {
        e.preventDefault(); setCameraView({ view: ["iso", "front", "top"][Number(key) - 1] });
      }
      if (key === "?") { e.preventDefault(); setShowHotkeys(true); }
    }
    window.addEventListener("keydown", key);
    return () => window.removeEventListener("keydown", key);
  }, [active, locked, cameraLocked, showHotkeys, showJog]);
  useEffect(() => {
    if (!playing || !plan) return;
    let id;
    clock.current = performance.now();
    function animate(now) {
      const dt = (now - clock.current) / 1000;
      clock.current = now;
      setTime((t) => {
        const n = Math.min(plan.duration, t + dt * speed);
        if (n === plan.duration) setPlaying(false);
        return n;
      });
      id = requestAnimationFrame(animate);
    }
    id = requestAnimationFrame(animate);
    return () => cancelAnimationFrame(id);
  }, [playing, plan, speed]);
  useEffect(() => {
    if (!online || busy || playing || active || recording || showJog) return;
    let cancelled = false, id, attempts = 0;
    const run = () =>
      api("pose", { q: doc.q, tool: doc.tool, tool_scene: doc.tool_scene, obstacles: doc.obstacles })
        .then((v) => {
          if (!cancelled) setCheck(v);
        })
        .catch(e => {
          if (cancelled) return;
          // Another request (or another Studio tab) holding the planner is not
          // a pose failure. Retry instead of showing a stale red check.
          if (isPlannerBusy(e.message) && ++attempts <= 20) id = setTimeout(run, 1000);
          else setCheck({ error: e.message });
        });
    id = setTimeout(run, 500);
    return () => {
      cancelled = true;
      clearTimeout(id);
    };
  }, [doc.q, doc.tool, doc.tool_scene, doc.obstacles, online, busy, playing, active, recording, showJog, hardware.setup_revision]);
  function replacePose(values, context) {
    poseEditor.current?.clearLocks();
    edit(d => ({ ...d, ...(context ? { ...context, tool_scene: context.tool_scene
      ? { ...structuredClone(context.tool_scene), loads: { ...d.tool_scene?.loads, ...structuredClone(context.tool_scene.loads) } }
      : null } : {}), q: [...values] }));
  }
  async function captureRobotPose(name) {
    if (capturePending.current || busy || playing || (locked && !(hardware.teaching && ["teaching", "support_hold"].includes(hardware.phase))) || !online) return;
    const previous = docRef.current, title = name.trim();
    if (!title || title.length > 80 || previous.poses.length >= 200) return;
    capturePending.current = true;
    try {
      await task(async () => {
        const state = await api("read", {});
        setHardware(state);
        if (docRef.current !== previous)
          throw Error("The project changed during capture. Save the robot pose again.");
        const measured = capturedRobotPose(state, previous.tool);
        if (state.motor_states?.some(Boolean) && !sameInstalledTool(toolContext(previous), state.tool_context))
          throw Error("The selected pose tool differs from the active powered session. End that session before changing its load.");
        poseEditor.current?.clearLocks();
        edit(d => ({ ...d, q: [...measured], poses: [
          ...d.poses, { id: uid(), name: title, q: [...measured], tool_context: toolContext(previous) },
        ] }));
        message(`Saved robot pose “${title}” to the library. Plan before moving to it.`);
      });
    } finally {
      capturePending.current = false;
    }
  }
  function updateCartesian(axis, millimeters) {
    if (locked || !Number.isFinite(millimeters)) return;
    const values = poseEditor.current?.translate(axis, millimeters / 1000);
    if (!values) {
      message("XYZ target cannot be reached with the current orientation, locks, and joint limits.", true);
      return;
    }
    edit(d => ({ ...d, q: values }));
    message("XYZ editor pose updated. Plan a sequence to check collisions and the motion path.");
  }
  function updateJoint(i, value) {
    if (locked || !Number.isFinite(value)) return;
    const values = [...q];
    values[i] = Math.max(LOW[i], Math.min(HIGH[i], value));
    const constrained = poseEditor.current?.constrain(values, i) ?? values;
    edit((d) => ({ ...d, q: constrained }));
  }
  function addMove(p) {
    if (sequenceSize(doc.steps) >= MAX_SEQUENCE_STEPS) { message("The sequence is limited to 60 entries.", true); return; }
    edit((d) => ({
      ...d,
      steps: [
        ...d.steps,
        { id: uid(), kind: "move", name: p.name, q: [...p.q], tool_context: structuredClone(p.tool_context ?? null) },
      ],
    }));
    message(`Added “${p.name}” to the sequence.`);
  }
  async function buildPlan() {
    const problem = sequenceProblem(doc.steps, doc.tool);
    if (problem) {
      message(problem, true);
      return;
    }
    const current = revision.current;
    await task(async () => {
      setPlan(null);
      setPreview(false);
      setTime(0);
      message(startSource === "live"
        ? "Reading the live robot pose and checking your sequence…"
        : "Checking the route from the editor pose…");
      const result = await api("plan", {
        start_source: startSource,
        tool: doc.tool,
        tool_scene: sequenceStartContext(doc).tool_scene,
        start: doc.q,
        steps: doc.steps,
        speed: doc.speed,
        ramp: doc.ramp,
        obstacles: doc.obstacles,
      });
      if (current !== revision.current) return;
      setPlan(result);
      setTime(0);
      setPreview(true);
      message(
        `Plan ready from ${result.start_source === "live" ? "live robot" : "editor pose"} · ${result.duration.toFixed(1)} s · ${result.frames.length.toLocaleString()} checked samples`,
      );
    });
  }
  function demo() {
    poseEditor.current?.clearLocks();
    edit((d) => ({
      ...d,
      q: [...HOME],
      steps: [
        {
          id: uid(),
          kind: "move",
          name: "Look left",
          q: [0.55, 1.2, 1.6, 0, 0, 0, 0.025],
        },
        { id: uid(), kind: "wait", name: "Inspect", seconds: 1 },
        {
          id: uid(),
          kind: "move",
          name: "Look right",
          q: [-0.55, 1.2, 1.6, 0, 0, 0, 0.025],
        },
        ...(d.tool === "gripper" ? [{ id: uid(), kind: "gripper", name: "Open gripper", opening: 0.045 }] : []),
        { id: uid(), kind: "move", name: "Ready", q: [...HOME] },
      ],
    }));
  }
  async function selectTool(tool) {
    await task(async () => {
      const state = await api("tool", { tool });
      setHardware(state);
      poseEditor.current?.clearLocks();
      edit(d => ({ ...d, tool, tool_scene: tool === d.tool ? d.tool_scene : null }));
      message(`Selected ${TOOLS[tool]}. Replan before execution.`);
    });
  }
  async function transferTool() {
    const current = revision.current;
    await task(async () => {
      const result = await api('tool-scene/transition', { tool: doc.tool, tool_scene: doc.tool_scene,
        q: doc.q, attachment: doc.tool_scene.attachment === 'attached' ? 'docked' : 'attached', confirm: 'TRANSFER IN PREVIEW' });
      if (current !== revision.current) return;
      edit(d => ({ ...d, tool_scene: result.tool_scene }));
      message('Preview transfer confirmed. The carried geometry and load model have changed; replan.');
    });
  }
  async function startTeaching() {
    if (executionPending.current || locked) return;
    executionPending.current = true;
    try {
      await task(async () => {
        const state = await api("teach", { confirm: "TEACH ON REBOT", obstacles: doc.obstacles, tool_context: toolContext(doc) });
        executionLease.current = state.lease;
        setHardware(state);
        invalidatePlan();
        message("Starting Seeed basic gravity mode. Hand guidance begins after the half-second transition.");
      });
    } finally { executionPending.current = false; }
  }
  async function resumeTeaching() {
    if (executionPending.current) return;
    executionPending.current = true;
    try {
      await task(async () => {
        if (!executionLease.current) throw Error("Resume from the browser tab that started this teaching session.");
        const state = await api("teach/resume", { confirm: "RESUME GRAVITY MODE",
          lease: executionLease.current, hold_generation: hardware.hold_generation });
        setHardware(state);
        message("Resuming gravity mode from the held position.");
      });
    } finally { executionPending.current = false; }
  }
  async function startControllerJog(stillWanted) {
    if (executionPending.current) throw Error("Another execution request is pending.");
    if (hardware.jog && executionLease.current && hardware.phase === "holding") return;
    executionPending.current = true;
    try {
      const current = docRef.current;
      const held = await api("jog/prepare", { tool: current.tool, obstacles: current.obstacles,
        tool_context: toolContext(current) });
      if (!stillWanted() || docRef.current !== current) return;
      const state = await api("execute", { plan_id: held.id, confirm: "EXECUTE ON REBOT" });
      executionLease.current = state.lease;
      setHardware(state);
      invalidatePlan();
      if (!stillWanted()) setHardware(await api("stop", {}));
    } finally { executionPending.current = false; }
  }
  async function controllerJogInput(direction, jogSpeed, stillWanted) {
    if (!stillWanted()) return;
    const sequence = ++jogInputSequence.current;
    const state = await api("jog/input", { lease: executionLease.current, sequence, direction, jog_speed: jogSpeed });
    if (sequence === jogInputSequence.current) setHardware(state);
  }
  async function controllerJogHistory(action, jogSpeed) {
    const sequence = ++jogInputSequence.current;
    const state = await api("jog/history", { lease: executionLease.current, sequence, action, jog_speed: jogSpeed });
    if (sequence === jogInputSequence.current) setHardware(state);
  }
  async function returnControllerHome(jogSpeed, stillWanted) {
    const current = docRef.current;
    const homeTool = projectHomeTool(current);
    if (homeTool && !sameInstalledTool(homeTool, hardware.tool_context))
      throw Error('Default Home requires a different tool/load model. Match its saved tool before returning Home.');
    const plan = await api("jog/home/plan", { lease: executionLease.current, tool: current.tool,
      target: projectHome(current), tool_context: toolContext(current),
      speed: Math.max(.05, Math.min(current.speed, jogSpeed)), ramp: current.ramp });
    if (!stillWanted() || docRef.current !== current) return;
    const state = await api("continue", { plan_id: plan.id, lease: executionLease.current, confirm: "EXECUTE ON REBOT" });
    setHardware(state);
    if (!stillWanted()) setHardware(await api("stop", {}));
    return plan.id;
  }
  function setControllerHome(id) {
    const point = docRef.current.poses.find(p => p.id === id);
    if (!point) return;
    history.current.end();
    edit(d => withProjectHome(d, point.q, point.tool_context ?? null));
  }
  async function cancelControllerJog() {
    if (executionLease.current && hardware.jog) {
      const sequence = ++jogInputSequence.current;
      const state = await api("jog/cancel", { lease: executionLease.current, sequence });
      if (sequence === jogInputSequence.current) setHardware(state);
    }
  }
  async function saveControllerPoint(name) {
    const title = name.trim(), current = docRef.current;
    if (!title || title.length > 80 || current.poses.length >= 200) throw Error("Use a point name of 1–80 characters; the library holds 200 points.");
    history.current.end();
    const state = await api("read", {});
    setHardware(state);
    const values = capturedRobotPose(state, current.tool);
    if (docRef.current !== current) throw Error("Project changed; save the point again.");
    const point = { id: uid(), name: title, q: [...values], tool_context: structuredClone(state.tool_context) };
    edit(d => ({ ...d, q: [...values], poses: [...d.poses, point] }));
    return point.id;
  }
  function renameControllerPoint(id, name) {
    const title = name.trim();
    if (!title || title.length > 80) throw Error("Use a point name of 1–80 characters.");
    history.current.end();
    edit(d => ({ ...d, poses: d.poses.map(p => p.id === id ? { ...p, name: title } : p) }));
  }
  const currentStep = plan
    ? plan.segments.findIndex((s) => time >= s.start && time < s.end)
    : -1;
  return (
    <div className="app" onPointerDownCapture={e => {
      if (e.target.matches?.('input[type="range"]')) history.current.begin();
    }}>
      <header className="header">
        <div className="brand" aria-label="Motion Studio">
          <span className="brand-icon">
            r<span>•</span>
          </span>
        </div>
        {active && <div className="header-center"><span className="dot" /> PHYSICAL CONTROL</div>}
        <div className="header-actions">
          <button className="accent" disabled={busy || playing || recording || (active && !hardware.jog)}
            onClick={() => { setPlaying(false); setShowJog(true); }}>Controller jog</button>
          <button title="Undo (⌘Z / Ctrl+Z)" disabled={locked || !history.current.canUndo} onClick={() => restoreHistory("undo")} aria-label="Undo">↶</button>
          <button title="Redo (⇧⌘Z / Ctrl+Shift+Z)" disabled={locked || !history.current.canRedo} onClick={() => restoreHistory("redo")} aria-label="Redo">↷</button>
          <ConnectionControls {...{ hardware, setHardware, locked, online, task, message, replacePose }} />
          <span className={"connection " + (online ? "connected" : "")}>
            {online ? "● Planner online" : "○ Planner offline"}
          </span>
        </div>
      </header>
      <input
        ref={file}
        hidden
        type="file"
        accept=".json"
        onChange={(e) => {
          const f = e.target.files[0];
          if (!f) return;
          if (f.size > 1e6) {
            message("Project file is too large", true);
            return;
          }
          f.text()
            .then((t) => {
              const parsed = validateDocument(JSON.parse(t));
              poseEditor.current?.clearLocks();
              edit(() => parsed);
              message("Project imported.");
            })
            .catch((e) => message(e.message, true));
          e.target.value = "";
        }}
      />
      <main>
        <PosePanel {...{ doc, q, locked, online, hardware, captureRobotPose, showPoseEditor, setShowPoseEditor, updateJoint, replacePose, tcp, updateCartesian, task, message, edit, addMove }} />
        <section className="workspace">
          <div className="viewport">
            <Scene
              q={q}
              toolConfiguration={displayTool}
              toolScene={active ? hardware.tool_context?.tool_scene : preview && plan ? planToolScene(plan, time) : doc.tool_scene}
              measuredPose={active || recording || Boolean(recordingPreview) || isReferenceHome(q, displayTool)}
              setupRevision={hardware.setup_revision}
              editorRef={poseEditor}
              cameraLocked={cameraLocked}
              showJointLocks={showJointLocks}
              onEditStart={() => history.current.begin()}
              onEditEnd={() => history.current.end()}
              editable={!locked}
              onPoseChange={(values) => { if (!locked) edit(d => ({ ...d, q: values })); }}
              plan={plan}
              obstacles={doc.obstacles}
              cameraView={cameraView}
              onReady={(ok, err) => {
                setReady(ok);
                if (err) message("Robot model could not load: " + err, true);
              }}
              onTcp={(xyz) => {
                setTcp(previous => previous && previous.every((v, i) => Math.abs(v - xyz[i]) < 1e-9) ? previous : xyz);
              }}
            />
            <div className="view-heading">
              <div className="view-caption">
                {ready
                  ? TOOLS[displayTool]
                  : "Loading official robot model…"}
              </div>
            </div>
            <div className="view-status">
              <span
                className={"status-dot " + (check?.collision || check?.error ? "bad" : "")}
              />
              {recordingPreview ? "Recorded setup preview · no motion" : check?.error
                ? (/joint limits/i.test(check.error) ? "Pose outside joint limits" : "Pose check failed")
                : check?.collision
                ? "Pose in collision"
                : check
                  ? "Pose checked"
                  : "Editing pose"}
              <small>{check?.error || check?.collision || (displayTool === "wingman" ? "Adapter v2 · nominal CAD" : "Official RS geometry")}</small>
            </div>
            <div className="view-tools">
              {["iso", "front", "top"].map((v) => (
                <button
                  key={v}
                  disabled={cameraLocked}
                  aria-label={`${v} camera view`}
                  onClick={() => setCameraView({ view: v })}
                >
                  {v === "iso"
                    ? "◇ Isometric"
                    : v === "front"
                      ? "▣ Front"
                      : "⊞ Top"}
                </button>
              ))}
              <button aria-pressed={cameraLocked} className={cameraLocked ? "camera-lock engaged" : "camera-lock"}
                title="Lock camera orbit, pan and zoom (C)" onClick={() => setCameraLocked(v => !v)}>
                {cameraLocked ? "Camera locked" : "Lock camera"}
              </button>
              <button className="joint-visibility" aria-label="Show joint locks" title="Show or hide joint lock circles"
                aria-pressed={showJointLocks} onClick={() => setShowJointLocks(v => !v)}>
                <svg viewBox="0 0 24 24" width="22" height="22" fill="none" stroke="currentColor" strokeWidth="2" aria-hidden="true">
                  <path d="M9 9 3 3M15 15l6 6" strokeWidth="5" strokeLinecap="round" />
                  <circle cx="12" cy="12" r="6" /><circle cx="12" cy="12" r="2" />
                </svg>
              </button>
            </div>
            <div className="view-legend">
              <span>
                <i /> Planned TCP path
              </span>
              <span>Grid 50 mm</span>
              <Help label="Controls">Drag a joint to pose. Drag empty space to orbit. Shift-drag anywhere to pan. Scroll to zoom.</Help>
            </div>
          </div>
          <section className="timeline panel">
            <div className="timeline-header">
              <div>
                <span className="eyebrow">MOTION PREVIEW</span>
                <h2>
                  {plan ? "Trajectory ready" : "Motion preview"}
                </h2>
              </div>
              <div className="metrics">
                <span>
                  {plan ? plan.duration.toFixed(1) : "—"}
                  <small>SECONDS</small>
                </span>
                <span>
                  {plan ? plan.segments.length : executedStepCount(doc.steps)}
                  <small>STEPS</small>
                </span>
                <span>
                  {plan ? plan.frames.length.toLocaleString() : "—"}
                  <small>SAMPLES</small>
                </span>
              </div>
            </div>
            <div className="timeline-track">
              {plan ? (
                plan.segments.map((s, i) => (
                  <button
                    key={i}
                    className={
                      "timeline-segment " + (currentStep === i ? "current" : "")
                    }
                    style={{ flex: Math.max(0.4, s.end - s.start) }}
                    title={`${s.name} · ${s.method}${s.loop_iteration ? ` · Run ${s.loop_iteration} of ${s.loop_count}` : ''}`}
                    onClick={() => {
                      setTime(s.start);
                      setPreview(true);
                      setPlaying(false);
                    }}
                  >
                    <small>{String(i + 1).padStart(2, "0")}</small>
                    <span>{s.name}</span>
                  </button>
                ))
              ) : (
                <div className="empty-track">
                  No trajectory
                </div>
              )}
            </div>
            <input
              className="scrubber"
              aria-label="Trajectory time"
              type="range"
              min="0"
              max={plan?.duration || 1}
              step=".01"
              value={time}
              disabled={!plan || active}
              onChange={(e) => {
                setTime(Number(e.target.value));
                setPreview(true);
                setPlaying(false);
              }}
            />
            <div className="playback">
              <div>
                <button
                  aria-label="Rewind preview"
                  disabled={!plan || active}
                  onClick={() => {
                    setTime(0);
                    setPlaying(false);
                    setPreview(true);
                  }}
                >
                  ↤
                </button>
                <button
                  className="play"
                  disabled={!plan || active}
                  onClick={() => {
                    if (time >= plan.duration) setTime(0);
                    setPreview(true);
                    setPlaying((v) => !v);
                  }}
                >
                  {playing ? "Ⅱ Pause" : "▶ Play preview"}
                </button>
                <span className="timecode">
                  {time.toFixed(1)} / {(plan?.duration || 0).toFixed(1)} s
                </span>
              </div>
              <label>
                Preview speed{" "}
                <select
                  aria-label="Preview speed"
                  value={speed}
                  onChange={(e) => setSpeed(Number(e.target.value))}
                >
                  {[1, 2, 4, 8].map((v) => (
                    <option key={v} value={v}>
                      {v}×
                    </option>
                  ))}
                </select>
              </label>
            </div>
          </section>
        </section>
        <aside className="right panel">
          <nav className="tabs">
            {["sequence", "scene", "settings"].map((t) => (
              <button
                className={tab === t ? "active" : ""}
                key={t}
                onClick={() => setTab(t)}
              >
                {t}
              </button>
            ))}
          </nav>
          <div className="scroll right-body">
            {tab === "sequence" && <SequencePanel {...{ doc, q, edit, locked, online, ready, busy, plan, currentStep, preview, demo, buildPlan, hardware, setHardware, active, recording, startMatches, startSource, executePlan, message, resumeTeaching }} />}
            {tab === "scene" && <ScenePanel {...{ doc, edit, locked, hardware, transferTool }} />}
            {tab === "settings" && <>
              <div className="settings-actions">
                <button onClick={() => setShowHotkeys(true)}>Hotkeys</button>
                <button disabled={locked} onClick={() => file.current.click()}>Import project</button>
                <button onClick={() => download("rebot-project.json", doc)}>Export project</button>
              </div>
              <ToolPanel {...{ doc, edit, locked, hardware, message, plan }} />
              <HardwarePanel docTool={doc.tool} selectTool={selectTool} {...{ startTeaching, resumeTeaching, hardware, setHardware, locked, online, busy, active, recording, task, message, invalidatePlan, recordingPreview, setRecordingPreview }} obstacles={doc.obstacles} />
            </>}
          </div>
        </aside>
      </main>
      {showJog && <ControllerJogDialog {...{ doc, hardware, online, setHardware, message }}
        onClose={() => setShowJog(false)} startJog={startControllerJog} jogInput={controllerJogInput}
        jogHistory={controllerJogHistory} cancelJog={cancelControllerJog}
        returnHome={returnControllerHome} setHome={setControllerHome}
        savePoint={saveControllerPoint} renamePoint={renameControllerPoint} />}
      <dialog ref={hotkeyDialog} className="hotkey-dialog" aria-labelledby="hotkey-title"
        onCancel={() => setShowHotkeys(false)} onClose={() => setShowHotkeys(false)}
        onClick={e => { if (e.target === hotkeyDialog.current) setShowHotkeys(false); }}>
        <div className="hotkey-heading"><h2 id="hotkey-title">Keyboard shortcuts</h2>
          <button aria-label="Close keyboard shortcuts" onClick={() => setShowHotkeys(false)}>×</button></div>
        <dl>
          {[["⌘Z / Ctrl+Z", "Undo edit"], ["⇧⌘Z / Ctrl+Shift+Z", "Redo edit"],
            ["C", "Lock / unlock camera"], ["L", "Lock / unlock selected joint"],
            ["Shift + drag", "Pan model view"], ["E", "Show / hide pose editor"], ["1 / 2 / 3", "Isometric / front / top view"],
            ["?", "Show shortcuts"], ["Esc", "Deselect · pause preview · stop robot"]].map(([keys, description]) =>
            <div key={keys}><dt>{description}</dt><dd><kbd>{keys}</kbd></dd></div>)}
        </dl>
        <p>Text fields keep their normal editing shortcuts. Undo changes the project, never the physical robot.</p>
      </dialog>
      <footer>
        <div className={error || otherTab ? "notice error" : "notice"} role="status">
          <span>{error || otherTab ? "!" : "●"}</span>
          {storageError || (otherTab ? "Motion Studio is open in another tab. Both tabs autosave the same project and overwrite each other, and both talk to the robot; close all but one." : notice)}
        </div>
        <span>
          {active
            ? `${hardware.phase.toUpperCase()} · ${hardware.elapsed?.toFixed(1)} s`
            : "LOCAL WORKSPACE · " +
              (storageError ? "SAVE FAILED" : otherTab ? "OTHER TAB OPEN" : "AUTOSAVED")}
        </span>
      </footer>
      {active && <RobotStopControls {...{ hardware, setHardware, message, resumeTeaching }} floating />}
    </div>
  );
}
createRoot(document.getElementById("root")).render(<App />);
