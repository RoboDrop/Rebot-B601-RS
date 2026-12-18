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
import { sequenceStartContext, sequenceProblem, sequenceSize, executedStepCount, MAX_SEQUENCE_STEPS, carriedToolContext } from "./sequence.js";
import ScenePanel from "./panels/ScenePanel.jsx";
import { toolContext, sameInstalledTool, planToolScene } from './toolScene.js';
import ToolPanel from './panels/ToolPanel.jsx';
import ConnectionControls from "./panels/ConnectionControls.jsx";
import Help from "./Help.jsx";
import HardwarePanel from "./panels/HardwarePanel.jsx";
import RobotStopControls from "./RobotStopControls.jsx";
import ControllerJogDialog from "./panels/ControllerJogDialog.jsx";
import LivePanel from "./panels/LivePanel.jsx";
import { useLiveController } from "./liveController.js";
import {
  defaultLiveTape, initialLiveTrack, advanceLiveTrack, liveQueues, liveStartProblem, liveCommandProblem,
  liveKeyAction, liveStepIndex, liveTripSummary, stepItem, nudgeItem, newLiveStep, newLiveMove, nextLiveStepName,
  liveNudgeGate, liveAtMeasured,
  insertLiveStep, touchUpLiveStep, baselineRequests, storeBaseline, DEFAULT_FORCE_N, LIVE_KEYS,
  removeLiveStep, trackAfterDelete, liveOwnedBy, liveHiddenHalt, liveBaselineIdentity, liveCursorMissing,
  liveSources as projectLiveSources, liveStepFromSource, insertLiveSteps, sourceItem, liveImportSequence, isMove,
  deltaText, queueSummary,
} from "./live.js";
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
  // Live tab session state stays here: switching tabs unmounts LivePanel.
  const [liveTrack, setLiveTrack] = useState(initialLiveTrack),
    [livePending, setLivePending] = useState("");
  // liveSession: the plan id of the live session this tab started (null: none).
  const liveSession = useRef(null), livePendingRef = useRef(false), liveTried = useRef(new Set()),
    liveKeepaliveError = useRef(""), liveTrackRef = useRef(liveTrack), liveApi = useRef(null), liveInFlight = useRef(0);
  liveTrackRef.current = liveTrack;
  // Controller jogging in live sessions: its ticks replace the keepalive while
  // they arrive. liveGuideAfterStart: Gravity mode pressed with no session.
  const liveControllerLatest = useRef(null), liveControllerAt = useRef(-Infinity), liveGuideAfterStart = useRef(false),
    liveImportAnchor = useRef({ cursor: null, after: null });
  const liveController = useLiveController(liveControllerLatest);
  const active = ["preparing", "running", "holding", "stopping", "teaching", "teaching_transition", "support_hold"].includes(hardware.phase) ||
      (hardware.live != null && !["ready", "fault", "disconnected", "recording"].includes(hardware.phase)),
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
    if (state.live) setLiveTrack(track => advanceLiveTrack(track, state, (docRef.current.live?.steps ?? []).map(s => s.id)));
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
    else if (hardware.phase === "teaching" && !hardware.live) message("Hand guidance active. Pause before saving a robot pose.");
  }, [hardware.phase, hardware.error, hardware.support_reason]);
  useEffect(() => {
    // "disconnected" too: a launcher/server disconnect can skip a visible "ready".
    if (active || !executionLease.current ||
      !["ready", "fault", "disconnected"].includes(hardware.phase)) return;
    executionLease.current = null;
    const wasLive = liveSession.current != null;
    liveSession.current = null;
    if (wasLive) setLiveTrack(track => ({ ...initialLiveTrack(), cursor: track.cursor }));
    setTime(hardware.elapsed || 0);
    if (hardware.error) message(hardware.error, true);
    else if (wasLive) message(Array.isArray(hardware.motor_states) && hardware.motor_states.length === hardware.motor_count &&
      hardware.motor_states.every(state => state === 0)
      ? "Live session ended. All motors disabled."
      : "Live session ended. Motor state is not confirmed off; check the arm before touching it.", true);
    else message(hardware.elapsed >= (plan?.duration ?? Infinity)
      ? "Sequence completed. All motors disabled."
      : "Stopped. All motors disabled.");
  }, [active, hardware.phase, hardware.error, hardware.elapsed, plan?.duration]);
  const liveTripKey = hardware.live?.trip ? JSON.stringify([hardware.live.trip.item_id, hardware.live.trip.force_n,
    hardware.live.trip.at_q, hardware.live.trip.backoff_done, hardware.live.trip.backoff_result]) : null;
  // Set by a force trip; only a fresh (non-repeat) nudge press clears it (liveNudgeGate).
  const liveNudgeNeedsPress = useRef(false);
  useEffect(() => {
    if (!hardware.live?.trip) return;
    liveNudgeNeedsPress.current = true;
    message(liveTripSummary(hardware.live.trip, docRef.current.live), true);
  }, [liveTripKey]);
  // Live keepalive: the server's input deadman stops live motion when these
  // stop (tab hidden, closed or offline). Responses give ~10 Hz status.
  const liveKeepalive = hardware.live != null &&
    !["preparing", "stopping", "support_hold", "ready", "fault", "disconnected", "recording"].includes(hardware.phase);
  useEffect(() => {
    if (!liveKeepalive) return;
    const controller = new AbortController();
    let pending = false;
    async function keepalive() {
      // Never overtake an operator command (run, halt, guide) with a higher input sequence.
      if (pending || liveInFlight.current || document.hidden || !liveApi.current?.owned()) return;
      // The controller loop renews the input while its sends keep arriving (a
      // skipped keepalive leaves at most ~0.22 s without input, under the 0.35 s deadman).
      if (performance.now() - liveControllerAt.current < 120) return;
      pending = true;
      const sequence = ++jogInputSequence.current;
      try {
        const state = await api("jog/input", { lease: executionLease.current, sequence, direction: {},
          jog_speed: docRef.current.live?.speed ?? .3 }, { signal: controller.signal });
        if (!controller.signal.aborted && sequence === jogInputSequence.current) setHardware(state);
        liveKeepaliveError.current = "";
      } catch (e) {
        if (!controller.signal.aborted && e.message !== liveKeepaliveError.current) {
          liveKeepaliveError.current = e.message;
          message(e.message, true);
        }
      } finally { pending = false; }
    }
    const id = setInterval(keepalive, 100);
    return () => {
      controller.abort();
      clearInterval(id);
    };
  }, [liveKeepalive]);
  useEffect(() => {
    if (hardware.live == null) return;
    const hidden = () => {
      // A hold at rest, a force-trip back-off or a latched trip needs no halt:
      // halting would clear the trip latch, and the input deadman stops motion
      // (keeping the latch, marked interrupted) once keepalives stop. Never
      // escalates to Stop: this is not an operator stop request.
      if (document.hidden && liveApi.current?.owned() && liveApi.current?.hiddenHalt())
        liveApi.current.halt("Page hidden: live session halted.", { fallbackStop: false });
    };
    document.addEventListener("visibilitychange", hidden);
    return () => document.removeEventListener("visibilitychange", hidden);
  }, [hardware.live != null]);
  useEffect(() => {
    function key(e) {
      if (e.key === "Escape") {
        setShowHotkeys(false);
        setPlaying(false);
        // A live session owned by this tab halts its queue (powered hold at the
        // commanded pose); every other active session keeps the hard stop.
        if (liveApi.current?.owned()) liveApi.current.halt();
        else if (active && !showJog) api("stop", {}).catch(() => {});
        return;
      }
      if (e.target.closest?.("input, textarea, select, [contenteditable=true]")) return;
      if (tab === "live" && !showHotkeys && !showJog && liveApi.current?.key(e)) return;
      if (e.repeat) return;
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
  }, [active, locked, cameraLocked, showHotkeys, showJog, tab]);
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
    message(`Added a Go to pose step for “${p.name}” to the sequence.`);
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
        blend: Boolean(doc.blend),
        soft_wrist: Boolean(doc.soft_wrist),
        obstacles: doc.obstacles,
      }).catch(error => {
        if (/saved docking pose|fixed holder reference/.test(error.message))
          throw Error(`${error.message}. If the holder moved, select its taught pose in Scene → Tool holder and click Set holder.`);
        throw error;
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
  // ---- Live tab -------------------------------------------------------
  const liveTape = doc.live ?? defaultLiveTape();
  // Owned only when the server reports the session this tab started.
  const liveOwned = liveOwnedBy(hardware, executionLease.current, liveSession.current);
  // A non-live run keeps its plan: no tape/pose/sequence edits from the Live tab
  // (as in the Pose and Sequence panels), except measured captures while teaching.
  const teachingCapture = hardware.teaching === true && ["teaching", "support_hold"].includes(hardware.phase);
  const liveTapeLocked = recording || showJog || (active && hardware.live == null && !teachingCapture);
  const liveTapeBlocked = () => {
    if (!liveTapeLocked) return false;
    message("Finish the active run before editing the live tape.", true);
    return true;
  };
  const liveCommandIssue = liveCommandProblem(hardware, { owned: liveOwned, pending: Boolean(livePending) });
  const liveQueue = liveQueues(liveTape, liveTrack, hardware);
  let liveCaptureIssue = "";
  try { capturedRobotPose(hardware, doc.tool); } catch (e) { liveCaptureIssue = e.message; }
  function liveEdit(fn) { edit(d => ({ ...d, live: fn(d.live ?? defaultLiveTape()) })); }
  // Resolves true when the reply is still the latest command; false when a newer
  // one (e.g. an Esc halt) superseded it, so its success text must not show.
  async function liveCommand(path, data) {
    if (!executionLease.current || !liveApi.current?.owned()) throw Error("Start a live session from this tab first.");
    const sequence = ++jogInputSequence.current;
    liveInFlight.current++;
    try {
      const state = await api(path, { lease: executionLease.current, sequence, ...data });
      const latest = sequence === jogInputSequence.current;
      if (latest) setHardware(state);
      return latest;
    } finally { liveInFlight.current--; }
  }
  async function liveRun(items, label, quiet = false) {
    if (!items?.length || livePendingRef.current) return;
    const problem = liveCommandProblem(hardware, { owned: liveOwned });
    if (problem) { if (!quiet) message(problem, true); return; }
    livePendingRef.current = true;
    setLivePending(label);
    try {
      const tape = docRef.current.live ?? defaultLiveTape();
      if (await liveCommand("live/run", { items, jog_speed: tape.speed ?? .3, backoff_mm: tape.backoff_mm ?? 5 }))
        message(`${label}. Esc halts.`);
    } catch (e) { message(e.message, true); }
    finally { livePendingRef.current = false; setLivePending(""); }
  }
  // Esc and the Halt button fall back to Stop when live/halt is refused; the
  // automatic page-hidden halt does not (the input deadman stops motion).
  async function liveHalt(text = "Halted. Motors are holding the commanded pose.", { fallbackStop = true } = {}) {
    try {
      await liveCommand("live/halt", {});
      message(text);
    } catch (e) {
      if (!fallbackStop) { message(e.message, true); return; }
      message(`${e.message} Sent Stop instead.`, true);
      api("stop", {}).then(setHardware).catch(stopError => message(stopError.message, true));
    }
  }
  // Acknowledge only clears the latch of an arm already holding: no Stop fallback.
  async function liveAcknowledge() {
    if (!["running", "holding"].includes(hardware.phase)) {
      message("The trip can only be acknowledged while the live session is holding.", true);
      return;
    }
    try {
      await liveCommand("live/halt", {});
      message("Trip acknowledged. Holding the commanded pose.");
    } catch (e) { message(e.message, true); }
  }
  async function liveGuide() {
    const on = !["guide", "guide_transition"].includes(hardware.live?.mode);
    if (on) {
      const problem = liveCommandProblem(hardware, { owned: liveOwned }) ||
        (hardware.tool !== "wingman" || !hardware.gravity?.active ? "Gravity mode needs Wingman gravity support." : "");
      if (problem) { message(problem, true); return; }
    }
    if (livePendingRef.current) return;
    livePendingRef.current = true;
    setLivePending(on ? "Starting gravity mode" : "Ending gravity mode");
    try {
      if (await liveCommand("live/guide", { on })) message(on ? "Gravity mode on: hand-guide the arm. The force guard keeps rated-torque limits."
        : "Gravity mode off. Holding the measured pose; movement history was cleared.");
    } catch (e) { message(e.message, true); }
    finally { livePendingRef.current = false; setLivePending(""); }
  }
  async function liveCapture() {
    const tool = docRef.current.tool;
    const state = await api("read", {});
    setHardware(state);
    return poseForTool(capturedRobotPose(state, tool), tool);
  }
  async function liveMark() {
    if (capturePending.current || liveTapeBlocked()) return;
    capturePending.current = true;
    try {
      const q = await liveCapture();
      const tape = docRef.current.live ?? defaultLiveTape();
      const step = newLiveStep(q, { name: nextLiveStepName(tape), speed: tape.speed });
      const after = liveTrackRef.current.cursor;
      insertLiveStep(tape, step, after); // throws when the tape is full
      liveEdit(t => insertLiveStep(t, step, after));
      setLiveTrack(track => ({ ...track, cursor: step.id, at: liveAtMeasured(hardware) }));
      message(`Marked “${step.name}” at the measured pose.`);
    } catch (e) { message(e.message, true); }
    finally { capturePending.current = false; }
  }
  async function liveTouchUp() {
    const id = liveTrackRef.current.cursor;
    const step = liveTape.steps.find(s => s.id === id);
    if (!step || capturePending.current || liveTapeBlocked()) return;
    if (isMove(step)) { message(`“${step.name}” is a move: edit its X/Y/Z distances instead, or Record pose.`, true); return; }
    capturePending.current = true;
    try {
      const q = await liveCapture();
      liveEdit(t => touchUpLiveStep(t, id, q));
      setLiveTrack(track => track.cursor === id ? { ...track, at: liveAtMeasured(hardware) } : track);
      message(`Touched up “${step.name}” to the measured pose. Its recorded baseline was cleared.`);
    } catch (e) { message(e.message, true); }
    finally { capturePending.current = false; }
  }
  function liveTransport(kind) {
    const items = liveQueue[kind];
    if (!items) {
      if (["next", "run"].includes(kind) && liveCursorMissing(liveTape, liveTrack))
        message("The current step was deleted. Select a step before Next or Run.", true);
      return;
    }
    const label = kind === "run" ? `Running to the end (${items.length} step${items.length === 1 ? "" : "s"})`
      : `${{ next: "Next", back: "Back", retry: "Retry" }[kind]}: ${queueSummary(items, liveTape)}`;
    liveRun(items, label);
  }
  function liveNudge(axis, sign, quiet = false) {
    const step = liveTape.steps[liveStepIndex(liveTape, liveTrack.cursor)];
    liveRun([nudgeItem(axis, sign, liveTape.nudge_mm, { speed: liveTape.speed, force_n: step?.force_n ?? DEFAULT_FORCE_N })],
      `Nudging ${sign > 0 ? "+" : "−"}${axis.toUpperCase()} ${liveTape.nudge_mm} mm`, quiet);
  }
  function liveGoto(id) {
    const step = liveTape.steps.find(s => s.id === id);
    if (step) liveRun([stepItem(step)], isMove(step) ? `Moving “${step.name}” ${deltaText(step.delta_m)}` : `Going to “${step.name}”`);
  }
  function liveSaveAsPose(id) {
    const step = docRef.current.live?.steps.find(s => s.id === id);
    if (!step || isMove(step) || liveTapeBlocked()) return;
    if (docRef.current.poses.length >= 200) { message("The pose library holds 200 poses.", true); return; }
    edit(d => ({ ...d, poses: [...d.poses, { id: uid(), name: step.name.trim() || "Live step", q: poseForTool(step.q, d.tool), tool_context: toolContext(d) }] }));
    message(`Saved “${step.name}” to the pose library.`);
  }
  function liveCopyToSequence() {
    const steps = docRef.current.live?.steps ?? [];
    if (!steps.length || liveTapeBlocked()) return;
    if (sequenceSize(docRef.current.steps) + steps.length > MAX_SEQUENCE_STEPS) {
      message(`The sequence is limited to ${MAX_SEQUENCE_STEPS} entries.`, true); return;
    }
    // Poses become Go-to-pose steps and moves Move steps (relative, carrying the
    // tool of the movement before them, as a Move added in the Sequence editor).
    edit(d => {
      const added = [];
      for (const s of steps) {
        const name = s.name.trim() || (isMove(s) ? "Move" : "Pose");
        const tool_context = isMove(s) ? carriedToolContext({ ...d, steps: [...d.steps, ...added] }) : toolContext(d);
        added.push(isMove(s) ? { id: uid(), kind: "delta_xyz", name, delta_xyz: [...s.delta_m], tool_context }
          : { id: uid(), kind: "move", name, q: poseForTool(s.q, d.tool), tool_context });
      }
      return { ...d, steps: [...d.steps, ...added] };
    });
    message(`Copied ${steps.length} live step${steps.length === 1 ? "" : "s"} to the Sequence (poses as Go-to-pose steps, moves as Move steps). Plan there to check collisions.`);
  }
  async function startLiveSession() {
    const problem = liveStartProblem(hardware, doc.tool, { online, locked });
    if (problem) { message(problem, true); return; }
    if (executionPending.current) return;
    executionPending.current = true;
    setLivePending("Starting live session");
    try {
      const current = docRef.current;
      const held = await api("jog/prepare", { tool: current.tool, obstacles: [], tool_context: toolContext(current), live: true });
      if (document.hidden || docRef.current.tool !== current.tool) { message("Live session not started.", true); return false; }
      const state = await api("execute", { plan_id: held.id, confirm: "EXECUTE ON REBOT" });
      executionLease.current = state.lease;
      liveSession.current = state.plan_id ?? held.id;
      liveTried.current = new Set();
      setLiveTrack(initialLiveTrack());
      setHardware(state);
      invalidatePlan();
      if (document.hidden) { setHardware(await api("stop", {})); return false; }
      message("Live session started. Collision checking is off; joint limits, tracking, watchdog and the force guard stay on.");
      return true;
    } catch (e) { message(e.message, true); return false; }
    finally { executionPending.current = false; setLivePending(""); }
  }
  // Gravity mode from the Live tab: in a session it toggles hand-guiding; with
  // no session it starts one (motors on, holding the measured pose) and then
  // switches to hand-guiding once the session is ready for commands.
  async function liveGravity() {
    if (hardware.live != null) { liveGuide(); return; }
    if (liveGuideAfterStart.current) return;
    liveGuideAfterStart.current = "starting";
    // Pending only for the session this click started; any other outcome clears it.
    liveGuideAfterStart.current = (await startLiveSession()) ? liveSession.current : false;
  }
  useEffect(() => {
    const pending = liveGuideAfterStart.current;
    if (!pending || pending === "starting" || livePending) return;
    if (hardware.live == null || hardware.plan_id !== pending || liveSession.current !== pending) {
      liveGuideAfterStart.current = false; // that session ended (or another started) before it was ready
      return;
    }
    if (liveOwned && !liveCommandIssue) {
      liveGuideAfterStart.current = false;
      liveGuide();
    } else if (["support_hold", "fault", "disconnected"].includes(hardware.phase) || (hardware.live != null && !liveOwned) ||
        hardware.live?.trip || hardware.live?.error) {
      liveGuideAfterStart.current = false;
      message("Gravity mode was not started; check the live session status.", true);
    }
  }, [liveOwned, liveCommandIssue, livePending, hardware.phase, hardware.live == null, hardware.plan_id]);
  // Recorded passes: fetch a recorded pass the server holds (recorded_ids) once
  // and keep it on its step; every later goto sends it back for the server to
  // validate. Stale baselines (other gravity profile/tool/hardware) are replaced.
  const liveIdentity = liveBaselineIdentity(hardware);
  const liveRecordedKey = (hardware.live?.recorded_ids ?? []).join("\n");
  const liveIdentityKey = JSON.stringify(liveIdentity);
  useEffect(() => {
    if (!liveOwned || !liveRecordedKey) return;
    const tape = docRef.current.live ?? defaultLiveTape();
    for (const id of baselineRequests(tape, hardware.live.recorded_ids, liveIdentity)) {
      const step = tape.steps.find(s => s.id === id);
      const attempt = JSON.stringify([id, liveRecordedKey, liveIdentityKey, step.q ?? step.delta_m, step.mode, step.speed]);
      if (liveTried.current.has(attempt)) continue;
      liveTried.current.add(attempt);
      api("live/recording", { lease: executionLease.current, id })
        .then(result => liveEdit(t => storeBaseline(t, id, result?.baseline ?? result, liveIdentity)))
        .catch(() => {}); // No recording: the model baseline stays in use.
    }
  }, [liveOwned, liveRecordedKey, liveIdentityKey, doc.live]);
  function liveKey(e) {
    const action = liveKeyAction(e);
    if (!action || (action.session && !liveOwned)) return false;
    e.preventDefault();
    if (e.repeat && !action.repeat) return true;
    // A held arrow key never keeps nudging toward a contact after a trip, even
    // once the trip is cleared: release and press again to resume.
    if (action.action === "nudge") {
      const gate = liveNudgeGate(liveNudgeNeedsPress.current, e.repeat, hardware.live?.trip);
      liveNudgeNeedsPress.current = gate.needsPress;
      if (gate.drop) return true;
    }
    if (action.action === "nudge") liveNudge(action.axis, action.sign, e.repeat);
    else if (action.action === "mark") liveMark();
    else if (action.action === "touch_up") liveTouchUp();
    else if (action.action === "guide") liveGuide();
    else liveTransport(action.action);
    return true;
  }
  function liveDeleteStep(id) {
    const tape = docRef.current.live ?? defaultLiveTape();
    if (!tape.steps.some(s => s.id === id)) return;
    liveEdit(t => removeLiveStep(t, id));
    // A deleted cursor moves to its predecessor so Next/Back keep explicit targets.
    setLiveTrack(track => trackAfterDelete(track, tape, id));
  }
  // Poses (pose library, Sequence Go-to-pose steps) and moves (Sequence Move and
  // Force move steps, or typed X/Y/Z) into the tape. Consecutive adds (cursor
  // unchanged) keep their order after the cursor, so Next reaches the first one.
  const liveSources = projectLiveSources(doc);
  function liveInsertSteps(steps, text) {
    if (liveTapeBlocked() || !steps.length) return false;
    const tape = docRef.current.live ?? defaultLiveTape();
    const cursor = liveTrackRef.current.cursor, anchor = liveImportAnchor.current;
    const after = anchor.cursor === cursor && liveStepIndex(tape, anchor.after) >= 0 ? anchor.after : cursor;
    insertLiveSteps(tape, steps, after); // throws when they do not fit
    liveEdit(t => insertLiveSteps(t, steps, after));
    liveImportAnchor.current = { cursor, after: steps.at(-1).id };
    message(text);
    return true;
  }
  const addedText = step => isMove(step)
    ? `Added move “${step.name}” ${deltaText(step.delta_m)}: it runs as a straight line from wherever the arm is.`
    : `Added pose “${step.name}”. ▶ Go or Next moves there.`;
  function liveAddSource(key) {
    const source = liveSources.find(s => s.key === key);
    if (!source) return;
    try {
      const step = liveStepFromSource(source, docRef.current.live ?? defaultLiveTape(), docRef.current.tool);
      liveInsertSteps([step], addedText(step));
    } catch (e) { message(e.message, true); }
  }
  function liveAddMove(delta) {
    try {
      const tape = docRef.current.live ?? defaultLiveTape();
      const step = newLiveMove(delta, { name: `Move ${deltaText(delta).slice(2)}`, speed: tape.speed });
      return liveInsertSteps([step], addedText(step));
    } catch (e) { message(e.message, true); return false; }
  }
  function liveAddSequence() {
    if (liveTapeBlocked()) return;
    try {
      const tape = docRef.current.live ?? defaultLiveTape();
      const { steps, waits, skipped, errors } = liveImportSequence(docRef.current, tape, docRef.current.tool);
      if (!steps.length) throw Error(errors[0] ?? "The Sequence has no poses or moves to add.");
      const poses = steps.filter(s => !isMove(s)).length;
      const notes = [waits && `${waits} wait${waits === 1 ? "" : "s"} became dwell`,
        skipped.length && `skipped ${skipped.length} (${skipped.slice(0, 3).join(", ")})`,
        errors.length && `${errors.length} not added: ${errors[0]}`].filter(Boolean);
      liveInsertSteps(steps, `Added ${steps.length} Sequence steps to the live tape: ${poses} pose${poses === 1 ? "" : "s"}, ${steps.length - poses} move${steps.length - poses === 1 ? "" : "s"}${notes.length ? `; ${notes.join("; ")}` : ""}.`);
      if (errors.length) message(`Added ${steps.length} steps; ${errors.length} not added: ${errors.join(" · ")}`, true);
    } catch (e) { message(e.message, true); }
  }
  function liveGotoSource(key) {
    const source = liveSources.find(s => s.key === key);
    if (!source) return;
    const step = liveTape.steps[liveStepIndex(liveTape, liveTrack.cursor)];
    try {
      liveRun([sourceItem(source, liveTape, doc.tool, step?.force_n ?? DEFAULT_FORCE_N)],
        source.type === "move" ? `Moving ${deltaText(source.delta_m)} (“${source.name}”)` : `Going to “${source.name}”`);
    } catch (e) { message(e.message, true); }
  }
  // Controller ticks: one jog/input each (direction or {}), never overtaking an
  // operator command already in flight (its lower sequence would be refused).
  async function liveJog(direction, speed) {
    if (!executionLease.current || !liveApi.current?.owned() || liveInFlight.current) return;
    const sequence = ++jogInputSequence.current;
    liveControllerAt.current = performance.now();
    const state = await api("jog/input", { lease: executionLease.current, sequence, direction, jog_speed: speed });
    liveControllerAt.current = performance.now();
    if (sequence === jogInputSequence.current) setHardware(state);
  }
  liveControllerLatest.current = { hardware, tool: doc.tool, owned: liveOwned, keepalive: liveKeepalive, commandProblem: liveCommandIssue,
    visible: tab === "live" && !showJog && !showHotkeys,
    actions: { jog: liveJog, history: (action, speed) => liveCommand("jog/history", { action, jog_speed: speed }),
      mark: liveMark, halt: () => liveHalt(), gravity: liveGuide, next: () => liveTransport("next"),
      release: () => api("release", { confirm: "RELEASE SUPPORTED ARM" }).then(state => { setHardware(state); message("Motors released."); })
        .catch(e => message(e.message, true)) } };
  liveApi.current = { owned: () => liveOwned, halt: liveHalt, key: liveKey, hiddenHalt: () => liveHiddenHalt(hardware) };
  const liveActions = {
    start: startLiveSession, transport: liveTransport, halt: () => liveHalt(),
    acknowledge: liveAcknowledge, guide: liveGuide, gravity: liveGravity,
    addSource: liveAddSource, addSequence: liveAddSequence, gotoSource: liveGotoSource, addMove: liveAddMove,
    mark: liveMark, touchUp: liveTouchUp, nudge: liveNudge, gotoStep: liveGoto,
    selectStep: id => setLiveTrack(track => ({ ...track, cursor: id, at: false })),
    deleteStep: liveDeleteStep,
    editTape: liveEdit, saveAsPose: liveSaveAsPose, copyToSequence: liveCopyToSequence,
  };
  const currentStep = plan
    ? plan.segments.findIndex((s) => time >= s.start && time < s.end)
    : -1;
  return (
    <div className="app" onPointerDownCapture={e => {
      if (e.target.matches?.('input[type="range"]')) history.current.begin();
    }} onClick={e => {
      // On the Live tab a mouse-clicked control drops focus so Space keeps
      // meaning Next; keyboard activation (detail 0) keeps focus.
      if (tab === "live" && e.detail > 0) e.target.closest?.("button, summary")?.blur();
    }}>
      <header className="header">
        <div className="brand" aria-label="Motion Studio">
          <span className="brand-icon">
            r<span>•</span>
          </span>
        </div>
        {active && <div className="header-center"><span className="dot" /> PHYSICAL CONTROL</div>}
        <div className="header-actions">
          <button className="accent" disabled={busy || playing || recording || (active && !hardware.jog) || hardware.live != null}
            onClick={() => {
              setPlaying(false);
              if (liveController.connected) liveController.disconnect("Controller handed to the Controller jog dialog.");
              setShowJog(true);
            }}>Controller jog</button>
          <button title="How the arm's motors work: recorded runs replayed with torques (opens a new tab)"
            onClick={() => window.open("/explain.html", "_blank", "noopener")}>Explain</button>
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
          if (f.size > 4e6) { // live tapes carry recorded-pass baselines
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
            {["sequence", "live", "scene", "settings"].map((t) => (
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
            {tab === "live" && <LivePanel {...{ doc, hardware, online, setHardware, message, resumeTeaching }}
              tape={liveTape} track={liveTrack} owned={liveOwned} pending={livePending} queues={liveQueue}
              startProblem={liveStartProblem(hardware, doc.tool, { online, locked })} captureProblem={liveCaptureIssue}
              commandProblem={liveCommandIssue} tapeLocked={liveTapeLocked} actions={liveActions}
              sources={liveSources} controller={liveController} />}
            {tab === "scene" && <ScenePanel {...{ doc, edit, locked, hardware, transferTool, message }} />}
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
            ["?", "Show shortcuts"], ["Esc", "Deselect · pause preview · stop robot (Live tab session: halt)"],
            ...LIVE_KEYS.map(k => [k.keys, k.description])].map(([keys, description]) =>
            <div key={keys}><dt>{description}</dt><dd><kbd>{keys}</kbd></dd></div>)}
        </dl>
        <p>Text fields keep their normal editing shortcuts. Undo changes the project, never the physical robot.
          Live keys work on the Live tab; motion keys need a live session started in this tab.</p>
      </dialog>
      <footer>
        <div className={error || otherTab ? "notice error" : "notice"} role="status">
          <span>{error || otherTab ? "!" : "●"}</span>
          {storageError || (otherTab ? "Motion Studio is open in another tab. Both tabs autosave the same project and overwrite each other, and both talk to the robot; close all but one." : notice)}
        </div>
        <span>
          {active
            ? `${hardware.live ? `LIVE · ${String(hardware.phase === "support_hold" ? hardware.phase : (hardware.live.mode || hardware.phase)).toUpperCase()}` : hardware.phase.toUpperCase()} · ${hardware.elapsed?.toFixed(1)} s`
            : "LOCAL WORKSPACE · " +
              (storageError ? "SAVE FAILED" : otherTab ? "OTHER TAB OPEN" : "AUTOSAVED")}
        </span>
      </footer>
      {active && <RobotStopControls {...{ hardware, setHardware, message, resumeTeaching }} floating />}
    </div>
  );
}
createRoot(document.getElementById("root")).render(<App />);
