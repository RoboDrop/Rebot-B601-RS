import React, { useEffect, useRef, useState } from "react";
import { api } from "../utils.js";
import { Numeric } from "../NumberInput.jsx";
import { AXES, ACTIONS, BUTTONS, DEFAULT_MAPPING, loadMapping, MAPPING_KEY, ControllerInput, controllerDirection, jogDirection, jogFeedback } from "../controller.js";
import { FramePicker } from "./StepFields.jsx";

import ControllerDrawing from "./ControllerDrawing.jsx";

const STALE_TOKEN = "Controller belongs to a different dialog.";
const STICKS = { lx: "Left stick ← →", ly: "Left stick ↑ ↓", rx: "Right stick ← →", ry: "Right stick ↑ ↓" };

export default function ControllerJogDialog(props) {
  const { doc, hardware, online, onClose, setHardware } = props;
  const [mapping, setMapping] = useState(loadMapping), [sample, setSample] = useState({ connected: false, buttons: [], axes: {} });
  const [speed, setSpeed] = useState(.3), [enabled, setEnabled] = useState(false);
  const [frame, setFrame] = useState(doc.live?.frame ?? "tool");
  const [status, setStatus] = useState("Connecting USB…"), [bad, setBad] = useState(false);
  const [connecting, setConnecting] = useState(false), [working, setWorking] = useState(false), [editing, setEditing] = useState(false);
  const [pointName, setPointName] = useState("Point 1"), [selected, setSelected] = useState(doc.poses.at(-1)?.id || ""), [rename, setRename] = useState(null);
  const [homing, setHoming] = useState(false);
  const pendingHome = useRef(null), homePlan = useRef(null), homeRequested = useRef(false);
  const dialog = useRef(null), renameInput = useRef(null), latest = useRef(null), token = useRef(null), alive = useRef(true);
  const input = useRef(new ControllerInput()), operation = useRef(false), epoch = useRef(0);
  const inputAt = useRef(0), enabledRef = useRef(false), saving = useRef(null), cancellation = useRef(Promise.resolve());
  const feedbackShown = useRef(false), connectingRef = useRef(false), receivedInput = useRef(false), pendingHistory = useRef(null);
  const say = (text, error = false) => { if (alive.current) { setStatus(text); setBad(error); } };
  latest.current = { ...props, mapping, speed, frame, enabled, pointName, selected, editing, rename, sample };
  const invalidate = () => {
    epoch.current++;
    cancellation.current = cancellation.current.catch(() => {}).then(() => latest.current.cancelJog());
    cancellation.current.catch(e => say(e.message, true));
  };
  function pause(text = "Jogging paused.") {
    enabledRef.current = false;
    pendingHistory.current = null;
    pendingHome.current = null;
    homeRequested.current = false;
    homePlan.current = null;
    setHoming(false);
    setEnabled(false);
    input.current.reset();
    invalidate();
    say(text);
  }
  function changeSpeed(value) {
    setSpeed(Math.round(Math.max(.01, Math.min(1, value)) * 100) / 100);
  }
  function editMapping(next) {
    pause("Mapping updated · paused");
    setMapping(next);
    try { localStorage.setItem(MAPPING_KEY, JSON.stringify(next)); }
    catch { say("Mapping could not be saved in this browser.", true); }
  }
  function requestSave() {
    if (homeRequested.current || saving.current || operation.current && !enabledRef.current) return;
    invalidate();
    input.current.reset();
    saving.current = latest.current.pointName;
    say("Stopping to capture…");
  }
  function requestHistory(action) {
    if (homeRequested.current || !enabledRef.current || pendingHistory.current || saving.current || latest.current.hardware.jog_stream?.replay) return;
    invalidate();
    input.current.reset();
    pendingHistory.current = action;
    say(action === "rewind" ? "Stopping to rewind…" : "Stopping to redo…");
  }
  function requestHome() {
    if (homeRequested.current || (operation.current && !enabledRef.current) || saving.current || pendingHistory.current || !sample.connected) return;
    invalidate();
    enabledRef.current = true;
    setEnabled(true);
    homeRequested.current = true;
    setHoming(true);
    const generation = epoch.current;
    cancellation.current.then(() => {
      if (alive.current && homeRequested.current && epoch.current === generation) pendingHome.current = generation;
    }).catch(e => { pause(); say(e.message, true); });
    say("Checking route to Home…");
  }
  function requestRename() {
    const point = latest.current.doc.poses.find(p => p.id === latest.current.selected);
    if (!point) return;
    pause("Renaming point · paused");
    setRename({ id: point.id, name: point.name });
  }
  async function release() {
    pause("Releasing motor torque…");
    try { setHardware(await api("release", { confirm: "RELEASE SUPPORTED ARM" })); say("Motors released."); }
    catch (e) { say(e.message, true); }
  }
  async function connect() {
    if (connectingRef.current) return;
    connectingRef.current = true;
    receivedInput.current = false;
    setConnecting(true);
    try {
      // Stop polling the old token before closing it; a read racing the
      // close would otherwise report "Controller belongs to a different dialog".
      const previous = token.current;
      token.current = null;
      if (previous) await api("controller/close", { token: previous }).catch(() => {});
      const state = await api("controller/connect", {});
      if (!alive.current) { await api("controller/close", { token: state.token }); return; }
      token.current = state.token;
      input.current.reset();
      setSample(state);
      say("Waiting for USB input…");
    } catch (e) {
      say(e.message === "Unknown API endpoint"
        ? "Controller API unavailable."
        : e.message, true);
    }
    finally { connectingRef.current = false; if (alive.current) setConnecting(false); }
  }
  async function start() {
    if (operation.current || !sample.connected || !input.current.neutral) return;
    const generation = ++epoch.current;
    operation.current = true;
    setWorking(true);
    const wanted = () => alive.current && generation === epoch.current && !document.hidden && document.hasFocus() &&
      performance.now() - inputAt.current < 250;
    try {
      await cancellation.current;
      await latest.current.startJog(wanted);
      if (wanted()) {
        enabledRef.current = true;
        setEnabled(true);
        feedbackShown.current = false;
        say("Jogging active · collision checking off");
      }
    } catch (e) { say(e.message, true); }
    finally { operation.current = false; if (alive.current) setWorking(false); }
  }
  useEffect(() => {
    alive.current = true;
    dialog.current.showModal();
    connect();
    const blur = () => {
      if (enabledRef.current || operation.current)
        pause("Jogging paused · window lost focus");
    };
    const hidden = () => { if (document.hidden) blur(); };
    window.addEventListener("blur", blur);
    document.addEventListener("visibilitychange", hidden);
    let polling = false;
    const poll = async () => {
      const pending = latest.current, hw = pending.hardware;
      if (homeRequested.current && (hw.error || hw.continuation_error || ["ready", "fault", "support_hold", "disconnected"].includes(hw.phase))) {
        pause(hw.error || hw.continuation_error || hw.support_reason || "Return Home stopped · check motor state");
      }
      if (homePlan.current && hw.plan_id === homePlan.current && hw.hold_settled) {
        say(hw.hold_position_check?.target_reached
          ? "Home reached · motors holding"
          : "Home settling · motors on");
      }
      if (pendingHome.current !== null && !operation.current && hw.hold_settled && hw.jog_stream?.stopped) {
        const generation = pendingHome.current;
        pendingHome.current = null;
        operation.current = true;
        const wanted = () => alive.current && homeRequested.current && epoch.current === generation &&
          !document.hidden && document.hasFocus() && performance.now() - inputAt.current < 250;
        cancellation.current.then(() => {
          if (wanted()) return pending.returnHome(pending.speed, wanted);
        }).then(id => {
          if (wanted() && id) { homePlan.current = id; say("Returning Home…"); }
        }).catch(e => { if (wanted()) { pause(); say(e.message, true); } })
          .finally(() => { operation.current = false; });
      }
      if (pendingHistory.current && !operation.current && hw.hold_settled) {
        const action = pendingHistory.current;
        const generation = epoch.current;
        pendingHistory.current = null;
        operation.current = true;
        cancellation.current.then(() => {
          if (alive.current && enabledRef.current && epoch.current === generation && document.hasFocus())
            return pending.jogHistory(action, pending.speed).then(() => {
              if (alive.current && epoch.current === generation)
                say(action === "rewind" ? "Rewinding…" : "Redoing…");
            });
        })
          .catch(e => say(e.message, true)).finally(() => { operation.current = false; });
      }
      if (saving.current && !operation.current) {
        if (!hw.jog || ["fault", "ready", "support_hold"].includes(hw.phase)) {
          saving.current = null; say("Session stopped · capture cancelled", true);
        } else if (hw.hold_settled) {
          const name = saving.current;
          saving.current = null;
          operation.current = true;
          cancellation.current.then(() => pending.savePoint(name)).then(id => {
            if (!alive.current) return;
            setSelected(id); setPointName(`Point ${pending.doc.poses.length + 2}`);
            say(`Saved “${name}”`);
          }).catch(e => say(e.message, true)).finally(() => { operation.current = false; });
        }
      }
      if (polling || !token.current) return;
      polling = true;
      try {
        const requestedAt = performance.now();
        const state = await api("controller/read", { token: token.current }, { signal: AbortSignal.timeout(1000) });
        if (!alive.current) return;
        if (performance.now() - requestedAt > 250) {
          if (enabledRef.current || operation.current) pause("USB delayed · paused");
          return;
        }
        setSample(state);
        inputAt.current = performance.now();
        const current = latest.current;
        if (!state.connected) {
          input.current.reset();
          if (enabledRef.current || homeRequested.current) pause(state.error || "USB lost · paused");
          else if (state.error) say(state.error, true);
          return;
        }
        if (!receivedInput.current || !current.sample.connected) {
          receivedInput.current = true;
          say("USB connected");
        }
        if (document.hidden || !document.hasFocus() || document.activeElement?.matches("input:not(#jog-speed), select, textarea")) {
          input.current.reset();
          return;
        }
        const result = input.current.read(state, current.mapping, current.doc.tool, performance.now());
        if (homeRequested.current && Object.keys(controllerDirection(state, current.mapping, current.doc.tool)).length) {
          pause("Return cancelled · direction input");
          return;
        }
        if (!current.editing && !current.rename) {
          for (const action of result.actions) {
            if (action === "pause") pause();
            if (action === "save") requestSave();
            if (action === "rename") requestRename();
            if (action === "rewind" || action === "redo") requestHistory(action);
            if (action === "slower") changeSpeed(current.speed - .1);
            if (action === "faster") changeSpeed(current.speed + .1);
            if (action === "reset_speed") changeSpeed(.3);
            if (action === "release_hint" && current.hardware.jog && !current.hardware.live) say("Press again within 0.7 s to release motors.");
            if (action === "release" && current.hardware.jog && !current.hardware.live) release();
          }
        }
        const hw = current.hardware;
        const stream = hw.jog_stream;
        const feedback = jogFeedback(stream);
        if (enabledRef.current && feedback) {
          if (feedback.pause) { pause(); say(feedback.text, true); return; }
          feedbackShown.current = true;
          say(feedback.text, feedback.bad);
        } else if (enabledRef.current && feedbackShown.current) {
          feedbackShown.current = false;
          say("Jogging active · collision checking off");
        }
        if (!enabledRef.current || operation.current || saving.current || pendingHistory.current || current.editing || current.rename) return;
        if (!hw.jog || !["preparing", "running", "holding"].includes(hw.phase)) {
          pause(hw.error || hw.support_reason || "Jog session stopped."); return;
        }
        if (hw.phase === "preparing") return;
        operation.current = true;
        const generation = epoch.current, capturedSpeed = current.speed;
        const wanted = () => alive.current && enabledRef.current && epoch.current === generation &&
          latest.current.speed === capturedSpeed && latest.current.frame === current.frame && !document.hidden && document.hasFocus() &&
          performance.now() - inputAt.current < 250;
        cancellation.current.then(() => {
          if (wanted()) return current.jogInput(homeRequested.current ? {} : jogDirection(result.direction, current.frame), capturedSpeed, wanted);
        }).catch(e => { if (wanted()) { pause(); say(e.message, true); } })
          .finally(() => { operation.current = false; });
      } catch (e) {
        if (!alive.current) return;
        setSample({ connected: false });
        if (e.message === STALE_TOKEN) {
          // The server restarted or another dialog took the controller. Stop
          // re-sending a dead token many times per second; reconnect explicitly.
          token.current = null;
          pause("USB reset · reconnect");
        } else pause(e.message);
      }
      finally { polling = false; }
    };
    const timer = setInterval(poll, 25);
    return () => {
      alive.current = false;
      enabledRef.current = false;
      epoch.current++;
      clearInterval(timer);
      window.removeEventListener("blur", blur);
      document.removeEventListener("visibilitychange", hidden);
      latest.current.cancelJog().catch(() => {});
      if (token.current) api("controller/close", { token: token.current }).catch(() => {});
    };
  }, []);
  useEffect(() => { if (rename) { renameInput.current?.focus(); renameInput.current?.select(); } }, [rename?.id]);
  const jogging = hardware.jog && !hardware.live;
  const neutral = input.current.neutral && !Object.keys(controllerDirection(sample, mapping, doc.tool)).length;
  const inputIssue = !sample.connected ? "Waiting for USB input" : working ? "Preparing robot"
    : editing || rename ? "Finish editing first" : !neutral ? "Release the sticks and direction buttons" : "";
  const startIssue = !online ? "Planner offline"
    : !hardware.configured ? "Simulation only" : hardware.phase === "disconnected" ? "Connect the robot first"
    : hardware.jog_protocol !== 7 ? "Controller API unavailable"
    : hardware.tool !== doc.tool ? "Match the project and installed tools"
    : !hardware.allowed ? "Physical execution disabled" : !hardware.calibrated ? "Joint setup required"
    : hardware.phase !== "ready" && !(jogging && hardware.phase === "holding") ? "Waiting for the robot to hold"
    : inputIssue;
  const saveName = () => {
    try { props.renamePoint(rename.id, rename.name); setRename(null); say("Point renamed."); }
    catch (e) { say(e.message, true); }
  };
  const shortcut = action => Object.keys(BUTTONS).filter(key => mapping.buttons[key] === action).map(key => BUTTONS[key]).join(" / ");
  return <dialog ref={dialog} className="controller-dialog" aria-labelledby="controller-title"
    onCancel={e => { e.preventDefault(); pause("Jogging paused with Escape."); }}
    onFocusCapture={e => { if (e.target.matches("input:not(#jog-speed), select, textarea") && enabledRef.current) pause("Jogging paused · editing"); }}>
    <div className="controller-heading">
      <h2 id="controller-title">Controller jog</h2>
      <button onClick={onClose} aria-label="Close controller jogging">×</button>
    </div>
    <div className="controller-layout"><section className="controller-main">
      <div className="controller-connection">
        <span className={sample.connected ? "pad-connected" : "muted"}>
          {sample.connected ? "● Switch 2 Pro · USB" : "○ Switch 2 Pro"}</span>
        {!enabled && !connecting && !working && <button onClick={connect}>Reconnect USB</button>}
      </div>
      <div className="controller-mode">
        {!enabled && <button className="primary" disabled={Boolean(startIssue)} onClick={start}
          title={startIssue || "Hold a direction to move the robot and release to brake. No collision checking."}>
          {working ? "Preparing…" : jogging ? "Resume robot jogging" : "Start robot jogging"}</button>}
        {(enabled || working) && <button className="primary" onClick={() => pause()}>Pause</button>}
        {jogging && <button className="accent" disabled={!online || hardware.jog_protocol !== 7 || hardware.home_protocol !== 1 ||
          !["running", "holding"].includes(hardware.phase) || hardware.tool !== doc.tool || Boolean(inputIssue) || homing || Boolean(saving.current)}
          title={inputIssue || "Move the robot to Home on a self-collision checked path. Motors remain on."}
          onClick={requestHome}>{homing ? (hardware.returning_home && hardware.hold_settled && hardware.hold_position_check?.target_reached
            ? "Home reached" : "Returning Home…") : "Return to Home"}</button>}
      </div>
      <div className={bad ? "controller-status error" : "controller-status"} role="status">{status}</div>
      {hardware.phase === "support_hold" && hardware.timing_hold_latched && <p role="alert">
        {hardware.support_reason} {hardware.support_health?.issues?.join("; ")} Support the arm before deliberately releasing motors. This session cannot resume motion.
      </p>}
      <ControllerDrawing {...{ mapping, sample }} />
      {jogging && <div className="controller-history">
        <button disabled={!enabled || !hardware.jog_stream?.undo_count || Boolean(hardware.jog_stream?.replay)}
          onClick={() => requestHistory("rewind")}>Rewind</button>
        <button disabled={!enabled || !hardware.jog_stream?.redo_count || Boolean(hardware.jog_stream?.replay)}
          onClick={() => requestHistory("redo")}>Redo</button>
        <span>{hardware.jog_stream?.undo_count || 0} movements</span>
      </div>}
      <div className="controller-speed" title={`XYZ · ${Math.round(speed * 100)} mm/s · ${(speed * 45).toFixed(2)}°/s`}>
        <FramePicker label="Jog frame" frame={frame} set={setFrame} />
        <label htmlFor="jog-speed">Jog speed <strong>{Math.round(speed * 100)}%</strong></label>
        <button aria-label="Slower jogging" onClick={() => changeSpeed(speed - .1)}>−</button>
        <input id="jog-speed" type="range" min="1" max="100" step="1" value={Math.round(speed * 100)} onChange={e => changeSpeed(Number(e.target.value) / 100)} />
        <button aria-label="Faster jogging" onClick={() => changeSpeed(speed + .1)}>+</button></div>
      <details open={editing} onToggle={e => { setEditing(e.currentTarget.open); if (e.currentTarget.open) pause("Editing mapping · paused"); }}>
        <summary>Edit commands & directions</summary>
        <div className="controller-mapping">
          {Object.entries(STICKS).map(([key, label]) => <div className="axis-binding" key={key}><label htmlFor={`map-${key}`}>{label}</label>
            <select id={`map-${key}`} value={mapping.axes[key].command} onChange={e => editMapping({ ...mapping, axes: { ...mapping.axes, [key]: { ...mapping.axes[key], command: e.target.value } } })}>
              {Object.entries(AXES).filter(([k]) => k !== "gripper" || doc.tool === "gripper").map(([k, v]) => <option key={k} value={k}>{v}</option>)}</select>
            <button aria-pressed={mapping.axes[key].invert} onClick={() => editMapping({ ...mapping, axes: { ...mapping.axes, [key]: { ...mapping.axes[key], invert: !mapping.axes[key].invert } } })}>Reverse {mapping.axes[key].invert ? "on" : "off"}</button></div>)}
          {Object.entries(BUTTONS).map(([key, label]) => <label className={sample.buttons?.includes(key) ? "button-binding active" : "button-binding"} key={key}>{label}
            <select aria-label={`${label} command`} value={mapping.buttons[key]} onChange={e => editMapping({ ...mapping, buttons: { ...mapping.buttons, [key]: e.target.value } })}>
              {Object.entries(ACTIONS).filter(([k]) => !k.startsWith("gripper") || doc.tool === "gripper").map(([k, v]) => <option key={k} value={k}>{v}</option>)}</select></label>)}
          <label>Stick dead zone <Numeric aria-label="Stick dead zone" min={10} max={40} integer value={Math.round(mapping.deadzone * 100)}
            set={value => editMapping({ ...mapping, deadzone: value / 100 })} /> %</label>
          <button onClick={() => editMapping(structuredClone(DEFAULT_MAPPING))}>Restore default mapping</button>
        </div>
      </details>
    </section><aside className="controller-points">
      <h3 title="Shared with the pose library">Saved points <span>{doc.poses.length}</span></h3>
      {jogging && <>
        <label>Point name<input maxLength="80" value={pointName} onChange={e => setPointName(e.target.value)}
          onKeyDown={e => { if (e.key === "Enter") e.currentTarget.blur(); }} /></label>
        <button className="accent full" title="Brake to a settled hold and save the measured pose"
          disabled={!pointName.trim() || doc.poses.length >= 200 || Boolean(rename) || homing ||
            !["running", "holding"].includes(hardware.phase)} onClick={requestSave}>
          Save robot point{shortcut("save") && ` · ${shortcut("save")}`}</button>
      </>}
      <div className="controller-point-list">{doc.poses.map(point =>
        <button key={point.id} className={selected === point.id ? "selected" : ""}
          onClick={() => setSelected(point.id)}><span>{point.name}</span></button>)}</div>
      {rename ? <form onSubmit={e => { e.preventDefault(); saveName(); }}><input ref={renameInput} aria-label="Rename saved point" maxLength="80" value={rename.name}
        onChange={e => setRename({ ...rename, name: e.target.value })} onKeyDown={e => { if (e.key === "Escape") { e.stopPropagation(); setRename(null); } }} />
        <div className="controller-mode"><button type="submit" disabled={!rename.name.trim()}>Save name</button><button type="button" onClick={() => setRename(null)}>Cancel</button></div></form>
        : selected && <button className="full" onClick={requestRename}>Rename{shortcut("rename") && ` · ${shortcut("rename")}`}</button>}
      {selected && !rename && <button className="full" disabled={enabled || working || homing}
        title="Pause jogging to set the selected point as Home"
        onClick={() => { props.setHome(selected); say("Home updated."); }}>Set selected point as Home</button>}
      {jogging && <div className="controller-robot-actions"><button className="full" onClick={async () => { pause(); try { setHardware(await api("stop", {})); } catch (e) { say(e.message, true); } }}>Stop robot · {hardware.gravity?.active ? "hold" : "disable torque"}</button>
        <button className="danger full" title="Support the arm first. Double-click to disable motor torque." onDoubleClick={release}>Release motors · double-click</button></div>}
    </aside></div>
  </dialog>;
}
