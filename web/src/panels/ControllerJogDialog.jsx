import React, { useEffect, useRef, useState } from "react";
import { api } from "../utils.js";
import { displayJointAngle } from "../document.js";
import { AXES, ACTIONS, BUTTONS, DEFAULT_MAPPING, loadMapping, ControllerInput, controllerDirection, directionKey, jogFeedback } from "../controller.js";

const STICKS = { lx: "Left stick ← →", ly: "Left stick ↑ ↓", rx: "Right stick ← →", ry: "Right stick ↑ ↓" };

export function ControllerDrawing({ mapping, sample }) {
  const active = new Set(sample.buttons || []);
  const button = (key, x, y, label = BUTTONS[key], radius = 15) => <g key={key} className={active.has(key) ? "pad-button pressed" : "pad-button"}>
    <circle cx={x} cy={y} r={radius} /><text x={x} y={y + 4}>{label}</text>
    <title>{BUTTONS[key]}: {ACTIONS[mapping.buttons[key]]}</title></g>;
  const stick = (key, x, y) => <g className="pad-stick"><circle cx={x} cy={y} r="31" />
    <circle cx={x + (sample.axes?.[key + 'x'] || 0) * 13} cy={y + (sample.axes?.[key + 'y'] || 0) * 13} r="22" /></g>;
  const label = key => {
    const { command, invert } = mapping.axes[key];
    if (command === "none") return "Unassigned";
    const axis = command === "gripper" ? "Finger" : command.toUpperCase();
    return key.endsWith("x") ? `← ${axis}${invert ? "+" : "−"} / ${axis}${invert ? "−" : "+"} →`
      : `↑ ${axis}${invert ? "+" : "−"} / ${axis}${invert ? "−" : "+"} ↓`;
  };
  return <svg className="controller-drawing" viewBox="0 0 680 355" role="img" aria-label="Nintendo Switch 2 Pro Controller with live inputs and mapped commands">
    <defs><linearGradient id="pad-body" x2="0" y2="1"><stop stopColor="#363e43"/><stop offset="1" stopColor="#171d21"/></linearGradient></defs>
    <text className="diagram-caption" x="340" y="19">NINTENDO SWITCH 2 PRO CONTROLLER</text>
    <path d="M177 95 Q169 57 206 55 L254 55 Q271 56 276 80 M404 80 Q409 56 426 55 L474 55 Q511 57 503 95" className="pad-shoulders" />
    <text x="213" y="73">ZL / L</text><text x="467" y="73">ZR / R</text>
    <path d="M205 80 C163 74 139 110 124 170 L104 248 C98 289 121 311 149 289 L216 236 Q229 225 255 225 H425 Q451 225 464 236 L531 289 C559 311 582 289 576 248 L556 170 C541 110 517 74 475 80 Z" fill="url(#pad-body)" stroke="#758183" strokeWidth="2"/>
    {stick('l', 214, 131)}{stick('r', 424, 208)}
    {button('minus', 294, 111, '−', 11)}{button('plus', 386, 111, '+', 11)}
    {button('X', 477, 110)}{button('Y', 451, 137)}{button('A', 504, 137)}{button('B', 477, 164)}
    {button('up', 262, 187, '↑', 12)}{button('left', 238, 211, '←', 12)}
    {button('right', 286, 211, '→', 12)}{button('down', 262, 235, '↓', 12)}
    {button('capture', 306, 173, '▣', 10)}{button('home', 374, 173, '⌂', 10)}
    <circle className="pad-extra" cx="340" cy="205" r="11"/><text x="340" y="209">C</text>
    <text className="pad-note" x="340" y="251">GL / GR · BACK BUTTONS</text>
    <path className="diagram-line" d="M181 130 H88 V105 M454 213 H594 V236"/>
    <text className="diagram-label" x="80" y="78">LEFT STICK</text>
    <text className="diagram-small" x="80" y="95">{label('lx')}</text>
    <text className="diagram-small" x="80" y="112">{label('ly')}</text>
    <text className="diagram-label" x="590" y="252">RIGHT STICK</text>
    <text className="diagram-small" x="590" y="269">{label('rx')}</text>
    <text className="diagram-small" x="590" y="286">{label('ry')}</text>
    <text className="diagram-small" x="340" y="315">A · {ACTIONS[mapping.buttons.A]}     B · {ACTIONS[mapping.buttons.B]}</text>
    <text className="diagram-small" x="340" y="337">GL · {ACTIONS[mapping.buttons.GL]}     GR · {ACTIONS[mapping.buttons.GR]}</text>
  </svg>;
}

export default function ControllerJogDialog(props) {
  const { doc, hardware, online, onClose, setHardware } = props;
  const [mapping, setMapping] = useState(loadMapping), [sample, setSample] = useState({ connected: false, buttons: [], axes: {} });
  const [speed, setSpeed] = useState(.3), [enabled, setEnabled] = useState(false), [physical, setPhysical] = useState(Boolean(hardware.jog));
  const [status, setStatus] = useState("Connect the USB controller to see its inputs."), [bad, setBad] = useState(false);
  const [connecting, setConnecting] = useState(false), [working, setWorking] = useState(false), [editing, setEditing] = useState(false);
  const [pointName, setPointName] = useState("Point 1"), [selected, setSelected] = useState(doc.poses.at(-1)?.id || ""), [rename, setRename] = useState(null);
  const dialog = useRef(null), renameInput = useRef(null), latest = useRef(null), token = useRef(null), alive = useRef(true);
  const input = useRef(new ControllerInput()), operation = useRef(false), epoch = useRef(0), lastDirection = useRef("");
  const inputAt = useRef(0), enabledRef = useRef(false), saving = useRef(null), cancellation = useRef(Promise.resolve());
  const feedbackShown = useRef(false);
  const say = (text, error = false) => { if (alive.current) { setStatus(text); setBad(error); } };
  latest.current = { ...props, mapping, speed, enabled, physical, pointName, selected, editing, rename, sample };
  const invalidate = () => {
    epoch.current++;
    lastDirection.current = "";
    cancellation.current = cancellation.current.catch(() => {}).then(() => latest.current.cancelJog());
    cancellation.current.catch(e => say(e.message, true));
  };
  function pause(text = "Jogging paused. Let go of both sticks and all direction buttons, then resume.") {
    enabledRef.current = false;
    setEnabled(false);
    input.current.reset();
    invalidate();
    say(text);
  }
  function changeSpeed(value) {
    setSpeed(Math.round(Math.max(.01, Math.min(1, value)) * 100) / 100);
  }
  function editMapping(next) {
    pause("Mapping updated. Let go of both sticks and all direction buttons, then resume.");
    setMapping(next);
    try { localStorage.setItem("rebot-switch2-v1", JSON.stringify(next)); }
    catch { say("Mapping could not be saved in this browser.", true); }
  }
  function requestSave() {
    if (saving.current || operation.current && !enabledRef.current) return;
    invalidate();
    input.current.reset();
    saving.current = latest.current.pointName;
    say(latest.current.physical ? "Braking to a hold, then saving the measured point…" : "Saving the editor point…");
  }
  function requestRename() {
    const point = latest.current.doc.poses.find(p => p.id === latest.current.selected);
    if (!point) return;
    pause("Rename the selected point below.");
    setRename({ id: point.id, name: point.name });
  }
  async function release() {
    pause("Releasing motor torque…");
    try { setHardware(await api("release", { confirm: "RELEASE SUPPORTED ARM" })); say("Motors released."); }
    catch (e) { say(e.message, true); }
  }
  async function connect() {
    setConnecting(true);
    try {
      if (token.current) await api("controller/close", { token: token.current });
      token.current = null;
      const state = await api("controller/connect", {});
      if (!alive.current) { await api("controller/close", { token: state.token }); return; }
      token.current = state.token;
      input.current.reset();
      setSample(state);
      say("Waiting for USB input. Let go of both sticks and all buttons.");
    } catch (e) {
      say(e.message === "Unknown API endpoint"
        ? "Motion Studio is still running an older server. Disconnect the robot, stop and relaunch Motion Studio, then reload this page. Opening the launcher alone reuses the running server."
        : e.message, true);
    }
    finally { if (alive.current) setConnecting(false); }
  }
  async function start(useRobot) {
    if (operation.current || !sample.connected || !input.current.neutral) return;
    const generation = ++epoch.current;
    operation.current = true;
    setWorking(true);
    setPhysical(useRobot);
    const wanted = () => alive.current && generation === epoch.current && !document.hidden && document.hasFocus() &&
      performance.now() - inputAt.current < 250;
    try {
      await cancellation.current;
      await latest.current.startJog(useRobot, wanted);
      if (wanted()) {
        enabledRef.current = true;
        setEnabled(true);
        feedbackShown.current = false;
        latest.current.beginGesture();
        say(useRobot ? "Robot jogging enabled. Hold a direction to move; let go to stop and hold position." : "Preview enabled. Controller moves the editor only.");
      }
    } catch (e) { say(e.message, true); }
    finally { operation.current = false; if (alive.current) setWorking(false); }
  }
  useEffect(() => {
    alive.current = true;
    dialog.current.showModal();
    const blur = () => pause("Jogging paused because the window lost focus. Return here, let go of both sticks and all buttons, then resume.");
    const hidden = () => { if (document.hidden) blur(); };
    window.addEventListener("blur", blur);
    document.addEventListener("visibilitychange", hidden);
    let polling = false;
    const poll = async () => {
      const pending = latest.current, hw = pending.hardware;
      if (!pending.physical && pending.previewState?.stopped === false && !operation.current && (!enabledRef.current || saving.current)) {
        operation.current = true;
        pending.observePreview().catch(e => say(e.message, true)).finally(() => { operation.current = false; });
      }
      if (saving.current && !operation.current) {
        if (pending.physical && (!hw.jog || ["fault", "ready", "support_hold"].includes(hw.phase))) {
          saving.current = null; say("Robot session stopped before capture; no point was saved.", true);
        } else if (pending.physical ? hw.hold_settled : pending.previewState?.stopped !== false) {
          const name = saving.current;
          saving.current = null;
          operation.current = true;
          cancellation.current.then(() => pending.savePoint(name, pending.physical)).then(id => {
            if (!alive.current) return;
            setSelected(id); setPointName(`Point ${pending.doc.poses.length + 2}`);
            say(`Saved “${name}” to the pose library.`);
          }).catch(e => say(e.message, true)).finally(() => { operation.current = false; });
        }
      }
      if (polling || !token.current) return;
      polling = true;
      try {
        const requestedAt = performance.now();
        const state = await api("controller/read", { token: token.current }, { signal: AbortSignal.timeout(1000) });
        if (!alive.current) return;
        if (performance.now() - requestedAt > 250) { pause("Controller input delayed. Jogging paused."); return; }
        setSample(state);
        inputAt.current = performance.now();
        const current = latest.current;
        if (!state.connected) {
          input.current.reset();
          if (enabledRef.current) pause(state.error || "Controller input lost. Jogging paused; reconnect to resume.");
          else if (state.error) say(state.error, true);
          return;
        }
        if (!current.sample.connected) say("Controller connected. Choose editor preview or start robot jogging.");
        if (document.hidden || !document.hasFocus() || document.activeElement?.matches("input:not(#jog-speed), select, textarea")) {
          input.current.reset();
          return;
        }
        const result = input.current.read(state, current.mapping, current.doc.tool, performance.now());
        if (!current.editing && !current.rename) {
          for (const action of result.actions) {
            if (action === "pause") pause();
            if (action === "save") requestSave();
            if (action === "rename") requestRename();
            if (action === "slower") changeSpeed(current.speed - .1);
            if (action === "faster") changeSpeed(current.speed + .1);
            if (action === "reset_speed") changeSpeed(.3);
            if (action === "release_hint") say("Press that button again within 0.7 seconds to release motor torque.");
            if (action === "release") release();
          }
        }
        const key = directionKey(result.direction);
        if (key !== lastDirection.current) {
          if (key && !lastDirection.current) current.beginGesture();
          lastDirection.current = key;
        }
        const hw = current.hardware;
        const stream = current.physical ? hw.jog_stream : current.previewState;
        const feedback = jogFeedback(stream, current.physical);
        if (enabledRef.current && feedback) {
          if (feedback.pause) { pause(); say(feedback.text, true); return; }
          feedbackShown.current = true;
          say(feedback.text, feedback.bad);
        } else if (enabledRef.current && feedbackShown.current) {
          feedbackShown.current = false;
          say("Ready for your direction. Hold to move; let go to stop and hold position.");
        }
        if (!enabledRef.current || operation.current || saving.current || current.editing || current.rename) return;
        if (current.physical && (!hw.jog || !["preparing", "running", "holding"].includes(hw.phase))) {
          pause(hw.error || "Robot session stopped. Start a new jogging session to continue."); return;
        }
        if (current.physical && hw.phase === "preparing") return;
        operation.current = true;
        const generation = epoch.current, capturedSpeed = current.speed;
        const wanted = () => alive.current && enabledRef.current && epoch.current === generation &&
          latest.current.speed === capturedSpeed && !document.hidden && document.hasFocus() &&
          performance.now() - inputAt.current < 250;
        cancellation.current.then(() => {
          if (wanted()) return current.jogInput(result.direction, capturedSpeed, current.physical, wanted);
        }).catch(e => { if (wanted()) { pause(); say(e.message, true); } })
          .finally(() => { operation.current = false; });
      } catch (e) { if (alive.current) { setSample({ connected: false }); pause(e.message); } }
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
      latest.current.closeJog().catch(() => {});
      if (token.current) api("controller/close", { token: token.current }).catch(() => {});
    };
  }, []);
  useEffect(() => { if (rename) { renameInput.current?.focus(); renameInput.current?.select(); } }, [rename?.id]);
  const canRobot = online && hardware.jog_protocol === 3 && hardware.tool === doc.tool && hardware.allowed && hardware.calibrated &&
    (hardware.phase === "ready" || hardware.jog && hardware.phase === "holding");
  const neutral = input.current.neutral && !Object.keys(controllerDirection(sample, mapping, doc.tool)).length;
  const unavailable = !sample.connected || !neutral || working || editing || Boolean(rename);
  const saveName = () => {
    try { props.renamePoint(rename.id, rename.name); setRename(null); say("Point renamed."); }
    catch (e) { say(e.message, true); }
  };
  const shortcut = action => Object.keys(BUTTONS).filter(key => mapping.buttons[key] === action).map(key => BUTTONS[key]).join(" / ");
  return <dialog ref={dialog} className="controller-dialog" aria-labelledby="controller-title"
    onCancel={e => { e.preventDefault(); pause("Jogging paused with Escape."); }}
    onFocusCapture={e => { if (e.target.matches("input:not(#jog-speed), select, textarea") && enabledRef.current) pause("Jogging paused while editing. Resume when ready."); }}>
    <div className="controller-heading"><div><span className="eyebrow">TEACH WITH A CONTROLLER</span><h2 id="controller-title">Controller jog</h2></div>
      <button onClick={onClose} aria-label="Close controller jogging">×</button></div>
    <div className="controller-layout"><section className="controller-main">
      <div className="controller-connection"><span className={sample.connected ? "pad-connected" : "muted"}>
        {sample.connected ? "● Switch 2 Pro · USB connected" : "○ Waiting for Switch 2 Pro · USB"}</span>
        <button disabled={connecting || enabled || working} onClick={connect}>{connecting ? "Connecting…" : token.current ? "Reconnect USB" : "Connect USB controller"}</button></div>
      <ControllerDrawing {...{ mapping, sample }} />
      <div className="controller-mode"><button className={!physical && enabled ? "accent" : ""}
        disabled={unavailable || hardware.jog || !online || !["ready", "disconnected"].includes(hardware.phase)} onClick={() => start(false)}>Preview in editor</button>
        <button className="primary" disabled={unavailable || !canRobot || enabled} onClick={() => start(true)}>
          {working ? "Preparing…" : hardware.jog ? "Resume robot jogging" : "Start robot jogging"}</button>
        <button disabled={!enabled && !working} onClick={() => pause()}>Pause</button></div>
      <p className="controller-help">{physical ? "ROBOT" : "EDITOR PREVIEW"} · Hold a direction for continuous motion; release to brake smoothly and hold.
        At 100%: up to 100 mm/s translation, 45°/s rotation, or 10 mm/s finger travel. X/Y/Z are world axes; joint signs follow the editor.
        Translation, joint rotation, and fingers use the strongest input group. C is not exposed by this USB report profile.</p>
      <p className="controller-help"><strong>Joint limits only · collision checking off.</strong> Small stick movements give fine control; full deflection reaches the selected speed.</p>
      <div className="controller-speed"><label htmlFor="jog-speed">Jog speed <strong>{Math.round(speed * 100)}%</strong></label>
        <button aria-label="Slower jogging" onClick={() => changeSpeed(speed - .1)}>−</button>
        <input id="jog-speed" type="range" min="1" max="100" step="1" value={Math.round(speed * 100)} onChange={e => changeSpeed(Number(e.target.value) / 100)} />
        <button aria-label="Faster jogging" onClick={() => changeSpeed(speed + .1)}>+</button></div>
      <p className="controller-help">Current maximum: {Math.round(speed * 100)} mm/s · {(speed * 45).toFixed(2)}°/s.</p>
      {online && hardware.jog_protocol !== 3 && <p role="alert">Restart Motion Studio’s backend while disconnected to load direct jogging.</p>}
      <div className={bad ? "controller-status error" : "controller-status"} role="status">{status}</div>
      {sample.connected && !input.current.neutral && <small className="muted">Let go of both sticks and release every button before resuming.</small>}
      <details open={editing} onToggle={e => { setEditing(e.currentTarget.open); if (e.currentTarget.open) pause("Edit any mapping below; changes save in this browser."); }}>
        <summary>Edit commands & directions</summary>
        <div className="controller-mapping">
          {Object.entries(STICKS).map(([key, label]) => <div className="axis-binding" key={key}><label htmlFor={`map-${key}`}>{label}</label>
            <select id={`map-${key}`} value={mapping.axes[key].command} onChange={e => editMapping({ ...mapping, axes: { ...mapping.axes, [key]: { ...mapping.axes[key], command: e.target.value } } })}>
              {Object.entries(AXES).filter(([k]) => k !== "gripper" || doc.tool === "gripper").map(([k, v]) => <option key={k} value={k}>{v}</option>)}</select>
            <button aria-pressed={mapping.axes[key].invert} onClick={() => editMapping({ ...mapping, axes: { ...mapping.axes, [key]: { ...mapping.axes[key], invert: !mapping.axes[key].invert } } })}>Reverse {mapping.axes[key].invert ? "on" : "off"}</button></div>)}
          {Object.entries(BUTTONS).map(([key, label]) => <label className={sample.buttons?.includes(key) ? "button-binding active" : "button-binding"} key={key}>{label}
            <select aria-label={`${label} command`} value={mapping.buttons[key]} onChange={e => editMapping({ ...mapping, buttons: { ...mapping.buttons, [key]: e.target.value } })}>
              {Object.entries(ACTIONS).filter(([k]) => !k.startsWith("gripper") || doc.tool === "gripper").map(([k, v]) => <option key={k} value={k}>{v}</option>)}</select></label>)}
          <label>Stick dead zone <input aria-label="Stick dead zone" type="number" min="10" max="40" step="1" value={Math.round(mapping.deadzone * 100)}
            onChange={e => { const value = Number(e.target.value); if (value >= 10 && value <= 40) editMapping({ ...mapping, deadzone: value / 100 }); }} /> %</label>
          <button onClick={() => editMapping(structuredClone(DEFAULT_MAPPING))}>Restore default mapping</button>
        </div>
      </details>
      {!editing && <div className="controller-legend">{Object.entries(BUTTONS).filter(([key]) => mapping.buttons[key] !== "none").map(([key, label]) =>
        <span key={key} className={sample.buttons?.includes(key) ? "active" : ""}><b>{label}</b> {ACTIONS[mapping.buttons[key]]}</span>)}</div>}
    </section><aside className="controller-points"><h3>Saved points <span>{doc.poses.length}</span></h3>
      <p>Same pose library. Autosaved with your project.</p>
      <label>Next point name<input maxLength="80" value={pointName} onChange={e => setPointName(e.target.value)} /></label>
      <button className="accent full" disabled={!pointName.trim() || doc.poses.length >= 200 || Boolean(rename) ||
        (physical && (!hardware.jog || !["running", "holding"].includes(hardware.phase)))} onClick={requestSave}>
        {physical ? "Save robot point" : "Save editor point"}{shortcut("save") && ` · ${shortcut("save")}`}</button>
      <div className="controller-point-list">{doc.poses.map(point => <button key={point.id} className={selected === point.id ? "selected" : ""}
        onClick={() => setSelected(point.id)}><span>{point.name}</span><small>{point.q.slice(0, 6).map((q, i) => (displayJointAngle(q, i, doc.tool) * 180 / Math.PI).toFixed(0)).join(" / ")}°{doc.tool === "wingman" ? " · from Home" : ""}</small></button>)}</div>
      {rename ? <form onSubmit={e => { e.preventDefault(); saveName(); }}><input ref={renameInput} aria-label="Rename saved point" maxLength="80" value={rename.name}
        onChange={e => setRename({ ...rename, name: e.target.value })} onKeyDown={e => { if (e.key === "Escape") { e.stopPropagation(); setRename(null); } }} />
        <div className="controller-mode"><button type="submit" disabled={!rename.name.trim()}>Save name</button><button type="button" onClick={() => setRename(null)}>Cancel</button></div></form>
        : <button className="full" disabled={!selected} onClick={requestRename}>Rename selected point{shortcut("rename") && ` · ${shortcut("rename")}`}</button>}
      <p>Saving a robot point waits for a settled hold and uses fresh measured angles. Renaming leaves existing sequence snapshots unchanged.</p>
      {hardware.jog && <div className="controller-robot-actions"><button className="full" onClick={async () => { pause(); try { setHardware(await api("stop", {})); } catch (e) { say(e.message, true); } }}>Stop robot · {hardware.gravity?.active ? "hold" : "disable torque"}</button>
        <button className="danger full" title="Support the arm first. Double-click to disable motor torque." onDoubleClick={release}>Release motors · double-click</button></div>}
    </aside></div>
  </dialog>;
}
