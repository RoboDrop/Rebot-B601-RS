import React, { useState } from "react";
import Help from "../Help.jsx";
import NumberInput from "../NumberInput.jsx";
import RobotStopControls from "../RobotStopControls.jsx";
import { displayJointAngle } from "../document.js";
import { degrees } from "../utils.js";
import { BUTTONS, ACTIONS } from "../controller.js";
import {
  LIVE_MAX_STEPS, LIVE_FORCE_N, LIVE_DWELL_S, LIVE_BACKOFF_MM, NUDGE_STEPS_MM, RECORDED_FORCE_N,
  liveStepIndex, liveStatusText, liveTripSummary, updateLiveStep, moveLiveStep, liveBackoffOutcome, liveBackoffFact,
  liveCursorMissing, liveBaselineIdentity, baselineCurrent, liveSourceProblem, deltaText, isMove, LIVE_MOVE_M,
  queueSummary,
} from "../live.js";

const percent = speed => Math.round(speed * 100);
const GUIDING = ["guide", "guide_transition"];
const fixed = (n, digits = 1) => Number.isFinite(n) ? n.toFixed(digits) : "—";

function jointSummary(q, tool) {
  return `${q.slice(0, 6).map((v, i) => degrees(displayJointAngle(v, i, tool)).toFixed(0)).join(" / ")}°${tool === "wingman" ? " · from Home" : ""}`;
}
const MOVE_NOTE = "straight line from wherever the arm is, tool orientation held";
// X/Y/Z distance inputs in millimetres (robot-base axes) for a move.
function DeltaInputs({ value, onChange, disabled, label }) {
  return <div className="live-delta">{["X", "Y", "Z"].map((axis, i) =>
    <label key={axis} className="live-field">Δ{axis} · mm
      <NumberInput aria-label={`${label} ${axis} millimetres`} min={-LIVE_MOVE_M * 1000} max={LIVE_MOVE_M * 1000} step="1"
        disabled={disabled} value={Number((value[i] * 1000).toFixed(3))} onChange={e => {
          const n = Number(e.target.value) / 1000;
          if (e.target.value !== "" && Number.isFinite(n) && Math.abs(n) <= LIVE_MOVE_M) onChange(value.map((v, j) => j === i ? n : v));
        }} /></label>)}</div>;
}

function GuardMeter({ guard }) {
  const ratio = Number.isFinite(guard?.ratio) ? Math.max(0, guard.ratio) : null;
  const level = ratio === null ? "" : ratio >= 1 ? " trip" : ratio >= .7 ? " warn" : "";
  // The ratio is the worst of TCP force, joint floors and rated torque; the ARIA
  // value stays in the declared range and the text says when it is over.
  const valueText = ratio === null ? undefined : `${Math.round(ratio * 100)}% of trip limit${ratio > 1 ? " (over limit)" : ""}; ` +
    `force ${fixed(guard?.force_n)} N, limit ${fixed(guard?.threshold_n, 0)} N`;
  const badge = guard?.baseline === "recorded" ? "Recorded baseline" : guard?.baseline === "model" ? "Model baseline" : "Idle";
  const notes = [guard?.note, guard?.baseline_note].filter(n => typeof n === "string" && n);
  return <div className="live-guard">
    <div className="section-label">FORCE GUARD
      <span className={`live-badge${guard?.baseline === "recorded" ? " recorded" : ""}`}>{badge}</span></div>
    <div className={`live-meter${level}`} role="meter" aria-label="Force guard relative to the trip limit"
      aria-valuemin="0" aria-valuemax="1" aria-valuenow={ratio === null ? undefined : Number(Math.min(ratio, 1).toFixed(3))}
      aria-valuetext={valueText}>
      <i style={{ width: `${ratio === null ? 0 : Number(Math.min(100, ratio * 100).toFixed(1))}%` }} />
    </div>
    <div className="live-guard-values"><b>{fixed(guard?.force_n)} N</b><span>limit {fixed(guard?.threshold_n, 0)} N</span></div>
    {notes.map(note => <p key={note} className="live-guard-note">{note}</p>)}
  </div>;
}

function TripBanner({ trip, tape, ready, queues, actions, owned, phase }) {
  const outcome = liveBackoffOutcome(trip);
  const holding = ["running", "holding"].includes(phase);
  return <div className={`live-trip${outcome.state === "not_done" ? " no-backoff" : ""}`} role="alert">
    <strong>Force trip{outcome.state === "pending" ? (holding ? " · backing off" : "") : outcome.state === "done" ? " · holding" : " · holding at contact"}</strong>
    <p>{liveTripSummary(trip, tape)}</p>
    <dl className="live-trip-facts">
      <div><dt>Force</dt><dd>{fixed(trip.force_n)} N</dd></div>
      <div><dt>Limit</dt><dd>{fixed(trip.threshold_n)} N</dd></div>
      <div><dt>Baseline</dt><dd>{trip.baseline === "recorded" ? "Recorded" : "Model"}</dd></div>
      <div><dt>Back-off</dt><dd>{liveBackoffFact(outcome)}</dd></div>
    </dl>
    <div className="live-trip-actions">
      <button disabled={!ready || !queues.retry} onClick={() => actions.transport("retry")}>↻ Retry</button>
      <button disabled={!ready || !queues.back} onClick={() => actions.transport("back")}>⏮ Back</button>
      <button disabled={!owned || !trip.backoff_done || !holding} title="Clears the trip latch and holds the commanded pose"
        onClick={actions.acknowledge}>Acknowledge</button>
    </div>
  </div>;
}

function StepSettings({ step, number, tool, locked, edit, actions, identity, issue }) {
  const change = update => edit(t => updateLiveStep(t, step.id, update));
  const label = what => `Live step ${number} ${what}`;
  const move = isMove(step);
  return <details className="live-step-settings">
    <summary>Settings · {move ? `Move ${deltaText(step.delta_m)}` : `Pose ${jointSummary(step.q, tool)}`}</summary>
    <label className="live-field">Name
      <input aria-label={label("name")} maxLength="80" value={step.name} disabled={locked}
        onChange={e => change({ name: e.target.value })} /></label>
    {move && <>
      <DeltaInputs value={step.delta_m} disabled={locked} label={label("move")}
        onChange={delta_m => { if (delta_m.some(v => v !== 0)) change({ delta_m }); }} />
      <p className="live-baseline">A move is relative: it runs as a {MOVE_NOTE}, never to a stored pose.</p>
    </>}
    <div className="live-field-grid">
      {!move && <label className="live-field">Path
        <select aria-label={label("path")} value={step.mode} disabled={locked} onChange={e => change({ mode: e.target.value })}>
          <option value="joint">Joint</option><option value="line">Straight line</option></select></label>}
      <label className="live-field">Speed · %
        <NumberInput aria-label={label("speed percent")} min="5" max="100" step="5" disabled={locked} value={percent(step.speed)}
          onChange={e => { const n = Number(e.target.value); if (e.target.value !== "" && n >= 5 && n <= 100) change({ speed: n / 100 }); }} /></label>
      <label className="live-field">Force limit · N
        <NumberInput aria-label={label("force limit newtons")} min={LIVE_FORCE_N.min} max={LIVE_FORCE_N.max} step="1" disabled={locked}
          value={step.force_n} onChange={e => { const n = Number(e.target.value);
            if (e.target.value !== "" && n >= LIVE_FORCE_N.min && n <= LIVE_FORCE_N.max) change({ force_n: n }); }} /></label>
      <label className="live-field">Dwell · s
        <NumberInput aria-label={label("dwell seconds")} min={LIVE_DWELL_S.min} max={LIVE_DWELL_S.max} step=".5" disabled={locked}
          value={step.dwell_s} onChange={e => { const n = Number(e.target.value);
            if (e.target.value !== "" && n >= LIVE_DWELL_S.min && n <= LIVE_DWELL_S.max) change({ dwell_s: n }); }} /></label>
      <label className="live-field" title="Run this step with the hardware profile's stiffer gains (all joints), blended in over 0.3 s. Use it for docking strokes; holds keep the normal gains. Changing it drops the recorded baseline.">Stiff
        <input type="checkbox" aria-label={label("stiff gains")} checked={step.stiff === true} disabled={locked}
          onChange={e => change({ stiff: e.target.checked })} /></label>
    </div>
    <p className="live-baseline">{step.baseline && !baselineCurrent(step.baseline, identity)
      ? "Recorded baseline is from another gravity profile, tool or hardware setup; the model baseline is used until a new clean pass is recorded."
      : step.baseline
      ? <>Recorded baseline · {step.baseline.source ?? "recorded pass"}.{step.force_n > RECORDED_FORCE_N && ` A limit near ${RECORDED_FORCE_N} N is now practical.`}</>
      : "Model baseline (gravity + friction). The first clean pass in a live session is recorded for later passes."}
      {step.baseline && move && " Used only when the move starts where that pass started."}</p>
    {issue && <p className="live-problem">{issue}</p>}
    <div className="live-step-tools">
      {step.baseline && <button disabled={locked} onClick={() => change({ baseline: null })}>Clear baseline</button>}
      {!move && <button disabled={locked} onClick={() => actions.saveAsPose(step.id)}>Save as pose</button>}
    </div>
  </details>;
}

function SourcePicker({ sources, tool, session, ready, locked, full, busy, actions }) {
  const [key, setKey] = useState("");
  const [delta, setDelta] = useState([0, 0, 0]);
  const source = sources.find(s => s.key === key) ?? null;
  const problem = source ? liveSourceProblem(source, tool) : "";
  const groups = [["library", "Pose library"], ["sequence-pose", "Sequence · poses"], ["sequence-move", "Sequence · moves"]]
    .map(([group, label]) => [label, sources.filter(s => s.group === group)]);
  const poseCount = sources.filter(s => s.type === "pose").length, moveCount = sources.length - poseCount;
  const sequenceCount = sources.filter(s => s.step_id).length;
  const newMove = delta.some(v => v !== 0);
  return <div className="live-source">
    <div className="section-label">ADD FROM PROJECT <span>{poseCount} poses · {moveCount} moves</span></div>
    <div className="live-source-row">
      <select aria-label="Pose or move from the project" value={source ? key : ""} onChange={e => setKey(e.target.value)}>
        <option value="">{sources.length ? "Choose a pose or move…" : "No saved poses or Sequence moves"}</option>
        {groups.map(([label, list]) => list.length > 0 && <optgroup key={label} label={label}>
          {list.map(s => <option key={s.key} value={s.key}>{s.label}</option>)}</optgroup>)}
      </select>
      <button disabled={!source || Boolean(problem) || locked || full || busy} title="Insert after the current step (no motion)"
        onClick={() => actions.addSource(key)}>+ Add</button>
      {session && <button className="live-go" disabled={!source || Boolean(problem) || !ready || busy}
        title={source?.type === "move" ? "Run this move now from where the arm is, without adding it · no collision checking"
          : "Go to this pose now without adding it · no collision checking"} onClick={() => actions.gotoSource(key)}>▶ Go</button>}
    </div>
    {source && <small className="muted">{source.type === "move"
      ? `Move ${deltaText(source.delta_m)} · ${MOVE_NOTE} · ${source.force_n} N limit${source.force_move ? " (planned force; live moves do not push)" : ""}`
      : `Pose ${jointSummary(source.q, tool)}`}</small>}
    {problem && <p className="live-problem">{problem}</p>}
    {sequenceCount > 0 && <button className="live-source-all" disabled={locked || full || busy} onClick={actions.addSequence}
      title="Insert the Sequence in order after the current step: Go-to-pose steps as poses, Move and Force move steps as moves, waits as dwell">
      Add whole Sequence ({sequenceCount})</button>}
    <div className="section-label live-new-move">NEW MOVE <span>relative · robot-base axes</span></div>
    <DeltaInputs value={delta} onChange={setDelta} disabled={locked} label="New move" />
    <button className="live-source-all" disabled={!newMove || locked || full || busy}
      title={`Insert a move after the current step (no motion): a ${MOVE_NOTE}`}
      onClick={() => { if (actions.addMove(delta)) setDelta([0, 0, 0]); }}>+ Add move</button>
  </div>;
}

const SHORT_BUTTONS = { LS: "L-stick press", RS: "R-stick press" };
const CONTROLLER_ACTIONS = ["save", "pause", "rewind", "redo", "guide", "next"];
const LIVE_ACTION_LABELS = { save: "record pose", pause: "halt", rewind: "rewind", redo: "redo", guide: "gravity mode", next: "next step" };
export function controllerLegend(mapping) {
  return CONTROLLER_ACTIONS.map(action => {
    const keys = Object.keys(BUTTONS).filter(key => mapping?.buttons?.[key] === action).map(key => SHORT_BUTTONS[key] ?? BUTTONS[key].split(" · ")[0]);
    return keys.length ? `${keys.join("/")} ${LIVE_ACTION_LABELS[action] ?? ACTIONS[action]}` : null;
  }).filter(Boolean).join(" · ");
}
function ControllerSection({ controller, session, owned }) {
  if (!controller) return null;
  const { sample, connected, connecting, note, speed } = controller;
  const legend = controllerLegend(controller.mapping());
  return <div className="live-controller">
    <div className="section-label">CONTROLLER
      <span className={sample.connected ? "pad-connected" : "muted"}>{sample.connected ? "● USB connected" : connected ? "○ waiting for USB" : "○ off"}</span></div>
    <div className="live-controller-row">
      <button disabled={connecting} onClick={() => connected ? controller.disconnect() : controller.connect()}>
        {connecting ? "Connecting…" : connected ? "Disconnect" : "Connect controller"}</button>
      <span className="live-speed" role="group" aria-label="Controller jog speed">
        <button aria-label="Slower controller jogging" onClick={() => controller.setSpeed(speed - .1)}>−</button>
        <b>{Math.round(speed * 100)}%</b>
        <button aria-label="Faster controller jogging" onClick={() => controller.setSpeed(speed + .1)}>+</button></span>
    </div>
    {note.text && <p className={note.bad ? "live-problem" : "live-controller-note"} role="status">{note.text}</p>}
    {connected && <small className="muted">{session && owned
      ? `Sticks and D-pad jog (no collision checking; force guard on). ${legend}.`
      : `Start a live session to jog. ${legend}.`}</small>}
  </div>;
}

export default function LivePanel({
  doc, tape, track, hardware, online, owned = false, pending = "", queues = {}, startProblem = "",
  captureProblem = "", commandProblem = "", tapeLocked = false, actions, setHardware, message, resumeTeaching,
  sources = [], controller = null,
}) {
  const live = hardware.live ?? null;
  const session = Boolean(live);
  const ready = owned && !commandProblem;
  const cursorIndex = liveStepIndex(tape, track.cursor);
  const cursorStep = tape.steps[cursorIndex];
  const cursorMissing = liveCursorMissing(tape, track);
  const guiding = GUIDING.includes(live?.mode);
  // A support hold ends live motion: the stream's last mode and readout are stale.
  const stopped = hardware.phase === "support_hold";
  const movingId = !stopped && ["moving", "backoff"].includes(live?.mode) ? live?.queue?.item_id : null;
  const identity = liveBaselineIdentity(hardware);
  const issues = live?.recording_issues ?? {};
  const tripId = live?.trip?.item_id ?? null;
  // Gravity mode with no session starts one first (motors on, holding).
  const gravityProblem = !session ? (pending ? `${pending}…` : startProblem) : !owned ? "This live session belongs to another browser tab." :
    guiding ? "" : hardware.tool !== "wingman" || !hardware.gravity?.active ? "Gravity mode needs Wingman gravity support." : commandProblem;
  const edit = actions.editTape;
  const kbd = text => <kbd>{text}</kbd>;
  return <div className="live-panel">
    {!session && <p className="live-intro">Teach and replay a tape on the powered arm (Wingman with gravity support).
      A <strong>pose</strong> is a place the arm goes to; a <strong>move</strong> is a straight line by X/Y/Z from wherever
      the arm is. <strong>No collision checking</strong>; joint limits, tracking, watchdog and a force guard stay on.</p>}
    {session && <section className="live-session" aria-label="Live session">
      <div className={`controller-status${live.trip || live.error ? " error" : ""}`} role="status">
        {liveStatusText(hardware)}{pending && ` · ${pending}…`}</div>
      {!owned && <p className="error-text">This live session belongs to another browser tab. Use that tab, or Stop / Release below.</p>}
      {live.trip && <TripBanner {...{ trip: live.trip, tape, ready, queues, actions, owned, phase: hardware.phase }} />}
      <div className="live-transport" role="group" aria-label="Live transport">
        <button disabled={!ready || !queues.back} onClick={() => actions.transport("back")}
          title={queues.back ? `Back: ${queueSummary(queues.back, tape)}` : "Nothing to go back to (no earlier pose reaches this point)"}>⏮ Back{kbd("⌫")}</button>
        <button disabled={!ready || !queues.retry} onClick={() => actions.transport("retry")}
          title={queues.retry ? `Retry: ${queueSummary(queues.retry, tape)}` : "Nothing to retry"}>↻ Retry{kbd("R")}</button>
        <button className="primary" disabled={!ready || !queues.next} onClick={() => actions.transport("next")}
          title={queues.next ? `Next: ${queueSummary(queues.next, tape)}` : cursorMissing ? "The current step was deleted: select a step" : "No next step"}>▶ Next{kbd("Space")}</button>
        <button className="live-run" disabled={!ready || !queues.run} onClick={() => actions.transport("run")}>⏭ Run to end{kbd("⇧ Space")}</button>
        <button className="danger" disabled={!owned} onClick={() => actions.halt()}
          title="Hold the commanded pose now and clear the queue">■ Halt{kbd("Esc")}</button>
      </div>
      {cursorMissing && <p className="live-problem">The current step was deleted. Select a step (or use ▶ Go on a step) before Next or Run.</p>}
      <GuardMeter guard={stopped ? null : live.guard} />
      <div className="live-nudge">
        <div className="section-label">NUDGE · ROBOT-BASE AXES
          <span className="live-segmented" role="group" aria-label="Nudge distance">{NUDGE_STEPS_MM.map(mm =>
            <button key={mm} aria-pressed={tape.nudge_mm === mm} onClick={() => edit(t => ({ ...t, nudge_mm: mm }))}>{mm} mm</button>)}</span></div>
        <div className="live-nudge-grid">{["x", "y", "z"].map(axis => <div className="live-nudge-axis" key={axis}>
          <button aria-label={`Nudge minus ${axis.toUpperCase()}`} disabled={!ready} onClick={() => actions.nudge(axis, -1)}>−</button>
          <span>{axis.toUpperCase()}</span>
          <button aria-label={`Nudge plus ${axis.toUpperCase()}`} disabled={!ready} onClick={() => actions.nudge(axis, 1)}>+</button>
        </div>)}</div>
        <small className="muted">Keys ← → X · ↓ ↑ Y · PgDn PgUp Z · straight move, orientation held</small>
      </div>
    </section>}
    <div className="live-capture">
      <button className="accent" disabled={Boolean(captureProblem) || tapeLocked || tape.steps.length >= LIVE_MAX_STEPS}
        title={captureProblem || "Read fresh motor positions and insert them as a pose after the current step. No motion is commanded."}
        onClick={actions.mark}>⌖ Record pose{kbd("M")}</button>
      <button disabled={Boolean(captureProblem) || tapeLocked || !cursorStep || isMove(cursorStep)}
        title={captureProblem || (!cursorStep ? "Select or reach a pose first" : isMove(cursorStep)
          ? "A move has no place to touch up: edit its X/Y/Z distances in its settings" : `Replace “${cursorStep.name}” with the measured pose`)}
        onClick={actions.touchUp}>Touch up{kbd("U")}</button>
      <button aria-pressed={guiding} disabled={Boolean(gravityProblem)}
        title={gravityProblem || (session ? "Hand-guide with gravity support; ending it holds the measured pose"
          : "Starts a live session (motors on, holding), then gravity mode")}
        onClick={actions.gravity}>{guiding ? "■ End gravity mode" : "Gravity mode"}{session && kbd("G")}</button>
    </div>
    {guiding && Number.isFinite(live.guide_remaining_s) && <p className="live-countdown" role="timer">
      Gravity mode ends in {Math.ceil(live.guide_remaining_s)} s, then holds the measured pose.</p>}
    {captureProblem && <p className="live-problem">{captureProblem}</p>}
    <ControllerSection {...{ controller, session, owned }} />
    <SourcePicker {...{ sources, tool: doc.tool, session, ready, locked: tapeLocked, full: tape.steps.length >= LIVE_MAX_STEPS,
      busy: Boolean(pending), actions }} />
    <div className="section-label live-tape-heading">LIVE TAPE <span>{tape.steps.length}/{LIVE_MAX_STEPS} steps</span></div>
    {tape.steps.length ? <ol className="live-steps">{tape.steps.map((s, i) => {
      const number = i + 1, current = s.id === track.cursor;
      const marker = current ? (session && track.at ? "AT" : "CURRENT") : movingId === s.id ? "MOVING" : tripId === s.id ? "TRIP" : "";
      return <li key={s.id} className={`live-step${current ? " current" : ""}${movingId === s.id ? " moving" : ""}${tripId === s.id ? " tripped" : ""}`}
        aria-current={current ? "step" : undefined}>
        <div className="live-step-row">
          <button className="live-step-select" disabled={session ? !ready : tapeLocked}
            aria-label={`Select step ${number}: ${s.name}`} title="Select as the current step (no motion)"
            onClick={() => actions.selectStep(s.id)}>
            <span className="live-step-index">{String(number).padStart(2, "0")}</span>
            <span className="live-step-text"><span>{s.name || "Untitled"}</span>
              <small>{isMove(s) ? `MOVE ${deltaText(s.delta_m)}` : `POSE · ${s.mode === "line" ? "LINE" : "JOINT"}`} · {percent(s.speed)}% · {s.force_n} N{s.dwell_s ? ` · ${s.dwell_s} s` : ""}{s.stiff ? " · STIFF" : ""}{s.baseline ? (baselineCurrent(s.baseline, identity) ? " · REC" : " · REC (stale)") : ""}{issues[s.id] ? " · NOT RECORDED" : ""}</small></span>
          </button>
          {marker && <span className={`live-marker ${marker.toLowerCase()}`}>{marker}</span>}
          <div className="live-step-actions">
            {session && <button className="pose-action live-step-move" aria-label={`${isMove(s) ? "Run" : "Go to"} step ${number}: ${s.name}`}
              title={isMove(s) ? "Run this move now from where the arm is · no collision checking" : "Go to this pose now · no collision checking"}
              disabled={!ready} onClick={() => actions.gotoStep(s.id)}>▶ Go</button>}
            <button className="pose-action subtle" aria-label={`Move step ${number} up`} disabled={tapeLocked || i === 0}
              onClick={() => edit(t => moveLiveStep(t, s.id, -1))}>↑</button>
            <button className="pose-action subtle" aria-label={`Move step ${number} down`} disabled={tapeLocked || i === tape.steps.length - 1}
              onClick={() => edit(t => moveLiveStep(t, s.id, 1))}>↓</button>
            <button className="pose-action subtle" aria-label={`Delete step ${number}`} disabled={tapeLocked}
              onClick={() => actions.deleteStep(s.id)}>×</button>
          </div>
        </div>
        <StepSettings {...{ step: s, number, tool: doc.tool, locked: tapeLocked, edit, actions, identity, issue: issues[s.id] }} />
      </li>;
    })}</ol> : <div className="sequence-drop-empty">No steps yet. {session ? "Jog, nudge or use gravity mode, then Record pose, or add poses and moves above." : "Add poses and moves above, or position the supported arm by hand with motors off and Record pose."}</div>}
    <div className="live-tape-settings">
      <label className="live-field">New step speed · %
        <NumberInput aria-label="Live default speed percent" min="5" max="100" step="5" disabled={tapeLocked} value={percent(tape.speed)}
          onChange={e => { const n = Number(e.target.value); if (e.target.value !== "" && n >= 5 && n <= 100) edit(t => ({ ...t, speed: n / 100 })); }} /></label>
      <label className="live-field">Trip back-off · mm
        <NumberInput aria-label="Live back-off millimetres" min={LIVE_BACKOFF_MM.min} max={LIVE_BACKOFF_MM.max} step="1" disabled={tapeLocked}
          value={tape.backoff_mm} onChange={e => { const n = Number(e.target.value);
            if (e.target.value !== "" && n >= LIVE_BACKOFF_MM.min && n <= LIVE_BACKOFF_MM.max) edit(t => ({ ...t, backoff_mm: n })); }} /></label>
      <button disabled={tapeLocked || !tape.steps.length} onClick={actions.copyToSequence}
        title="Append the tape to the Sequence tab: poses as Go-to-pose steps, moves as Move steps (collision-checked when planned)">Copy to Sequence</button>
    </div>
    {!session && <>
      <button className="primary full" disabled={Boolean(startProblem) || Boolean(pending)} onClick={actions.start}>
        {pending ? `${pending}…` : "● Start live session"}<span>↗</span></button>
      {startProblem && <p className="live-problem">{startProblem}</p>}
    </>}
    <div className="planning-note"><Help label="Live safety">
      Live moves have no collision checking: no scene boxes, self-collision or route planning. Joint limits, tracking,
      watchdog, lease and temperature checks stay on. Live sessions need Wingman with gravity support: each move is
      force-guarded (gravity + friction model, or the step’s recorded pass). A trip unloads at the measured pose, backs
      off about {tape.backoff_mm} mm along the executed path and holds until you choose Retry, Back or Acknowledge; the
      trip banner says when the back-off was skipped, failed or interrupted. Clicking a step selects it; ▶ Go runs it now
      (a pose: go there; a move: from where the arm is). Back and Retry reach a move's start through the nearest pose
      before it, or retrace the last movement.
      Esc halts; the floating Stop keeps its supported hold.</Help></div>
    {session && <RobotStopControls {...{ hardware, setHardware, message, resumeTeaching }} />}
  </div>;
}
