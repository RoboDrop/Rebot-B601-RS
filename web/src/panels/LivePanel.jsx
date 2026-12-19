import React from "react";
import { liveBackoffOutcome, liveBackoffFact, liveStatusText, NUDGE_STEPS_MM, queueSummary } from "../live.js";
import { FramePicker } from "./StepFields.jsx";
import { Numeric } from "../NumberInput.jsx";

export default function LivePanel({ live, hardware, edit }) {
  const { actions, tape, queues, commandProblem, owned, pending, controller } = live;
  const { mode, trip, guard, guide_pending, guide_remaining_s } = hardware.live;
  const guiding = ["guide", "guide_transition"].includes(mode) || guide_pending === "on";
  const holding = ["hold", "halted"].includes(mode) && !guiding && hardware.phase === "holding";
  const set = patch => edit(d => ({ ...d, live: { ...d.live, ...patch } }));
  const cursor = tape.steps.findIndex(s => s.id === live.track.cursor);
  const problem = tape.steps.slice(cursor + 1).find(s => s.blocked)?.blocked;
  if (!owned || hardware.phase === "support_hold") return null;
  return <section className="live-panel panel" aria-label="Live session">
    <div className="mode-row">
      <strong title={liveStatusText(hardware)}>Live · {mode}{guiding && Number.isFinite(guide_remaining_s) && " · " + Math.ceil(guide_remaining_s) + " s"}</strong>
      <div className="mode-switch">
        <button aria-pressed={holding} title="Pause and hold in this session · Esc"
          onClick={actions.halt}>Pause</button>
        <button aria-pressed={guiding} title={guiding ? "Hand guidance active" : commandProblem || "Hand guide · G"}
          disabled={!!pending || (!guiding && (!holding || !!commandProblem))}
          onClick={() => { if (!guiding) actions.guide(); }}>Gravity</button>
      </div>
    </div>
    {trip && <div className="live-trip" role="alert">
      <strong>Contact · {trip.reason}</strong> · Back-off {liveBackoffFact(liveBackoffOutcome(trip))}
      {trip.backoff_done && <button onClick={actions.acknowledge}>Acknowledge</button>}
    </div>}
    {!guiding && <>
      <div className="transport">
        {live.track.cursor != null && <button title="Reset cursor without moving the arm" aria-label="Reset live cursor"
          onClick={() => actions.selectStep(null)}>↤</button>}
        {Object.entries({back:"Back", retry:"Retry", next:"Next", run:"Run to end"}).map(([key, label]) =>
          <button key={key} className={key === "next" ? "accent" : ""} disabled={!!commandProblem || !queues[key]}
            title={commandProblem || (queues[key] ? queueSummary(queues[key], tape) : problem || "No target")}
            onClick={() => actions.transport(key)}>{label}</button>)}
      </div>
      <div className="mode-row">
        <FramePicker label="Nudge frame" frame={tape.frame ?? "tool"} set={frame => set({frame})} />
        <div className="mode-switch">{NUDGE_STEPS_MM.map(mm =>
          <button key={mm} aria-pressed={tape.nudge_mm === mm} onClick={() => set({nudge_mm:mm})}>{mm} mm</button>)}</div>
      </div>
      <div className="live-nudge-grid">{["x", "y", "z"].map(axis => <div className="live-nudge-axis" key={axis}>
        <button aria-label={"Nudge minus " + axis} title={commandProblem} disabled={!!commandProblem} onClick={() => actions.nudge(axis,-1)}>−</button>
        <span>{axis.toUpperCase()}</span>
        <button aria-label={"Nudge plus " + axis} title={commandProblem} disabled={!!commandProblem} onClick={() => actions.nudge(axis,1)}>+</button>
      </div>)}</div>
    </>}
    {Number.isFinite(guard?.ratio) && <div className="guard-readout" title={guard.note || guard.baseline_note || "Estimated contact force and fraction of trip threshold"}>
      {guard.baseline} · {guard.force_n?.toFixed(1) ?? "—"} N
      <meter min="0" max="1" high=".8" aria-label="Contact" value={guard.ratio} />
      {guard.ratio > 99 ? ">9900" : Math.round(guard.ratio * 100)}%
    </div>}
    {controller?.connected && <label className="mode-row">USB jog · %
      <Numeric min={5} max={100} value={controller.speed * 100} set={v => controller.setSpeed(v/100)} />
    </label>}
    {controller?.note.bad && <div role="alert" className="error-text">{controller.note.text}</div>}
  </section>;
}
