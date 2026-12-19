import React from "react";
import { sequenceStartContext, sequenceProblem, sequenceSize, MAX_SEQUENCE_STEPS } from "../sequence.js";
import { download } from "../utils.js";
import { legacySteps } from "../live.js";
import { Numeric } from "../NumberInput.jsx";
import SequenceEditor from "./SequenceEditor.jsx";
import { ToolPicker, PlannedSpeed } from "./StepFields.jsx";

function Options({ doc, edit, locked, message, plan }) {
  const set = patch => edit(d => ({...d, ...patch}));
  const setLive = patch => edit(d => ({...d, live: {...d.live, ...patch}}));
  function importTake() {
    const rows = legacySteps(doc.live);
    if (sequenceSize(doc.steps) + rows.length > MAX_SEQUENCE_STEPS) {
      message("Insufficient space. Export the program and clear it first.", true);
      return;
    }
    set({steps:[...doc.steps, ...rows], live:{...doc.live, steps:[]}});
  }
  return <details className="program-options">
    <summary>Program settings</summary>
    <fieldset className="fields" disabled={locked}>
      <label>Ramps<select value={doc.ramp} onChange={e => set({ramp:Number(e.target.value)})}>
        <option value="1">Standard</option>
        <option value="0.5">Gentle</option><option value="0.25">Extra gentle</option>
        {![1,.5,.25].includes(doc.ramp) && <option value={doc.ramp}>Custom</option>}
      </select></label>
      <label>Between poses<select value={doc.blend ? "flow" : "stop"} onChange={e => set({blend:e.target.value === "flow"})}>
        <option value="stop">Stop</option><option value="flow">Flow through</option>
      </select></label>
      {doc.tool === "wingman" && <>
        <label>Live speed · %<Numeric min={5} max={100} value={doc.live.speed * 100} set={n => setLive({speed:n/100})} /></label>
        <label>Back-off · mm<Numeric min={1} max={20} value={doc.live.backoff_mm} set={backoff_mm => setLive({backoff_mm})} /></label>
      </>}
      {doc.live.steps.length > 0 && <button onClick={importTake}>Append old Live take ({doc.live.steps.length})</button>}
      {doc.steps.length > 0 && <button title="Undo restores all steps" onClick={() => set({steps:[],start_tool:null})}>Clear sequence</button>}
      {plan && <button onClick={() => download("rebot-trajectory.json", {...plan, model:"B601-RS", units:"joint radians / finger meters / seconds"})}>Export trajectory</button>}
    </fieldset>
  </details>;
}

export default function SequencePanel({
  doc, q, edit, locked, programLocked, online, busy, plan, currentStep, preview, demo, buildPlan,
  hardware, active, startMatches, executePlan, message, live,
}) {
  const session = Boolean(hardware.live && live?.owned && hardware.phase !== "support_hold");
  const problem = sequenceProblem(doc.steps, doc.tool);
  const configured = hardware.configured && hardware.phase !== "disconnected";
  const showLive = doc.tool === "wingman" && configured && !active;
  const canExecute = plan && !plan.simulation_only && startMatches && hardware.phase === "ready" &&
    hardware.allowed && hardware.calibrated && online;
  const set = patch => edit(d => ({ ...d, ...patch }));
  return <>
    {configured && (showLive || session || hardware.teaching || !active) && <div className="live-actions">
      <button className="accent" title={live.captureProblem || "Record in library and sequence · M"}
        disabled={programLocked || !!live.captureProblem} onClick={live.actions.mark}>Record pose</button>
      {showLive && <>
        <button title={live.startProblem || "Enable motors and hold position · no collision checks"}
          disabled={!!live.startProblem || !!live.pending} onClick={live.actions.start}>Start Live</button>
        <button title={live.startProblem || "Enable motors and enter hand guidance"}
          disabled={!!live.startProblem || !!live.pending} onClick={live.actions.gravity}>Gravity</button>
      </>}
    </div>}
    <SequenceEditor {...{doc, q, edit, plan, currentStep, preview, demo, message, live, session}} locked={programLocked} />
    <div className="program-footer">
      <Options {...{doc, edit, message, plan}} locked={programLocked} />
      <div className="fields">
        {doc.tool === "wingman" && <label>Starting tool
          <ToolPicker {...{doc, message}} label="Starting tool" context={sequenceStartContext(doc)}
            disabled={programLocked} set={start_tool => set({start_tool})} />
        </label>}
        <PlannedSpeed speed={doc.speed} set={speed => set({speed})} disabled={programLocked} />
      </div>
      {!active && <div className="plan-actions">
        <button className="primary" disabled={locked || !online || !doc.steps.length}
          title={problem || (!online ? "Planner offline" : !doc.steps.length ? "Add a step first" : "Plan and check self-collisions")}
          onClick={buildPlan}>{busy ? "Working…" : plan && !startMatches && configured ? "Replan from robot" : "Plan sequence"}</button>
        {canExecute && <button className="execute" disabled={locked} title="Double-click to execute on the robot"
          onDoubleClick={executePlan}>Execute ×2</button>}
      </div>}
    </div>
  </>;
}
