import React from "react";
import { toolContextLabel } from "../toolScene.js";
import { MAX_SPEED, speedPercent } from "../document.js";
import { degrees, download } from "../utils.js";
import Help from "../Help.jsx";
import SequenceEditor from "./SequenceEditor.jsx";
import { sequenceStartContext, sequenceProblem } from "../sequence.js";
import RobotStopControls from "../RobotStopControls.jsx";

export default function SequencePanel({
  doc, q, edit, locked, online, ready, busy, plan, currentStep, preview, demo, buildPlan,
  hardware, setHardware, active, recording, startMatches, startSource, executePlan, message, resumeTeaching,
}) {
  return (
    <>
      <p><strong>Starting tool: {toolContextLabel(sequenceStartContext(doc))}</strong><br />Uses the first move’s selected tool. Starting position comes from the editor or live robot.</p>
      <SequenceEditor {...{ doc, q, edit, locked, plan, currentStep, preview, demo, message }} />
      {sequenceProblem(doc.steps, doc.tool) && <p className="error-text">{sequenceProblem(doc.steps, doc.tool)}</p>}
      <div className="sequence-options">
        <div className="section-label">
          MOTION SPEED <b>{speedPercent(doc.speed).toFixed(2).replace(/\.?0+$/, "")}%</b>
        </div>
        <input
          title={`${degrees(0.25 * doc.speed).toFixed(1)}°/s arm${doc.tool === "gripper" ? ` · ${(10 * Math.min(doc.speed, 1) * Math.max(1, doc.speed / 10)).toFixed(1)} mm/s gripper` : ""} · continuous jerk`}
          aria-label="Motion speed"
          type="range"
          min=".05"
          max={MAX_SPEED}
          step=".05"
          value={doc.speed}
          disabled={locked}
          onChange={(e) =>
            edit((d) => ({ ...d, speed: Number(e.target.value) }))
          }
        />

        <label className="section-label">
          MOTION RAMPS
          <select aria-label="Motion ramps" value={doc.ramp} disabled={locked}
            onChange={(e) => edit((d) => ({ ...d, ramp: Number(e.target.value) }))}>
            <option value="1">Standard</option>
            <option value="0.5">Gentle</option>
            <option value="0.25">Extra gentle</option>
            {![1, 0.5, 0.25].includes(doc.ramp) && <option value={doc.ramp}>Custom ({Math.round(doc.ramp * 100)}%)</option>}
          </select>
        </label>

        <label className="section-label">
          BETWEEN POSES
          <select aria-label="Motion between poses" value={doc.blend ? "blend" : "stop"} disabled={locked}
            title="Flow through: consecutive Go-to-pose moves pass through their shared pose without stopping where every moving joint keeps its direction. Same durations and limits; stops remain at waits, tool transfers, gripper, Delta XYZ and force steps. Blended curves are collision-checked."
            onChange={(e) => edit((d) => ({ ...d, blend: e.target.value === "blend" }))}>
            <option value="stop">Stop at each pose</option>
            <option value="blend">Flow through poses</option>
          </select>
        </label>

        <label className="section-label">
          WRIST IN FREE SPACE
          <select aria-label="Wrist stiffness in free space" value={doc.soft_wrist ? "soft" : "stiff"} disabled={locked}
            title="Soft: during runs of Go-to-pose moves J4-J6 blend to the hardware profile's softer free-space gains (0.3 s each way), absorbing drive ripple like the MakerMods arms. Delta XYZ, force, tool transfer, gripper and wait steps and every hold stay stiff."
            onChange={(e) => edit((d) => ({ ...d, soft_wrist: e.target.value === "soft" }))}>
            <option value="stiff">Stiff everywhere</option>
            <option value="soft">Soft between poses</option>
          </select>
        </label>
      </div>
      <button
        className="primary full"
        disabled={locked || !doc.steps.length || !online || !ready || Boolean(sequenceProblem(doc.steps, doc.tool))}
        onClick={buildPlan}
      >
        {busy ? "Planning…" : "◇ Plan sequence"}
        <span>↗</span>
      </button>
      {!recording && <div className="planning-note">
        <Help label="Playback safety">
          {hardware.gravity?.ready
            ? "Playback uses gravity support. Stop or heartbeat loss holds position; faults retain support attempts and report unverified support. Position errors are reported without pausing."
            : "Stop or loss of contact disables torque. Support the arm if it may fall."}
        </Help>
      </div>}
      {plan && !active && hardware.actual && (
        <div className="planning-note">
          <p>{plan.simulation_only
            ? "Simulation only · replan from live pose."
            : startMatches
            ? "Start pose matches."
            : "Start pose changed · replan."}</p>
          {(plan.simulation_only || !startMatches) && <button disabled={locked || startSource !== "live"} onClick={() =>
            buildPlan()}>
            Replan from live pose
          </button>}
        </div>
      )}
      <button
        className="primary full"
        disabled={
          !plan ||
          plan.simulation_only ||
          !startMatches ||
          locked ||
          !online ||
          !hardware.allowed ||
          !hardware.calibrated ||
          hardware.phase !== "ready"
        }
        title="Double-click to execute on Rebot"
        onDoubleClick={executePlan}
      >
        Physically Execute ↗
      </button>
      <RobotStopControls {...{ hardware, setHardware, message, resumeTeaching, recording }} />
      {plan && (
        <>
          <Help label="Plan checks">{plan.validation}</Help>
          {plan.cartesian && <Help label="Path accuracy">
            Straight-path checks: ≤ {(plan.cartesian.position_tolerance_m * 1000).toFixed(1)} mm position / {degrees(plan.cartesian.angular_tolerance_rad).toFixed(2)}° orientation.
            {" "}Model checks; physical accuracy depends on calibration and tracking.
          </Help>}
          <button
            className="full"
            onClick={() =>
              download("rebot-trajectory.json", {
                ...plan,
                model: "B601-RS",
                units: "joint radians / finger meters / seconds",
              })
            }
          >
            Export trajectory
          </button>
        </>
      )}
      <button
        className="text-button clear"
        disabled={locked || !doc.steps.length}
        onClick={() => edit((d) => ({ ...d, steps: [] }))}
      >
        Clear sequence
      </button>
    </>
  );
}
