import React from "react";
import { MAX_SPEED, speedPercent, uid, displayJointAngle } from "../document.js";
import { api, degrees, download } from "../utils.js";
import LinearXYFields from "../LinearXYFields.jsx";
import RobotStopControls from "../RobotStopControls.jsx";

export default function SequencePanel({
  doc, q, edit, locked, online, ready, busy, plan, currentStep, preview, addLinearXY, demo, reorder, buildPlan,
  hardware, setHardware, active, recording, startMatches, startSource, executePlan, message, resumeTeaching,
}) {
  return (
    <>
      <div className="section-label">
        SEQUENCE BUILDER <span>{doc.steps.length}/60</span>
      </div>
      <div className="add-actions">
        <button className="linear-xy-add" disabled={locked || doc.steps.length >= 60}
          onClick={() => addLinearXY()}>＋ Linear XY</button>
        <button
          disabled={locked || doc.steps.length >= 60}
          onClick={() =>
            edit((d) => ({
              ...d,
              steps: [
                ...d.steps,
                { id: uid(), kind: "wait", name: "Wait", seconds: 1 },
              ],
            }))
          }
        >
          ＋ Wait
        </button>
        {doc.tool === "gripper" && <button
          disabled={locked || doc.steps.length >= 60}
          onClick={() =>
            edit((d) => ({
              ...d,
              steps: [
                ...d.steps,
                {
                  id: uid(),
                  kind: "gripper",
                  name: "Gripper",
                  opening: q[6],
                },
              ],
            }))
          }
        >
          ＋ Gripper
        </button>}
      </div>
      <button className="text-button linear-xy-example" disabled={locked || doc.steps.length > 58}
        onClick={() => addLinearXY(true)}>＋ Add XY out-and-back example</button>
      {doc.tool === "wingman" && doc.steps.some(s => s.kind === "gripper") &&
        <p className="error-text">Gripper actions require J7. Remove those steps before planning with Wingman.</p>}
      {!doc.steps.length ? (
        <div className="empty-sequence" title="Add a saved pose with ＋ to start building your sequence.">
          <span>⌁</span>
          <h3>No steps yet</h3>
          <button disabled={locked} onClick={demo}>
            Load example sequence ↗
          </button>
        </div>
      ) : (
        <div className="steps">
          {doc.steps.map((s, i) => (
            <div
              className={
                "step " +
                (currentStep === i && preview ? "highlight" : "")
              }
              key={s.id}
            >
              <div className="step-header">
                <span className="step-index">
                  {String(i + 1).padStart(2, "0")}
                </span>
                <div>
                  <input
                    aria-label={`Step ${i + 1} name`}
                    value={s.name}
                    maxLength="80"
                    disabled={locked}
                    onChange={(e) =>
                      edit((d) => ({
                        ...d,
                        steps: d.steps.map((x) =>
                          x.id === s.id
                            ? { ...x, name: e.target.value }
                            : x,
                        ),
                      }))
                    }
                  />
                  <small>
                    {s.kind === "move"
                      ? "JOINT MOVE"
                      : s.kind === "linear_xy"
                        ? "LINEAR XY · FIXED HEIGHT & ORIENTATION"
                        : s.kind === "wait"
                        ? "DWELL"
                        : "GRIPPER"}
                  </small>
                </div>
                <button
                  className="icon subtle"
                  title="Remove step"
                  aria-label={`Remove step ${i + 1}`}
                  disabled={locked}
                  onClick={() =>
                    edit((d) => ({
                      ...d,
                      steps: d.steps.filter((x) => x.id !== s.id),
                    }))
                  }
                >
                  ×
                </button>
              </div>
              {["move", "linear_xy"].includes(s.kind) && <div className="step-timing">
                <label>
                  <input type="checkbox" aria-label={`Step ${i + 1} custom speed`}
                    checked={s.speed !== undefined} disabled={locked}
                    onChange={e => edit(d => ({ ...d, steps: d.steps.map(x => {
                      if (x.id !== s.id) return x;
                      const { speed, ...inherited } = x;
                      return e.target.checked ? { ...x, speed: d.speed } : inherited;
                    }) }))} /> Step speed
                </label>
                {s.speed === undefined ? <small>Use global</small> : <label>
                  <input type="number" aria-label={`Step ${i + 1} speed percent`}
                    min={speedPercent(0.05)} max="100" step="0.1" disabled={locked}
                    value={Number(speedPercent(s.speed).toFixed(3))}
                    onChange={e => {
                      const speed = Number(e.target.value) * MAX_SPEED / 100;
                      if (!Number.isFinite(speed) || speed < 0.05 || speed > MAX_SPEED) return;
                      edit(d => ({ ...d, steps: d.steps.map(x => x.id === s.id ? { ...x, speed } : x) }));
                    }} /> %
                </label>}
              </div>}
              <div className="step-detail">
                {s.kind === "linear_xy" ? (
                  <LinearXYFields step={s} index={i} disabled={locked}
                    onChange={delta_xy => edit(d => ({ ...d, steps: d.steps.map(x =>
                      x.id === s.id ? { ...x, delta_xy } : x) }))} />
                ) : s.kind === "move" ? (
                  <span>
                    {s.q
                      .slice(0, 3)
                      .map((n, joint) => `${degrees(displayJointAngle(n, joint, doc.tool)).toFixed(0)}°`)
                      .join(" / ")}
                  </span>
                ) : (
                  <label>
                    {s.kind === "wait" ? "Duration" : "Finger travel"}{" "}
                    <input
                      aria-label={`Step ${i + 1} ${s.kind === "wait" ? "seconds" : "millimeters"}`}
                      type="number"
                      min={s.kind === "wait" ? 0.05 : 0}
                      max={s.kind === "wait" ? 30 : 50}
                      step={s.kind === "wait" ? 0.1 : 0.5}
                      disabled={locked}
                      value={
                        s.kind === "wait"
                          ? s.seconds
                          : s.opening * 1000
                      }
                      onChange={(e) => {
                        const n = Number(e.target.value);
                        if (
                          n < (s.kind === "wait" ? 0.05 : 0) ||
                          n > (s.kind === "wait" ? 30 : 50)
                        )
                          return;
                        edit((d) => ({
                          ...d,
                          steps: d.steps.map((x) =>
                            x.id === s.id
                              ? {
                                  ...x,
                                  ...(s.kind === "wait"
                                    ? { seconds: n }
                                    : { opening: n / 1000 }),
                                }
                              : x,
                          ),
                        }));
                      }}
                    />{" "}
                    {s.kind === "wait" ? "s" : "mm"}
                  </label>
                )}
                <div>
                  <button
                    aria-label={`Move step ${i + 1} up`}
                    disabled={locked || i === 0}
                    onClick={() => reorder(i, -1)}
                  >
                    ↑
                  </button>
                  <button
                    aria-label={`Move step ${i + 1} down`}
                    disabled={locked || i === doc.steps.length - 1}
                    onClick={() => reorder(i, 1)}
                  >
                    ↓
                  </button>
                </div>
              </div>
            </div>
          ))}
        </div>
      )}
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
      </div>
      <button
        className="primary full"
        disabled={locked || !doc.steps.length || !online || !ready}
        onClick={buildPlan}
      >
        {busy ? "Planning…" : "◇ Plan sequence"}
        <span>↗</span>
      </button>
      {!recording && <div className="planning-note">
        <p title="Plan from the captured pose, preview it, then execute. The arm holds its final pose until stopped.">
          {hardware.gravity?.ready
            ? "Playback follows the planned timing with gravity support. Position errors are reported without pausing the sequence. Stop or heartbeat loss holds position; hardware and collision faults still disable torque."
            : "Stop or loss of contact disables torque; support the arm if it may fall."}
        </p>
      </div>}
      {plan && !active && hardware.actual && (
        <div className="planning-note">
          <p>{plan.simulation_only
            ? "Simulation-only plan. Apply recorded limits and plan from the live robot before executing."
            : startMatches
            ? "Robot position matches this plan’s start."
            : "Robot position differs from this plan’s start. Replan from the live robot before executing."}</p>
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
          <p className="validation">✓ {plan.validation}</p>
          {plan.cartesian && <p className="validation cartesian-validation">
            Straight-path checks: ≤ {(plan.cartesian.position_tolerance_m * 1000).toFixed(1)} mm position / {degrees(plan.cartesian.angular_tolerance_rad).toFixed(2)}° orientation.
            {" "}Model checks; physical accuracy depends on calibration and tracking.
          </p>}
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
