import React, { useState } from "react";
import { MAX_SPEED, speedPercent, projectHome, uid, poseForTool } from "../document.js";
import { DEFAULT_PUSH_N, sequenceEntries, motionStep } from "../sequence.js";
import { DEFAULT_FORCE_N } from "../live.js";
import { poseDelta, posePosition } from "../coordinates.js";
import { poseToolChoice, poseToolContext, toolContextLabel } from "../toolScene.js";

import { Numeric } from "../NumberInput.jsx";

export function FramePicker({ frame, set, label }) {
  return <select aria-label={label} value={frame} onChange={e => set(e.target.value)}
    title="XYZ axes at the beginning of each move">
    <option value="tool">Tool axes</option><option value="base">Base axes</option>
  </select>;
}

export function ToolPicker({ doc, context, set, label, message, disabled }) {
  return <select aria-label={label} value={poseToolChoice(context)} disabled={disabled}
    title={doc.tool_scene ? toolContextLabel(context) : "Set a holder in Scene to use removable tools"}
    onChange={e => {
      try { set(poseToolContext(doc, context, e.target.value)); }
      catch (error) { message(error.message, true); }
    }}>
    <option value="none">Bare wrist</option>
    <option value="adapter">Adapter</option>
    <option value="pipette">Pipette</option>
  </select>;
}

export function poseChoices(doc, q) {
  const fits = p => !p.tool_context || p.tool_context.tool === doc.tool;
  return [{ id: "home", name: "Home", q: projectHome(doc) },
    ...doc.poses.filter(fits),
    ...sequenceEntries(doc.steps).filter(({step}) => step.kind === "move")
      .map(({step,number}) => ({...step, name: number + " · " + step.name})),
    { id: "view", name: "Current view", q }];
}

function BetweenPoses({ doc, q, frame, set }) {
  const points = poseChoices(doc, q);
  const [from, setFrom] = useState(""), [to, setTo] = useState("");
  const a = points.find(p => p.id === from), b = points.find(p => p.id === to);
  const picker = (label, value, change) => <select aria-label={label} value={value} onChange={e => change(e.target.value)}>
    <option value="">{label}…</option>
    {points.map(p => <option key={p.id} value={p.id}>{p.name}</option>)}
  </select>;
  return <details className="between-poses">
    <summary title="Use the difference in coupling positions. The move holds its starting orientation.">From two poses</summary>
    <div className="fields">
      {picker("From pose", from, setFrom)}
      {picker("To pose", to, setTo)}
    </div>
    <button disabled={!a || !b} onClick={() => set(poseDelta(a.q, b.q, doc.tool, frame))}
      title="Copy the translation in the selected frame. Later pose edits leave the move unchanged.">Calculate XYZ</button>
  </details>;
}

export function PlannedSpeed({ speed, set, fallback, label = "Motion speed percent", disabled }) {
  return <label>Speed · %
    <Numeric optional={fallback != null} aria-label={label} disabled={disabled} min={speedPercent(.05)} max={100}
      value={speed === undefined ? null : speedPercent(speed)}
      placeholder={fallback && Number(speedPercent(fallback).toFixed(3)) + " auto"}
      title={fallback ? "Clear to inherit the program speed" : "Planned motion speed"}
      set={n => set(n == null ? undefined : n * MAX_SPEED / 100)} />
  </label>;
}

function Stroke({ doc, q, step, change, result, number }) {
  const frame = step.frame ?? "base";
  const setDelta = delta_xyz => change({ delta_xyz });
  const push = step.kind === "force_xyz";
  const unit = step.dock_line ? "dock" : push ? (step.torque_nm != null ? "torque_nm" : "force_n") : "off";
  return <>
    <div className="fields">
      <FramePicker label="Move frame" frame={frame} set={frame => change({ frame })} />
      <select aria-label="Push mode" value={unit} onChange={e => {
        const mode = e.target.value;
        change({ kind: mode === "off" ? "delta_xyz" : "force_xyz",
          dock_line: mode === "dock" || undefined,
          name: ["Move", "Push", "Dock line"].includes(step.name)
            ? (mode === "off" ? "Move" : mode === "dock" ? "Dock line" : "Push") : step.name,
          torque_nm: mode === "torque_nm" ? 1 : undefined, force_n: mode === "force_n" ? DEFAULT_PUSH_N : undefined,
          slot_tilt_rad: mode === "dock" ? step.slot_tilt_rad : undefined,
          seat_push_m: mode === "dock" ? step.seat_push_m : undefined,
          peak_effort: mode === "dock" ? step.peak_effort : undefined,
          seat_overtravel_m: mode === "dock" ? step.seat_overtravel_m : undefined,
          seat_force_n: mode === "dock" ? step.seat_force_n : undefined });
      }}>
        <option value="off">Move only</option>
        <option value="force_n">Push · N</option>
        <option value="torque_nm">Push · N·m</option>
        {doc.tool === "wingman" && <option value="dock">Dock line</option>}
      </select>
    </div>
    <div className="fields three">
      {step.delta_xyz.map((v, i) => <label key={i}>{"XYZ"[i]} · mm
        <Numeric aria-label={`Step ${number} delta ${"XYZ"[i]} millimeters`} value={v * 1000} min={-1000} max={1000}
          set={n => setDelta(step.delta_xyz.map((d,j) => j === i ? n / 1000 : d))} />
      </label>)}
    </div>
    <BetweenPoses {...{doc, q, frame}} set={setDelta} />
    {step.dock_line && <div className="fields">
      <label title="Set on the W2–W3 line. Tilt held through this transfer's seat, slot and outer line, about the in-plane axis across the slot. Positive moves the holder-side face edge toward the tool.">
        Slot tilt · °
        <Numeric optional aria-label={`Step ${number} slot tilt degrees`} value={step.slot_tilt_rad == null ? null : step.slot_tilt_rad * 180 / Math.PI}
          placeholder="0" set={n => change({ slot_tilt_rad: n == null || n === 0 ? undefined : n * Math.PI / 180 })} />
      </label>
      <label title="Set on the W2–W3 line. Seat this transfer this far past W2 into the face (tool +Z). Include it in the line's Z.">
        Seat push · mm
        <Numeric optional min={0} aria-label={`Step ${number} seat push millimeters`} value={step.seat_push_m == null ? null : step.seat_push_m * 1000}
          placeholder="0" set={n => change({ seat_push_m: n == null || n === 0 ? undefined : n / 1000 })} />
      </label>
      <label title="Return W3–W2 line only. At W2, push along the slot with this force for 3 seconds at up to peak motor torque, wherever the tool is, then check arrival. Replaces Overtravel and Effort. At most 100 N, the changer's lever rating.">
        Push force · N
        <Numeric optional min={1} max={100} aria-label={`Step ${number} push force newtons`} value={step.seat_force_n ?? null}
          placeholder="off" set={n => change({ seat_force_n: n || undefined, ...(n ? { seat_overtravel_m: undefined, peak_effort: undefined } : {}) })} />
      </label>
      <label title="Return W3–W2 line only. Push as if the target continued this far past W2 along the slot, ramped in over the same distance. The path and arrival check stay at W2.">
        Overtravel · mm
        <Numeric optional min={0} aria-label={`Step ${number} overtravel millimeters`} value={step.seat_overtravel_m == null ? null : step.seat_overtravel_m * 1000}
          placeholder="0" set={n => change({ seat_overtravel_m: n == null || n === 0 ? undefined : n / 1000 })} />
      </label>
      <label title="Rated: continuous motor torque. Peak: transient motor torque (36 N·m J1–J3, 14 N·m J4–J6) for this line, bounded by its stall and arrival timeouts and the 100 N changer limit.">
        Effort
        <select aria-label={`Step ${number} dock effort`} value={step.peak_effort ? "peak" : "rated"}
          onChange={e => change({ peak_effort: e.target.value === "peak" || undefined })}>
          <option value="rated">Rated</option>
          <option value="peak">Peak</option>
        </select>
      </label>
    </div>}
    {step.dock_line && <output tabIndex={0} title={result?.dock?.description ??
      "Plan a straight coupling move with automatic assist. Verify the slot, load and independent force protection before contact."}>
      {result?.dock?.guard ? "Guarded withdrawal" : result?.dock?.available_n != null
        ? "Available · " + result.dock.available_n.toFixed(1) + " N · " + result.dock.limiter : "Unverified"}
    </output>}
    {push && !step.dock_line && <div className="fields">
      <label title="Assist along the stroke. Torque selects the largest joint assist across the stroke.">
        {unit === "force_n" ? "Push · N" : "Peak assist · N·m"}
        <Numeric key={unit} aria-label={unit === "force_n" ? "Push force newtons" : "Peak assist torque"}
          value={step[unit]} min={Number.MIN_VALUE} set={n => change({ [unit]: n })} />
      </label>
      {result?.peak_assist_nm && <output title={"Before gravity · " + result.max_force_n.toFixed(1) + " N maximum · J" + result.limiting_joint + "\n" + result.peak_assist_nm.map((v,i) => "J" + (i + 1) + " · " + v.toFixed(2) + " N·m").join("\n")}>
        {result.force_n.toFixed(1)} N<br />
        {Math.max(...result.peak_assist_nm).toFixed(2)} N·m
      </output>}
    </div>}
  </>;
}

export default function StepFields({ doc, q, edit, step, number, change, result, locked, message }) {
  const opts = step.live ?? {};
  const setLive = patch => change({ live: { ...opts, ...patch } });
  const pose = step.kind === "move";
  return <fieldset className="step-fields" disabled={locked}>
    <input aria-label={`Step ${number} name`} value={step.name} maxLength={80} onChange={e => change({name:e.target.value})} />
    {step.kind === "tool_change" && <label>Carry after change
      <ToolPicker {...{doc, message}} context={step.tool_context} label="Tool after change" set={tool_context => change({ tool_context })} />
    </label>}
    {pose && <>
      <div className="fields">
        <select value="" aria-label="Replace pose" onChange={e => {
          const p = poseChoices(doc, q).find(p => p.id === e.target.value);
          if (p) change({ q: poseForTool(p.q, doc.tool), name: p.name.slice(0, 80) });
        }}>
          <option value="" disabled>Replace pose…</option>
          {poseChoices(doc, q).filter(p => p.id !== step.id).map(p => <option key={p.id} value={p.id}>{p.name}</option>)}
        </select>
        <button disabled={doc.poses.length >= 200} title="Copy the pose and inherited tool to the library"
          onClick={() => edit(d => ({...d, poses: [...d.poses, { id: uid(), name: step.name || "Pose",
            q: [...step.q], tool_context: structuredClone(step.tool_context) }] }))}>Save to library</button>
      </div>
      <output title="Coupling position in base axes">{posePosition(step.q, doc.tool).map((v,i) =>
        "XYZ"[i] + " " + (1000*v).toFixed(1)).join("  ")} mm</output>
    </>}
    {["delta_xyz", "force_xyz"].includes(step.kind) && <Stroke {...{doc, q, step, change, result, number}} />}
    {motionStep(step) && <div className="fields">
      <PlannedSpeed speed={step.speed} set={speed => change({speed})} fallback={doc.speed} label={`Step ${number} speed percent`} />
      <output title="Inherited from the preceding tool change or starting tool">{toolContextLabel(step.tool_context)}</output>
    </div>}
    {doc.tool === "wingman" && (pose || step.kind === "delta_xyz") && <details>
      <summary title="Live playback uses jog timing and measured contact thresholds">Live settings</summary>
      <div className="fields">
        {pose && <label>Path<select value={opts.mode ?? "joint"} onChange={e => setLive({mode:e.target.value})}>
          <option value="joint">Joint</option><option value="line">Line</option>
        </select></label>}
        <label>Speed · %<Numeric min={5} max={100} optional placeholder={Math.round(doc.live.speed * 100) + " auto"}
          value={opts.speed && opts.speed * 100} set={n => setLive({speed:n && n / 100})} /></label>
        <label title="Measured contact trip setting, independent of planned push">Trip · N
          <Numeric min={Number.MIN_VALUE} value={opts.force_n ?? DEFAULT_FORCE_N} set={force_n => setLive({force_n})} /></label>
        {opts.baseline && <button onClick={() => setLive({baseline:null})}>Clear recording</button>}
      </div>
    </details>}
    {step.kind === "wait" && <label>Pause · seconds<Numeric min={Number.MIN_VALUE} max={30} value={step.seconds} set={seconds => change({seconds})} /></label>}
    {step.kind === "loop" && <label>Runs<Numeric integer min={2} max={20} value={step.count} set={count => change({count})} /></label>}
    {step.kind === "gripper" && <label>Finger · mm<Numeric min={0} max={50} value={step.opening*1000} set={n => change({opening:n/1000})} /></label>}
  </fieldset>;
}
