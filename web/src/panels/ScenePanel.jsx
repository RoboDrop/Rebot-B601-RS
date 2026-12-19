import React, { useState } from "react";
import { Numeric } from "../NumberInput.jsx";
import { displayJointAngle, uid, withProjectDock } from "../document.js";
import { sequenceEntries } from "../sequence.js";
import { degrees } from "../utils.js";

function ToolHolder({ doc, edit, locked, hardware, transferTool, message }) {
  const [source, setSource] = useState("");
  const dock = doc.tool_scene?.dock;
  const usable = pose => pose.name.trim() && (!pose.tool_context || pose.tool_context.tool === "wingman") && pose.q[6] === 0;
  const poses = doc.poses.filter(usable);
  const steps = sequenceEntries(doc.steps).filter(({ step }) => step.kind === "move" && usable(step));
  const selected = poses.find(p => p.id === source) ?? steps.find(({ step }) => step.id === source)?.step;
  const angles = q => q.slice(0, 6).map((v, i) =>
    degrees(displayJointAngle(v, i, "wingman")).toFixed(3) + "°").join(" · ");
  function setHolder() {
    if (locked || !selected) return;
    try {
      edit(d => withProjectDock(d, selected));
      setSource("");
      message(`Holder · ${selected.name}`);
    } catch (e) { message(e.message, true); }
  }
  return <details className="holder-settings" open={!dock}>
    <summary>Tool holder{dock && ` · ${dock.name}`}</summary>
    <label>Holder location
      <select value={selected ? source : ""} disabled={locked} onChange={e => setSource(e.target.value)}>
        <option value="">Choose a saved pose or step…</option>
        {poses.length > 0 && <optgroup label="Pose library">{poses.map((p, i) =>
          <option key={p.id} value={p.id}>{i + 1} · {p.name}</option>)}</optgroup>}
        {steps.length > 0 && <optgroup label="Sequence">{steps.map(({ step, number }) =>
          <option key={step.id} value={step.id}>Step {number} · {step.name}</option>)}</optgroup>}
      </select>
    </label>
    {selected && <div title="J1–J6 relative to Home">
      {dock && <small>Current · {angles(dock.q)}</small>}
      <small>Selected · {angles(selected.q)}</small>
    </div>}
    <button className="accent"
      title={selected ? "Set the project holder from this coupling pose. Targets and carried loads stay unchanged." : "Choose a Wingman pose first"}
      disabled={locked || !selected} onClick={setHolder}>Set holder</button>
    {dock && <>
      <button title={angles(dock.q)} disabled={locked} onClick={() => edit(d => ({ ...d, q: [...d.tool_scene.dock.q] }))}>Load docking pose</button>
      {hardware?.phase === "disconnected" &&
        <button disabled={locked} title="Load the docking pose before the preview transfer" onClick={transferTool}>
          {doc.tool_scene.attachment === "attached" ? "Return tool in preview" : "Pick up tool in preview"}
        </button>}
    </>}
  </details>;
}

export default function ScenePanel(props) {
  const { doc, edit, locked } = props;
  function addBox() {
    edit(d => ({ ...d, obstacles: [...d.obstacles, {
      id: uid(), name: `Box ${d.obstacles.length + 1}`, enabled: true,
      center: [0.35, 0, 0.12], size: [0.12, 0.18, 0.24],
    }] }));
  }
  function updateBox(id, update) {
    edit(d => ({ ...d, obstacles: d.obstacles.map(box => box.id === id ? update(box) : box) }));
  }
  return <>
    {doc.tool === "wingman" && <ToolHolder {...props} />}
    <div className="section-label" title="Boxes are visual references only. Planning checks the arm against itself.">
      Visual references <span>{doc.obstacles.length}</span>
    </div>
    <button className="full" disabled={locked || doc.obstacles.length >= 20}
      title="Add a visual reference in millimeters" onClick={addBox}>＋ Add box</button>
    {doc.obstacles.map(box =>
      <div className="obstacle" key={box.id}>
        <div className="obstacle-header">
          <b>{box.name}</b>
          <button disabled={locked} aria-label={`${box.enabled ? "Hide" : "Show"} ${box.name}`}
            onClick={() => updateBox(box.id, b => ({ ...b, enabled: !b.enabled }))}>
            {box.enabled ? "Hide" : "Show"}
          </button>
          <button aria-label={`Remove ${box.name}`} disabled={locked}
            onClick={() => edit(d => ({ ...d, obstacles: d.obstacles.filter(b => b.id !== box.id) }))}>×</button>
        </div>
        {["center", "size"].map(key => <div key={key}>
          <small className="section-label">{key === "center" ? "Center" : "Size"} · mm</small>
          <div className="xyz">
            {box[key].map((value, i) => <label key={i}>{"XYZ"[i]}
              <Numeric aria-label={`${box.name} ${key} ${"XYZ"[i]}`}
                value={value * 1000} disabled={locked} min={key === "size" ? 5 : -3000} max={3000}
                set={mm => updateBox(box.id, b => ({ ...b, [key]: b[key].map((n, j) => i === j ? mm / 1000 : n) }))} />
            </label>)}
          </div>
        </div>)}
      </div>
    )}
  </>;
}
