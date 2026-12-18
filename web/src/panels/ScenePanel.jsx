import Help from "../Help.jsx";
import React, { useState } from "react";
import { displayJointAngle, uid, withProjectDock } from "../document.js";
import { sequenceEntries } from "../sequence.js";
import { degrees } from "../utils.js";

function ToolHolder({ doc, edit, locked, hardware, transferTool, message }) {
  const [source, setSource] = useState('');
  const dock = doc.tool_scene?.dock;
  const usable = p => p.name.trim() && (!p.tool_context || p.tool_context.tool === 'wingman') && p.q[6] === 0;
  const poses = doc.poses.filter(usable);
  const steps = sequenceEntries(doc.steps).filter(({ step }) => step.kind === 'move' && usable(step));
  const selected = poses.find(p => p.id === source) ?? steps.find(({ step }) => step.id === source)?.step;
  const angles = q => q.slice(0, 6).map((v, i) =>
    degrees(displayJointAngle(v, i, 'wingman')).toFixed(3) + '°').join(' · ');
  function setHolder() {
    if (locked || !selected) return;
    try {
      edit(d => withProjectDock(d, selected));
      setSource('');
      message(`Holder set from “${selected.name}” throughout this project. Replan to check the new location.`);
    } catch (e) { message(e.message, true); }
  }
  return <details className="holder-settings">
    <summary>Tool holder{dock && ` · ${dock.name}`}</summary>
    {dock && <p>Current J1–J6 from Home<small>{angles(dock.q)}</small></p>}
    <label>Holder location
      <select value={selected ? source : ''} disabled={locked} onChange={e => setSource(e.target.value)}>
        <option value="">Choose a saved pose or step…</option>
        {poses.length > 0 && <optgroup label="Pose library">{poses.map((p, i) =>
          <option key={p.id} value={p.id}>{i + 1} · {p.name}</option>)}</optgroup>}
        {steps.length > 0 && <optgroup label="Sequence">{steps.map(({ step, number }) =>
          <option key={step.id} value={step.id}>Step {number} · {step.name}</option>)}</optgroup>}
      </select>
    </label>
    {selected && <p>Selected J1–J6 from Home<small>{angles(selected.q)}</small></p>}
    <p className="muted">Use the taught coupling pose. This updates the holder in the scene, saved poses, sequence and Home. Joint targets and carried tools stay unchanged.</p>
    <button className="accent" disabled={locked || !selected} onClick={setHolder}>Set holder</button>
    {dock && <>
      <button disabled={locked} onClick={() => edit(d => ({ ...d, q: [...d.tool_scene.dock.q] }))}>Load docking pose</button>
      <button disabled={locked || hardware?.phase !== 'disconnected'} onClick={transferTool}>
        {doc.tool_scene.attachment === 'attached' ? 'Return tool in preview' : 'Pick up tool in preview'}
      </button>
      <Help label="Preview transfer">Requires the docking pose and a disconnected simulation session. This only changes the preview. Pose and sequence tool selections define planned transfers.</Help>
    </>}
  </details>;
}

export default function ScenePanel({
  doc, edit, locked, hardware, transferTool, message,
}) {
  return (
    <>
      <div className="section-label">WORKCELL OBSTACLES</div>
      <h2 title="Add boxes for equipment or keep-out areas. Dimensions and positions are in millimeters.">Obstacles <span className="help-icon">ⓘ</span></h2>
      <button
        className="full"
        disabled={locked || doc.obstacles.length >= 20}
        onClick={() =>
          edit((d) => ({
            ...d,
            obstacles: [
              ...d.obstacles,
              {
                id: uid(),
                name: `Box ${d.obstacles.length + 1}`,
                enabled: true,
                center: [0.35, 0, 0.12],
                size: [0.12, 0.18, 0.24],
              },
            ],
          }))
        }
      >
        ＋ Add box
      </button>
      {doc.obstacles.map((b) => (
        <div className="obstacle" key={b.id}>
          <div className="obstacle-header">
            <label>
              <input
                aria-label={`Enable ${b.name}`}
                type="checkbox"
                checked={b.enabled}
                disabled={locked}
                onChange={(e) =>
                  edit((d) => ({
                    ...d,
                    obstacles: d.obstacles.map((x) =>
                      x.id === b.id
                        ? { ...x, enabled: e.target.checked }
                        : x,
                    ),
                  }))
                }
              />
              {b.name}
            </label>
            <button
              aria-label={`Remove ${b.name}`}
              disabled={locked}
              onClick={() =>
                edit((d) => ({
                  ...d,
                  obstacles: d.obstacles.filter((x) => x.id !== b.id),
                }))
              }
            >
              ×
            </button>
          </div>
          {["center", "size"].map((key) => (
            <div key={key}>
              <small className="section-label">
                {key === "center" ? "CENTER XYZ" : "SIZE XYZ"}
              </small>
              <div className="xyz">
                {b[key].map((n, i) => (
                  <input
                    key={i}
                    aria-label={`${b.name} ${key} ${"XYZ"[i]}`}
                    type="number"
                    value={Math.round(n * 1000)}
                    disabled={locked}
                    min={key === "size" ? 5 : -3000}
                    max="3000"
                    onChange={(e) => {
                      const v = Number(e.target.value) / 1000;
                      if (
                        !Number.isFinite(v) ||
                        Math.abs(v) > 3 ||
                        (key === "size" && v < 0.005)
                      )
                        return;
                      edit((d) => ({
                        ...d,
                        obstacles: d.obstacles.map((x) =>
                          x.id === b.id
                            ? {
                                ...x,
                                [key]: x[key].map((k, j) =>
                                  i === j ? v : k,
                                ),
                              }
                            : x,
                        ),
                      }));
                    }}
                  />
                ))}
              </div>
            </div>
          ))}
        </div>
      ))}
      <Help label="Collision checks">CAD self-contact checks and a 2 mm margin for configured obstacles. The grid is not a floor obstacle. Small features and the physical workcell still need review.</Help>
      {doc.tool === 'wingman' && <ToolHolder {...{ doc, edit, locked, hardware, transferTool, message }} />}
    </>
  );
}
