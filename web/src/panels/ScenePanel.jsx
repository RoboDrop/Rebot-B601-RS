import Help from "../Help.jsx";
import React from "react";
import { uid } from "../document.js";
import { initialToolScene } from '../toolScene.js';

export default function ScenePanel({
  doc, edit, locked, hardware, transferTool,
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
      {doc.tool === 'wingman' && <details className="holder-settings">
        <summary>Tool holder{doc.tool_scene ? ` · ${doc.tool_scene.dock.name}` : ''}</summary>
        {doc.tool_scene ? <>
          <p className="muted">Fixed at the saved dock reference. Holder and tool-changer parts may contact each other. Arm, obstacle, harness and pipette collisions remain checked.</p>
          <button disabled={locked} onClick={() => edit(d => ({ ...d, q: [...d.tool_scene.dock.q] }))}>Load docking pose</button>
          <button disabled={locked || hardware?.phase !== 'disconnected'} onClick={transferTool}>
            {doc.tool_scene.attachment === 'attached' ? 'Return tool in preview' : 'Pick up tool in preview'}
          </button>
          <Help label="Preview transfer">Requires the docking pose and a disconnected simulation session. This only changes the preview. Pose and sequence tool selections define planned transfers.</Help>
        </> : <>
          <p className="muted">Place the holder using one saved pose named “docked”.</p>
          <button disabled={locked || !initialToolScene(doc.poses)} onClick={() => edit(d => ({ ...d, tool_scene: initialToolScene(d.poses) }))}>Place holder from docked pose</button>
        </>}
      </details>}
    </>
  );
}
