import React, { useState } from "react";
import { HOME, LOW, HIGH, uid } from "../document.js";
import { api, degrees, radians } from "../utils.js";

export default function PosePanel({
  doc, q, locked, online, showPoseEditor, setShowPoseEditor, updateJoint, replacePose, tcpLabel, task, message, edit, addMove,
}) {
  const [poseName, setPoseName] = useState("New pose");
  const [target, setTarget] = useState(["200", "0", "300"]);
  return (
    <aside className="left panel">
      <div className="panel-title">
        <h2>Pose library</h2>
        <button className="editor-toggle" aria-expanded={showPoseEditor}
          aria-controls="pose-editor" title="Show or hide joint angle controls"
          onClick={() => setShowPoseEditor(v => !v)}>⚙ {showPoseEditor ? "Hide" : "Edit"}</button>
      </div>
      <div className="scroll">
        {showPoseEditor && <div id="pose-editor">
        <div className="section-label">
          JOINT POSITION{" "}
          <button
            className="text-button"
            disabled={locked}
            onClick={() => replacePose(HOME)}
          >
            Reset ready ↺
          </button>
        </div>
        <div className="joint-controls">
          {q.slice(0, 6).map((v, i) => (
            <div className="joint" key={i}>
              <div className="joint-heading">
                <span className="joint-name">J{i + 1}</span>
                <span className="muted">
                  {
                    [
                      "Base",
                      "Shoulder",
                      "Elbow",
                      "Wrist pitch",
                      "Wrist roll",
                      "Tool rotation",
                    ][i]
                  }
                </span>
                <label>
                  <input
                    aria-label={`Joint ${i + 1} degrees`}
                    type="number"
                    step="1"
                    min={degrees(LOW[i])}
                    max={degrees(HIGH[i])}
                    disabled={locked}
                    value={Number(degrees(v).toFixed(1))}
                    onChange={(e) =>
                      updateJoint(i, radians(Number(e.target.value)))
                    }
                  />
                  <span>°</span>
                </label>
              </div>
              <input
                aria-label={`Joint ${i + 1} slider`}
                type="range"
                min={LOW[i]}
                max={HIGH[i]}
                step="0.001"
                value={v}
                disabled={locked}
                onChange={(e) => updateJoint(i, Number(e.target.value))}
              />
            </div>
          ))}
        </div>
        <div className="gripper joint">
          <div className="joint-heading">
            <span className="joint-name">⇔</span>
            <span title="Nominal modeled finger travel. Motor endpoints recorded; physical jaw spacing not measured.">Modeled travel ⓘ</span>
            <label>
              <input
                aria-label="Finger travel millimeters"
                type="number"
                min="0"
                max="50"
                step=".5"
                disabled={locked}
                value={Number((q[6] * 1000).toFixed(1))}
                onChange={(e) =>
                  updateJoint(6, Number(e.target.value) / 1000)
                }
              />
              <span>mm</span>
            </label>
          </div>
          <input
            aria-label="Gripper slider"
            type="range"
            min="0"
            max=".05"
            step=".0005"
            value={q[6]}
            disabled={locked}
            onChange={(e) => updateJoint(6, Number(e.target.value))}
          />

        </div>
        <div className="tcp" title="Position of the URDF gripper_end origin">
          <span className="section-label">TOOL FRAME · XYZ / MM</span>
          <strong ref={tcpLabel}>— / — / —</strong>

        </div>
        <details>
          <summary>Position target / inverse kinematics</summary>
          <div className="xyz">
            {["X", "Y", "Z"].map((a, i) => (
              <label key={a}>
                {a}
                <input
                  aria-label={`Target ${a} millimeters`}
                  type="number"
                  value={target[i]}
                  onChange={(e) =>
                    setTarget((v) =>
                      v.map((n, j) => (j === i ? e.target.value : n)),
                    )
                  }
                />
              </label>
            ))}
          </div>
          <button
            className="full"
            disabled={locked || !online}
            onClick={() =>
              task(async () => {
                const res = await api("ik", {
                  target: target.map((n) => Number(n) / 1000),
                  seed: q,
                  obstacles: doc.obstacles,
                });
                replacePose(res.q);
                message("Position IK found. Orientation is unconstrained.");
              })
            }
          >
            Solve position
          </button>
          <small className="muted">
            Orientation is free. Plan a sequence to validate the path.
          </small>
        </details>
        </div>}
        <div className="save-pose">
          <input
            aria-label="Pose name"
            placeholder="Name this pose"
            maxLength="80"
            value={poseName}
            onChange={(e) => setPoseName(e.target.value)}
          />
          <button
            className="accent"
            disabled={locked || !poseName.trim() || doc.poses.length >= 200}
            onClick={() => {
              edit((d) => ({
                ...d,
                poses: [
                  ...d.poses,
                  { id: uid(), name: poseName.trim(), q: [...q] },
                ],
              }));
              message(`Saved “${poseName.trim()}”.`);
            }}
          >
            ＋ Save pose
          </button>
        </div>
        <div className="section-label">
          POSE LIBRARY <span>{doc.poses.length} POSES</span>
        </div>
        <div className="pose-list">
          {doc.poses.map((p, i) => (
            <div className="pose-card" key={p.id}>
              <button
                className="pose-load"
                disabled={locked}
                onClick={() => replacePose(p.q)}
              >
                <span className="pose-icon">⌖</span>
                <span>
                  {p.name}
                  <small>
                    {p.q
                      .slice(0, 3)
                      .map((n) => `${degrees(n).toFixed(0)}°`)
                      .join(" · ")}
                  </small>
                </span>
              </button>
              <button
                title={`Add ${p.name} to sequence`}
                aria-label={`Add ${p.name} to sequence`}
                disabled={locked || doc.steps.length >= 60}
                onClick={() => addMove(p)}
              >
                ＋
              </button>
              <button
                className="icon subtle"
                title={`Delete ${p.name}`}
                aria-label={`Delete ${p.name}`}
                disabled={locked}
                onClick={() =>
                  edit((d) => ({
                    ...d,
                    poses: d.poses.filter((x) => x.id !== p.id),
                  }))
                }
              >
                ×
              </button>
            </div>
          ))}
        </div>
      </div>
    </aside>
  );
}
