import Help from "../Help.jsx";
import NumberInput from "../NumberInput.jsx";
import React, { useState, useRef } from "react";
import { HOME_REFERENCE, homePose, projectHome, withProjectHome, displayJointAngle, storedJointAngle, LOW, HIGH, uid, capturedRobotPose } from "../document.js";
import { api, degrees, radians } from "../utils.js";

export default function PosePanel({
  doc, q, locked, online, hardware, captureRobotPose, showPoseEditor, setShowPoseEditor, updateJoint, replacePose, tcpLabel, tcp, updateCartesian, task, message, edit, addMove,
}) {
  const [poseName, setPoseName] = useState("New pose");
  const [renaming, setRenaming] = useState(null);
  const [editingId, setEditingId] = useState(null);
  const editingPose = doc.poses.find(p => p.id === editingId);
  const scroll = useRef(null);
  const teaching = hardware.teaching === true && ["teaching", "support_hold"].includes(hardware.phase);
  let captureReason = "";
  try { capturedRobotPose(hardware, doc.tool); }
  catch (error) { captureReason = error.message; }
  const [target, setTarget] = useState(["200", "0", "300"]);
  const referenceHome = doc.tool === HOME_REFERENCE?.tool;
  return (
    <aside className="left panel">
      <div className="panel-title">
        <h2>Pose library</h2>
        <button className="editor-toggle" aria-expanded={showPoseEditor}
          aria-controls="pose-editor" title="Show or hide joint and XYZ controls"
          onClick={() => setShowPoseEditor(v => !v)}>⚙ {showPoseEditor ? "Hide" : "Edit"}</button>
      </div>
      <div className="scroll" ref={scroll}>
        <div className="save-pose">
          <input
            aria-label="Pose name"
            placeholder="Name this pose"
            maxLength="80"
            disabled={locked && !teaching}
            value={poseName}
            onChange={(e) => setPoseName(e.target.value)}
          />
          <button
            className="accent"
            disabled={(locked && !teaching) || !online || Boolean(captureReason) || !poseName.trim() || doc.poses.length >= 200}
            title={captureReason || "Read fresh motor positions and save them to the pose library. No motion is commanded."}
            onClick={() => captureRobotPose(poseName)}>
            ⌖ Save robot pose
          </button>
          <Help label="Capture tips">{!online ? "Motion Studio must be online to read the robot." : captureReason ||
            (hardware.phase === "support_hold" && teaching ? "Motors are holding. Save this pose, then Resume gravity mode to teach the next one." :
            teaching ? "Guide slowly, pause your hand, then save the measured pose." :
            "Position the supported arm by hand with motors off, then save. This does not move the robot.")}</Help>
          {showPoseEditor && <button
            className="save-editor-pose"
            disabled={locked || !poseName.trim() || (!editingPose && doc.poses.length >= 200)}
            onClick={() => {
              const name = poseName.trim();
              edit(d => ({ ...d, poses: editingPose
                ? d.poses.map(p => p.id === editingPose.id ? { ...p, name, q: [...q] } : p)
                : [...d.poses, { id: uid(), name, q: [...q] }] }));
              message(`${editingPose ? "Updated" : "Saved editor pose"} “${name}”.`);
              setEditingId(null);
            }}
          >
            {editingPose ? "Save changes" : "＋ Save editor pose"}
          </button>}
          {showPoseEditor && editingPose && <button className="text-button" disabled={locked}
            onClick={() => { replacePose(editingPose.q); setEditingId(null); setPoseName("New pose"); }}>Cancel edit</button>}
        </div>
        <div className="pose-card">
          <button className="pose-load" disabled={locked} onClick={() => { setEditingId(null); replacePose(projectHome(doc)); }}
            title="Load default Home in the editor; does not move the robot.">⌂ <span>Default Home</span></button>
          <span className="home-lock" role="img" aria-label="Protected Home" title="Default Home cannot be deleted">
            <svg viewBox="0 0 24 24" width="16" height="16" fill="none" stroke="currentColor" strokeWidth="2" aria-hidden="true">
              <rect x="5" y="10" width="14" height="11" rx="2" /><path d="M8 10V6a4 4 0 0 1 8 0v4" />
            </svg>
          </span>
          <button disabled={locked || doc.steps.length >= 60} onClick={() => addMove({ name: "Home", q: projectHome(doc) })}
            aria-label="Add default Home to sequence">＋</button>
        </div>
        {showPoseEditor && <div id="pose-editor">
        <div className="section-label">XYZ · MM <Help>Move the tool along one world axis, keeping orientation fixed. Editor only; plan before execution.</Help></div>
        <div className="joint-controls">
          {["X", "Y", "Z"].map((axis, i) => (
            <div className="joint" key={axis}>
              <div className="joint-heading">
                <span className="joint-name">{axis}</span>
                <span className="muted">Tool position</span>
                <label>
                  <NumberInput aria-label={`Tool ${axis} millimeters`} type="number" step="1"
                    disabled={locked || !tcp} value={tcp ? Number((tcp[i] * 1000).toFixed(1)) : ""}
                    onChange={e => { if (e.target.value !== "") updateCartesian(i, Number(e.target.value)); }} />
                  <span>mm</span>
                </label>
              </div>
              <input aria-label={`Tool ${axis} slider`} type="range" min="-1000" max="1000" step="1"
                disabled={locked || !tcp} value={tcp ? tcp[i] * 1000 : 0}
                onChange={e => updateCartesian(i, Number(e.target.value))} />
            </div>
          ))}
        </div>
        <div className="section-label">
          {referenceHome ? "JOINTS · FROM HOME" : "JOINT POSITION"}{" "}
          <button
            className="text-button"
            disabled={locked}
            title="Load the reference pose in the editor. Does not move the robot."
            onClick={() => replacePose(homePose(doc.tool))}
          >
            {referenceHome ? "Home / zero ↺" : "Reset ready ↺"}
          </button>
        </div>
        {referenceHome && <Help label="Home reference">
          Measured home reads 0°. The fitted model still has a {HOME_REFERENCE.unresolved_J4_J2_gap_mm.toFixed(2)} mm J4/J2 gap.
        </Help>}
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
                  <NumberInput
                    aria-label={`Joint ${i + 1} degrees`}
                    type="number"
                    step="1"
                    min={degrees(displayJointAngle(LOW[i], i, doc.tool))}
                    max={degrees(displayJointAngle(HIGH[i], i, doc.tool))}
                    disabled={locked}
                    value={Number(degrees(displayJointAngle(v, i, doc.tool)).toFixed(1))}
                    onChange={(e) =>
                      updateJoint(i, storedJointAngle(radians(Number(e.target.value)), i, doc.tool))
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
        {doc.tool === "gripper" && <div className="gripper joint">
          <div className="joint-heading">
            <span className="joint-name">⇔</span>
            <span title="Nominal modeled finger travel. Motor endpoints recorded; physical jaw spacing not measured.">Modeled travel ⓘ</span>
            <label>
              <NumberInput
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

        </div>}
        <div className="tcp" title={doc.tool === "wingman" ? "Center of the robot-side coupling face" : "Position of the URDF gripper_end origin"}>
          <span className="section-label">TOOL FRAME · XYZ / MM</span>
          <strong ref={tcpLabel}>— / — / —</strong>

        </div>
        <details>
          <summary>Position target (IK)</summary>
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
                  tool: doc.tool,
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
          <Help label="IK">Orientation is free. Plan a sequence to validate the path.</Help>
        </details>
        </div>}
        <div className="section-label">
          POSE LIBRARY <span>{doc.poses.length} POSES</span>
        </div>
        <div className="pose-list">
          {doc.poses.map(p => (
            <div className={`pose-card${editingId === p.id ? " editing" : ""}`} key={p.id}>
              {renaming?.id === p.id ? (
                <form className="pose-rename" onSubmit={event => {
                  event.preventDefault();
                  const name = renaming.name.trim();
                  if (locked || !name || name.length > 80) return;
                  edit(d => ({ ...d, poses: d.poses.map(pose => pose.id === p.id ? { ...pose, name } : pose) }));
                  setRenaming(null);
                  message(`Renamed pose to “${name}”.`);
                }}>
                  <input autoFocus aria-label={`New name for ${p.name}`} maxLength="80"
                    value={renaming.name} disabled={locked}
                    onChange={event => setRenaming({ id: p.id, name: event.target.value })}
                    onKeyDown={event => {
                      if (event.key === "Escape") {
                        event.preventDefault();
                        event.stopPropagation();
                        setRenaming(null);
                      }
                    }} />
                  <div className="pose-rename-actions">
                    <button type="submit" disabled={locked || !renaming.name.trim()}>Save name</button>
                    <button type="button" disabled={locked} onClick={() => setRenaming(null)}>Cancel</button>
                  </div>
                </form>
              ) : <>
              <button
                className="pose-load"
                title={`Load ${p.name}`}
                disabled={locked}
                onClick={() => { setEditingId(null); replacePose(p.q); }}
              >
                <span className="pose-icon">⌖</span>
                <span>
                  {p.name}
                  <small>
                    {p.q
                      .slice(0, 3)
                      .map((n, i) => `${degrees(displayJointAngle(n, i, doc.tool)).toFixed(0)}°`)
                      .join(" · ")}
                  </small>
                </span>
              </button>
              <button className="pose-home-button pose-action" disabled={locked}
                aria-label={`Set ${p.name} as Home`} title={`Set ${p.name} as Home`}
                onClick={() => { edit(d => withProjectHome(d, p.q)); message(`Default Home updated from “${p.name}”.`); }}>
                <svg viewBox="0 0 24 24" width="16" height="16" fill="none" stroke="currentColor" strokeWidth="2" aria-hidden="true">
                  <path d="m3 10 9-7 9 7M5 9v12h14V9M9 21v-8h6v8" />
                </svg>
              </button>
              <button className="pose-action" disabled={locked} aria-label={`Edit ${p.name}`} title={`Edit ${p.name}`}
                onClick={() => {
                  replacePose(p.q);
                  setEditingId(p.id);
                  setPoseName(p.name);
                  setRenaming(null);
                  setShowPoseEditor(true);
                  scroll.current?.scrollTo({ top: 0, behavior: "smooth" });
                }}>
                <svg viewBox="0 0 24 24" width="16" height="16" fill="none" stroke="currentColor" strokeWidth="2" aria-hidden="true">
                  <path d="m15 4 5 5M4 20l5-1L21 7a2 2 0 0 0-5-5L4 14z" />
                </svg>
              </button>
              <button className="icon subtle pose-rename-button"
                aria-label={`Rename ${p.name}`} title={`Rename ${p.name}`} disabled={locked}
                onClick={() => setRenaming({ id: p.id, name: p.name })}>Rename</button>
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
              </>}
            </div>
          ))}
        </div>
      </div>
    </aside>
  );
}
