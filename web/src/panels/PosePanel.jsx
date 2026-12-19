import { toolContext, toolContextLabel, sameInstalledTool } from "../toolScene.js";
import { sequenceSize, MAX_SEQUENCE_STEPS } from "../sequence.js";
import PoseToolEditor from "./PoseToolEditor.jsx";
import PosePositionEditor from "./PosePositionEditor.jsx";
import LivePanel from "./LivePanel.jsx";
import React, { useEffect, useState } from "react";
import { projectHome, projectHomeTool, withProjectHome, withProjectHomeTool, uid, capturedRobotPose } from "../document.js";

const HOME_ID = 'default-home';
function PoseIcon({ kind }) {
  const paths = {
    edit: <><path d="M4 7h16M4 17h16" /><circle cx="9" cy="7" r="3" /><circle cx="15" cy="17" r="3" /></>,
    rename: <path d="m15 4 5 5M4 20l5-1L21 7a2 2 0 0 0-5-5L4 14z" />,
    home: <path d="m3 10 9-7 9 7M5 9v12h14V9M9 21v-8h6v8" />,
    pose: <><circle cx="12" cy="12" r="7" /><path d="M12 2v6m0 8v6M2 12h6m8 0h6" /></>,
    plus: <path d="M12 5v14M5 12h14" />,
    close: <path d="m6 6 12 12M6 18 18 6" />,
  };
  return <svg viewBox="0 0 24 24" width="16" height="16" fill="none" stroke="currentColor" strokeWidth="1.6" strokeLinecap="round" strokeLinejoin="round" aria-hidden="true">{paths[kind]}</svg>;
}
function Expansion({ id, children }) {
  return <div className="pose-expansion" id={id}><div><div className="pose-expansion-body">{children}</div></div></div>;
}

export default function PosePanel({
  doc, q, locked, programLocked, online, hardware, live, captureRobotPose, showPoseEditor, setShowPoseEditor, updateFinger, replacePose, tcp, updateCartesian, task, message, edit, addMove,
}) {
  const [poseName, setPoseName] = useState("");
  const title = poseName || "Pose " + (doc.poses.length + 1);
  const [menuId, setMenuId] = useState(null);
  const [renaming, setRenaming] = useState(null);
  const [editingId, setEditingId] = useState(null);
  const [toolEditingId, setToolEditingId] = useState(null);
  const [currentToolEditing, setCurrentToolEditing] = useState(false);
  useEffect(() => {
    if (showPoseEditor) { setToolEditingId(null); setRenaming(null); }
  }, [showPoseEditor]);
  const home = { id: HOME_ID, name: 'Default Home', q: projectHome(doc), tool_context: projectHomeTool(doc) };
  const teaching = hardware.teaching === true && ["teaching", "support_hold"].includes(hardware.phase);
  const libraryLocked = programLocked ?? (locked && !teaching);
  let captureReason = "";
  try { capturedRobotPose(hardware, doc.tool); }
  catch (error) { captureReason = error.message; }
  function closeEditors() {
    setMenuId(null); setEditingId(null); setToolEditingId(null); setRenaming(null); setShowPoseEditor(false);
  }
  function openPosition(p) {
    if (p.tool_context && p.tool_context.tool !== doc.tool) {
      message("Pose uses another motor assembly.", true);
      return;
    }
    setMenuId(null);
    if (showPoseEditor && editingId === p.id) { closeEditors(); return; }
    replacePose(p.q, p.tool_context);
    setEditingId(p.id); setToolEditingId(null); setRenaming(null); setShowPoseEditor(true);
  }
  const controls = <PosePositionEditor {...{ doc, q, locked, online, updateFinger, replacePose, tcp, updateCartesian, task, message }} />;
  return <aside className="left panel">
    {hardware.live && live && <LivePanel {...{live, hardware, edit}} />}
    <div className="panel-title">
      <h2>Pose library</h2>
      {!locked && <button className="editor-toggle" disabled={locked} aria-expanded={showPoseEditor && editingId === null}
        aria-controls="current-pose-editor" title="Edit the current preview and save a new pose"
        onClick={() => { const open = !showPoseEditor || editingId !== null; closeEditors(); setShowPoseEditor(open); }}>
        <PoseIcon kind="plus" /> New pose
      </button>}
    </div>
    <div className="scroll pose-library-scroll">
      {doc.tool === "wingman" && !locked && <div className="pose-card">
        <button className="pose-tool-button" disabled={locked} aria-expanded={currentToolEditing}
          onClick={() => setCurrentToolEditing(open => !open)}>Wrist · {toolContextLabel(toolContext(doc))} ▾</button>
        {currentToolEditing && <PoseToolEditor key={JSON.stringify(toolContext(doc))} pose={{name: 'Current pose', tool_context: toolContext(doc)}}
          {...{doc, locked, edit, message}} allowUnassigned={false} close={() => setCurrentToolEditing(false)}
          saveTool={context => edit(d => ({...d, ...context, tool_scene: context.tool_scene
            ? {...context.tool_scene, loads: {...d.tool_scene?.loads, ...context.tool_scene.loads}} : null}))} />}
      </div>}
      {(showPoseEditor || hardware.phase !== "disconnected") && <div className="save-pose">
        <input aria-label="Pose name" placeholder={"Pose " + (doc.poses.length + 1)} maxLength="80" disabled={libraryLocked}
          value={poseName} onChange={e => setPoseName(e.target.value)} />
        {hardware.phase !== "disconnected" && <button className="accent" disabled={libraryLocked || !online || Boolean(captureReason) || !title.trim() || doc.poses.length >= 200}
          title={captureReason || "Read fresh motor positions and save them to the pose library. No motion is commanded."}
          onClick={() => captureRobotPose(title)}>⌖ Save robot pose</button>
        }
      </div>}
      {showPoseEditor && editingId === null && <div className="pose-card editing current-pose-card">
        <div className="pose-card-row"><span className="pose-editor-title">Current preview</span></div>
        <Expansion id="current-pose-editor">
          {controls}
          <div className="pose-edit-actions">
            <button className="accent" disabled={locked || !title.trim() || doc.poses.length >= 200} onClick={() => {
              edit(d => ({ ...d, poses: [...d.poses, { id: uid(), name: title.trim(), q: [...q], tool_context: toolContext(d) }] }));
              message(`Saved “${title.trim()}”.`); setPoseName(""); closeEditors();
            }}>＋ Save editor pose</button>
            <button disabled={locked} onClick={closeEditors}>Close</button>
          </div>
        </Expansion>
      </div>}

      <div className="pose-list">
        {[home, ...doc.poses].map(p => {
          const isHome = p.id === HOME_ID;
          const go = live?.owned && hardware.phase !== "support_hold";
          const mismatch = p.tool_context && !sameInstalledTool(p.tool_context, hardware.tool_context);
          const icon = <><PoseIcon kind={isHome ? 'home' : 'pose'} /><span>{p.name}</span></>;
          const menu = menuId === p.id;
          const canEditTool = !locked && doc.tool === "wingman";
          const expanded = showPoseEditor && editingId === p.id;
          return <div className={`pose-card${expanded || toolEditingId === p.id ? ' editing' : ''}`} key={p.id}>
            <div className="pose-card-row">
              {locked ? <span className="pose-load">{icon}</span> : <button className="pose-load" title={isHome ? 'Load default Home in the editor; does not move the robot.' : `Load ${p.name}`}
                onClick={() => { closeEditors(); replacePose(p.q, p.tool_context); }}>{icon}</button>}
              <div className="pose-actions">
                {go && <button className="go" disabled={!!live.commandProblem || !!mismatch}
                  aria-label={`Go to ${p.name} now`} title={mismatch ? "Different carried tool" : live.commandProblem || "Move to this pose in Live"}
                  onClick={() => live.actions.gotoPose(p)}>Go</button>}
                {!locked && <button className="pose-action" aria-label={`Edit ${p.name}`} title={`Edit ${p.name}`}
                  aria-expanded={expanded} aria-controls={`pose-editor-${p.id}`} onClick={() => openPosition(p)}><PoseIcon kind="edit" /></button>}
                <button className="pose-action" disabled={libraryLocked || sequenceSize(doc.steps) >= MAX_SEQUENCE_STEPS}
                  aria-label={isHome ? 'Add default Home to sequence' : `Add ${p.name} to sequence`}
                  title={`Add a Go to pose step for ${p.name} to the sequence`} onClick={() => addMove(isHome ? { ...p, name: 'Home' } : p)}><PoseIcon kind="plus" /></button>
                {(canEditTool || !isHome) && <button className="pose-action" aria-label={`Options for ${p.name}`}
                  aria-expanded={menu} title={toolContextLabel(p.tool_context)}
                  onClick={() => { closeEditors(); setMenuId(menu ? null : p.id); }}>⋯</button>}
              </div>
            </div>
            {menu && <div className="pose-card-footer">
              {canEditTool && <button className="pose-tool-button" aria-label={`${p.tool_context ? 'Edit' : 'Assign'} tool for ${p.name}`}
                aria-expanded={toolEditingId === p.id} aria-controls={`pose-tool-${p.id}`}
                title="Choose the tool and load saved with this pose" onClick={() => {
                  const open = toolEditingId !== p.id; closeEditors(); if (open) setToolEditingId(p.id);
                }}>{toolContextLabel(p.tool_context)} <span aria-hidden="true">⌄</span></button>}
              {!isHome && <div className="pose-actions">
                <button className="pose-action subtle" disabled={libraryLocked} aria-label={`Rename ${p.name}`} title={`Rename ${p.name}`}
                  onClick={() => { closeEditors(); setRenaming({ id: p.id, name: p.name }); }}><PoseIcon kind="rename" /></button>
                <button className="pose-action subtle" disabled={libraryLocked} aria-label={`Delete ${p.name}`} title={`Delete ${p.name}`}
                  onClick={() => { closeEditors();
                    edit(d => ({ ...d, poses: d.poses.filter(x => x.id !== p.id) })); }}><PoseIcon kind="close" /></button>
              </div>}
            </div>}
            {expanded && <Expansion id={`pose-editor-${p.id}`}>
              {controls}
              <div className="pose-edit-actions">
                <button className="accent" disabled={locked} onClick={() => {
                  edit(d => isHome ? withProjectHome(d, q) : { ...d, poses: d.poses.map(x => x.id === p.id ? { ...x, q: [...q] } : x) });
                  message(`Updated “${p.name}”.`); closeEditors();
                }}>Save changes</button>
                <button disabled={locked} onClick={() => { replacePose(p.q, p.tool_context); closeEditors(); }}>Cancel edit</button>
                {!isHome && <button className="text-button pose-set-home" disabled={locked} aria-label={`Set ${p.name} as Home`}
                  onClick={() => { edit(d => withProjectHome(d, q, p.tool_context ?? null)); message(`Default Home and its tool updated from “${p.name}”.`); }}><PoseIcon kind="home" /> Set as Home</button>}
              </div>
            </Expansion>}
            {toolEditingId === p.id && <Expansion id={`pose-tool-${p.id}`}>
              <PoseToolEditor key={JSON.stringify([p.tool_context, doc.tool_scene?.dock])}
                {...{ doc, locked, edit, message }} pose={p} close={() => setToolEditingId(null)}
                saveTool={isHome ? context => edit(d => withProjectHomeTool(d, context)) : undefined} />
            </Expansion>}
            {renaming?.id === p.id && <Expansion id={`pose-rename-${p.id}`}>
              <form className="pose-rename" onSubmit={event => {
                event.preventDefault(); const name = renaming.name.trim(); if (libraryLocked || !name) return;
                edit(d => ({ ...d, poses: d.poses.map(x => x.id === p.id ? { ...x, name } : x) }));
                setRenaming(null); message(`Renamed pose to “${name}”.`);
              }}>
                <input autoFocus aria-label={`New name for ${p.name}`} maxLength="80" value={renaming.name} disabled={libraryLocked}
                  onChange={e => setRenaming({ id: p.id, name: e.target.value })}
                  onKeyDown={e => { if (e.key === 'Escape') { e.preventDefault(); e.stopPropagation(); setRenaming(null); } }} />
                <div className="pose-rename-actions"><button disabled={libraryLocked || !renaming.name.trim()}>Save name</button>
                  <button type="button" onClick={() => setRenaming(null)}>Cancel</button></div>
              </form>
            </Expansion>}
          </div>;
        })}
      </div>
    </div>
  </aside>;
}
