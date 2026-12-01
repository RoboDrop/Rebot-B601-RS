import React, { useState } from 'react';
import { poseToolChoice, poseToolContext, sameToolContext, toolContext, toolContextLabel } from '../toolScene.js';

export default function PoseToolEditor({ pose, doc, locked, edit, message, close, saveTool, allowUnassigned = true }) {
  const [draft, setDraft] = useState(() => structuredClone(pose.tool_context ?? null));
  const [error, setError] = useState('');
  const tool = pose.tool_context?.tool ?? doc.tool;
  const scene = draft?.tool_scene;
  const load = scene?.attachment === 'attached' ? scene.loads[scene.configuration] : null;
  const changed = !sameToolContext(draft, pose.tool_context ?? null);
  return <form className="pose-tool-editor" aria-label={`Tool for ${pose.name}`} onSubmit={event => {
    event.preventDefault();
    if (locked || error || !changed) return;
    if (saveTool) saveTool(draft);
    else edit(d => ({ ...d, poses: d.poses.map(p => p.id === pose.id ? { ...p, tool_context: structuredClone(draft) } : p) }));
    message(`“${pose.name}”: ${toolContextLabel(draft)} saved.${!allowUnassigned ? " This is the starting tool for planning." : pose.kind ? " Replan to use this step’s tool." : " Load the pose to use its tool as the starting state; existing sequence snapshots stay unchanged."}`);
    close();
  }}>
    <label>Tool saved with this pose
      <select aria-label={`Saved tool for ${pose.name}`} value={poseToolChoice(draft)} disabled={locked}
        onChange={event => {
          try { setDraft(poseToolContext(doc, pose.tool_context, event.target.value)); setError(''); }
          catch (e) { setError(e.message); }
        }}>
        {allowUnassigned && <option value="unassigned">Unassigned</option>}
        {tool === 'gripper' ? <option value="gripper">Parallel gripper</option> : <>
          <option value="none">No carried tool · Wingman robot side</option>
          <option value="adapter">Bare tool-side adapter</option>
          <option value="pipette">Adapter + harness + INTEGRA pipette</option>
        </>}
      </select>
    </label>
    <p role="status">{toolContextLabel(draft)}{load ? (/estimate|guess/i.test(load.source) ? ' · estimated load' : ' · saved load') : ''}</p>
    {load && <details><summary>Saved load and tool tip</summary>
      <p>Mass: {(load.mass_kg * 1000).toFixed(1)} g<br />
        Center of mass (mm): {load.com_m.map(v => (v * 1000).toFixed(2)).join(' / ')}<br />
        Tool tip (mm): {scene.tcp_m.map(v => (v * 1000).toFixed(2)).join(' / ')}</p>
      <p>{load.source}</p>
      <p>For custom values, open Settings → Load model & tool tip, then use “Use editor tool and load” here.</p>
    </details>}
    <button type="button" disabled={locked || doc.tool !== tool} onClick={() => { setDraft(toolContext(doc)); setError(''); }}>
      Use editor tool and load
    </button>
    <p className="muted">{!allowUnassigned ? 'Select what is on the wrist at the start of planning.' : pose.kind
      ? 'Applies to this sequence step. Replan after saving.'
      : 'Saved with this pose. Existing sequence steps keep their own editable tool snapshots.'}</p>
    {error && <p className="error-text" role="alert">{error}</p>}
    <div className="pose-rename-actions">
      <button type="submit" className="accent" disabled={locked || Boolean(error) || !changed}>Save tool</button>
      <button type="button" onClick={close}>Cancel</button>
    </div>
  </form>;
}
