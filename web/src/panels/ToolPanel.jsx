import React, { useEffect, useState } from 'react';
import { catalogue, estimatedLoads, toolContextLabel, toolContext } from '../toolScene.js';
import { api } from '../utils.js';
const blankLoad = () => ({mass_kg: null, com_m: [0,0,0], inertia_kg_m2: [[null,0,0],[0,null,0],[0,0,null]], source:''});

export default function ToolPanel({ doc, edit, locked, hardware, message, plan }) {
  const scene = doc.tool_scene;
  const [draft, setDraft] = useState(blankLoad), [pending, setPending] = useState(false);
  useEffect(() => setDraft(structuredClone(scene?.loads?.[scene.configuration] ?? blankLoad())), [scene?.configuration, scene?.loads]);
  if (doc.tool !== 'wingman') return null;
  const busy = locked || pending;
  async function applyLoad() {
    setPending(true);
    try {
      const next = { ...scene, loads: { ...scene.loads, [scene.configuration]: draft } };
      const result = await api('tool-scene/model', { tool: doc.tool, tool_scene: next });
      edit(d => ({ ...d, tool_scene: result.tool_scene }));
      message('Assembly load saved. Replan to recompute effort.');
    } catch (e) { message(e.message, true); }
    finally { setPending(false); }
  }
  return <section className="tool-scene-panel">
    <div className="section-label">WINGMAN ASSEMBLY</div>
    {!scene ? <>
      <p>Place the holder in Scene to model removable tools, then select the tool on the pose.</p>
    </> : <>
      <p><strong>Current pose: {toolContextLabel(toolContext(doc))}</strong></p>
      <p>Select the carried tool on a pose or sequence step. Tool changes in a sequence happen at the saved dock; no separate installation confirmation is needed.</p>
      <details><summary>Load model & tool tip</summary>
      <p><strong>{catalogue.configurations[scene.configuration].name}</strong></p>
      <p>{catalogue.configurations[scene.configuration].tcp_note}</p>
      <div className="section-label">TOOL TIP · COUPLING FRAME · MM</div>
      <div className="xyz">{scene.tcp_m.map((v, i) => <input key={i} type="number" step="0.1"
        aria-label={`Tool tip ${'XYZ'[i]} mm`} value={Number((v*1000).toFixed(3))} disabled={busy}
        onChange={e => { const n = Number(e.target.value)/1000;
          if (Number.isFinite(n) && Math.abs(n) <= .5) edit(d => ({ ...d,
            tool_scene: { ...d.tool_scene, tcp_m: d.tool_scene.tcp_m.map((x, j) => i === j ? n : x) } })); }} />)}</div>
      <button disabled={busy} onClick={() => edit(d => ({ ...d, tool_scene: { ...d.tool_scene,
        tcp_m: [...catalogue.configurations[d.tool_scene.configuration].tcp_m] } }))}>Use model tip reference</button>
      <p>{scene.loads[scene.configuration] ? `Assembly mass: ${(scene.loads[scene.configuration].mass_kg*1000).toFixed(1)} g · ${/estimate|guess/i.test(scene.loads[scene.configuration].source) ? "estimated" : "user input"}; editable below`
        : 'Assembly mass, center of mass and inertia: unknown. Geometry preview only.'}</p>
      <button disabled={busy} onClick={async () => {
        setPending(true);
        try {
          const next = { ...scene, loads: { ...scene.loads, [scene.configuration]: estimatedLoads()[scene.configuration] } };
          const result = await api('tool-scene/model', { tool: doc.tool, tool_scene: next });
          edit(d => ({ ...d, tool_scene: result.tool_scene }));
        } catch (e) { message(e.message, true); } finally { setPending(false); }
      }}>Use estimated load</button>
      <h3>Assembly mass properties</h3>
        <p>Enter the complete removable assembly, including fasteners and liners. Mass in kg, COM in meters from the coupling frame; inertia in kg·m² about COM, aligned with that frame. Record measurement or estimate provenance.</p>
        <label>Complete assembly mass · kg<input type="number" step="0.001" min="0" max="5" aria-label="Assembly mass kg"
          value={draft.mass_kg ?? ''} disabled={busy} onChange={e => setDraft(d => ({...d, mass_kg: e.target.value === '' ? null : Number(e.target.value)}))} /></label>
        <div className="section-label">CENTER OF MASS · METERS</div>
        <div className="xyz">{draft.com_m.map((v,i) => <label key={i}>{'XYZ'[i]}<input type="number" step="0.001" aria-label={`Assembly COM ${'XYZ'[i]} meters`}
          value={v ?? ''} disabled={busy} onChange={e => setDraft(d => ({...d,com_m:d.com_m.map((x,j) => i === j ? (e.target.value === '' ? null : Number(e.target.value)) : x)}))}/></label>)}</div>
        <div className="section-label">INERTIA ABOUT COM · KG·M²</div>
        <div className="xyz">{[[0,0],[1,1],[2,2],[0,1],[0,2],[1,2]].map(([i,j]) => <label key={`${i}${j}`}>I{'xyz'[i]}{'xyz'[j]}
          <input type="number" step="0.000001" aria-label={`Assembly inertia ${'xyz'[i]}${'xyz'[j]}`} value={draft.inertia_kg_m2[i][j] ?? ''} disabled={busy}
            onChange={e => setDraft(d => ({...d, inertia_kg_m2:d.inertia_kg_m2.map((row,a) => row.map((x,b) =>
              ((a===i && b===j)||(a===j && b===i)) ? (e.target.value === '' ? null : Number(e.target.value)) : x))}))}/></label>)}</div>
        <label>Measurement or estimate source<textarea aria-label="Load measurement source" rows={3} value={draft.source} disabled={busy} onChange={e => setDraft(d => ({...d,source:e.target.value}))} /></label>
        <button disabled={busy} onClick={applyLoad}>Apply load properties</button>
      </details>
      {plan?.load_analysis && <p>{plan.load_analysis.reason}</p>}
      {plan?.load_analysis?.report && <p>Sampled peak joint effort (N·m): {plan.load_analysis.report.sampled_peak_effort.slice(0,6).map(x => x.toFixed(2)).join(' · ')}</p>}
    </>}
  </section>;
}
