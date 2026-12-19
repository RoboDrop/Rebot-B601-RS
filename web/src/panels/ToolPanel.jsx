import React, { useEffect, useState } from "react";
import { Numeric } from "../NumberInput.jsx";
import { catalogue, estimatedLoads, toolContextLabel, toolContext } from "../toolScene.js";
import { api } from "../utils.js";

const blankLoad = () => ({
  mass_kg: null, com_m: [0, 0, 0], inertia_kg_m2: [[null, 0, 0], [0, null, 0], [0, 0, null]], source: "",
});
const inertiaRows = [[[0, 0], [1, 1], [2, 2]], [[0, 1], [0, 2], [1, 2]]];

export default function ToolPanel({ doc, edit, locked, message, plan }) {
  const scene = doc.tool_scene;
  const load = scene?.loads?.[scene.configuration];
  const [draft, setDraft] = useState(blankLoad), [pending, setPending] = useState(false);
  useEffect(() => setDraft(structuredClone(load ?? blankLoad())), [scene?.configuration, load]);
  if (doc.tool !== "wingman") return null;
  if (!scene) return <div className="section-label" title="Set the holder location in Scene to configure a removable tool">
    Wingman <span>No holder</span>
  </div>;
  const { configuration } = scene;
  const model = catalogue.configurations[configuration];
  const busy = locked || pending;
  const analysis = plan?.load_analysis;

  async function applyLoad(properties) {
    setPending(true);
    try {
      const next = { ...scene, loads: { ...scene.loads, [configuration]: properties } };
      const result = await api("tool-scene/model", { tool: doc.tool, tool_scene: next });
      edit(d => {
        if (d.tool_scene !== scene) throw Error("Tool changed during validation. Apply the load again.");
        return { ...d, tool_scene: result.tool_scene };
      });
      message("Assembly load saved.");
    } catch (e) { message(e.message, true); }
    finally { setPending(false); }
  }
  function setInertia(i, j, value) {
    setDraft(d => {
      const matrix = d.inertia_kg_m2.map(row => [...row]);
      matrix[i][j] = matrix[j][i] = value;
      return { ...d, inertia_kg_m2: matrix };
    });
  }
  function setTip(tcp_m) {
    if (Math.hypot(...tcp_m) > .5) {
      message("Tool tip outside the 500 mm model range.", true);
      return;
    }
    edit(d => ({ ...d, tool_scene: { ...d.tool_scene, tcp_m } }));
  }
  return <section className="tool-scene-panel">
    <details>
      <summary>Load model &amp; tool tip</summary>
      <p>Current pose: {toolContextLabel(toolContext(doc))}</p>
      <strong title={model.tcp_note}>{model.name}</strong>
      <div className="section-label" title="Position relative to the tool changer coupling frame">Tool tip · mm</div>
      <div className="xyz">{scene.tcp_m.map((v, i) => <label key={i}>{"XYZ"[i]}
        <Numeric aria-label={`Tool tip ${"XYZ"[i]} mm`}
          value={v * 1000} disabled={busy}
          set={value => setTip(scene.tcp_m.map((x, j) => i === j ? value / 1000 : x))} />
      </label>)}</div>
      <button disabled={busy} onClick={() => setTip([...model.tcp_m])}>Use model tip reference</button>
      <details>
        <summary title={load?.source}>Assembly mass properties · {load
          ? `${(load.mass_kg * 1000).toFixed(1)} g${/estimate|guess/i.test(load.source) ? " estimated" : ""}` : "unknown"}</summary>
        <button disabled={busy} onClick={() => applyLoad(estimatedLoads()[configuration])}>Use estimated load</button>
        <label title="Complete assembly including fasteners and liners">Mass · kg
          <Numeric min={Number.MIN_VALUE} max={5} aria-label="Assembly mass kg"
            value={draft.mass_kg} disabled={busy}
            set={mass_kg => setDraft({ ...draft, mass_kg })} />
        </label>
        <div className="section-label" title="Relative to the coupling frame">Center of mass · m</div>
        <div className="xyz">{draft.com_m.map((v, i) => <label key={i}>{"XYZ"[i]}
          <Numeric min={-.5} max={.5} aria-label={`Assembly COM ${"XYZ"[i]} meters`}
            value={v} disabled={busy}
            set={n => setDraft({ ...draft, com_m: draft.com_m.map((x, j) => i === j ? n : x) })} />
        </label>)}</div>
        <div className="section-label" title="About the center of mass, aligned with the coupling frame">Inertia · kg·m²</div>
        {inertiaRows.map((row, r) => <div className="xyz" key={r}>
          {row.map(([i, j]) => <label key={`${i}${j}`}>I{"xyz"[i]}{"xyz"[j]}
            <Numeric min={-1} max={1} aria-label={`Assembly inertia ${"xyz"[i]}${"xyz"[j]}`}
              value={draft.inertia_kg_m2[i][j]} disabled={busy}
              set={n => setInertia(i, j, n)} />
          </label>)}
        </div>)}
        <label>Source
          <textarea aria-label="Load measurement source" rows={3} value={draft.source} disabled={busy}
            onChange={e => setDraft({ ...draft, source: e.target.value })} />
        </label>
        <button disabled={busy} onClick={() => applyLoad(draft)}>Apply load properties</button>
      </details>
      {analysis && <p title={analysis.reason}>{analysis.report
        ? `Sampled peak · N·m · ${analysis.report.sampled_peak_effort.slice(0, 6).map(x => x.toFixed(2)).join(" · ")}`
        : "Load analysis unavailable"}</p>}
    </details>
  </section>;
}
