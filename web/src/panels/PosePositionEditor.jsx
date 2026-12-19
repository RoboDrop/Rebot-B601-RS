import React, { useState } from "react";
import { Numeric } from "../NumberInput.jsx";
import { homePose, LOW, HIGH } from "../document.js";
import { api } from "../utils.js";

const toMeters = values => values.map(v => Number(v) / 1000);

function XYZ({ label, values, onChange, locked }) {
  return <div className="xyz">{["X", "Y", "Z"].map((axis, i) =>
    <label key={axis}>{axis}
      <Numeric aria-label={`${label} ${axis} millimeters`}
        value={values[i]} disabled={locked}
        set={n => onChange(values.map((v, j) => i === j ? n : v))} />
    </label>)}</div>;
}

export default function PosePositionEditor({
  doc, q, locked, online, updateFinger, replacePose, tcp, updateCartesian, task, message,
}) {
  const [frame, setFrame] = useState("tool");
  const [delta, setDelta] = useState([0, 0, 0]);
  const [target, setTarget] = useState(null);
  const tip = target ?? (tcp?.map(v => Number((v * 1000).toFixed(2))) ?? [null, null, null]);

  function solve(e) {
    e.preventDefault();
    task(async () => {
      const result = await api("ik", { tool: doc.tool, tool_scene: doc.tool_scene, target: toMeters(tip), seed: q });
      replacePose(result.q);
      setTarget(null);
      message("Position updated.");
    });
  }

  return <div className="pose-position-editor">
    <form onSubmit={e => { e.preventDefault(); updateCartesian(toMeters(delta), frame); }}>
      <div className="pose-control-heading">
        <span>Offset · mm</span>
        <select aria-label="Pose offset frame" value={frame} disabled={locked}
          title="Translate along the current tool or robot base axes, keeping orientation fixed."
          onChange={e => setFrame(e.target.value)}>
          <option value="tool">Tool axes</option>
          <option value="base">Base axes</option>
        </select>
      </div>
      <XYZ label="Pose offset" values={delta} onChange={setDelta} locked={locked} />
      <button disabled={locked} title="Shift the preview from its current position. No physical motion.">Apply offset</button>
    </form>
    {doc.tool === "gripper" && <div className="pose-control-heading">
      <span title="Nominal travel of each finger">Finger · mm</span>
      <Numeric aria-label="Finger travel millimeters" min={LOW[6] * 1000} max={HIGH[6] * 1000}
        value={q[6] * 1000} disabled={locked} set={n => updateFinger(n / 1000)} />
    </div>}
    <details className="pose-ik">
      <summary title="Set the tool tip in base coordinates. The solver may change the tool orientation.">
        Tip position · mm · free IK
      </summary>
      <form onSubmit={solve}>
        <XYZ label="Base target" values={tip} onChange={setTarget} locked={locked} />
        <button disabled={locked || !online || tip.includes(null)} title={online ? "Solve the tip target in base coordinates (mm)" : "Planner offline"}>
          Solve position
        </button>
      </form>
    </details>
    <button className="text-button pose-reset" disabled={locked} title="Restore the reference in the preview only"
      onClick={() => { setTarget(null); replacePose(homePose(doc.tool)); }}>
      {doc.tool === "wingman" ? "Reset to Home" : "Reset ready"}
    </button>
  </div>;
}
