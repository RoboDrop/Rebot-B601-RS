import React, { useState } from 'react';
import NumberInput from '../NumberInput.jsx';
import Help from '../Help.jsx';
import { HOME_REFERENCE, homePose, displayJointAngle, storedJointAngle, LOW, HIGH } from '../document.js';
import { api, degrees, radians } from '../utils.js';

export default function PosePositionEditor({ doc, q, locked, online, updateJoint, replacePose, tcp, updateCartesian, task, message }) {
  const [target, setTarget] = useState(['200', '0', '300']);
  const referenceHome = doc.tool === HOME_REFERENCE?.tool;
  const jointNames = ['Base', 'Shoulder', 'Elbow', 'Wrist pitch', 'Wrist roll', 'Tool rotation'];
  return <div className="pose-position-editor">
    <div className="pose-control-heading">
      <span>{referenceHome ? 'Joints · from Home' : 'Joint position'}</span>
      <Help label="Joint controls">Edit the preview with sliders, numeric values, or − / + in 1° increments.
        {referenceHome && ` Home is the measured display reference; the model still has a ${HOME_REFERENCE.unresolved_J4_J2_gap_mm.toFixed(2)} mm J4/J2 gap.`}</Help>
    </div>
    <div className="compact-axis-controls">
      {q.slice(0, 6).map((v, i) => <div className="axis-control" key={i}>
        <span className="axis-name" title={jointNames[i]}>J{i + 1}</span>
        <input aria-label={`Joint ${i + 1} slider`} type="range" min={LOW[i]} max={HIGH[i]} step="0.001" value={v} disabled={locked}
          onChange={e => updateJoint(i, Number(e.target.value))} />
        <label className="axis-value"><NumberInput aria-label={`Joint ${i + 1} degrees`} step="1"
          min={degrees(displayJointAngle(LOW[i], i, doc.tool))} max={degrees(displayJointAngle(HIGH[i], i, doc.tool))}
          value={Number(degrees(displayJointAngle(v, i, doc.tool)).toFixed(1))} disabled={locked}
          onChange={e => { if (e.target.value !== '') updateJoint(i, storedJointAngle(radians(Number(e.target.value)), i, doc.tool)); }} /><span>°</span></label>
      </div>)}
      {doc.tool === 'gripper' && <div className="axis-control">
        <span className="axis-name" title="Nominal per-finger travel, not jaw gap">⇔</span>
        <input aria-label="Gripper slider" type="range" min="0" max=".05" step=".0005" value={q[6]} disabled={locked}
          onChange={e => updateJoint(6, Number(e.target.value))} />
        <label className="axis-value"><NumberInput aria-label="Finger travel millimeters" min="0" max="50" step=".5"
          value={Number((q[6] * 1000).toFixed(1))} disabled={locked} onChange={e => updateJoint(6, Number(e.target.value) / 1000)} /><span>mm</span></label>
      </div>}
    </div>
    <details className="pose-cartesian"><summary>XYZ position & IK</summary>
      <Help label="XYZ controls">Move along one world axis with orientation fixed, in 1 mm increments. Unreachable targets are rejected.</Help>
      <div className="compact-axis-controls">{['X', 'Y', 'Z'].map((axis, i) => <div className="axis-control" key={axis}>
        <span className="axis-name">{axis}</span>
        <input aria-label={`Tool ${axis} slider`} type="range" min="-1000" max="1000" step="1" value={tcp ? tcp[i] * 1000 : 0}
          disabled={locked || !tcp} onChange={e => updateCartesian(i, Number(e.target.value))} />
        <label className="axis-value"><NumberInput aria-label={`Tool ${axis} millimeters`} step="1" disabled={locked || !tcp}
          value={tcp ? Number((tcp[i] * 1000).toFixed(1)) : ''}
          onChange={e => { if (e.target.value !== '') updateCartesian(i, Number(e.target.value)); }} /><span>mm</span></label>
      </div>)}</div>
      <details className="pose-ik"><summary>Position target (free orientation)</summary>
        <div className="xyz">{['X', 'Y', 'Z'].map((axis, i) => <label key={axis}>{axis} · mm
          <input aria-label={`Target ${axis} millimeters`} type="number" value={target[i]} disabled={locked}
            onChange={e => setTarget(v => v.map((n, j) => j === i ? e.target.value : n))} /></label>)}</div>
        <button disabled={locked || !online} onClick={() => task(async () => {
          const res = await api('ik', { tool: doc.tool, tool_scene: doc.tool_scene, target: target.map(n => Number(n) / 1000), seed: q, obstacles: doc.obstacles });
          replacePose(res.q); message('Position IK found. Orientation is unconstrained.');
        })}>Solve position</button>
      </details>
    </details>
    <button className="text-button pose-reset" disabled={locked} title="Load the reference pose in the preview; does not move the robot"
      onClick={() => replacePose(homePose(doc.tool))}>{referenceHome ? 'Reset to Home' : 'Reset ready'}</button>
  </div>;
}
