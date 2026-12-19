import React from "react";
import { api, degrees, download } from "../utils.js";
import { TOOLS } from "../document.js";
import { JointRecordingPanel } from "../JointRecordingPanel.jsx";

const motorState = state => state === 0 ? "off" : state === 2 ? "on" :
  Number.isFinite(state) ? `state ${state}` : "unknown";

export default function HardwarePanel({
  docTool, selectTool, startTeaching, hardware, setHardware, locked, online, busy, active, recording,
  task, message, invalidatePlan, obstacles, recordingPreview, setRecordingPreview,
}) {
  const { tool = "gripper", phase, gravity, motor_count: count = 7 } = hardware;
  const disconnected = phase === "disconnected";
  const motorsOff = hardware.feedback_valid && hardware.motor_states?.length === count &&
    hardware.motor_states.every(state => state === 0);
  const watchdog = hardware.parameters?.length === count &&
    hardware.parameters.every(p => p.run_mode === 0 && p.watchdog_ms === 300);
  const changeTool = !locked && online && disconnected;
  const canSetRate = !locked && online && phase === "ready" && motorsOff;
  const load = gravity?.ready
    ? `Wrist ${Math.round(gravity.load_kg * 1000)} g · carried load ${Math.round((gravity.load?.mass_kg ?? 0) * 1000)} g`
    : gravity?.reason;

  return <>
    <label className="section-label" title="Disconnect before changing the installed motor assembly">
      Installed tool
      <select aria-label="Installed tool" value={tool} disabled={!changeTool} onChange={e => selectTool(e.target.value)}>
        {Object.entries(TOOLS).map(([id, name]) => <option key={id} value={id}>{name}</option>)}
      </select>
    </label>
    {docTool !== tool && <div className="error-text" role="alert">
      Project · {TOOLS[docTool]}
      <button className="full" title="Use the installed assembly for this project"
        disabled={locked || !online} onClick={() => selectTool(tool)}>Use installed tool</button>
    </div>}
    {hardware.error && <p className="error-text" role="alert">{hardware.error}</p>}
    {hardware.pose_warning && !recording && <p className="error-text" role="alert">{hardware.pose_warning}</p>}
    {hardware.configured && <>
      <div className="section-label">Robot <span className="hardware-phase">{phase}</span></div>
      {hardware.allowed && gravity?.ready && !active && !recording &&
        <button className="full" disabled={locked || !online || !hardware.calibrated || phase !== "ready" || docTool !== tool}
          title={disconnected ? "Connect the robot first" : docTool !== tool ? "Match the project and installed tools"
            : !hardware.calibrated ? "Record and apply joint limits first"
            : "Enable the motors for hand guidance. Pause holds position. Support the arm before release."}
          onClick={startTeaching}>Start gravity mode</button>}
      <label className="section-label"
        title={`Session only · profile ${hardware.configured_control_hz ?? "—"} Hz. Connect with all motors off to change the command rate.`}>
        Command updates
        <select aria-label="Command update rate" value={hardware.control_hz ?? 50} disabled={!canSetRate}
          onChange={e => {
            const control_hz = Number(e.target.value);
            task(async () => {
              const state = await api("control-rate", { control_hz });
              setHardware(state);
              message(`Command rate · ${state.control_hz} Hz`);
            });
          }}>
          {[50, 100, 200, 400].map(rate => <option key={rate} value={rate}>
            {rate} Hz{rate === 400 && " · no Live"}
          </option>)}
          {hardware.control_hz && ![50, 100, 200, 400].includes(hardware.control_hz) &&
            <option value={hardware.control_hz}>{hardware.control_hz} Hz</option>}
        </select>
      </label>
      <details>
        <summary>Hardware details</summary>
        <dl className="hardware-facts">
          <dt>Execution</dt><dd>{hardware.allowed ? "Enabled" : "Locked"}</dd>
          <dt>Joint setup</dt><dd>{hardware.calibrated ? "Calibrated" : "Pending"}</dd>
          <dt>Gravity</dt><dd title={load}>{gravity?.active ? "Active" : gravity?.ready ? "Ready" : "Unavailable"}</dd>
          <dt>Interface</dt><dd>RobStride · CAN 1–{count}</dd>
          <dt>Adapter</dt><dd>{hardware.adapter || "—"}</dd>
          <dt>CAN watchdog</dt><dd>{watchdog ? "300 ms · verified" : "Unverified"}</dd>
        </dl>
      </details>
      {hardware.raw && <details>
        <summary>Raw encoder angles & torque</summary>
        {!hardware.feedback_valid && <p className="telemetry-stale" role="status">Stale feedback</p>}
        <table className="guide-ranges" title={hardware.torque_feedback_note}>
          <thead><tr><th>Joint</th><th>°</th><th>N·m</th><th>°C</th><th>Motor</th></tr></thead>
          <tbody>{hardware.raw.map((angle, i) => <tr key={i}>
            <th>J{i + 1}</th><td>{degrees(angle).toFixed(1)}</td>
            <td>{hardware.torque_nm?.[i]?.toFixed(2) ?? "—"}</td>
            <td>{hardware.temperatures?.[i]?.toFixed(0) ?? "—"}</td>
            <td>{motorState(hardware.motor_states?.[i])}</td>
          </tr>)}</tbody>
        </table>
      </details>}
      <JointRecordingPanel {...{hardware, locked, online, api, task, setHardware, invalidatePlan, download,
        message, obstacles, recordingPreview, setRecordingPreview}} />
      {hardware.trace_available &&
        <button className="full" disabled={!online || active || recording || busy || (!disconnected && !motorsOff)}
          title="Export is available after all motors are off"
          onClick={() => task(async () => {
            const trace = await api("trace");
            download(`rebot-motion-trace-${trace.plan_id || "run"}.json`, trace);
            message(`Exported ${trace.summary.samples} motion samples.`);
          })}>Export motion trace</button>}
    </>}
  </>;
}
