import Help from "../Help.jsx";
import React from "react";
import { api, degrees, download } from "../utils.js";
import { TOOLS } from "../document.js";
import { JointRecordingPanel } from "../JointRecordingPanel.jsx";
import RobotStopControls from "../RobotStopControls.jsx";
const motorState = (state) => state === 0 ? "off" : state === 2 ? "on" :
  Number.isFinite(state) ? `state ${state}` : "unknown";

export default function HardwarePanel({
  docTool, selectTool, startTeaching, resumeTeaching, hardware, setHardware, locked, online, busy, active, recording, task, message, invalidatePlan, obstacles, recordingPreview, setRecordingPreview,
}) {
  return (
    <>
      <label className="section-label">INSTALLED TOOL
        <select aria-label="Installed tool" value={hardware.tool ?? "gripper"}
          disabled={locked || !online || hardware.phase !== "disconnected"}
          onChange={e => selectTool(e.target.value)}>
          {Object.entries(TOOLS).map(([id, name]) => <option key={id} value={id}>{name}</option>)}
        </select>
      </label>
      <Help label="Tool details">Select the assembly fitted to the wrist while disconnected.
        {hardware.tool === "wingman" ? " J7 is absent. TCP: robot-side coupling face. Bare mechanical changer; no attached tool." : " J7 controls finger travel."}</Help>
      {docTool !== (hardware.tool ?? "gripper") && <p className="error-text">
        Project uses {TOOLS[docTool]}. Installed tool uses {TOOLS[hardware.tool ?? "gripper"]}.
        <button className="full" disabled={locked || !online || hardware.phase !== "disconnected"}
          onClick={() => selectTool(hardware.tool ?? "gripper")}>Use installed tool for this project</button>
      </p>}
      <div className="section-label">
        PHYSICAL REBOT{" "}
        <span className="hardware-phase">{hardware.phase}</span>
      </div>
      <h2 title="Dedicated MotorBridge CAN connection. Connecting reads positions without enabling motors.">Robot control <span className="help-icon">ⓘ</span></h2>
      <dl className="hardware-facts">
        <dt>Execution</dt>
        <dd>
          {hardware.allowed
            ? "Enabled at launch"
            : "Locked at launch"}
        </dd>
        <dt>Joint setup</dt>
        <dd>
          {hardware.calibrated
            ? "Ready · Seeed baseline"
            : "Record and apply limits"}
        </dd>
        <dt>Interface</dt>
        <dd>RobStride · CAN IDs 1–{hardware.motor_count ?? 7}</dd>
        <dt>Adapter</dt>
        <dd>{hardware.adapter || "Not configured"}</dd>
        <dt>CAN watchdog</dt>
        <dd>{hardware.parameters?.length === (hardware.motor_count ?? 7) && hardware.parameters.every(p => p.run_mode === 0 && p.watchdog_ms === 300)
          ? "300 ms · readback verified"
          : "Verified before each run"}</dd>
      </dl>
      <div className="section-label">GRAVITY SUPPORT</div>
      <Help label={hardware.gravity?.ready ? "Load estimate" : "Unavailable"}>{hardware.gravity?.ready
        ? `Estimated fixed wrist: ${Math.round(hardware.gravity.load_kg * 1000)} g; carried assembly: ${Math.round((hardware.gravity.load?.mass_kg ?? 0) * 1000)} g. Teaching and playback use this load and report measured position error.`
        : hardware.gravity?.reason || "Restart the controller to load the gravity support update."}</Help>
      <button className="full" disabled={locked || !online || !hardware.allowed ||
        !hardware.calibrated || !hardware.gravity?.ready || hardware.phase !== "ready" ||
        docTool !== hardware.tool}
        title="Power the arm in Seeed basic gravity mode"
        onClick={startTeaching}>Start gravity mode</button>
      <Help label="Hand guidance">Powers the arm and eases into hand guidance over half a second;
        once the state says teaching, guide the arm, then Pause &amp; hold position.
        Save robot pose in the Pose library; Resume gravity mode continues teaching.
        Release motors turns motors off. Drive or power faults can still release the arm.</Help>
      {hardware.gravity?.active && <RobotStopControls {...{ hardware, setHardware, message, resumeTeaching }} />}
      <label className="section-label">
        COMMAND UPDATES
        <select aria-label="Command update rate" value={hardware.control_hz ?? 50}
          disabled={locked || !online || hardware.phase !== "ready" || !hardware.feedback_valid ||
            hardware.motor_states?.length !== (hardware.motor_count ?? 7) || hardware.motor_states.some(Boolean)}
          onChange={e => {
            const control_hz = Number(e.target.value);
            task(async () => {
              const state = await api("control-rate", { control_hz });
              setHardware(state);
              message(`Applied ${state.control_hz} Hz command updates for this server session.`);
            });
          }}>
          <option value="50">50 Hz</option>
          <option value="100">100 Hz · evaluation</option>
          <option value="200">200 Hz · evaluation, not for Live</option>
          <option value="400">400 Hz · evaluation, not for Live</option>
          {hardware.control_hz && ![50, 100, 200, 400].includes(hardware.control_hz) &&
            <option value={hardware.control_hz}>{hardware.control_hz} Hz · loaded profile</option>}
        </select>
      </label>
      <Help label="Update rate">Applied: {hardware.control_hz ?? "—"} Hz · profile: {hardware.configured_control_hz ?? "—"} Hz.
        {" "}Changes command spacing, not motion or playback speed. Motors must be off. Session only.</Help>
      <JointRecordingPanel hardware={hardware} locked={locked} online={online}
        api={api} task={task} setHardware={setHardware}
        invalidatePlan={invalidatePlan} download={download} message={message}
        {...{ obstacles, recordingPreview, setRecordingPreview }} />
      {hardware.raw && (
        <>
        <div className="section-label">RAW ENCODER ANGLES</div>
        {hardware.feedback_valid === false && <p className="telemetry-stale">Last sampled positions · feedback is stale</p>}
        <div className="telemetry">
          {hardware.raw.map((n, i) => (
            <div key={i}>
              <span>J{i + 1}</span>
              <b>{degrees(n).toFixed(1)}°</b>
              <small>
                {hardware.temperatures?.[i]?.toFixed(0) || "—"} °C
                {" · "}{motorState(hardware.motor_states?.[i])}
              </small>
            </div>
          ))}
        </div>
        </>
      )}
      {hardware.error && (
        <p className="error-text">{hardware.error}</p>
      )}
      {hardware.pose_warning && !recording && (
        <p>Connected; measured pose is outside the planning limits.
          Planned motion is blocked; joint surveying remains available. {hardware.pose_warning}</p>
      )}
      <button className="full" disabled={!online || active || recording || busy || !hardware.trace_available ||
        Boolean(hardware.motor_states?.some(state => state !== 0))}
        title="Available when every motor is off; exporting while powered can delay motor commands."
        onClick={() => task(async () => {
          const trace = await api("trace");
          download(`rebot-motion-trace-${trace.plan_id || "run"}.json`, trace);
          message(`Exported ${trace.summary.samples} motion samples for speed and smoothness comparison.`);
        })}>
        Export motion trace
      </button>

    </>
  );
}
