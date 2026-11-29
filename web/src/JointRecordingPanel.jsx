import Help from "./Help.jsx";
import React, { useEffect, useRef, useState } from "react";

const degrees = value => value == null ? "—" : (value * 180 / Math.PI).toFixed(1);
const position = (value, i) => i === 6 ? `${(value * 1000).toFixed(1)} mm` : `${degrees(value)}°`;

export function JointRecordingPanel({ hardware, locked, online, api, task, setHardware,
  invalidatePlan, download, message, obstacles, recordingPreview, setRecordingPreview }) {
  const joints = Array.from({ length: hardware.motor_count ?? 7 }, (_, i) => i + 1);
  const hasGripper = joints.length === 7;
  const [proposal, setProposal] = useState(null), [confirmed, setConfirmed] = useState(false);
  const [receipt, setReceipt] = useState(null), [localError, setLocalError] = useState("");
  const review = useRef(null);
  const recording = hardware.phase === "recording", survey = hardware.survey;
  const connected = online && ["ready", "fault"].includes(hardware.phase);
  const setupAvailable = online && hardware.allowed && hardware.profile_verified &&
    hardware.phase === "ready" && hardware.recording_setup_supported;
  const complete = i => (survey?.setup_samples_per_joint?.[i] || 0) >= 6 &&
    survey.setup_max_rad[i] - survey.setup_min_rad[i] >= .05;
  const allRecorded = joints.every(j => complete(j - 1));
  useEffect(() => {
    if (!recordingPreview) { setProposal(null); setConfirmed(false); }
  }, [recordingPreview]);
  useEffect(() => () => setRecordingPreview(null), [setRecordingPreview]);
  useEffect(() => {
    if (proposal) review.current?.scrollIntoView({ block: "nearest" });
  }, [proposal?.id]);
  function run(fn) {
    return task(async () => {
      setLocalError("");
      try { await fn(); }
      catch (error) { setLocalError(error.message); throw error; }
    });
  }
  async function prepare(selectedJoints) {
    invalidatePlan();
    const result = await api(selectedJoints ? "recording/review-zero" : "recording/review", {
      obstacles, ...(selectedJoints ? { joints: selectedJoints } : {}),
    });
    setProposal(result);
    setConfirmed(false);
    setRecordingPreview(result.pose.measured);
    message(selectedJoints ? "Review the motor zeros below. Keep the supported arm still."
      : "Review the recorded limits and compare the 3D pose with the arm.");
  }
  function apply() {
    if (!confirmed || !proposal) return;
    run(async () => {
      const draft = proposal;
      invalidatePlan();
      const result = await api(draft.kind === "zero" ? "recording/zero" : "recording/apply", {
        id: draft.id, confirm: draft.kind === "zero" ? "ZERO SELECTED MOTORS" : "APPLY RECORDED FULL TRAVEL",
      });
      setHardware(result.status);
      setReceipt(result.receipt);
      message(result.warning || (draft.kind === "zero"
        ? "Motor zeros saved. Model positions and planned travel are preserved."
        : "Joint limits and references saved. Plan from the live robot when the arm is clear."));
    });
  }
  return <section className="recording-setup">
    <h3>Record joint limits</h3>
    <Help label="Recording guide">Record the full travel of all {joints.length} installed joints, then apply it to planning and the
      3D model. Support the arm and move it by hand with motors off.</Help>
    {!hardware.recording_setup_supported && <p>Reload after starting the updated Motion Studio to use recorded setup.</p>}
    {!recording && !proposal && <button className="full" disabled={locked || !connected}
      onClick={() => run(async () => {
        invalidatePlan();
        setReceipt(null);
        setHardware(await api("recording/start", {}));
        message("Recording all installed joints. Move each through its full physical travel." + (hasGripper ? " Fully close and open the empty gripper." : ""));
      })}>{survey ? "Start a new recording" : "1 · Start recording"}</button>}
    {recording && <>
      <p>No powered support. Visit both ends of every joint’s travel. Recording continues
        across tabs and does not stop at planning limits or modeled collisions.</p>
      <button className="primary full" onClick={() => run(async () => {
        const status = await api("recording/stop", {});
        setHardware(status);
        message("Recording saved. Review and apply it below.");
      })}>Finish recording</button>
    </>}
    {hardware.recording_warning && <p role="status">{hardware.recording_warning}</p>}
    {localError && <p className="error-text" role="alert">{localError}</p>}
    {survey && <>
      <p>{recording ? "Recording" : hardware.recording_applied ? "Applied to Motion Studio" : "Saved"}
        {" · "}{survey.samples.toLocaleString()} samples</p>
      <div className="setup-joints" aria-label="Recorded joint travel">
        {joints.map(j => <span key={j} className={complete(j - 1) ? "complete" : ""}>
          J{j} {complete(j - 1) ? "✓" : "· move through travel"}
        </span>)}
      </div>
      <Help label="Recorded travel">A check means movement was recorded; confirm that it covered the full travel.</Help>
      {!recording && !proposal && !hardware.recording_applied && <button className="primary full"
        disabled={locked || !setupAvailable || !allRecorded || !hardware.recording_current}
        onClick={() => run(() => prepare())}>2 · Review and apply limits</button>}
      {!recording && !hardware.recording_applied && !hardware.recording_current &&
        <p>Motor setup changed since this recording. Start a new recording to capture the current coordinates.</p>}
      {!hardware.allowed && <p>Use the hardware launcher to apply limits or zero motors.</p>}
      <details><summary>Recorded motor angles & exports</summary>
        <table className="guide-ranges"><thead><tr><th>Joint</th><th>Min °</th><th>Now °</th><th>Max °</th></tr></thead>
          <tbody>{joints.map((j, i) => <tr key={j}><th>J{j}</th>
            <td>{degrees(survey.raw_min_rad[i])}</td><td>{degrees(survey.latest?.raw_rad[i])}</td>
            <td>{degrees(survey.raw_max_rad[i])}</td></tr>)}</tbody></table>
        <Help label="Sample details">Raw motor angles for installed motors. Only fresh, healthy, motors-off samples with
          new encoder reports are used to propose limits.</Help>
        <a className="full" href="/api/recording/download" download>Download full recording</a>
        <button className="full" disabled={!online} onClick={() => run(async () => {
          download(`rebot-joint-limits-${survey.id}.json`, await api("recording/summary"));
        })}>Export recording summary</button>
      </details>
    </>}
    {proposal && <div className="setup-review" ref={review} role="region" aria-label="Review recorded setup">
      <b>{proposal.kind === "zero" ? `Zero ${proposal.joints.map(j => `J${j}`).join(", ")} here`
        : "Apply recorded joint limits"}</b>
      {proposal.kind === "limits" ? <>
        <p>Compare the 3D preview with the physical arm. These limits and references
          will become active together. {hasGripper && "J7 is nominal travel per finger, not jaw gap."}</p>
        <table className="guide-ranges"><thead><tr><th>Joint</th><th>Minimum</th><th>Maximum</th></tr></thead>
          <tbody>{joints.map((j, i) => <tr key={j}><th>J{j}</th>
            <td>{position(proposal.limits.lower[i], i)}</td><td>{position(proposal.limits.upper[i], i)}</td></tr>)}</tbody></table>
      </> : <p>This writes the selected motors’ internal zeros at the current supported pose.
        Motion Studio updates its mapping so the 3D pose, limits, and saved poses stay aligned.
        Motors remain off.</p>}
      {proposal.pose.warning && <p role="status">{proposal.pose.warning}</p>}
      <label className="setup-confirm"><input type="checkbox" checked={confirmed}
        disabled={locked} onChange={e => setConfirmed(e.target.checked)} />
        {proposal.kind === "zero" ? "The arm is supported and stationary. Write these motor zeros."
          : hasGripper ? "I recorded every joint’s full travel, fully closed/opened the empty gripper, and the 3D pose matches the arm." : "I recorded all six joints’ full travel and the 3D pose matches the arm."}
      </label>
      <button className="primary full" disabled={locked || !setupAvailable || !confirmed} onClick={apply}>
        {proposal.kind === "zero" ? "Write motor zeros" : "Apply limits and references"}
      </button>
      <button className="full" disabled={locked} onClick={() => setRecordingPreview(null)}>Cancel review</button>
      <p>Keep the arm still until saved. Review expires after five minutes.</p>
    </div>}
    {!recording && !proposal && <details><summary>Motor zeros · optional</summary>
      <Help label="About zeroing">After applying limits, zero any installed joint or all {joints.length} at the current supported pose.
        This is optional; applying the recording already sets the software references.</Help>
      <div className="zero-buttons">{joints.map(j => <button key={j}
        disabled={locked || !setupAvailable || !hardware.calibrated}
        onClick={() => run(() => prepare([j]))}>Zero J{j}</button>)}</div>
      <button className="full" disabled={locked || !setupAvailable || !hardware.calibrated}
        onClick={() => run(() => prepare(joints))}>Review zeroing all motors here</button>
    </details>}
    {receipt && <button className="full" onClick={() => download("rebot-joint-setup-receipt.json", receipt)}>
      Export setup receipt
    </button>}
  </section>;
}
