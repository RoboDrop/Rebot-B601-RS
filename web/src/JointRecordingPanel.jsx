import React, { useEffect, useRef, useState } from "react";

const degrees = value => value == null ? "—" : (value * 180 / Math.PI).toFixed(1);
const position = (value, i) => i === 6 ? `${(value * 1000).toFixed(1)} mm` : `${degrees(value)}°`;

export function JointRecordingPanel({ hardware, locked, online, api, task, setHardware,
  invalidatePlan, download, message, obstacles, recordingPreview, setRecordingPreview }) {
  const joints = Array.from({ length: hardware.motor_count ?? 7 }, (_, i) => i + 1);
  const hasGripper = joints.length === 7;
  const [proposal, setProposal] = useState(null), [confirmed, setConfirmed] = useState(false);
  const [receipt, setReceipt] = useState(null), [localError, setLocalError] = useState("");
  const [expanded, setExpanded] = useState(false);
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
    message(selectedJoints ? "Motor zero review · keep arm supported and still" : "Full travel review · compare preview with arm");
  }
  function apply() {
    if (!confirmed || !proposal || !setupAvailable || locked) return;
    run(async () => {
      const draft = proposal;
      invalidatePlan();
      const result = await api(draft.kind === "zero" ? "recording/zero" : "recording/apply", {
        id: draft.id, confirm: draft.kind === "zero" ? "ZERO SELECTED MOTORS" : "APPLY RECORDED FULL TRAVEL",
      });
      setHardware(result.status);
      setReceipt(result.receipt);
      message(result.warning || (draft.kind === "zero" ? "Motor zeros saved." : "Joint limits and references saved."));
    });
  }
  const reviewIssue = !connected ? "Connect the robot with motors off"
    : !setupAvailable ? "Review requires the hardware launcher and a verified profile"
    : !hardware.recording_current ? "The setup changed. Record a new survey."
    : !allRecorded ? "Record full travel on all installed joints" : "";
  return <details open={expanded || recording || Boolean(proposal)} onToggle={e => setExpanded(e.currentTarget.open)}>
    <summary>Record joint limits{recording && " · recording"}</summary>
    <section className="recording-setup">
      {!recording && !proposal && <button className="full" disabled={locked || !connected}
        title={!connected ? "Connect the robot first" : "Support the arm with motors off. Move each joint through its full travel."}
        onClick={() => run(async () => {
          invalidatePlan();
          setReceipt(null);
          setHardware(await api("recording/start", {}));
          message("Recording · support the arm");
        })}>{survey ? "New recording" : "Start recording"}</button>}
      {recording && <>
        <strong title="Visit both stops of every joint by hand. Fully close and open the empty gripper if installed.">Passive recording · support the arm</strong>
        <button className="primary full" onClick={() => run(async () => {
          const status = await api("recording/stop", {});
          setHardware(status);
          message("Recording saved.");
        })}>Finish recording</button>
      </>}
      {hardware.recording_warning && <p role="status">{hardware.recording_warning}</p>}
      {localError && <p className="error-text" role="alert">{localError}</p>}
      {survey && <>
        <p>{recording ? "Recording" : hardware.recording_applied ? "Applied to Motion Studio" : "Saved"}
          {" · "}{survey.samples.toLocaleString()} samples</p>
        <div className="setup-joints" aria-label="Recorded joint travel"
          title="A check means movement was recorded. Confirm full travel separately.">
          {joints.map(j => <span key={j} className={complete(j - 1) ? "complete" : ""}>
            J{j} {complete(j - 1) ? "✓" : "—"}
          </span>)}
        </div>
        {!recording && !proposal && !hardware.recording_applied && (
          <button className="primary full" disabled={locked || Boolean(reviewIssue)}
            title={reviewIssue || "Compare the proposed limits and 3D preview with the arm"}
            onClick={() => run(() => prepare())}>Review limits</button>
        )}
        {!recording && !hardware.recording_applied && !hardware.recording_current &&
          <p className="error-text" role="alert">Recording out of date</p>}
        <details><summary>Recorded motor angles & exports</summary>
          <table className="guide-ranges"><thead><tr><th>Joint</th><th>Min °</th><th>Now °</th><th>Max °</th></tr></thead>
            <tbody>{joints.map((j, i) => <tr key={j}><th>J{j}</th>
              <td>{degrees(survey.raw_min_rad[i])}</td><td>{degrees(survey.latest?.raw_rad[i])}</td>
              <td>{degrees(survey.raw_max_rad[i])}</td></tr>)}</tbody></table>
          <a className="full" href="/api/recording/download" download>Download full recording</a>
          <button className="full" disabled={!online} onClick={() => run(async () => {
            download(`rebot-joint-limits-${survey.id}.json`, await api("recording/summary"));
          })}>Export recording summary</button>
        </details>
      </>}
      {proposal && <div className="setup-review" ref={review} role="region" aria-label="Review recorded setup">
        <b>{proposal.kind === "zero" ? `Zero ${proposal.joints.map(j => `J${j}`).join(", ")} here`
          : "Apply recorded joint limits"}</b>
        {proposal.kind === "limits" && (
          <table className="guide-ranges" title={hasGripper ? "J7 measures nominal travel per finger" : undefined}>
            <thead><tr><th>Joint</th><th>Minimum</th><th>Maximum</th></tr></thead>
            <tbody>{joints.map((j, i) => <tr key={j}><th>J{j}</th>
              <td>{position(proposal.limits.lower[i], i)}</td><td>{position(proposal.limits.upper[i], i)}</td></tr>)}</tbody></table>
        )}
        {proposal.pose.warning && <p role="status">{proposal.pose.warning}</p>}
        <button className="full" disabled={locked || !setupAvailable || confirmed}
          title={proposal.kind === "zero" ? "Keep the supported arm still. The next action writes the selected motors' internal zeros."
            : "Confirm complete travel of every joint and compare the 3D preview with the arm." +
              (hasGripper ? " Fully open and close the empty gripper." : "")}
          onClick={() => setConfirmed(true)}>
          {confirmed ? "✓ Confirmed" : proposal.kind === "zero" ? "Confirm arm supported and still"
            : hasGripper ? "Confirm full travel, gripper and pose" : "Confirm full travel and pose"}
        </button>
        <button className={proposal.kind === "zero" ? "danger full" : "primary full"}
          disabled={locked || !setupAvailable || !confirmed} onClick={apply}
          title="Hold the arm still through the write. This review expires in five minutes.">
          {proposal.kind === "zero" ? "Write motor zeros" : "Apply limits and references"}
        </button>
        <button className="full" disabled={locked} onClick={() => setRecordingPreview(null)}>Cancel review</button>
      </div>}
      {!recording && !proposal && setupAvailable && hardware.calibrated && <details>
        <summary title="Review internal motor zero writes at the current supported pose">Motor zeros</summary>
        <div className="zero-buttons">{joints.map(j => <button key={j} disabled={locked}
          onClick={() => run(() => prepare([j]))}>Review J{j}</button>)}</div>
        <button className="full" disabled={locked} onClick={() => run(() => prepare(joints))}>Review all motor zeros</button>
      </details>}
      {receipt && <button className="full" onClick={() => download("rebot-joint-setup-receipt.json", receipt)}>
        Export setup receipt
      </button>}
    </section>
  </details>;
}
