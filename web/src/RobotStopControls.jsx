import React from "react";
import { api, degrees } from "./utils.js";

export default function RobotStopControls({ hardware, setHardware, message, resumeTeaching, floating = false, recording = false }) {
  const supported = hardware.gravity?.active;
  const accuracy = hardware.playback_accuracy;
  const endpoint = accuracy?.endpoints?.at(-1);
  const action = (path, data) => api(path, data).then(setHardware).catch(e => message(e.message, true));
  // In a live session Esc halts the queue (live/halt); these buttons keep the
  // existing hard stop and release.
  const live = Boolean(hardware.live) && hardware.phase !== "support_hold";
  return <div className={floating ? "floating-stop" : "robot-stop-controls"}>
    {live && hardware.live.error && <p role="alert">{hardware.live.error}</p>}
    {supported && <>
      {!live && hardware.phase === "teaching_transition" && <p role="status">Entering hand guidance</p>}
      {!live && hardware.phase === "teaching" && <p role="status">Hand guidance active</p>}
      {!live && !hardware.teaching && hardware.phase === "running" && <p role="status">Sequence playback active</p>}
      {!live && !hardware.teaching && hardware.phase === "holding" && <p role="status">Sequence finished · holding</p>}
      {hardware.phase === "support_hold" && <p role="alert">{hardware.teaching ? "Teaching paused." : hardware.live ? "Live session stopped." : hardware.jog ? "Jogging paused." : "Sequence playback paused."} {hardware.support_health?.verified === false ? "Fixed hold requested; support is unverified." : "Fixed position hold requested."}
        {" "}{hardware.support_reason || hardware.error}
        {hardware.support_health?.issues?.length > 0 && <span> {hardware.support_health.issues.join("; ")}</span>}</p>}
      {hardware.phase === "support_hold" && hardware.timing_hold_latched && <p>
        Motion cannot resume in this session.
      </p>}
      {hardware.phase === "support_hold" && hardware.teaching && !hardware.timing_hold_latched && <>
        <button className="accent full" disabled={!hardware.teaching_resume_ready || !resumeTeaching}
          title={hardware.teaching_resume_ready ? "Return to hand guidance without releasing the motors" : "Waiting for stable, fresh held positions"}
          onClick={resumeTeaching}>Resume gravity mode</button>
      </>}
      <button className="full" disabled={hardware.phase === "support_hold"}
        title={live ? "End Live and hold position with motors on" : "Pause and hold with motors on · Esc"}
        onClick={() => action("stop", {})}>{live ? "Stop Live" : "Pause & hold position"}</button>
      <button className="danger full" title="Support the arm before double-clicking to turn off motor torque"
        onDoubleClick={() => action("release", { confirm: "RELEASE SUPPORTED ARM" })}>
        Release motors ×2
      </button>
    </>}
    {!hardware.teaching && endpoint && <p role="status" className="validation"
      title={endpoint.error_rad.map((error, i) => `J${i + 1}: ${degrees(error).toFixed(2)}°`).join(" · ")}>
      {!supported && "Previous run · "}
      {endpoint.final ? "Final pose" : "Last waypoint"} “{endpoint.name}”: largest measured error {degrees(endpoint.max_error_rad).toFixed(2)}° (J{endpoint.worst_joint}).
      {" "}Accuracy target ±{degrees(accuracy.tolerance_rad).toFixed(2)}° {endpoint.within_tolerance ? "met" : "not met"}.
    </p>}
    {!supported && <button className="danger full" disabled={hardware.phase === "disconnected" || recording}
      onClick={() => action("stop", {})}>■ Stop & disable torque{floating && <small>{live ? "ENDS LIVE SESSION" : "ESC"}</small>}</button>}
  </div>;
}
