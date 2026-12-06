import React from "react";
import { api, degrees } from "./utils.js";
import { liveStatusText } from "./live.js";

export default function RobotStopControls({ hardware, setHardware, message, resumeTeaching, floating = false, recording = false }) {
  const supported = hardware.gravity?.active;
  const accuracy = hardware.playback_accuracy;
  const endpoint = accuracy?.endpoints?.at(-1);
  const action = (path, data) => api(path, data).then(setHardware).catch(e => message(e.message, true));
  // In a live session Esc halts the queue (live/halt); these buttons keep the
  // existing hard stop and release.
  const live = Boolean(hardware.live) && hardware.phase !== "support_hold";
  return <div className={floating ? "floating-stop" : "robot-stop-controls"}>
    {live && <p role="status">Live session · {liveStatusText(hardware)}</p>}
    {supported && <>
      {!live && hardware.phase === "teaching_transition" && <p role="status">Entering hand guidance — easing into compliant control.</p>}
      {!live && hardware.phase === "teaching" && <p role="status">Hand guidance active — pause before saving a pose.</p>}
      {!live && !hardware.teaching && hardware.phase === "running" && <p role="status">Sequence playback active — following planned positions.</p>}
      {!live && !hardware.teaching && hardware.phase === "holding" && <p role="status">Sequence finished. Motors are holding the final target.</p>}
      {hardware.phase === "support_hold" && <p role="alert">{hardware.teaching ? "Teaching paused." : hardware.live ? "Live session stopped." : hardware.jog ? "Jogging paused." : "Sequence playback paused."} {hardware.support_health?.verified === false ? "Fixed hold requested; support is unverified." : "Fixed position hold requested."}
        {" "}{hardware.support_reason || hardware.error}
        {hardware.support_health?.issues?.length > 0 && <span> {hardware.support_health.issues.join("; ")}</span>}</p>}
      {hardware.phase === "support_hold" && hardware.timing_hold_latched && <p>
        Motion cannot resume in this session. Support the arm before deliberately releasing motors.
      </p>}
      {hardware.phase === "support_hold" && hardware.teaching && !hardware.timing_hold_latched && <>
        <p>Save robot pose in the Pose library, or resume to teach another position.</p>
        <button className="accent full" disabled={!hardware.teaching_resume_ready || !resumeTeaching}
          title={hardware.teaching_resume_ready ? "Return to hand guidance without releasing the motors" : "Waiting for stable, fresh held positions"}
          onClick={resumeTeaching}>Resume gravity mode</button>
      </>}
      <button className="full" disabled={hardware.phase === "support_hold"}
        onClick={() => action("stop", {})}>Pause & hold position{floating && <small>{live ? "ENDS LIVE MOTION · KEEPS MOTORS ON" : "ESC · KEEPS MOTORS ON"}</small>}</button>
      <button className="danger full" title="Turns off all motors immediately; the arm will no longer be supported by the motors"
        onDoubleClick={() => action("release", { confirm: "RELEASE SUPPORTED ARM" })}>
        Release motors{floating && <small>DISABLE TORQUE · DOUBLE CLICK</small>}
      </button>
    </>}
    {!hardware.teaching && endpoint && <p role="status" className="validation"
      title={endpoint.error_rad.map((error, i) => `J${i + 1}: ${degrees(error).toFixed(2)}°`).join(" · ")}>
      {!supported && "Previous run · "}
      {endpoint.final ? "Final pose" : "Last waypoint"} “{endpoint.name}”: largest measured error {degrees(endpoint.max_error_rad).toFixed(2)}° (J{endpoint.worst_joint}).
      {" "}Accuracy target ±{degrees(accuracy.tolerance_rad).toFixed(2)}° {endpoint.within_tolerance ? "met" : "not met"}.
      {!supported && " Recorded before motors were released; this is not a result for the current plan."}
    </p>}
    {!supported && <button className="danger full" disabled={hardware.phase === "disconnected" || recording}
      onClick={() => action("stop", {})}>■ Stop & disable torque{floating && <small>{live ? "ENDS LIVE SESSION" : "ESC"}</small>}</button>}
  </div>;
}
