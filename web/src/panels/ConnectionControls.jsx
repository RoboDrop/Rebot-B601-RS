import React from "react";
import { api } from "../utils.js";
import { capturedRobotPose } from "../document.js";

export default function ConnectionControls({ hardware, docTool, setHardware, locked, online, task, message, replacePose }) {
  if (!online) return null;
  if (hardware.configured === false)
    return <span className="muted" title="The simulation server has no hardware profile">Simulation</span>;
  const disconnected = hardware.phase === "disconnected";
  // The powered session's stop and release actions live in RobotStopControls.
  if (!disconnected && !["ready", "fault"].includes(hardware.phase)) return null;
  return <div className="connection-controls" aria-label="Robot connection">
    {disconnected ? <button title="Connect telemetry with motors off" disabled={locked}
      onClick={() => task(async () => {
        setHardware(await api("connect", {}));
        message("Telemetry connected.");
      })}>Connect</button> : <>
      {hardware.calibrated && hardware.phase === "ready" && <button
        title="Load the measured pose into the editor" disabled={locked}
        onClick={() => task(async () => {
          const state = await api("read", {});
          setHardware(state);
          replacePose(capturedRobotPose(state, docTool ?? hardware.tool));
          message("Live pose captured.");
        })}>Capture</button>}
      <button title="Disable motors and release the CAN adapter" disabled={locked}
        onClick={() => task(async () => {
          const state = await api("disconnect", {});
          setHardware(state);
          if (state.error?.startsWith("Disable failed:"))
            message("Motor disable failed. Torque state unknown. Support the arm.", true);
          else message(state.phase === "disconnected" ? "Disconnected." : "Disconnecting…");
        })}>Disconnect</button>
    </>}
  </div>;
}
