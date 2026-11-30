import React from "react";
import { api } from "../utils.js";

export default function ConnectionControls({ hardware, setHardware, locked, online, task, message, replacePose }) {
  return <div className="connection-controls" aria-label="Robot connection">
      <button
        title="Read motor positions without enabling torque"
        disabled={locked || !online || hardware.phase !== "disconnected"}
        onClick={() =>
          task(async () => {
            try {
              setHardware(await api("connect", {}));
            } catch (e) {
              throw Error(`Robot connection failed: ${e.message}`);
            }
            message("CAN connected; motors have not been enabled.");
          })
        }
      >
        Connect
      </button>
      <button
        title="Read the robot pose into the editor"
        disabled={locked || !online || !hardware.actual}
        onClick={() =>
          task(async () => {
            const h = await api("read", {});
            setHardware(h);
            if (!h.actual)
              throw Error(
                "Record and apply joint limits first",
              );
            if (h.pose_warning) throw Error(h.pose_warning);
            replacePose(h.actual);
            message(
              "Live pose captured. Plan the sequence from this start.",
            );
          })
        }
      >
        Capture live pose
      </button>
      <button
        title="Disable motors and release the CAN adapter"
        disabled={locked || !online || hardware.phase === "disconnected"}
        onClick={() => task(async () => {
          const state = await api("disconnect", {});
          setHardware(state);
          message(state.phase !== "disconnected"
            ? "Disconnect is still finishing; wait for the adapter to be released."
            : state.error?.startsWith("Disable failed:")
              ? "Adapter released, but motor disable failed. Torque state is unknown; support the arm."
              : "CAN adapter released.");
        })}
      >Disconnect</button>
  </div>;
}
