import React from "react";

export function JointRecordingPanel({ hardware, locked, online, api, task, setHardware,
  invalidatePlan, download, message }) {
  const recording = hardware.phase === "recording";
  const survey = hardware.survey;
  const degrees = value => value == null ? "—" : (value * 180 / Math.PI).toFixed(2);
  return <section className="hand-guiding">
    <h3>Record joint limits</h3>
    <p>Move the arm by hand. This mode only records encoder readings; it provides no
      powered support and sends no motor commands. Support the arm yourself.</p>
    <p>All seven joints are saved continuously. Planning limits, speed, and modeled
      collisions do not interrupt recording. Switching tabs does not stop it.</p>
    {hardware.recording_warning && <p role="status">{hardware.recording_warning}</p>}
    {!recording ? <button className="full" disabled={locked || !online ||
      !["ready", "fault"].includes(hardware.phase)} onClick={() => task(async () => {
        setHardware(await api("recording/start", {}));
        invalidatePlan();
        message("Recording all joint positions. Move the arm manually; samples save continuously.");
      })}>Start recording joint limits</button>
      : <button className="full" onClick={() => task(async () => {
        setHardware(await api("recording/stop", {}));
        message("Recording saved. Motor state was not changed.");
      })}>Finish recording</button>}
    {survey && <>
      <p>{recording ? "● Recording" : "Recording saved"} · {survey.samples} samples
        {survey.gap_samples > 0 ? ` · ${survey.gap_samples} samples with telemetry gaps` : ""}</p>
      <table className="guide-ranges">
        <thead><tr><th>Joint</th><th>Min °</th><th>Now °</th><th>Max °</th><th>Mark endpoint</th></tr></thead>
        <tbody>{Array.from({ length: 7 }, (_, i) => <tr key={i}>
          <th>J{i + 1}</th><td>{degrees(survey.raw_min_rad?.[i])}</td>
          <td>{degrees(survey.latest?.raw_rad?.[i])}</td><td>{degrees(survey.raw_max_rad?.[i])}</td>
          <td>{["minimum", "maximum"].map(endpoint => <button key={endpoint}
            disabled={!recording || !survey.latest?.fresh?.[i]}
            title={`Mark J${i + 1} ${endpoint} at its current angle`}
            onClick={() => task(async () => {
              setHardware(await api("recording/mark", { joint: i + 1, endpoint }));
            })}>{endpoint === "minimum" ? "Min" : "Max"}
            {survey.markers.some(m => m.joint === i + 1 && m.endpoint === endpoint) ? " ✓" : ""}
          </button>)}</td>
        </tr>)}</tbody>
      </table>
      <p>Min/max update automatically. Endpoint marks are optional. Angles are raw motor
        degrees, including J7. Nothing changes the planner limits automatically.</p>
      <a className="full" href="/api/recording/download" download>Download full recording</a>
      <button className="full" disabled={!online} onClick={() => task(async () => {
        download(`rebot-joint-limits-${survey.id}.json`, await api("recording/summary"));
      })}>Export min/max & endpoint marks</button>
    </>}
  </section>;
}
