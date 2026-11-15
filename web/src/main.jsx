import React, { useState, useEffect, useRef } from "react";
import { createRoot } from "react-dom/client";
import Scene from "./Scene.jsx";
import {
  HOME,
  LOW,
  HIGH,
  uid,
  loadDocument,
  validateDocument,
  sample,
  planStartSource,
  matchesPlanStart,
} from "./document.js";
import "./style.css";

const degrees = (n) => (n * 180) / Math.PI,
  radians = (n) => (n * Math.PI) / 180;
async function api(path, data) {
  const r = await fetch(
    "/api/" + path,
    data === undefined
      ? {}
      : {
          method: "POST",
          headers: { "Content-Type": "application/json" },
          body: JSON.stringify(data),
        },
  );
  const body = await r.json();
  if (!r.ok) throw Error(body.error || "Request failed");
  return body;
}
function download(name, value) {
  const url = URL.createObjectURL(
    new Blob([JSON.stringify(value, null, 2)], { type: "application/json" }),
  );
  const a = document.createElement("a");
  a.href = url;
  a.download = name;
  a.click();
  setTimeout(() => URL.revokeObjectURL(url), 1000);
}
function App() {
  const [doc, setDoc] = useState(loadDocument),
    [plan, setPlan] = useState(null),
    [time, setTime] = useState(0),
    [playing, setPlaying] = useState(false),
    [speed, setSpeed] = useState(1);
  const [busy, setBusy] = useState(false),
    [notice, setNotice] = useState(
      "Save a pose, add it to a sequence, then plan your motion.",
    ),
    [error, setError] = useState(false);
  const [tab, setTab] = useState("sequence"),
    [poseName, setPoseName] = useState("New pose"),
    [ready, setReady] = useState(false),
    [check, setCheck] = useState(null),
    [target, setTarget] = useState(["200", "0", "300"]);
  const [hardware, setHardware] = useState({ phase: "disconnected" }),
    [online, setOnline] = useState(false),
    [cameraView, setCameraView] = useState({ view: "iso" }),
    [runDialog, setRunDialog] = useState(false),
    [confirmed, setConfirmed] = useState(false),
    [runError, setRunError] = useState("");
  const [preview, setPreview] = useState(false),
    [storageError, setStorageError] = useState("");
  const revision = useRef(0),
    file = useRef(),
    tcp = useRef([0, 0, 0]),
    tcpLabel = useRef(),
    clock = useRef(0),
    executionLease = useRef(null);
  const active = ["preparing", "running", "holding", "stopping"].includes(hardware.phase),
    locked = busy || playing || active,
    startSource = planStartSource(hardware),
    startMatches = matchesPlanStart(plan, hardware.actual);
  const q =
    active && hardware.actual
      ? hardware.actual
      : preview && plan
        ? sample(plan, time)
        : doc.q;
  function message(text, bad = false) {
    setNotice(text);
    setError(bad);
  }
  function edit(fn) {
    revision.current++;
    setDoc((d) => fn(d));
    setPlan(null);
    setPreview(false);
    setTime(0);
    setPlaying(false);
    setCheck(null);
  }
  async function task(fn) {
    setBusy(true);
    try {
      await fn();
    } catch (e) {
      message(e.message, true);
    } finally {
      setBusy(false);
    }
  }
  useEffect(() => {
    try {
      localStorage.setItem("rebot-project-v1", JSON.stringify(doc));
      setStorageError("");
    } catch {
      setStorageError(
        "Local save failed. Export a project file to keep your work.",
      );
    }
  }, [doc]);
  useEffect(() => {
    let alive = true;
    async function tick() {
      try {
        const h = await api("status");
        if (alive) {
          setHardware(h);
          setOnline(true);
        }
      } catch {
        if (alive) setOnline(false);
      }
    }
    tick();
    const id = setInterval(tick, 1000);
    return () => {
      alive = false;
      clearInterval(id);
    };
  }, []);
  useEffect(() => {
    if (!active || !executionLease.current) return;
    const id = setInterval(
      () =>
        api("heartbeat", { lease: executionLease.current })
          .then(setHardware)
          .catch((e) => message(e.message, true)),
      400,
    );
    return () => clearInterval(id);
  }, [active]);
  useEffect(() => {
    if (active) {
      setPlaying(false);
      setTime(hardware.elapsed || 0);
    }
  }, [active, hardware.elapsed]);
  useEffect(() => {
    if (active || !executionLease.current ||
      !["ready", "fault"].includes(hardware.phase)) return;
    executionLease.current = null;
    setTime(hardware.elapsed || 0);
    if (hardware.error) message(hardware.error, true);
    else message(hardware.elapsed >= (plan?.duration ?? Infinity)
      ? "Sequence completed. All motors disabled."
      : "Stopped. All motors disabled.");
  }, [active, hardware.phase, hardware.error, hardware.elapsed, plan?.duration]);
  useEffect(() => {
    function key(e) {
      if (e.key === "Escape") {
        setPlaying(false);
        setRunDialog(false);
        if (active) api("stop", {}).catch(() => {});
      }
    }
    window.addEventListener("keydown", key);
    return () => window.removeEventListener("keydown", key);
  }, [active]);
  useEffect(() => {
    if (!playing || !plan) return;
    let id;
    clock.current = performance.now();
    function animate(now) {
      const dt = (now - clock.current) / 1000;
      clock.current = now;
      setTime((t) => {
        const n = Math.min(plan.duration, t + dt * speed);
        if (n === plan.duration) setPlaying(false);
        return n;
      });
      id = requestAnimationFrame(animate);
    }
    id = requestAnimationFrame(animate);
    return () => cancelAnimationFrame(id);
  }, [playing, plan, speed]);
  useEffect(() => {
    if (!online || busy || playing || active) return;
    let cancelled = false;
    const id = setTimeout(
      () =>
        api("pose", { q: doc.q, obstacles: doc.obstacles })
          .then((v) => {
            if (!cancelled) setCheck(v);
          })
          .catch(() => {}),
      500,
    );
    return () => {
      cancelled = true;
      clearTimeout(id);
    };
  }, [doc.q, doc.obstacles, online, busy, playing, active]);
  function updateJoint(i, value) {
    if (!Number.isFinite(value)) return;
    const values = [...q];
    values[i] = Math.max(LOW[i], Math.min(HIGH[i], value));
    edit((d) => ({ ...d, q: values }));
  }
  function addMove(p) {
    edit((d) => ({
      ...d,
      steps: [
        ...d.steps,
        { id: uid(), kind: "move", name: p.name, q: [...p.q] },
      ],
    }));
    message(`Added “${p.name}” to the sequence.`);
  }
  async function buildPlan() {
    const current = revision.current;
    await task(async () => {
      setPlan(null);
      setPreview(false);
      setTime(0);
      message(startSource === "live"
        ? "Reading the live robot pose and checking your sequence…"
        : "Checking the route from the editor pose…");
      const result = await api("plan", {
        start_source: startSource,
        start: doc.q,
        steps: doc.steps,
        speed: doc.speed,
        obstacles: doc.obstacles,
      });
      if (current !== revision.current) return;
      setPlan(result);
      setTime(0);
      setPreview(true);
      message(
        `Plan ready from ${result.start_source === "live" ? "live robot" : "editor pose"} · ${result.duration.toFixed(1)} s · ${result.frames.length.toLocaleString()} checked samples`,
      );
    });
  }
  function reorder(index, offset) {
    edit((d) => {
      const steps = [...d.steps];
      [steps[index], steps[index + offset]] = [
        steps[index + offset],
        steps[index],
      ];
      return { ...d, steps };
    });
  }
  function demo() {
    edit((d) => ({
      ...d,
      q: [...HOME],
      steps: [
        {
          id: uid(),
          kind: "move",
          name: "Look left",
          q: [0.55, 1.2, 1.6, 0, 0, 0, 0.025],
        },
        { id: uid(), kind: "wait", name: "Inspect", seconds: 1 },
        {
          id: uid(),
          kind: "move",
          name: "Look right",
          q: [-0.55, 1.2, 1.6, 0, 0, 0, 0.025],
        },
        { id: uid(), kind: "gripper", name: "Open gripper", opening: 0.045 },
        { id: uid(), kind: "move", name: "Ready", q: [...HOME] },
      ],
    }));
  }
  const currentStep = plan
    ? plan.segments.findIndex((s) => time >= s.start && time < s.end)
    : -1;
  return (
    <div className="app">
      <header className="header">
        <div className="brand">
          <span className="brand-icon">
            r<span>•</span>
          </span>
          <div>
            rebot <b>Motion Studio</b>
            <small>B601-RS / WORKCELL 01</small>
          </div>
        </div>
        <div className="header-center">
          <span className="dot" />{" "}
          {active ? "PHYSICAL CONTROL" : "SIMULATION WORKSPACE"}
        </div>
        <div className="header-actions">
          <button disabled={locked} onClick={() => file.current.click()}>
            ↥ Import
          </button>
          <button onClick={() => download("rebot-project.json", doc)}>
            ↧ Export project
          </button>
          <span className={"connection " + (online ? "connected" : "")}>
            {online ? "● Planner online" : "○ Planner offline"}
          </span>
        </div>
      </header>
      <input
        ref={file}
        hidden
        type="file"
        accept=".json"
        onChange={(e) => {
          const f = e.target.files[0];
          if (!f) return;
          if (f.size > 1e6) {
            message("Project file is too large", true);
            return;
          }
          f.text()
            .then((t) => {
              const parsed = validateDocument(JSON.parse(t));
              edit(() => parsed);
              message("Project imported.");
            })
            .catch((e) => message(e.message, true));
          e.target.value = "";
        }}
      />
      <main>
        <aside className="left panel">
          <div className="panel-title">
            <h2>Pose editor</h2>
            <span className="eyebrow">6 AXES + GRIPPER</span>
          </div>
          <div className="scroll">
            <div className="section-label">
              JOINT POSITION{" "}
              <button
                className="text-button"
                disabled={locked}
                onClick={() => edit((d) => ({ ...d, q: [...HOME] }))}
              >
                Reset ready ↺
              </button>
            </div>
            <div className="joint-controls">
              {q.slice(0, 6).map((v, i) => (
                <div className="joint" key={i}>
                  <div className="joint-heading">
                    <span className="joint-name">J{i + 1}</span>
                    <span className="muted">
                      {
                        [
                          "Base",
                          "Shoulder",
                          "Elbow",
                          "Wrist pitch",
                          "Wrist roll",
                          "Tool rotation",
                        ][i]
                      }
                    </span>
                    <label>
                      <input
                        aria-label={`Joint ${i + 1} degrees`}
                        type="number"
                        step="1"
                        min={degrees(LOW[i])}
                        max={degrees(HIGH[i])}
                        disabled={locked}
                        value={Number(degrees(v).toFixed(1))}
                        onChange={(e) =>
                          updateJoint(i, radians(Number(e.target.value)))
                        }
                      />
                      <span>°</span>
                    </label>
                  </div>
                  <input
                    aria-label={`Joint ${i + 1} slider`}
                    type="range"
                    min={LOW[i]}
                    max={HIGH[i]}
                    step="0.001"
                    value={v}
                    disabled={locked}
                    onChange={(e) => updateJoint(i, Number(e.target.value))}
                  />
                </div>
              ))}
            </div>
            <div className="gripper joint">
              <div className="joint-heading">
                <span className="joint-name">⇔</span>
                <span>Finger travel</span>
                <label>
                  <input
                    aria-label="Finger travel millimeters"
                    type="number"
                    min="0"
                    max="50"
                    step=".5"
                    disabled={locked}
                    value={Number((q[6] * 1000).toFixed(1))}
                    onChange={(e) =>
                      updateJoint(6, Number(e.target.value) / 1000)
                    }
                  />
                  <span>mm</span>
                </label>
              </div>
              <input
                aria-label="Gripper slider"
                type="range"
                min="0"
                max=".05"
                step=".0005"
                value={q[6]}
                disabled={locked}
                onChange={(e) => updateJoint(6, Number(e.target.value))}
              />
              <small className="muted">
                Equal travel per finger · not jaw gap
              </small>
            </div>
            <div className="tcp">
              <span className="section-label">TOOL FRAME · XYZ / MM</span>
              <strong ref={tcpLabel}>— / — / —</strong>
              <small className="muted">URDF gripper_end origin</small>
            </div>
            <details>
              <summary>Position target / inverse kinematics</summary>
              <div className="xyz">
                {["X", "Y", "Z"].map((a, i) => (
                  <label key={a}>
                    {a}
                    <input
                      aria-label={`Target ${a} millimeters`}
                      type="number"
                      value={target[i]}
                      onChange={(e) =>
                        setTarget((v) =>
                          v.map((n, j) => (j === i ? e.target.value : n)),
                        )
                      }
                    />
                  </label>
                ))}
              </div>
              <button
                className="full"
                disabled={locked || !online}
                onClick={() =>
                  task(async () => {
                    const res = await api("ik", {
                      target: target.map((n) => Number(n) / 1000),
                      seed: q,
                      obstacles: doc.obstacles,
                    });
                    edit((d) => ({ ...d, q: res.q }));
                    message("Position IK found. Orientation is unconstrained.");
                  })
                }
              >
                Solve position
              </button>
              <small className="muted">
                Orientation is free. Plan a sequence to validate the path.
              </small>
            </details>
            <div className="save-pose">
              <input
                aria-label="Pose name"
                placeholder="Name this pose"
                maxLength="80"
                value={poseName}
                onChange={(e) => setPoseName(e.target.value)}
              />
              <button
                className="accent"
                disabled={locked || !poseName.trim() || doc.poses.length >= 200}
                onClick={() => {
                  edit((d) => ({
                    ...d,
                    poses: [
                      ...d.poses,
                      { id: uid(), name: poseName.trim(), q: [...q] },
                    ],
                  }));
                  message(`Saved “${poseName.trim()}”.`);
                }}
              >
                ＋ Save pose
              </button>
            </div>
            <div className="section-label">
              POSE LIBRARY <span>{doc.poses.length} POSES</span>
            </div>
            <div className="pose-list">
              {doc.poses.map((p, i) => (
                <div className="pose-card" key={p.id}>
                  <button
                    className="pose-load"
                    disabled={locked}
                    onClick={() => edit((d) => ({ ...d, q: [...p.q] }))}
                  >
                    <span className="pose-icon">⌖</span>
                    <span>
                      {p.name}
                      <small>
                        {p.q
                          .slice(0, 3)
                          .map((n) => `${degrees(n).toFixed(0)}°`)
                          .join(" · ")}
                      </small>
                    </span>
                  </button>
                  <button
                    title={`Add ${p.name} to sequence`}
                    aria-label={`Add ${p.name} to sequence`}
                    disabled={locked || doc.steps.length >= 60}
                    onClick={() => addMove(p)}
                  >
                    ＋
                  </button>
                  <button
                    className="icon subtle"
                    title={`Delete ${p.name}`}
                    aria-label={`Delete ${p.name}`}
                    disabled={locked}
                    onClick={() =>
                      edit((d) => ({
                        ...d,
                        poses: d.poses.filter((x) => x.id !== p.id),
                      }))
                    }
                  >
                    ×
                  </button>
                </div>
              ))}
            </div>
          </div>
        </aside>
        <section className="workspace">
          <div className="viewport">
            <Scene
              q={q}
              plan={plan}
              obstacles={doc.obstacles}
              cameraView={cameraView}
              onReady={(ok, err) => {
                setReady(ok);
                if (err) message("Robot model could not load: " + err, true);
              }}
              onTcp={(xyz) => {
                tcp.current = xyz;
                if (tcpLabel.current)
                  tcpLabel.current.textContent = xyz
                    .map((n) => (n * 1000).toFixed(1))
                    .join(" / ");
              }}
            />
            <div className="view-heading">
              <span className="eyebrow">DIGITAL TWIN</span>
              <h1>Rebot B601-RS</h1>
              <div className="view-caption">
                {ready
                  ? "Six-axis arm · parallel gripper"
                  : "Loading official robot model…"}
              </div>
            </div>
            <div className="view-status">
              <span
                className={"status-dot " + (check?.collision ? "bad" : "")}
              />
              {check?.collision
                ? "Pose in collision"
                : check
                  ? "Pose checked"
                  : "Editing pose"}
              <small>{check?.collision || "Official RS geometry"}</small>
            </div>
            <div className="view-tools">
              {["iso", "front", "top"].map((v) => (
                <button
                  key={v}
                  aria-label={`${v} camera view`}
                  onClick={() => setCameraView({ view: v })}
                >
                  {v === "iso"
                    ? "◇ Isometric"
                    : v === "front"
                      ? "▣ Front"
                      : "⊞ Top"}
                </button>
              ))}
            </div>
            <div className="view-legend">
              <span>
                <i /> Planned TCP path
              </span>
              <span>Grid 50 mm</span>
              <span>Drag to orbit · scroll to zoom</span>
            </div>
          </div>
          <section className="timeline panel">
            <div className="timeline-header">
              <div>
                <span className="eyebrow">MOTION PREVIEW</span>
                <h2>
                  {plan ? "Trajectory ready" : "Your motion, before it moves"}
                </h2>
              </div>
              <div className="metrics">
                <span>
                  {plan ? plan.duration.toFixed(1) : "—"}
                  <small>SECONDS</small>
                </span>
                <span>
                  {doc.steps.length}
                  <small>STEPS</small>
                </span>
                <span>
                  {plan ? plan.frames.length.toLocaleString() : "—"}
                  <small>SAMPLES</small>
                </span>
              </div>
            </div>
            <div className="timeline-track">
              {plan ? (
                plan.segments.map((s, i) => (
                  <button
                    key={i}
                    className={
                      "timeline-segment " + (currentStep === i ? "current" : "")
                    }
                    style={{ flex: Math.max(0.4, s.end - s.start) }}
                    title={`${s.name} · ${s.method}`}
                    onClick={() => {
                      setTime(s.start);
                      setPreview(true);
                      setPlaying(false);
                    }}
                  >
                    <small>{String(i + 1).padStart(2, "0")}</small>
                    <span>{s.name}</span>
                  </button>
                ))
              ) : (
                <div className="empty-track">
                  Build a sequence to see its timed trajectory here.
                </div>
              )}
            </div>
            <input
              className="scrubber"
              aria-label="Trajectory time"
              type="range"
              min="0"
              max={plan?.duration || 1}
              step=".01"
              value={time}
              disabled={!plan || active}
              onChange={(e) => {
                setTime(Number(e.target.value));
                setPreview(true);
                setPlaying(false);
              }}
            />
            <div className="playback">
              <div>
                <button
                  aria-label="Rewind preview"
                  disabled={!plan || active}
                  onClick={() => {
                    setTime(0);
                    setPlaying(false);
                    setPreview(true);
                  }}
                >
                  ↤
                </button>
                <button
                  className="play"
                  disabled={!plan || active}
                  onClick={() => {
                    if (time >= plan.duration) setTime(0);
                    setPreview(true);
                    setPlaying((v) => !v);
                  }}
                >
                  {playing ? "Ⅱ Pause" : "▶ Play preview"}
                </button>
                <span className="timecode">
                  {time.toFixed(1)} / {(plan?.duration || 0).toFixed(1)} s
                </span>
              </div>
              <label>
                Preview speed{" "}
                <select
                  aria-label="Preview speed"
                  value={speed}
                  onChange={(e) => setSpeed(Number(e.target.value))}
                >
                  {[0.25, 0.5, 1, 2].map((v) => (
                    <option key={v} value={v}>
                      {v}×
                    </option>
                  ))}
                </select>
              </label>
            </div>
          </section>
        </section>
        <aside className="right panel">
          <nav className="tabs">
            {["sequence", "scene", "hardware"].map((t) => (
              <button
                className={tab === t ? "active" : ""}
                key={t}
                onClick={() => setTab(t)}
              >
                {t}
              </button>
            ))}
          </nav>
          <div className="scroll right-body">
            {tab === "sequence" && (
              <>
                <div className="section-label">
                  SEQUENCE BUILDER <span>{doc.steps.length}/60</span>
                </div>
                <input
                  className="sequence-name"
                  aria-label="Sequence name"
                  value={doc.name}
                  maxLength="80"
                  disabled={locked}
                  onChange={(e) =>
                    edit((d) => ({ ...d, name: e.target.value }))
                  }
                />
                <p className="muted intro">
                  Arrange poses and actions in the order you want the arm to
                  follow.
                </p>
                <div className="add-actions">
                  <button
                    disabled={locked || doc.steps.length >= 60}
                    onClick={() =>
                      edit((d) => ({
                        ...d,
                        steps: [
                          ...d.steps,
                          { id: uid(), kind: "wait", name: "Wait", seconds: 1 },
                        ],
                      }))
                    }
                  >
                    ＋ Wait
                  </button>
                  <button
                    disabled={locked || doc.steps.length >= 60}
                    onClick={() =>
                      edit((d) => ({
                        ...d,
                        steps: [
                          ...d.steps,
                          {
                            id: uid(),
                            kind: "gripper",
                            name: "Gripper",
                            opening: q[6],
                          },
                        ],
                      }))
                    }
                  >
                    ＋ Gripper
                  </button>
                  <button
                    disabled={locked || doc.steps.length >= 60}
                    onClick={() =>
                      addMove({ name: poseName.trim() || "Current pose", q })
                    }
                  >
                    ＋ Pose
                  </button>
                </div>
                {!doc.steps.length ? (
                  <div className="empty-sequence">
                    <span>⌁</span>
                    <h3>A little choreography.</h3>
                    <p>
                      Add a saved pose with ＋ to start building your sequence.
                    </p>
                    <button disabled={locked} onClick={demo}>
                      Load example sequence ↗
                    </button>
                  </div>
                ) : (
                  <div className="steps">
                    {doc.steps.map((s, i) => (
                      <div
                        className={
                          "step " +
                          (currentStep === i && preview ? "highlight" : "")
                        }
                        key={s.id}
                      >
                        <div className="step-header">
                          <span className="step-index">
                            {String(i + 1).padStart(2, "0")}
                          </span>
                          <div>
                            <input
                              aria-label={`Step ${i + 1} name`}
                              value={s.name}
                              maxLength="80"
                              disabled={locked}
                              onChange={(e) =>
                                edit((d) => ({
                                  ...d,
                                  steps: d.steps.map((x) =>
                                    x.id === s.id
                                      ? { ...x, name: e.target.value }
                                      : x,
                                  ),
                                }))
                              }
                            />
                            <small>
                              {s.kind === "move"
                                ? "JOINT MOVE"
                                : s.kind === "wait"
                                  ? "DWELL"
                                  : "GRIPPER"}
                            </small>
                          </div>
                          <button
                            className="icon subtle"
                            title="Remove step"
                            aria-label={`Remove step ${i + 1}`}
                            disabled={locked}
                            onClick={() =>
                              edit((d) => ({
                                ...d,
                                steps: d.steps.filter((x) => x.id !== s.id),
                              }))
                            }
                          >
                            ×
                          </button>
                        </div>
                        <div className="step-detail">
                          {s.kind === "move" ? (
                            <span>
                              {s.q
                                .slice(0, 3)
                                .map((n) => `${degrees(n).toFixed(0)}°`)
                                .join(" / ")}
                            </span>
                          ) : (
                            <label>
                              {s.kind === "wait" ? "Duration" : "Finger travel"}{" "}
                              <input
                                aria-label={`Step ${i + 1} ${s.kind === "wait" ? "seconds" : "millimeters"}`}
                                type="number"
                                min={s.kind === "wait" ? 0.05 : 0}
                                max={s.kind === "wait" ? 30 : 50}
                                step={s.kind === "wait" ? 0.1 : 0.5}
                                disabled={locked}
                                value={
                                  s.kind === "wait"
                                    ? s.seconds
                                    : s.opening * 1000
                                }
                                onChange={(e) => {
                                  const n = Number(e.target.value);
                                  if (
                                    n < (s.kind === "wait" ? 0.05 : 0) ||
                                    n > (s.kind === "wait" ? 30 : 50)
                                  )
                                    return;
                                  edit((d) => ({
                                    ...d,
                                    steps: d.steps.map((x) =>
                                      x.id === s.id
                                        ? {
                                            ...x,
                                            ...(s.kind === "wait"
                                              ? { seconds: n }
                                              : { opening: n / 1000 }),
                                          }
                                        : x,
                                    ),
                                  }));
                                }}
                              />{" "}
                              {s.kind === "wait" ? "s" : "mm"}
                            </label>
                          )}
                          <div>
                            <button
                              aria-label={`Move step ${i + 1} up`}
                              disabled={locked || i === 0}
                              onClick={() => reorder(i, -1)}
                            >
                              ↑
                            </button>
                            <button
                              aria-label={`Move step ${i + 1} down`}
                              disabled={locked || i === doc.steps.length - 1}
                              onClick={() => reorder(i, 1)}
                            >
                              ↓
                            </button>
                          </div>
                        </div>
                      </div>
                    ))}
                  </div>
                )}
                <div className="planning-note">
                  <p><b>Plan start: {startSource === "live" ? "live robot position" : "editor pose"}</b><br />
                    {startSource === "live"
                      ? "Read when you plan. Editing and saving target poses does not change where the robot starts."
                      : "Connect the robot to plan from its measured position."}
                  </p>
                </div>
                <div className="sequence-options">
                  <div className="section-label">
                    MOTION SPEED <b>{Math.round(doc.speed * 100)}%</b>
                  </div>
                  <input
                    aria-label="Motion speed"
                    type="range"
                    min=".05"
                    max="1"
                    step=".05"
                    value={doc.speed}
                    disabled={locked}
                    onChange={(e) =>
                      edit((d) => ({ ...d, speed: Number(e.target.value) }))
                    }
                  />
                  <small className="muted">
                    {degrees(0.25 * doc.speed).toFixed(1)}°/s joint limit ·
                    quintic easing
                  </small>
                </div>
                <div className="planning-note">
                  <span>◈</span>
                  <p>
                    Routes checked against the arm, floor, and enabled
                    obstacles. A detour is searched when needed.
                  </p>
                </div>
                <button
                  className="primary full"
                  disabled={locked || !doc.steps.length || !online || !ready}
                  onClick={buildPlan}
                >
                  {busy ? "Planning…" : "◇ Plan sequence"}
                  <span>↗</span>
                </button>
                {plan && (
                  <>
                    <p className="validation">✓ {plan.validation}</p>
                    <button
                      className="full"
                      onClick={() =>
                        download("rebot-trajectory.json", {
                          ...plan,
                          model: "B601-RS",
                          units: "joint radians / finger meters / seconds",
                        })
                      }
                    >
                      Export trajectory
                    </button>
                  </>
                )}
                <button
                  className="text-button clear"
                  disabled={locked || !doc.steps.length}
                  onClick={() => edit((d) => ({ ...d, steps: [] }))}
                >
                  Clear sequence
                </button>
              </>
            )}
            {tab === "scene" && (
              <>
                <div className="section-label">WORKCELL OBSTACLES</div>
                <h2>Make space for motion.</h2>
                <p className="muted intro">
                  Add boxes for equipment or keep-out areas. Dimensions and
                  positions are in millimeters.
                </p>
                <button
                  className="full"
                  disabled={locked || doc.obstacles.length >= 20}
                  onClick={() =>
                    edit((d) => ({
                      ...d,
                      obstacles: [
                        ...d.obstacles,
                        {
                          id: uid(),
                          name: `Box ${d.obstacles.length + 1}`,
                          enabled: true,
                          center: [0.35, 0, 0.12],
                          size: [0.12, 0.18, 0.24],
                        },
                      ],
                    }))
                  }
                >
                  ＋ Add box obstacle
                </button>
                {doc.obstacles.map((b) => (
                  <div className="obstacle" key={b.id}>
                    <div className="obstacle-header">
                      <label>
                        <input
                          aria-label={`Enable ${b.name}`}
                          type="checkbox"
                          checked={b.enabled}
                          disabled={locked}
                          onChange={(e) =>
                            edit((d) => ({
                              ...d,
                              obstacles: d.obstacles.map((x) =>
                                x.id === b.id
                                  ? { ...x, enabled: e.target.checked }
                                  : x,
                              ),
                            }))
                          }
                        />
                        {b.name}
                      </label>
                      <button
                        aria-label={`Remove ${b.name}`}
                        disabled={locked}
                        onClick={() =>
                          edit((d) => ({
                            ...d,
                            obstacles: d.obstacles.filter((x) => x.id !== b.id),
                          }))
                        }
                      >
                        ×
                      </button>
                    </div>
                    {["center", "size"].map((key) => (
                      <div key={key}>
                        <small className="section-label">
                          {key === "center" ? "CENTER XYZ" : "SIZE XYZ"}
                        </small>
                        <div className="xyz">
                          {b[key].map((n, i) => (
                            <input
                              key={i}
                              aria-label={`${b.name} ${key} ${"XYZ"[i]}`}
                              type="number"
                              value={Math.round(n * 1000)}
                              disabled={locked}
                              min={key === "size" ? 5 : -3000}
                              max="3000"
                              onChange={(e) => {
                                const v = Number(e.target.value) / 1000;
                                if (
                                  !Number.isFinite(v) ||
                                  Math.abs(v) > 3 ||
                                  (key === "size" && v < 0.005)
                                )
                                  return;
                                edit((d) => ({
                                  ...d,
                                  obstacles: d.obstacles.map((x) =>
                                    x.id === b.id
                                      ? {
                                          ...x,
                                          [key]: x[key].map((k, j) =>
                                            i === j ? v : k,
                                          ),
                                        }
                                      : x,
                                  ),
                                }));
                              }}
                            />
                          ))}
                        </div>
                      </div>
                    ))}
                  </div>
                ))}
                <div className="planning-note">
                  <p>
                    Official CAD collision geometry, a 2 mm default
                    margin, and discrete path checks. Small features and the
                    physical workcell still need review.
                  </p>
                </div>
              </>
            )}
            {tab === "hardware" && (
              <>
                <div className="section-label">
                  PHYSICAL REBOT{" "}
                  <span className="hardware-phase">{hardware.phase}</span>
                </div>
                <h2>From preview to robot.</h2>
                <p className="muted intro">
                  Dedicated MotorBridge CAN connection. Connecting reads
                  positions without enabling motors.
                </p>
                <dl className="hardware-facts">
                  <dt>Execution</dt>
                  <dd>
                    {hardware.allowed
                      ? "Enabled at launch"
                      : "Locked at launch"}
                  </dd>
                  <dt>Calibration & profile</dt>
                  <dd>
                    {hardware.calibrated
                      ? "Ready · Seeed baseline"
                      : "Needs verification"}
                  </dd>
                  <dt>Interface</dt>
                  <dd>RobStride · CAN IDs 1–7</dd>
                  <dt>Adapter</dt>
                  <dd>{hardware.adapter || "Not configured"}</dd>
                  <dt>CAN watchdog</dt>
                  <dd>{hardware.parameters?.length === 7 && hardware.parameters.every(p => p.run_mode === 0 && p.watchdog_ms === 300)
                    ? "300 ms · readback verified"
                    : "Verified before each run"}</dd>
                </dl>
                <button
                  className="full"
                  disabled={locked || !online}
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
                  Connect / read positions
                </button>
                <button
                  className="full"
                  disabled={locked || !hardware.actual}
                  onClick={() =>
                    task(async () => {
                      const h = await api("read", {});
                      setHardware(h);
                      if (!h.actual)
                        throw Error(
                          "Verify the motor-to-model calibration first",
                        );
                      edit((d) => ({ ...d, q: [...h.actual] }));
                      message(
                        "Live pose captured. Plan the sequence from this start.",
                      );
                    })
                  }
                >
                  Capture live pose as start
                </button>
                <button
                  className="full"
                  disabled={locked || hardware.phase === "disconnected"}
                  onClick={() => task(async () => {
                    setHardware(await api("disconnect", {}));
                    message("Motors disabled and CAN adapter released.");
                  })}
                >Disconnect & release adapter</button>
                {hardware.raw && (
                  <div className="telemetry">
                    {hardware.raw.map((n, i) => (
                      <div key={i}>
                        <span>J{i + 1}</span>
                        <b>{degrees(n).toFixed(1)}°</b>
                        <small>
                          {hardware.temperatures?.[i]?.toFixed(0) || "—"} °C
                          {" · "}{hardware.motor_states?.[i] === 2 ? "on" : "off"}
                        </small>
                      </div>
                    ))}
                  </div>
                )}
                <div className="planning-note">
                  <p>
                    Plan from the captured pose, preview it, then execute. The
                    arm holds its final pose until stopped. Stop or loss of
                    contact disables torque; support the arm if it may fall.
                  </p>
                </div>
                {plan && !active && (
                  <div className="planning-note">
                    <p>{startMatches
                      ? "Robot position matches this plan’s start."
                      : "Robot position differs from this plan’s start. Replan from the live robot before executing."}</p>
                    {!startMatches && <button disabled={locked || startSource !== "live"} onClick={buildPlan}>
                      Replan from live pose
                    </button>}
                  </div>
                )}
                <button
                  className="primary full"
                  disabled={
                    !plan ||
                    !startMatches ||
                    locked ||
                    !hardware.allowed ||
                    !hardware.calibrated ||
                    hardware.phase !== "ready"
                  }
                  onClick={() => {
                    setConfirmed(false);
                    setRunError("");
                    setRunDialog(true);
                  }}
                >
                  Execute on Rebot ↗
                </button>
                <button
                  className="danger full"
                  disabled={hardware.phase === "disconnected"}
                  onClick={() =>
                    api("stop", {})
                      .then(setHardware)
                      .catch((e) => message(e.message, true))
                  }
                >
                  ■ Stop & disable torque
                </button>
                {hardware.error && (
                  <p className="error-text">{hardware.error}</p>
                )}
                <details>
                  <summary>Hardware setup</summary>
                  <p>
                    {hardware.configured
                      ? "This Mac has a Rebot hardware profile. Connect, capture the live pose, and plan a sequence. Only one application can own the USB CAN adapter."
                      : "Launch with start-motion-studio.command after configuring the dedicated Rebot adapter and calibrated motor profile."}
                  </p>
                  <p>
                    <a href="https://wiki.seeedstudio.com/rebot_b601_rs_getting_started/" target="_blank" rel="noreferrer">Seeed setup guide ↗</a>
                  </p>
                  <p>No physical motion is sent until you confirm Execute.</p>
                </details>
              </>
            )}
          </div>
        </aside>
      </main>
      <footer>
        <div className={error ? "notice error" : "notice"} role="status">
          <span>{error ? "!" : "●"}</span>
          {storageError || notice}
        </div>
        <span>
          {active
            ? `${hardware.phase.toUpperCase()} · ${hardware.elapsed?.toFixed(1)} s`
            : "LOCAL WORKSPACE · " +
              (storageError ? "SAVE FAILED" : "AUTOSAVED")}
        </span>
      </footer>
      {active && (
        <button
          className="floating-stop"
          onClick={() =>
            api("stop", {})
              .then(setHardware)
              .catch((e) => message(e.message, true))
          }
        >
          ■ STOP ROBOT <small>DISABLE TORQUE · ESC</small>
        </button>
      )}
      {runDialog && (
        <div className="modal-backdrop">
          <section
            className="modal"
            role="dialog"
            aria-modal="true"
            aria-labelledby="run-title"
          >
            <span className="eyebrow">PHYSICAL EXECUTION</span>
            <h2 id="run-title">Run this sequence on Rebot?</h2>
            <p>
              {doc.name} · {plan.duration.toFixed(1)} seconds ·{" "}
              {doc.steps.length} steps
            </p>
            <p>
              The arm will move from the measured start pose and hold at the
              final pose. Stop disables torque.
            </p>
            {runError && <p className="error-text" role="alert">{runError}</p>}
            <label className="confirm">
              <input
                type="checkbox"
                checked={confirmed}
                onChange={(e) => setConfirmed(e.target.checked)}
              />
              I previewed this path, verified the calibration, cleared the
              workcell, and have the physical power cutoff ready.
            </label>
            <div className="modal-actions">
              <button onClick={() => setRunDialog(false)}>Cancel</button>
              {runError && <button disabled={busy} onClick={() => {
                setRunDialog(false);
                buildPlan();
              }}>Replan sequence</button>}
              <button
                className="primary"
                disabled={!confirmed || busy || !startMatches}
                onClick={() =>
                  task(async () => {
                    setRunError("");
                    let result;
                    try {
                      result = await api("execute", {
                        plan_id: plan.id,
                        confirm: "EXECUTE ON REBOT",
                      });
                    } catch (e) {
                      setRunError(e.message);
                      throw e;
                    }
                    executionLease.current = result.lease;
                    setHardware(result);
                    setRunDialog(false);
                    setTab("hardware");
                    message("Physical run started. Keep this page active.");
                  })
                }
              >
                Execute on Rebot
              </button>
            </div>
          </section>
        </div>
      )}
    </div>
  );
}
createRoot(document.getElementById("root")).render(<App />);
