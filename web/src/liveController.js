// USB controller jogging inside a Live session. main.jsx owns it (switching
// tabs unmounts LivePanel). While connected and owning a session, every tick
// sends exactly one jog/input: the stick direction, or {} as the keepalive, so
// the server's input deadman (0.35 s) stops the arm if this loop stalls.
// Decisions that lead to motion are in live.js (liveControllerDirection).
import { useEffect, useRef, useState } from "react";
import { api } from "./utils.js";
import { ControllerInput, loadMapping } from "./controller.js";
import { liveControllerDirection, liveControllerSpeed, LIVE_JOG_SPEED } from "./live.js";

const STALE_TOKEN = "Controller belongs to a different dialog.";
const POLL_MS = 40, STALE_MS = 250, SETTLE_MS = 4000;
const typing = () => Boolean(document.activeElement?.matches?.("input, select, textarea"));
const sameSample = (a, b) => a?.connected === b?.connected && a?.error === b?.error &&
  (a?.buttons ?? []).join() === (b?.buttons ?? []).join() &&
  ["lx", "ly", "rx", "ry"].every(k => Math.abs((a?.axes?.[k] ?? 0) - (b?.axes?.[k] ?? 0)) < .02);

// latest.current (refreshed by main on every render):
// { hardware, tool, owned, keepalive, commandProblem, visible, actions: { jog, history, mark, halt, gravity, next, release } }
export function useLiveController(latest) {
  const [sample, setSample] = useState({ connected: false, buttons: [], axes: {} });
  const [connected, setConnected] = useState(false), [connecting, setConnecting] = useState(false);
  const [note, setNote] = useState({ text: "", bad: false });
  const [speed, setSpeedState] = useState(LIVE_JOG_SPEED.initial);
  const token = useRef(null), input = useRef(new ControllerInput()), mapping = useRef(loadMapping());
  const speedRef = useRef(speed), waiting = useRef(null), reading = useRef(false), sending = useRef(false);
  const tripKey = useRef(null), alive = useRef(true), lastNote = useRef("");
  const say = (text, bad = false) => {
    if (!alive.current || lastNote.current === `${bad}${text}`) return;
    lastNote.current = `${bad}${text}`;
    setNote({ text, bad });
  };
  const setSpeed = value => { speedRef.current = liveControllerSpeed(value); setSpeedState(speedRef.current); };

  // Speed changes and the release hint leave the input armed; every other button
  // drops the held stick, so a direction never carries into a halt, gravity
  // mode toggle, step or retrace (a fresh deflection is needed afterwards).
  const KEEPS_INPUT = ["slower", "faster", "reset_speed", "release_hint", "rename"];
  function handle(action, L) {
    if (!KEEPS_INPUT.includes(action)) input.current.reset();
    // Motion from a button needs the Live tab showing, as the stick does.
    const session = L.owned && (L.visible || ["pause", "release"].includes(action));
    if (action === "pause") { waiting.current = null; if (session) L.actions.halt(); }
    else if (action === "save") {
      // Brake to a settled hold first; capture only reads measured encoders.
      if (session) { waiting.current = { kind: "mark", until: performance.now() + SETTLE_MS }; say("Holding, then recording the measured pose…"); }
      else L.actions.mark();
    } else if (action === "rewind" || action === "redo") {
      if (session) { waiting.current = { kind: action, until: performance.now() + SETTLE_MS };
        say(action === "rewind" ? "Stopping, then rewinding the last movement…" : "Stopping, then redoing the movement…"); }
    } else if (action === "guide") { if (session) L.actions.gravity(); }
    else if (action === "next") { if (session) L.actions.next(); }
    else if (action === "slower") setSpeed(speedRef.current - .1);
    else if (action === "faster") setSpeed(speedRef.current + .1);
    else if (action === "reset_speed") setSpeed(LIVE_JOG_SPEED.initial);
    else if (action === "release_hint") say("Press that button again within 0.7 s to release motor torque.");
    else if (action === "release") { waiting.current = null; L.actions.release(); }
  }
  function settle(L) {
    const w = waiting.current;
    if (!w) return;
    const hw = L.hardware;
    if (!L.owned || performance.now() > w.until) {
      waiting.current = null;
      say(w.kind === "mark" ? "The arm did not settle in a hold; nothing was recorded." : "The arm did not settle; nothing was retraced.", true);
      return;
    }
    if (w.kind === "mark" ? hw.live_capture_ready === true
      : !L.commandProblem && hw.jog_stream?.stopped === true && hw.hold_settled === true) {
      waiting.current = null;
      if (w.kind === "mark") L.actions.mark();
      else L.actions.history(w.kind, speedRef.current).catch(e => say(e.message, true));
      say(w.kind === "mark" ? "" : w.kind === "rewind" ? "Rewinding the last movement." : "Redoing the movement.");
    }
  }
  async function tick() {
    if (!token.current || reading.current) return;
    reading.current = true;
    let direction = {}, actions = [];
    // A new force trip needs every input released before the stick is read, so
    // a direction held through the trip is never sent (not even this tick).
    {
      const trip = latest.current.hardware.live?.trip;
      const key = trip ? JSON.stringify([trip.item_id, trip.at_q, trip.force_n]) : null;
      if (key && key !== tripKey.current) input.current.reset();
      tripKey.current = key;
    }
    try {
      const requested = performance.now();
      const state = await api("controller/read", { token: token.current }, { signal: AbortSignal.timeout(1000) });
      if (!alive.current) return;
      setSample(previous => sameSample(previous, state) ? previous : state);
      if (!state.connected) { input.current.reset(); say(state.error || "Waiting for the USB controller…", Boolean(state.error)); }
      else if (performance.now() - requested > STALE_MS || document.hidden || !document.hasFocus() || typing()) input.current.reset();
      else ({ direction, actions } = input.current.read(state, mapping.current, latest.current.tool, performance.now()));
    } catch (e) {
      input.current.reset();
      if (e.message === STALE_TOKEN) {
        token.current = null;
        setConnected(false);
        say("The controller was taken by another window or Motion Studio restarted. Connect it again.", true);
      } else say(e.message, true);
    } finally { reading.current = false; }
    const L = latest.current;
    const trip = L.hardware.live?.trip;
    if ((trip ? JSON.stringify([trip.item_id, trip.at_q, trip.force_n]) : null) !== tripKey.current) {
      // A trip arrived while reading: drop this sample entirely.
      input.current.reset();
      direction = {}; actions = [];
    }
    for (const action of actions) handle(action, L);
    settle(L);
    // Same conditions as main's keepalive: hidden pages and non-live phases send
    // nothing (the deadman then stops motion, as designed).
    if (!L.owned || !L.keepalive || document.hidden) return;
    const decision = liveControllerDirection(direction, { commandProblem: L.commandProblem, visible: L.visible,
      waiting: waiting.current != null });
    if (decision.ignored) say(decision.ignored);
    else if (Object.keys(decision.direction).length && !waiting.current) say("Jogging · release to hold.");
    if (sending.current) return;
    sending.current = true;
    L.actions.jog(decision.direction, speedRef.current)
      .catch(e => { input.current.reset(); say(e.message, true); })
      .finally(() => { sending.current = false; });
  }
  const tickRef = useRef(tick);
  tickRef.current = tick;
  useEffect(() => {
    alive.current = true;
    const timer = setInterval(() => tickRef.current(), POLL_MS);
    const blur = () => input.current.reset();
    window.addEventListener("blur", blur);
    return () => {
      alive.current = false;
      clearInterval(timer);
      window.removeEventListener("blur", blur);
      if (token.current) api("controller/close", { token: token.current }).catch(() => {});
      token.current = null;
    };
  }, []);
  async function connect() {
    if (connecting) return;
    setConnecting(true);
    try {
      const previous = token.current;
      token.current = null;
      if (previous) await api("controller/close", { token: previous }).catch(() => {});
      const state = await api("controller/connect", {});
      if (!alive.current) { api("controller/close", { token: state.token }).catch(() => {}); return; }
      mapping.current = loadMapping(); // the controller jog dialog edits the mapping
      input.current.reset();
      waiting.current = null;
      token.current = state.token;
      setSample(state);
      setConnected(true);
      say("Controller connected. Let go of both sticks and all buttons to arm it.");
    } catch (e) {
      say(e.message === "Unknown API endpoint" ? "This Motion Studio server has no controller support; restart it after updating." : e.message, true);
    } finally { if (alive.current) setConnecting(false); }
  }
  function disconnect(text = "Controller disconnected.") {
    const previous = token.current;
    token.current = null;
    waiting.current = null;
    input.current.reset();
    setConnected(false);
    setSample({ connected: false, buttons: [], axes: {} });
    if (previous) api("controller/close", { token: previous }).catch(() => {});
    say(text);
  }
  return { sample, connected, connecting, note, speed, setSpeed, connect, disconnect,
    mapping: () => mapping.current, armed: () => input.current.neutral };
}
