import React, { useEffect, useLayoutEffect, useRef, useState } from "react";
import { createPortal } from "react-dom";
import { uid, poseForTool } from "../document.js";
import { poseToolChoice, poseToolContext } from "../toolScene.js";
import { deltaText } from "../live.js";
import { MAX_SEQUENCE_STEPS, DEFAULT_PUSH_N, carriedToolContext, sequenceEntries, sequenceSize,
  moveSequenceStep, removeSequenceStep, updateSequenceStep } from "../sequence.js";
import StepFields from "./StepFields.jsx";

const useClientLayoutEffect = typeof window === "undefined" ? useEffect : useLayoutEffect;

function detail(s) {
  switch (s.kind) {
    case "move": return "Pose";
    case "tool_change": return "Tool → " + (poseToolChoice(s.tool_context) === "none" ? "bare wrist" : poseToolChoice(s.tool_context));
    case "wait": return s.seconds + " s";
    case "gripper": return (s.opening * 1000).toFixed(1) + " mm";
    case "loop": return s.count + " runs";
    default: return [(s.frame === "tool" ? "Tool" : "Base"), deltaText(s.delta_xyz),
      s.dock_line ? s.name !== "Dock line" && "Dock line" : s.kind === "force_xyz" && (s.torque_nm ? s.torque_nm + " N·m" : s.force_n + " N")].filter(Boolean).join(" · ");
  }
}

export default function SequenceEditor({ doc, q, edit, locked, plan, currentStep, preview, demo, message, live, session }) {
  const [expanded, setExpanded] = useState(null);
  const [drag, setDrag] = useState(null), [announcement, announce] = useState('');
  const root = useRef(null), gesture = useRef(null), previousRects = useRef(new Map()), addedId = useRef(null);
  const latest = useRef(); latest.current = { doc, edit, locked, message };
  const reduced = () => window.matchMedia('(prefers-reduced-motion: reduce)').matches;
  const active = plan?.segments[currentStep];
  const runningPath = active?.source_path ?? [currentStep];
  const size = sequenceSize(doc.steps);

  // FLIP the remaining cards from their old positions into the new order.
  useClientLayoutEffect(() => {
    const next = new Map();
    const nodes = [...(root.current?.querySelectorAll('[data-step-id]') ?? [])];
    nodes.forEach(node => next.set(node.dataset.stepId, node.getBoundingClientRect()));
    nodes.forEach(node => {
      const rect = next.get(node.dataset.stepId), before = previousRects.current.get(node.dataset.stepId);
      if (before && !gesture.current && !reduced()) {
        const parentId = node.parentElement.closest('[data-step-id]')?.dataset.stepId;
        const parentBefore = previousRects.current.get(parentId), parentAfter = next.get(parentId);
        const delta = before.top - rect.top - (parentBefore && parentAfter ? parentBefore.top - parentAfter.top : 0);
        if (Math.abs(delta) > 1) node.animate([{ transform: `translateY(${delta}px)` }, { transform: 'translateY(0)' }],
          { duration: 220, easing: 'cubic-bezier(.2,.75,.25,1)' });
      }
    });
    previousRects.current = next;
    if (addedId.current) {
      nodes.find(node => node.dataset.stepId === addedId.current)?.scrollIntoView({ block: 'nearest', behavior: reduced() ? 'auto' : 'smooth' });
      addedId.current = null;
    }
  }, [doc.steps, drag?.target?.parentId, drag?.target?.slot]);

  function locate(x, y, moving) {
    const hit = document.elementFromPoint(x, y);
    let list = hit?.closest('[data-sequence-list]');
    if (!list || !root.current?.contains(list)) return null;
    if (moving.step.kind === 'loop') list = root.current.querySelector('[data-sequence-list="root"]');
    const parentId = list.dataset.sequenceList === 'root' ? null : list.dataset.sequenceList;
    const cards = [...list.children].filter(n => n.dataset.stepId);
    const slot = cards.findIndex(node => y < node.getBoundingClientRect().top + node.getBoundingClientRect().height / 2);
    return { parentId, slot: slot < 0 ? cards.length : slot };
  }
  function commit(moving, target) {
    const { doc: current, edit: apply, locked: disabled } = latest.current;
    if (disabled || !target) return;
    const steps = moveSequenceStep(current.steps, moving.step.id, target.parentId, target.slot);
    if (steps === current.steps) { announce('Order unchanged.'); return; }
    apply(d => ({ ...d, steps: moveSequenceStep(d.steps, moving.step.id, target.parentId, target.slot) }));
    const placed = sequenceEntries(steps).find(e => e.step.id === moving.step.id);
    announce(`Moved ${moving.step.name} to step ${placed.number}.`);
    requestAnimationFrame(() => root.current?.querySelector(`[data-drag-id="${moving.step.id}"]`)?.focus({ preventScroll: true }));
  }
  useEffect(() => {
    let frame;
    function cancel() { gesture.current = null; setDrag(null); }
    function move(event) {
      const g = gesture.current;
      if (!g || g.keyboard) return;
      if (latest.current.locked) { cancel(); return; }
      g.x = event.clientX; g.y = event.clientY;
      if (!g.started && Math.hypot(g.x - g.startX, g.y - g.startY) < 5) return;
      event.preventDefault();
      g.started = true; g.target = locate(g.x, g.y, g);
      setDrag({ ...g });
    }
    function finish() {
      const g = gesture.current;
      if (!g || g.keyboard) return;
      gesture.current = null;
      if (g.started) commit(g, g.target);
      setDrag(null);
    }
    function escape(event) {
      if (event.key === 'Escape' && gesture.current) {
        cancel(); announce('Reorder cancelled.');
      }
    }
    function scroll() {
      const g = gesture.current, panel = root.current?.querySelector('.step-scroll');
      if (g?.started && !g.keyboard && panel) {
        const rect = panel.getBoundingClientRect();
        if (g.x >= rect.left && g.x <= rect.right) {
          const speed = g.y < rect.top + 45 ? -10 : g.y > rect.bottom - 45 ? 10 : 0;
          if (speed) {
            panel.scrollTop += speed;
            g.target = locate(g.x, g.y, g); setDrag({ ...g });
          }
        }
      }
      if (gesture.current) frame = requestAnimationFrame(scroll);
    }
    function startScroll() { if (gesture.current) { cancelAnimationFrame(frame); frame = requestAnimationFrame(scroll); } }
    window.addEventListener('pointermove', move, { passive: false });
    window.addEventListener('pointerup', finish);
    window.addEventListener('pointercancel', cancel);
    window.addEventListener('blur', cancel);
    window.addEventListener('keydown', escape);
    window.addEventListener('pointerdown', startScroll);
    return () => {
      cancelAnimationFrame(frame); gesture.current = null;
      window.removeEventListener('pointermove', move); window.removeEventListener('pointerup', finish);
      window.removeEventListener('pointercancel', cancel); window.removeEventListener('blur', cancel);
      window.removeEventListener('keydown', escape); window.removeEventListener('pointerdown', startScroll);
    };
  }, []);
  useEffect(() => { if (locked) { gesture.current = null; setDrag(null); } }, [locked]);

  function start(event, entry) {
    if (locked || event.button !== 0) return;
    event.preventDefault(); event.currentTarget.focus();
    const rect = event.currentTarget.closest('[data-step-id]').getBoundingClientRect();
    gesture.current = { ...entry, startX: event.clientX, startY: event.clientY, x: event.clientX, y: event.clientY,
      offsetX: event.clientX - rect.left, offsetY: event.clientY - rect.top, width: rect.width,
      target: { parentId: entry.parentId, slot: entry.index }, started: false };
  }
  function keyboard(event, entry) {
    if (locked) return;
    const key = event.key, g = gesture.current;
    if (key === ' ' || key === 'Enter') {
      event.preventDefault(); event.stopPropagation();
      if (g?.keyboard) { gesture.current = null; commit(g, g.target); setDrag(null); }
      else {
        const next = { ...entry, keyboard: true, started: true, target: { parentId: entry.parentId, slot: entry.index } };
        gesture.current = next; setDrag(next); announce(`Moving ${entry.step.name}. Use arrows, Enter to place, Escape to cancel.`);
      }
    } else if (g?.keyboard && ['ArrowUp', 'ArrowDown', 'ArrowLeft', 'ArrowRight'].includes(key)) {
      event.preventDefault(); event.stopPropagation();
      const list = g.target.parentId === null ? doc.steps : doc.steps.find(s => s.id === g.target.parentId).steps;
      let target = { ...g.target };
      if (key === 'ArrowUp' || key === 'ArrowDown') {
        const direction = key === 'ArrowUp' ? -1 : 1;
        target.slot = Math.max(0, Math.min(list.length, target.slot + direction));
        if (target.parentId === entry.parentId && target.slot === entry.index + (direction > 0 ? 1 : 0))
          target.slot = Math.max(0, Math.min(list.length, target.slot + direction));
      }
      if (key === 'ArrowRight' && entry.step.kind !== 'loop' && target.parentId === null) {
        const loop = [list[target.slot], list[target.slot - 1]].find(s => s?.kind === 'loop');
        if (loop) target = { parentId: loop.id, slot: loop.steps.length };
      }
      if (key === 'ArrowLeft' && target.parentId !== null) target = { parentId: null, slot: doc.steps.findIndex(s => s.id === target.parentId) + 1 };
      gesture.current = { ...g, target }; setDrag({ ...g, target });
      announce(`Insert ${target.parentId ? 'inside repeat block' : 'in sequence'} at position ${target.slot + 1}.`);
    }
  }
  function change(id, patch) {
    edit(d => ({ ...d, steps: updateSequenceStep(d.steps, id, s => {
      const next = { ...s, ...patch };
      if (s.live?.baseline && (patch.delta_xyz || patch.q || patch.frame || next.slot_tilt_rad !== s.slot_tilt_rad || next.seat_push_m !== s.seat_push_m || next.peak_effort !== s.peak_effort || next.seat_overtravel_m !== s.seat_overtravel_m || next.seat_force_n !== s.seat_force_n || next.kind !== s.kind || next.dock_line !== s.dock_line || next.live?.speed !== s.live.speed ||
          next.live?.mode !== s.live.mode)) next.live = { ...next.live, baseline: null };
      return next;
    }) }));
  }
  function add(kind) {
    if (locked || size >= MAX_SEQUENCE_STEPS) return;
    const context = carriedToolContext(doc);
    const id = uid();
    let step;
    switch (kind) {
      case "loop": step = { name: "Repeat", count: 2, steps: [] }; break;
      case "wait": step = { name: "Pause", seconds: 1 }; break;
      case "move": step = { name: "Pose", q: poseForTool(q, doc.tool) }; break;
      case "delta_xyz": step = { name: "Move", delta_xyz: [0, 0, 0], frame: "tool" }; break;
      case "force_xyz": step = { name: "Push", delta_xyz: [0, 0, 0], frame: "tool", force_n: DEFAULT_PUSH_N }; break;
      case "tool_change": {
        if (!doc.tool_scene) { message("Set holder in Scene first.", true); return; }
        const to = poseToolChoice(context) === "none" ? doc.tool_scene.configuration : "none";
        step = { name: "Tool change", tool_context: poseToolContext(doc, context, to) };
        break;
      }
      case "dock": step = { name: doc.tool_scene.dock.name, q: [...doc.tool_scene.dock.q] }; kind = "move"; break;
      case "gripper": step = { name: "Gripper", opening: q[6] }; break;
      default: return;
    }
    addedId.current = id;
    setExpanded(id);
    edit(d => ({ ...d, steps: [...d.steps, { ...step, kind, id }] }));
  }
  function remove(id) {
    live.actions.deleteStep(id);
    edit(d => {
      const steps = removeSequenceStep(d.steps, id);
      return { ...d, steps, start_tool: steps.length ? d.start_tool : null };
    });
  }
  function slot(parentId, index) {
    const selected = drag?.target?.parentId === parentId && drag?.target?.slot === index;
    return <div key={`slot-${index}`} className={`sequence-slot${selected ? ' selected' : ''}`} aria-hidden="true">
      {selected && <span>Insert here</span>}
    </div>;
  }
  function list(steps, parentId = null, prefix = []) {
    const children = [slot(parentId, 0)];
    steps.forEach((s, index) => {
      const path = [...prefix, index], number = path.map(i => i + 1).join('.');
      const entry = { step: s, parentId, index, number };
      const running = session && live.tape.steps.find(item => item.id === live.track.cursor)?.sourceId === s.id;
      const isActive = running || (preview && path.every((n, i) => runningPath[i] === n));
      const open = expanded === s.id;
      const item = session && live.tape.steps.find(item => item.id === s.id);
      const results = plan?.segments.filter(segment => segment.source_path?.join(".") === path.join("."));
      const result = s.dock_line && results?.length
        ? results.reduce((a, b) => b.dock?.available_n < a.dock?.available_n ? b : a)
        : results?.[0];
      children.push(<div className={`step${s.kind === 'loop' ? ' repeat-block' : ''}${isActive ? ' highlight' : ''}${drag?.step.id === s.id ? ' drag-source' : ''}${open ? ' expanded' : ''}`}
        data-step-id={s.id} key={s.id}>
        <div className="step-header">
          <button className="step-drag-handle" data-drag-id={s.id} disabled={locked} aria-label={`Reorder step ${number}: ${s.name}`}
            title="Drag to reorder. Keyboard: Space to pick up, arrows to position, Enter to drop, Escape to cancel."
            aria-describedby="sequence-drag-help" aria-pressed={drag?.step.id === s.id}
            onPointerDown={e => start(e, entry)} onKeyDown={e => keyboard(e, entry)}>
            <svg width="10" height="16" viewBox="0 0 10 16" fill="currentColor" aria-hidden="true"><path d="M1 2h2v2H1zm6 0h2v2H7zM1 7h2v2H1zm6 0h2v2H7zM1 12h2v2H1zm6 0h2v2H7z" /></svg>
            <span className="step-index">{number}</span>
          </button>
          <button className="step-title" aria-expanded={open} title={item?.blocked || [s.name, detail(s)].join(" · ")}
            aria-label={`Edit step ${number} ${s.name}`} onClick={() => setExpanded(open ? null : s.id)}>
            <span>{s.name || "Untitled"}</span><small>{detail(s)}{s.live?.baseline && " · REC"}</small>
          </button>
          {item && !item.blocked && <button className="go" disabled={!!live.commandProblem}
            title={live.commandProblem || "Run this step now with the active tool"} aria-label={`Run step ${number} now`}
            onClick={() => live.actions.gotoStep(item.id)}>Go</button>}
          <button className="pose-action subtle" title="Remove step" aria-label={`Remove step ${number}`}
            disabled={locked} onClick={() => remove(s.id)}>×</button>
        </div>
        {open && <>
          <StepFields {...{doc, q, edit, number, locked, message, result}} step={s} change={patch => change(s.id, patch)} />
          {item && !item.blocked && <button className="text-button" title="Set the cursor here without moving the arm"
            onClick={() => live.actions.selectStep(item.id)}>Continue after this step</button>}
        </>}
        {s.kind === "loop" && list(s.steps, s.id, path)}
      </div>);
      children.push(slot(parentId, index + 1));
    });
    return <div className={`sequence-list${parentId ? ' repeat-steps' : ''}`} data-sequence-list={parentId ?? 'root'}>
      {children}{!steps.length && <div className="sequence-drop-empty">{parentId ? 'Drop steps' : 'Empty sequence'}</div>}
    </div>;
  }
  return <div ref={root} className={`sequence-editor${drag ? ' is-dragging' : ''}`}>
    <div className="sequence-toolbar">
      <strong>Sequence <small>{size}</small></strong>
      <select aria-label="Add step" value="" disabled={locked || size >= MAX_SEQUENCE_STEPS} onChange={e => add(e.target.value)}>
        <option value="" disabled>＋ Add step</option>
        <option value="move">Go to pose</option>
        <option value="delta_xyz">Move XYZ</option>
        <option value="force_xyz">Push XYZ</option>
        {doc.tool === "wingman" && doc.tool_scene && <option value="dock">Go to holder</option>}
        {doc.tool === "wingman" && <option value="tool_change">Tool change</option>}
        {doc.tool === "gripper" && <option value="gripper">Gripper action</option>}
        <option value="wait">Timed pause</option>
        <option value="loop">Repeat block</option>
      </select>
    </div>
    <span className="sr-only" id="sequence-drag-help">Drag the numbered grip to reorder. Space picks up, Up or Down chooses a slot, Right enters a repeat, Left exits, Enter places, Escape cancels.</span>
    <span className="sr-only" role="status" aria-live="polite">{announcement}</span>
    <div className="scroll step-scroll">{list(doc.steps)}
    {!doc.steps.length && <button className="text-button" disabled={locked} onClick={demo}>Load example</button>}
    </div>
    {drag && !drag.keyboard && createPortal(<div className="sequence-drag-preview" style={{ left: drag.x - drag.offsetX, top: drag.y - Math.min(drag.offsetY, 24), width: drag.width }}>
      <span>{drag.number}</span><strong>{drag.step.name}</strong>{drag.step.kind === 'loop' && <small>{drag.step.count}×</small>}
    </div>, document.body)}
  </div>;
}
