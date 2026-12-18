import PoseToolEditor from './PoseToolEditor.jsx';
import React, { useEffect, useLayoutEffect, useRef, useState } from 'react';
import { createPortal } from 'react-dom';
import { MAX_SPEED, speedPercent, uid, poseForTool, LOW, HIGH, displayJointAngle, storedJointAngle } from '../document.js';
import { degrees, radians } from '../utils.js';
import NumberInput from '../NumberInput.jsx';
import { toolContext, toolContextLabel } from '../toolScene.js';
import { MAX_SEQUENCE_STEPS, MAX_LOOP_COUNT, FORCE_MOVE_MAX_FORCE_N, FORCE_MOVE_DEFAULT_FORCE_N, FORCE_MOVE_MAX_STROKE_M, carriedToolContext, sequenceEntries, sequenceSize, executedStepCount,
  moveSequenceStep, removeSequenceStep, updateSequenceStep } from '../sequence.js';

export default function SequenceEditor({ doc, q, edit, locked, plan, currentStep, preview, demo, message }) {
  const [toolEditing, setToolEditing] = useState(null);
  const [drag, setDrag] = useState(null), [announcement, announce] = useState('');
  const root = useRef(null), gesture = useRef(null), previousRects = useRef(new Map()), addedId = useRef(null);
  const latest = useRef(); latest.current = { doc, edit, locked, message };
  const reduced = () => window.matchMedia('(prefers-reduced-motion: reduce)').matches;
  const active = plan?.segments[currentStep];
  const runningPath = active?.source_path ?? [currentStep];
  const size = sequenceSize(doc.steps);

  // FLIP the remaining cards from their old positions into the new order.
  useLayoutEffect(() => {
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
      const g = gesture.current, panel = root.current?.closest('.scroll');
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
  function change(id, update) { edit(d => ({ ...d, steps: updateSequenceStep(d.steps, id, update) })); }
  function add(kind) {
    if (!['move', 'delta_xyz', 'force_xyz', 'wait', 'loop', 'gripper'].includes(kind) || locked || size >= MAX_SEQUENCE_STEPS) return;
    if (kind === 'gripper' && doc.tool !== 'gripper') return;
    const strokeTool = carriedToolContext(doc);
    const step = kind === 'loop' ? { kind, name: 'Repeat', count: 2, steps: [] } : kind === 'wait' ?
      { kind, name: 'Pause', seconds: 1 } : kind === 'move' ?
      { kind, name: 'Pose', q: poseForTool(q, doc.tool), tool_context: toolContext(doc) } : kind === 'delta_xyz' ?
      { kind, name: 'Move', delta_xyz: [0, 0, 0], tool_context: strokeTool } : kind === 'force_xyz' ?
      { kind, name: 'Force move', delta_xyz: [0, 0, 0], force_n: FORCE_MOVE_DEFAULT_FORCE_N, tool_context: strokeTool } :
      { kind: 'gripper', name: 'Gripper', opening: q[6], tool_context: toolContext(doc) };
    const id = uid(); addedId.current = id;
    edit(d => ({ ...d, steps: [...d.steps, { ...step, id }] }));
    message?.(kind === 'loop' ? 'Repeat block added. Drag steps inside and set the total number of runs.' : `Added ${step.name.toLowerCase()} to the sequence.`);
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
      const isActive = preview && path.every((n, i) => runningPath[i] === n);
      children.push(<div className={`step${s.kind === 'loop' ? ' repeat-block' : ''}${isActive ? ' highlight' : ''}${drag?.step.id === s.id ? ' drag-source' : ''}`}
        data-step-id={s.id} key={s.id}>
        <div className="step-header">
          <button className="step-drag-handle" data-drag-id={s.id} disabled={locked} aria-label={`Reorder step ${number}: ${s.name}`}
            title="Drag to reorder. Keyboard: Space to pick up, arrows to position, Enter to drop, Escape to cancel."
            aria-describedby="sequence-drag-help" aria-pressed={drag?.step.id === s.id}
            onPointerDown={e => start(e, entry)} onKeyDown={e => keyboard(e, entry)}>
            <svg width="10" height="16" viewBox="0 0 10 16" fill="currentColor" aria-hidden="true"><path d="M1 2h2v2H1zm6 0h2v2H7zM1 7h2v2H1zm6 0h2v2H7zM1 12h2v2H1zm6 0h2v2H7z" /></svg>
            <span className="step-index">{number}</span>
          </button>
          <div><input aria-label={`Step ${number} name`} value={s.name} maxLength="80" disabled={locked}
            onChange={e => change(s.id, x => ({ ...x, name: e.target.value }))} />
            <small>{s.kind === 'move' ? 'GO TO POSE' : s.kind === 'delta_xyz' ? 'MOVE · RELATIVE XYZ' : s.kind === 'force_xyz' ? 'FORCE MOVE · RELATIVE XYZ' : s.kind === 'wait' ? 'TIMED PAUSE' : s.kind === 'loop' ? 'REPEAT BLOCK' : 'GRIPPER'}</small>
          </div>
          <button className="icon subtle" title={s.kind === 'loop' ? 'Remove block and its steps (Undo restores them)' : 'Remove step'}
            aria-label={`Remove step ${number}`} disabled={locked} onClick={() => edit(d => ({ ...d, steps: removeSequenceStep(d.steps, s.id) }))}>×</button>
        </div>
        {s.kind === 'move' && <details className="sequence-joints">
          <summary>Edit pose{doc.tool === 'wingman' ? ' · from Home' : ''}</summary>
          <p className="step-tool">A pose is a place: absolute joint angles, reached by a joint move from wherever the arm is. A copy, not linked to the pose library. Editing this step does not move the robot.</p>
          <div className="sequence-joint-values">{s.q.slice(0, doc.tool === 'wingman' ? 6 : 7).map((v, i) =>
            <label key={i}>{i < 6 ? `J${i + 1} · °` : 'Finger travel · mm'}
              <NumberInput aria-label={`Step ${number} ${i < 6 ? `joint ${i + 1} degrees` : 'finger millimeters'}`}
                disabled={locked} step={i < 6 ? 1 : .5}
                min={i < 6 ? degrees(displayJointAngle(LOW[i], i, doc.tool)) : LOW[i] * 1000}
                max={i < 6 ? degrees(displayJointAngle(HIGH[i], i, doc.tool)) : HIGH[i] * 1000}
                value={Number((i < 6 ? degrees(displayJointAngle(v, i, doc.tool)) : v * 1000).toFixed(3))}
                onChange={e => {
                  if (e.target.value === '') return;
                  const value = i < 6 ? storedJointAngle(radians(Number(e.target.value)), i, doc.tool) : Number(e.target.value) / 1000;
                  if (Number.isFinite(value) && value >= LOW[i] && value <= HIGH[i])
                    change(s.id, x => ({ ...x, q: x.q.map((n, j) => j === i ? value : n) }));
                }} />
            </label>)}</div>
        </details>}
        {['delta_xyz', 'force_xyz'].includes(s.kind) && <>
          <p className="step-tool">{s.kind === 'force_xyz'
            ? 'A move with force: a straight line by X/Y/Z from wherever the previous step left the arm (not a pose), e.g. pulling the tool out of or pushing it into the holder (peak 20 mm/s). The stroke waits while the tool lags it, and the set force assists only while the tool is held back. It finishes only when the tool reaches its end and stays there as the push is released; otherwise, or after 4 s without progress, the run ends in a powered hold.'
            : 'A move is relative: a straight line by X/Y/Z in robot-base axes from wherever the previous step left the arm, tool orientation fixed. It is not a pose.'}</p>
          <div className="xyz">{['X', 'Y', 'Z'].map((axis, i) => <label key={axis}>Δ{axis} · mm
            <input type="number" aria-label={`Step ${number} delta ${axis} millimeters`}
              min={s.kind === 'force_xyz' ? -FORCE_MOVE_MAX_STROKE_M * 1000 : -1000} max={s.kind === 'force_xyz' ? FORCE_MOVE_MAX_STROKE_M * 1000 : 1000} step="1"
              disabled={locked} value={Number((s.delta_xyz[i] * 1000).toFixed(6))} onChange={e => {
                if (e.target.value === '') return;
                const value = Number(e.target.value) / 1000;
                if (Number.isFinite(value) && Math.abs(value) <= (s.kind === 'force_xyz' ? FORCE_MOVE_MAX_STROKE_M : 1))
                  change(s.id, x => ({ ...x, delta_xyz: x.delta_xyz.map((n, j) => j === i ? value : n) }));
              }} />
          </label>)}</div>
          {s.kind === 'force_xyz' && <label className="sequence-value">Force
            <input type="number" aria-label={`Step ${number} force newtons`} min="1" max={FORCE_MOVE_MAX_FORCE_N} step="1"
              disabled={locked} value={s.force_n} onChange={e => {
                const n = Number(e.target.value);
                if (Number.isFinite(n) && n >= 1 && n <= FORCE_MOVE_MAX_FORCE_N) change(s.id, x => ({ ...x, force_n: n }));
              }} /> N</label>}
          {s.kind === 'force_xyz' && <label className="sequence-value" title="Press to seat: at the end, press with the full force plus 10 N down until the tool stops at least as deep as it sat when it was picked up, then release and check it stays. Auto turns it on when this stroke ends where the tool is returned to its holder.">Press to seat
            <select aria-label={`Step ${number} press to seat`} disabled={locked}
              value={s.press === true ? 'on' : s.press === false ? 'off' : 'auto'}
              onChange={e => change(s.id, x => { const { press, ...rest } = x;
                return e.target.value === 'auto' ? rest : { ...rest, press: e.target.value === 'on' }; })}>
              <option value="auto">Auto (when returning the tool)</option>
              <option value="on">On</option>
              <option value="off">Off</option>
            </select></label>}
          {s.kind === 'force_xyz' && s.press !== false && <label className="sequence-value" title="Force for the final press only (blank: same as Force). During the press J4 may exceed its 5 N·m rating up to 8 N·m for at most 1.5 s.">Press force
            <input type="number" aria-label={`Step ${number} press force newtons`} min="1" max={FORCE_MOVE_MAX_FORCE_N} step="1"
              placeholder={String(s.force_n)} disabled={locked} value={s.press_force_n ?? ''} onChange={e => {
                if (e.target.value === '') { change(s.id, x => { const { press_force_n, ...rest } = x; return rest; }); return; }
                const n = Number(e.target.value);
                if (Number.isFinite(n) && n >= 1 && n <= FORCE_MOVE_MAX_FORCE_N) change(s.id, x => ({ ...x, press_force_n: n }));
              }} /> N</label>}
        </>}
        {['move', 'delta_xyz', 'force_xyz'].includes(s.kind) && <>
          <button className="pose-tool-button" disabled={locked} aria-label={`Tool for step ${number}`}
            onClick={() => setToolEditing(toolEditing === s.id ? null : s.id)}>{toolContextLabel(s.tool_context)} ▾</button>
          {toolEditing === s.id && <PoseToolEditor key={JSON.stringify([s.tool_context, doc.tool_scene?.dock])}
            pose={s} {...{doc, locked, edit, message}}
            close={() => setToolEditing(null)} saveTool={context => change(s.id, x => ({...x, tool_context: context}))} /> }
          <div className="step-timing"><label><input type="checkbox" aria-label={`Step ${number} custom speed`} checked={s.speed !== undefined} disabled={locked}
            onChange={e => change(s.id, x => { const { speed, ...rest } = x; return e.target.checked ? { ...x, speed: doc.speed } : rest; })} /> Step speed</label>
            {s.speed !== undefined && <label><input type="number" aria-label={`Step ${number} speed percent`}
              min={speedPercent(.05)} max="100" step="0.1" disabled={locked} value={Number(speedPercent(s.speed).toFixed(3))}
              onChange={e => { const speed = Number(e.target.value) * MAX_SPEED / 100;
                if (Number.isFinite(speed) && speed >= .05 && speed <= MAX_SPEED) change(s.id, x => ({ ...x, speed })); }} /> %</label>}
            <label title="Run this step with the hardware profile's stiffer gains (all joints), blended in over 0.3 s before it starts and out after it ends. Use it for docking and force strokes; holds and other steps keep the normal gains.">
              <input type="checkbox" aria-label={`Step ${number} stiff gains`} checked={s.stiff === true} disabled={locked}
                onChange={e => change(s.id, x => { const { stiff, ...rest } = x; return e.target.checked ? { ...rest, stiff: true } : rest; })} /> Stiff</label>
          </div>
        </>}
        {['wait', 'gripper'].includes(s.kind) && <label className="sequence-value">{s.kind === 'wait' ? 'Pause for' : 'Finger travel'}
          <input type="number" aria-label={`Step ${number} ${s.kind === 'wait' ? 'seconds' : 'millimeters'}`} disabled={locked}
            min={s.kind === 'wait' ? .05 : 0} max={s.kind === 'wait' ? 30 : 50} step={s.kind === 'wait' ? .1 : .5}
            value={s.kind === 'wait' ? s.seconds : s.opening * 1000} onChange={e => {
              const n = Number(e.target.value); if (!Number.isFinite(n) || n < (s.kind === 'wait' ? .05 : 0) || n > (s.kind === 'wait' ? 30 : 50)) return;
              change(s.id, x => ({ ...x, ...(s.kind === 'wait' ? { seconds: n } : { opening: n / 1000 }) }));
            }} /> {s.kind === 'wait' ? 's' : 'mm'}</label>}
        {s.kind === 'loop' && <>
          <label className="sequence-value">Run block <input type="number" aria-label={`Step ${number} repeat count`} min="2" max={MAX_LOOP_COUNT} step="1"
            value={s.count} disabled={locked} onChange={e => { const count = Number(e.target.value);
              if (Number.isInteger(count) && count >= 2 && count <= MAX_LOOP_COUNT) change(s.id, x => ({ ...x, count })); }} /> times</label>
          {isActive && active?.loop_iteration && <p className="step-tool">Run {active.loop_iteration} of {active.loop_count}</p>}
          {list(s.steps, s.id, path)}
        </>}
      </div>);
      children.push(slot(parentId, index + 1));
    });
    return <div className={`sequence-list${parentId ? ' repeat-steps' : ''}`} data-sequence-list={parentId ?? 'root'}>
      {children}{!steps.length && <div className="sequence-drop-empty">{parentId ? 'Drag steps here to repeat' : 'Add a pose or drag a step here'}</div>}
    </div>;
  }
  return <div ref={root} className={`sequence-editor${drag ? ' is-dragging' : ''}`}>
    <div className="sequence-toolbar"><span className="section-label">SEQUENCE <span>{executedStepCount(doc.steps)}/60 steps</span></span>
      <select aria-label="Add sequence logic" value="" disabled={locked || size >= MAX_SEQUENCE_STEPS} onChange={e => add(e.target.value)}>
        <option value="" disabled>＋ Add logic</option><option value="wait">Timed pause</option><option value="loop">Repeat block</option>
        <option value="move">Go to pose</option><option value="delta_xyz">Move (relative XYZ)</option><option value="force_xyz">Force move</option>
        {doc.tool === 'gripper' && <option value="gripper">Gripper action</option>}
      </select>
    </div>
    <span className="sr-only" id="sequence-drag-help">Drag the numbered grip to reorder. Space picks up, Up or Down chooses a slot, Right enters a repeat, Left exits, Enter places, Escape cancels.</span>
    <span className="sr-only" role="status" aria-live="polite">{announcement}</span>
    {list(doc.steps)}
    {!doc.steps.length && <div className="empty-sequence"><h3>No steps yet</h3><p>Add saved poses with ＋.</p><button disabled={locked} onClick={demo}>Load example</button></div>}
    {drag && !drag.keyboard && createPortal(<div className="sequence-drag-preview" style={{ left: drag.x - drag.offsetX, top: drag.y - Math.min(drag.offsetY, 24), width: drag.width }}>
      <span>{drag.number}</span><strong>{drag.step.name}</strong>{drag.step.kind === 'loop' && <small>{drag.step.count}×</small>}
    </div>, document.body)}
  </div>;
}
