import { toolContext, sameInstalledTool } from './toolScene.js';

// Editable sequence structure. Loops contain ordinary steps, not other loops.
export const MAX_SEQUENCE_STEPS = 60;
export const MAX_LOOP_COUNT = 20;
export const DEFAULT_PUSH_N = 35;
export const motionStep = step => ['move', 'delta_xyz', 'force_xyz'].includes(step.kind);
export function sequenceEntries(steps) {
  return steps.flatMap((step, index) => [
    { step, parentId: null, index, number: String(index + 1), path: [index] },
    ...(step.kind === 'loop' ? step.steps.map((child, childIndex) => ({
      step: child, parentId: step.id, index: childIndex,
      number: `${index + 1}.${childIndex + 1}`, path: [index, childIndex],
    })) : []),
  ]);
}
// The first movement declares what is already carried at sequence start.
// The editor pose supplies coordinates, not an implicit initial tool transfer.
export function sequenceStartContext(doc) {
  const entries = sequenceEntries(doc.steps);
  const first = entries.find(({ step }) =>
    ['move', 'cartesian', 'delta_xyz', 'force_xyz'].includes(step.kind ?? 'move'))?.step;
  const saved = doc.start_tool ?? first?.tool_context;
  const context = toolContext(saved?.tool === doc.tool ? saved : doc);
  // The first pickup determines which assembly rests in the single holder.
  // Preserve its taught coordinates. A later pickup must match the return.
  const pickup = entries.find(({step}) => step.kind === "tool_change")?.step.tool_context?.tool_scene;
  if (context.tool === "wingman" && context.tool_scene?.attachment !== "attached" && pickup?.attachment === "attached") {
    const dock = context.tool_scene?.dock ?? doc.tool_scene?.dock ?? pickup.dock;
    context.tool_scene = { ...structuredClone(pickup), attachment: "docked", dock: structuredClone(dock), loads: {} };
  }
  if (context.tool === 'wingman' && !context.tool_scene && doc.tool_scene) {
    context.tool_scene = { ...structuredClone(doc.tool_scene), attachment: 'docked', loads: {} };
  }
  return context;
}
// Materialize inherited snapshots only at the document boundary. Reordering,
// deleting a change and retargeting the holder all use the same forward pass.
export function inheritTools(doc) {
  const start_tool = sequenceStartContext(doc);
  let carried = start_tool;
  function visit(step) {
    if (step.kind === 'loop') return { ...step, steps: step.steps.map(visit) };
    if (step.kind === 'tool_change') carried = step.tool_context;
    return motionStep(step) ? { ...step, tool_context: carried } : step;
  }
  const declared = doc.start_tool || sequenceEntries(doc.steps).some(({step}) => motionStep(step) || step.kind === "tool_change");
  return { ...doc, start_tool: declared ? start_tool : null, steps: doc.steps.map(visit) };
}
export function carriedToolContext(doc) {
  const change = sequenceEntries(doc.steps).reverse().find(({step}) => step.kind === 'tool_change');
  return change ? structuredClone(change.step.tool_context) : sequenceStartContext(doc);
}

// Old projects declared transfers on arrival at, or departure from, a joint
// pose. Preserve its exact coordinates and expose the transfer as its own row.
export function migrateTransfers(doc, makeId) {
  const start_tool = sequenceStartContext(doc);
  let carried = start_tool;
  function visit(step) {
    if (step.kind === 'loop') return [{ ...step, steps: step.steps.flatMap(visit) }];
    const next = step.tool_context;
    if (!motionStep(step) || !next || sameInstalledTool(next, carried)) return [step];
    const dock = next.tool_scene?.dock ?? carried.tool_scene?.dock;
    const arrival = dock && step.q?.every((v, i) => Math.abs(dock.q[i] - v) < 1e-7);
    const change = { kind: 'tool_change', id: makeId(), name: 'Tool change', tool_context: next };
    carried = next;
    return arrival ? [step, change] : [change, step];
  }
  return { ...doc, start_tool: doc.steps.length ? start_tool : null, steps: doc.steps.flatMap(visit) };
}

export const planSteps = steps => steps.map(({ live, id, steps: children, ...step }) =>
  // A distinct wire kind makes older servers reject the request instead of applying a default push.
  children ? { ...step, steps: planSteps(children) } : step.dock_line ? { ...step, kind: 'dock_line' } : step);

export const sequenceSize = steps => sequenceEntries(steps).length;
export const executedStepCount = steps => steps.reduce((n, s) => n + (s.kind === 'loop' ? s.count * s.steps.length : 1), 0);
export function sequenceProblem(steps, tool) {
  const entries = sequenceEntries(steps);
  if (tool !== 'wingman' && entries.some(({step}) => step.dock_line)) return 'Dock line requires Wingman.';
  if (entries.some(({step}) => step.dock_line && Math.hypot(...step.delta_xyz) < 1e-6))
    return 'Dock line needs a direction and distance.';
  if (entries.some(({step}) => step.kind === 'delta_xyz' && Math.hypot(...step.delta_xyz) < 1e-6))
    return 'Move needs a nonzero XYZ distance.';
  if (entries.some(({step}) => step.kind === 'force_xyz' && Math.hypot(...step.delta_xyz) < 1e-6))
    return 'Push needs a direction and distance.';
  if (entries.some(({step}) => step.kind === 'tool_change' && !step.tool_context?.tool_scene))
    return 'Set the holder in Scene before changing tools.';
  if (tool === 'gripper' && entries.some(({step}) => step.kind === 'tool_change')) return 'Tool changes require Wingman.';
  if (tool === 'wingman' && entries.some(({step}) => step.kind === 'gripper')) return 'Gripper actions require J7. Remove those steps before planning with Wingman.';
  if (steps.some(s => s.kind === 'loop' && !s.steps.length)) return 'Drag at least one step into each repeat block.';
  if (executedStepCount(steps) > MAX_SEQUENCE_STEPS) return 'Repeats exceed 60 executed steps. Reduce the repeat count or remove steps.';
  return '';
}
export function updateSequenceStep(steps, id, update) {
  return steps.map(s => s.id === id ? update(s) : s.kind === 'loop' ? { ...s, steps: s.steps.map(c => c.id === id ? update(c) : c) } : s);
}
export function removeSequenceStep(steps, id) {
  return steps.filter(s => s.id !== id).map(s => s.kind === 'loop' ? { ...s, steps: s.steps.filter(c => c.id !== id) } : s);
}
// Destination is an insertion slot in the original list, before removal.
export function moveSequenceStep(steps, id, parentId, slot) {
  const source = sequenceEntries(steps).find(entry => entry.step.id === id);
  const parent = parentId === null ? null : steps.find(s => s.id === parentId && s.kind === 'loop');
  if (!source || (parentId !== null && !parent) || (parent && source.step.kind === 'loop')) return steps;
  const list = parent ? parent.steps : steps;
  if (!Number.isInteger(slot) || slot < 0 || slot > list.length) return steps;
  const index = slot - (source.parentId === parentId && source.index < slot ? 1 : 0);
  if (source.parentId === parentId && source.index === index) return steps;
  const next = removeSequenceStep(steps, id);
  const insert = items => [...items.slice(0, index), source.step, ...items.slice(index)];
  return parentId === null ? insert(next) : next.map(s => s.id === parentId ? { ...s, steps: insert(s.steps) } : s);
}
