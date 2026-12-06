import { toolContext } from './toolScene.js';

// Editable sequence structure. Loops contain ordinary steps, not other loops.
export const MAX_SEQUENCE_STEPS = 60;
export const MAX_LOOP_COUNT = 20;
// Planner limits for force moves (TripleA Wingman: robot force <= 100 N).
export const FORCE_MOVE_MAX_FORCE_N = 100;
export const FORCE_MOVE_DEFAULT_FORCE_N = 35;
export const FORCE_MOVE_MAX_STROKE_M = 0.1;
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
  const first = sequenceEntries(doc.steps).find(({ step }) =>
    ['move', 'cartesian', 'delta_xyz', 'force_xyz'].includes(step.kind ?? 'move'))?.step;
  const context = toolContext(first?.tool_context ?? doc);
  if (context.tool === 'wingman' && !context.tool_scene && doc.tool_scene) {
    context.tool_scene = { ...structuredClone(doc.tool_scene), attachment: 'docked', loads: {} };
  }
  return context;
}
// A straight-line move carries whatever the last movement carries; it cannot
// change tools, so a new one starts from that snapshot, not the editor's.
export function carriedToolContext(doc) {
  const last = sequenceEntries(doc.steps).reverse().find(({ step }) =>
    ['move', 'cartesian', 'delta_xyz', 'force_xyz'].includes(step.kind ?? 'move') && step.tool_context)?.step;
  return last ? structuredClone(last.tool_context) : toolContext(doc);
}
export const sequenceSize = steps => sequenceEntries(steps).length;
export const executedStepCount = steps => steps.reduce((n, s) => n + (s.kind === 'loop' ? s.count * s.steps.length : 1), 0);
export function sequenceProblem(steps, tool) {
  const entries = sequenceEntries(steps);
  if (entries.some(({step}) => step.kind === 'delta_xyz' && Math.hypot(...step.delta_xyz) < 1e-6))
    return 'Enter a nonzero X/Y/Z distance for each move before planning.';
  if (entries.some(({step}) => step.kind === 'force_xyz' && Math.hypot(...step.delta_xyz) < 1e-6))
    return 'Enter the force move direction and distance before planning.';
  if (entries.some(({step}) => step.kind === 'force_xyz' && Math.hypot(...step.delta_xyz) > FORCE_MOVE_MAX_STROKE_M + 1e-9))
    return `Force moves are limited to ${FORCE_MOVE_MAX_STROKE_M * 1000} mm.`;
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
