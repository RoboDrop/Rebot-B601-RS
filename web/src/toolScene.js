import catalogue from '../../public/robot/tools/wingman/attachments/manifest.json' with { type: 'json' };
import estimates from '../../public/robot/tools/wingman/attachments/load_estimates.json' with { type: 'json' };

export { catalogue };
export const estimatedLoads = () => structuredClone(estimates.loads);
export function toolContext(doc) {
  const scene = structuredClone(doc.tool_scene ?? null);
  if (scene) scene.loads = scene.attachment === 'attached' ? { [scene.configuration]: scene.loads[scene.configuration] ?? null } : {};
  return { tool: doc.tool, tool_scene: scene };
}
export function validateToolContext(raw) {
  if (raw == null) return null; // Legacy poses stay explicitly unassigned.
  if (!raw || Object.keys(raw).sort().join() !== 'tool,tool_scene' || !['wingman', 'gripper'].includes(raw.tool))
    throw Error('Invalid saved pose tool');
  return toolContext({ tool: raw.tool, tool_scene: validateToolScene(raw.tool_scene, raw.tool) });
}
const canonical = value => Array.isArray(value) ? value.map(canonical) :
  value && typeof value === 'object' ? Object.fromEntries(Object.keys(value).sort().map(k => [k, canonical(value[k])])) : value;
export const sameToolContext = (a, b) => JSON.stringify(canonical(a)) === JSON.stringify(canonical(b));
export function installedTool(context) {
  if (context == null) return null; // Unassigned is not a confirmed bare wrist.
  const { tool, tool_scene: scene } = validateToolContext(context);
  const attached = scene?.attachment === 'attached';
  return { tool, configuration: attached ? scene.configuration : null,
    load: attached ? scene.loads[scene.configuration] ?? null : null,
    tcp_m: attached ? [...scene.tcp_m] : null };
}
export const sameInstalledTool = (a, b) => sameToolContext(installedTool(a), installedTool(b));
// Only fields that change rendered geometry. Loads/inertia never reload the model.
export function visualSceneKey(toolConfiguration, scene) {
  if (toolConfiguration !== 'wingman' || !scene) return JSON.stringify([toolConfiguration, null]);
  return JSON.stringify([toolConfiguration, scene.configuration, scene.attachment,
    (scene.dock?.q ?? []).slice(0, 6).map(Number), (scene.tcp_m ?? []).map(Number)]);
}
export function planToolScene(plan, seconds) {
  let scene = plan?.tool_scene ?? null;
  for (const change of plan?.tool_changes ?? []) {
    if (seconds < change.start) break;
    scene = change.tool_scene;
  }
  return scene;
}
export function toolContextLabel(context) {
  if (!context) return 'Tool unassigned';
  if (context.tool === 'gripper') return 'Gripper';
  const scene = context.tool_scene;
  if (!scene || scene.attachment === 'docked') return 'Wingman · no carried tool';
  const load = scene.loads[scene.configuration];
  return `${scene.configuration === 'pipette' ? 'Pipette' : 'Bare adapter'} · ${load ? (load.mass_kg*1000).toFixed(0)+' g' : 'unknown load'}`;
}
export function poseToolChoice(context) {
  if (!context) return 'unassigned';
  if (context.tool === 'gripper') return 'gripper';
  return context.tool_scene?.attachment === 'attached' ? context.tool_scene.configuration : 'none';
}
// Edit only a pose's snapshot. Never change the editor or physical installation.
export function poseToolContext(doc, saved, choice) {
  if (choice === 'unassigned') return null;
  const tool = saved?.tool ?? doc.tool;
  if (tool === 'gripper' && choice === 'gripper') return { tool, tool_scene: null };
  if (tool !== 'wingman' || !['none', 'adapter', 'pipette'].includes(choice))
    throw Error('Choose a tool for this pose’s robot configuration.');
  const scene = saved?.tool_scene ?? doc.tool_scene ?? initialToolScene(doc.poses);
  if (choice === 'none') return toolContext({ tool, tool_scene: scene ? { ...scene, attachment: 'docked' } : null });
  if (!scene) throw Error('Place the holder from a saved “docked” pose in Scene before assigning an assembly.');
  const savedScene = saved?.tool_scene;
  const load = savedScene?.loads[choice] ?? doc.tool_scene?.loads[choice] ?? estimatedLoads()[choice];
  const tipScene = [savedScene, doc.tool_scene].find(s => s?.configuration === choice);
  return validateToolContext({ tool, tool_scene: { ...scene, configuration: choice, attachment: 'attached',
    loads: { [choice]: load }, tcp_m: tipScene?.tcp_m ?? catalogue.configurations[choice].tcp_m } });
}
export function initialToolScene(poses) {
  const matches = poses.filter(p => p.name.trim().toLowerCase() === 'docked');
  if (matches.length !== 1) return null;
  return { configuration: 'adapter', attachment: 'docked',
    dock: { name: matches[0].name, q: [...matches[0].q.slice(0, 6), 0] },
    loads: estimatedLoads(), tcp_m: [...catalogue.configurations.adapter.tcp_m] };
}
export function validateToolScene(scene, tool) {
  if (scene == null) return null;
  const vector = (v, n, max) => Array.isArray(v) && v.length === n && v.every(x => Number.isFinite(x) && Math.abs(x) <= max);
  if (tool !== 'wingman' || !Object.hasOwn(catalogue.configurations, scene.configuration) ||
      !['docked', 'attached'].includes(scene.attachment) ||
      !scene.dock || typeof scene.dock.name !== 'string' || !scene.dock.name.length || scene.dock.name.length > 80 ||
      !vector(scene.dock.q, 7, 8 * Math.PI) || scene.dock.q[6] !== 0 ||
      !vector(scene.tcp_m, 3, .5) || Math.hypot(...scene.tcp_m) > .5 ||
      !scene.loads || typeof scene.loads !== 'object' || Array.isArray(scene.loads))
    throw Error('Invalid removable-tool scene');
  for (const [key, load] of Object.entries(scene.loads)) {
    if (!Object.hasOwn(catalogue.configurations, key)) throw Error('Unknown tool load');
    if (load === null) continue;
    if (!(load.mass_kg > 0 && load.mass_kg <= 5) || !vector(load.com_m, 3, .5) ||
        Math.hypot(...load.com_m) > .5 || !Array.isArray(load.inertia_kg_m2) || load.inertia_kg_m2.length !== 3 ||
        !load.inertia_kg_m2.every(row => vector(row, 3, 1)) ||
        typeof load.source !== 'string' || !load.source.trim() || load.source.length > 1000)
      throw Error('Invalid tool mass, center of mass, inertia or source');
  }
  if (scene.effort_envelope && (!vector(scene.effort_envelope.limit_nm, 6, Infinity) ||
      scene.effort_envelope.limit_nm.some(n => n <= 0) || typeof scene.effort_envelope.source !== 'string' || !scene.effort_envelope.source.trim()))
    throw Error('Invalid effort envelope or missing source');
  return structuredClone(scene);
}

export function selectAssembly(scene, configuration) {
  if (scene.attachment !== 'docked') throw Error('Return the attached tool before choosing another assembly');
  return { ...scene, configuration, tcp_m: [...catalogue.configurations[configuration].tcp_m] };
}
