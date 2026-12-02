import React, { useEffect, useRef, useState } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { applyPose, solvePose, jointGuide, gripperPose, translateTool } from "./poseInteraction.js";
import URDFLoader from "urdf-loader";
import wingmanAssets from "../../public/robot/tools/wingman/manifest.json" with { type: "json" };
import { applyJointProfile, applyJointLimits } from "./jointProfile.js";
import { api } from './utils.js';
import { catalogue, visualSceneKey } from './toolScene.js';

function disposeObject(object) {
  object.traverse((x) => {
    x.geometry?.dispose();
    if (x.material) (Array.isArray(x.material) ? x.material : [x.material]).forEach((m) => m.dispose());
  });
}
// Loaded models kept per visual scene so preview tool changes swap instantly.
const ROBOT_CACHE_SIZE = 3;

export default function Scene({
  q,
  toolConfiguration = "gripper",
  toolScene = null,
  measuredPose = false,
  setupRevision,
  plan,
  obstacles,
  cameraView,
  onReady,
  onTcp,
  onPoseChange,
  editable,
  editorRef,
  cameraLocked,
  showJointLocks = true,
  onEditStart,
  onEditEnd,
}) {
  const visualKey = visualSceneKey(toolConfiguration, toolScene);
  const tcpLink = toolConfiguration === 'wingman'
    ? (toolScene?.attachment === 'attached' ? 'tool_tcp' : 'wingman_tcp') : 'gripper_end';
  const [selection, setSelection] = useState(null);
  const toolbar = useRef(null);
  const mount = useRef(null),
    sceneRef = useRef(null),
    props = useRef({ q, measuredPose, onReady, onTcp, onPoseChange, editable, cameraLocked, showJointLocks, onEditStart, onEditEnd });
  props.current = { q, measuredPose, onReady, onTcp, onPoseChange, editable, cameraLocked, showJointLocks, onEditStart, onEditEnd };
  useEffect(() => {
    setSelection(null);
    props.current.onReady(false);
    const host = mount.current,
      scene = new THREE.Scene();
    scene.background = new THREE.Color("#171c20");
    const renderer = new THREE.WebGLRenderer({ antialias: true });
    renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFShadowMap;
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    host.appendChild(renderer.domElement);
    const camera = new THREE.PerspectiveCamera(38, 1, 0.005, 20);
    camera.up.set(0, 0, 1);
    if (sceneRef.current) {
      camera.position.copy(sceneRef.current.camera.position);
      camera.quaternion.copy(sceneRef.current.camera.quaternion);
    } else camera.position.set(0.95, -1.15, 0.85);
    const controls = new OrbitControls(camera, renderer.domElement);
    if (sceneRef.current) controls.target.copy(sceneRef.current.controls.target);
    else controls.target.set(0, 0, 0.25);
    controls.enableDamping = true;
    controls.minDistance = 0.25;
    controls.maxDistance = 4;
    controls.update();
    scene.add(new THREE.HemisphereLight(0xdce9f4, 0x707b65, 2.8));
    const sun = new THREE.DirectionalLight(0xffffff, 3.2);
    sun.position.set(0.5, -0.6, 1.8);
    sun.castShadow = true;
    sun.shadow.mapSize.set(2048, 2048);
    sun.shadow.camera.left = -1;
    sun.shadow.camera.right = 1;
    sun.shadow.camera.top = 1;
    sun.shadow.camera.bottom = -1;
    sun.shadow.normalBias = 0.001;
    scene.add(sun);
    const grid = new THREE.GridHelper(2, 40, 0x52605e, 0x343f42);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = -0.004;
    scene.add(grid);
    const axes = new THREE.AxesHelper(0.12);
    axes.position.set(-0.35, -0.35, 0.001);
    scene.add(axes);
    const pathGroup = new THREE.Group(),
      boxes = new THREE.Group();
    scene.add(pathGroup, boxes);
    const tool = new THREE.Mesh(
      new THREE.SphereGeometry(0.006, 16, 16),
      new THREE.MeshBasicMaterial({ color: 0xd5ef77 }),
    );
    scene.add(tool);
    const ctx = {
      scene,
      renderer,
      camera,
      controls,
      robot: null,
      robots: new Map(),
      disposed: false,
      pathGroup,
      boxes,
    };
    sceneRef.current = ctx;
    const locks = new Map(), handles = [];
    const guide = new THREE.LineSegments(new THREE.BufferGeometry(),
      new THREE.LineBasicMaterial({ color: 0xd3eb86, transparent: true, opacity: 0.5, depthTest: false, depthWrite: false }));
    guide.renderOrder = 9;
    scene.add(guide);
    let guideSamples = [];
    let selected = null, drag = null;
    let finger = "gripper_joint1", fingerAnchor = new THREE.Vector3();
    const raycaster = new THREE.Raycaster();
    raycaster.params.Line.threshold = 0.012;
    const pointer = new THREE.Vector2();
    const canvas = renderer.domElement;
    function ray(event) {
      const rect = canvas.getBoundingClientRect();
      pointer.set((event.clientX - rect.left) / rect.width * 2 - 1, -(event.clientY - rect.top) / rect.height * 2 + 1);
      raycaster.setFromCamera(pointer, camera);
    }
    function refreshGuide() {
      if (drag) return;
      guideSamples = selected === null || !ctx.robot || !props.current.editable ? []
        : jointGuide(ctx.robot, props.current.q, locks, selected, 49, finger, fingerAnchor);
      const points = [];
      for (let i = 1; i < guideSamples.length; i++) {
        if (guideSamples[i - 1] && guideSamples[i]) points.push(guideSamples[i - 1].position, guideSamples[i].position);
      }
      guide.geometry.dispose();
      guide.geometry = new THREE.BufferGeometry().setFromPoints(points);
      guide.visible = points.length > 0;
      guide.material.color.set(locks.has(selected) ? 0xffbf70 : 0xd3eb86);
    }
    ctx.refreshGuide = refreshGuide;
    // Project the true movement arc to the screen, then slide along its nearest segment.
    function guideAngle(event) {
      const rect = canvas.getBoundingClientRect();
      const cursor = new THREE.Vector2(event.clientX - rect.left, event.clientY - rect.top);
      let best = Infinity, angle = null;
      for (let i = 1; i < guideSamples.length; i++) {
        const a = guideSamples[i - 1], b = guideSamples[i];
        if (!a || !b) continue;
        const pa = a.position.clone().project(camera), pb = b.position.clone().project(camera);
        const start = new THREE.Vector2((pa.x + 1) * rect.width / 2, (1 - pa.y) * rect.height / 2);
        const end = new THREE.Vector2((pb.x + 1) * rect.width / 2, (1 - pb.y) * rect.height / 2);
        const delta = end.clone().sub(start);
        const t = THREE.MathUtils.clamp(cursor.clone().sub(start).dot(delta) / Math.max(delta.lengthSq(), 1e-8), 0, 1);
        const distance = cursor.distanceToSquared(start.addScaledVector(delta, t));
        if (distance < best) { best = distance; angle = a.angle + (b.angle - a.angle) * t; }
      }
      return angle;
    }
    function select(index) {
      selected = index;
      refreshGuide();
      setSelection(index === null ? null : { index, locked: locks.has(index) });
    }
    ctx.toggleLock = () => {
      if (selected === null || selected === 6 || !ctx.robot || !props.current.editable) return;
      applyPose(ctx.robot, props.current.q, props.current.measuredPose);
      if (locks.has(selected)) locks.delete(selected);
      else locks.set(selected, ctx.robot.joints[`joint${selected + 1}`].getWorldQuaternion(new THREE.Quaternion()));
      select(selected);
    };
    if (editorRef) editorRef.current = {
      clearLocks() { up(); locks.clear(); select(null); },
      toggleLock() { ctx.toggleLock(); },
      translate(axis, value) {
        if (!ctx.robot || !props.current.editable) return null;
        return translateTool(ctx.robot, props.current.q, locks,
          ctx.robot.userData.tcpLink, axis, value);
      },
      constrain(values, index) {
        if (!ctx.robot || !locks.size || index === 6) return values;
        return solvePose(ctx.robot, props.current.q, locks, { index, angle: values[index] });
      },
    };
    function down(event) {
      // Let OrbitControls receive Shift-drag even when it starts over a joint.
      if (event.shiftKey || event.button !== 0 || !props.current.editable || !ctx.robot) return;
      applyPose(ctx.robot, props.current.q, props.current.measuredPose);
      ray(event);
      const meshHit = raycaster.intersectObject(ctx.robot, true)[0];
      let gripperPart = meshHit?.object;
      let hitFinger = null;
      while (gripperPart) {
        if (/^gripper_joint[12]$/.test(gripperPart.name)) { hitFinger = gripperPart.name; break; }
        if (gripperPart.name === "gripper_end") { hitFinger = "gripper_joint1"; break; }
        gripperPart = gripperPart.parent;
      }
      let hit = raycaster.intersectObjects(props.current.showJointLocks ? handles : [], false)[0];
      let index = hit?.object.userData.jointIndex;
      // Actual finger surfaces take precedence over an overlapping wrist marker.
      if (hitFinger && (!hit || gripperPart?.name !== "gripper_end")) {
        index = 6;
        finger = hitFinger;
        fingerAnchor = ctx.robot.joints[finger].worldToLocal(meshHit.point.clone());
      }
      const onGuide = index === undefined && selected !== null && guide.visible && raycaster.intersectObject(guide)[0];
      if (onGuide) index = selected;
      if (index === undefined) {
        hit = meshHit;
        let object = hit?.object;
        while (object && index === undefined) {
          const match = /^joint([1-6])$/.exec(object.name);
          if (match) index = Number(match[1]) - 1;
          object = object.parent;
        }
      }
      if (index === undefined) { select(null); return; }
      event.stopImmediatePropagation();
      controls.enabled = false;
      canvas.setPointerCapture(event.pointerId);
      select(index);
      props.current.onEditStart?.();
      const position = index === 6 ? ctx.robot.joints[finger].localToWorld(fingerAnchor.clone())
        : ctx.robot.joints[`joint${index < 3 && index > 0 ? index + 2 : index + 1}`].getWorldPosition(new THREE.Vector3());
      const plane = new THREE.Plane().setFromNormalAndCoplanarPoint(camera.getWorldDirection(new THREE.Vector3()), position);
      const start = raycaster.ray.intersectPlane(plane, new THREE.Vector3());
      drag = { guided: Boolean(onGuide) || index === 0 || index >= 3, angleOffset: onGuide ? 0 : props.current.q[index] - (guideAngle(event) ?? props.current.q[index]), index, plane, start, position, x: event.clientX, y: event.clientY, q: [...props.current.q], pointerId: event.pointerId };
      if (index === 6) {
        const rect = canvas.getBoundingClientRect();
        const a = guideSamples[0].position.clone().project(camera);
        const b = guideSamples[1].position.clone().project(camera);
        drag.widthDirection = new THREE.Vector2((b.x - a.x) * rect.width / 2, -(b.y - a.y) * rect.height / 2);
        // A side-on jaw axis has no usable screen projection; horizontal dragging still works.
        if (drag.widthDirection.length() < 12) drag.widthDirection.set(120, 0);
      }
      canvas.style.cursor = "grabbing";
    }
    function move(event) {
      if (!drag || event.pointerId !== drag.pointerId) return;
      if (!props.current.editable) { up(); return; }
      event.stopImmediatePropagation();
      ray(event);
      if (drag.index === 6) {
        const delta = new THREE.Vector2(event.clientX - drag.x, event.clientY - drag.y);
        const travel = drag.q[6] + 0.05 * delta.dot(drag.widthDirection) / drag.widthDirection.lengthSq();
        props.current.onPoseChange(gripperPose(props.current.q, travel));
        return;
      }
      const point = raycaster.ray.intersectPlane(drag.plane, new THREE.Vector3());
      if (!point || !drag.start) return;
      const angle = guideAngle(event);
      if (drag.guided && angle === null) return;
      const goal = drag.guided
        ? { index: drag.index, angle: angle + drag.angleOffset }
        : { index: drag.index + 1, position: drag.position.clone().add(point.sub(drag.start)) };
      const next = solvePose(ctx.robot, props.current.q, locks, goal);
      props.current.onPoseChange(next);
    }
    function up() {
      if (!drag) return;
      const id = drag.pointerId;
      drag = null;
      if (canvas.hasPointerCapture(id)) canvas.releasePointerCapture(id);
      controls.enabled = !props.current.cameraLocked;
      props.current.onEditEnd?.();
      refreshGuide();
      canvas.style.cursor = "";
    }
    function escape(event) { if (event.key === "Escape") { up(); select(null); } }
    canvas.addEventListener("pointerdown", down, true);
    canvas.addEventListener("pointermove", move, true);
    canvas.addEventListener("pointerup", up, true);
    canvas.addEventListener("pointercancel", up, true);
    canvas.addEventListener("lostpointercapture", up);
    window.addEventListener("keydown", escape);
    window.addEventListener("blur", up);
    let disposed = false, frame = null;
    function invalidate() {
      if (!disposed && frame === null) frame = requestAnimationFrame(animate);
    }
    ctx.invalidate = invalidate;
    controls.addEventListener("change", invalidate);
    for (let i = 0; i < 6; i++) {
      const handle = new THREE.Mesh(new THREE.SphereGeometry(0.011, 16, 12),
        new THREE.MeshBasicMaterial({ color: 0xd3eb86, depthTest: false, transparent: true, opacity: 0.75 }));
      handle.userData.jointIndex = i;
      handle.renderOrder = 10;
      handle.visible = false;
      handles.push(handle);
      scene.add(handle);
    }
    // Swap only the robot; the renderer, camera and overlays persist. The
    // previous model stays visible until the next one has fully loaded.
    ctx.showRobot = (robot) => {
      if (ctx.robot === robot) return;
      if (ctx.robot) scene.remove(ctx.robot);
      ctx.robot = robot;
      scene.add(robot);
      applyJointLimits(robot);
      refreshGuide();
      invalidate();
    };
    function animate() {
      frame = null;
      if (ctx.robot) {
        applyPose(ctx.robot, props.current.q, props.current.measuredPose);
        if (!props.current.editable) {
          if (drag) up();
          if (locks.size || selected !== null) { locks.clear(); select(null); }
        }
        handles.forEach((handle, i) => {
          ctx.robot.joints[`joint${i + 1}`].getWorldPosition(handle.position);
          handle.visible = props.current.editable && props.current.showJointLocks;
          handle.material.color.set(locks.has(i) ? 0xffbf70 : selected === i ? 0xffffff : 0xd3eb86);
          handle.scale.setScalar(selected === i ? 1.3 : 1);
        });
        if (toolbar.current && selected !== null) {
          const screen = (selected === 6 ? ctx.robot.joints[finger].localToWorld(fingerAnchor.clone())
            : handles[selected].position.clone()).project(camera);
          toolbar.current.style.left = `${Math.max(90, Math.min(host.clientWidth - 90, (screen.x + 1) * host.clientWidth / 2))}px`;
          toolbar.current.style.top = `${Math.max(12, Math.min(host.clientHeight - 60, (1 - screen.y) * host.clientHeight / 2 + 40))}px`;
        }
        const tcp = new THREE.Vector3();
        ctx.robot.links[ctx.robot.userData.tcpLink].getWorldPosition(tcp);
        tool.position.copy(tcp);
        props.current.onTcp(tcp.toArray());
      }
      if (!props.current.cameraLocked && !drag) controls.update();
      renderer.render(scene, camera);
    }
    const resize = new ResizeObserver(() => {
      const w = host.clientWidth,
        h = host.clientHeight;
      if (!w || !h) return;
      renderer.setSize(w, h);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      invalidate();
    });
    resize.observe(host);
    invalidate();
    return () => {
      disposed = true;
      ctx.disposed = true;
      cancelAnimationFrame(frame);
      resize.disconnect();
      up();
      canvas.removeEventListener("pointerdown", down, true);
      canvas.removeEventListener("pointermove", move, true);
      canvas.removeEventListener("pointerup", up, true);
      canvas.removeEventListener("pointercancel", up, true);
      canvas.removeEventListener("lostpointercapture", up);
      window.removeEventListener("keydown", escape);
      window.removeEventListener("blur", up);
      if (editorRef) editorRef.current = null;
      controls.removeEventListener("change", invalidate);
      controls.dispose();
      for (const robot of ctx.robots.values()) if (robot !== ctx.robot) disposeObject(robot);
      ctx.robots.clear();
      disposeObject(scene);
      renderer.dispose();
      host.replaceChildren();
    };
  }, [toolConfiguration]);
  useEffect(() => {
    const ctx = sceneRef.current;
    if (!ctx) return;
    const cached = ctx.robots.get(visualKey);
    if (cached) {
      ctx.robots.delete(visualKey);
      ctx.robots.set(visualKey, cached);
      ctx.showRobot(cached);
      props.current.onReady(true);
      return;
    }
    if (!ctx.robot) props.current.onReady(false);
    let cancelled = false, robot = null;
    const finish = () => {
      if (!robot) return;
      if (cancelled || ctx.disposed) { disposeObject(robot); return; }
      applyJointProfile(robot);
      robot.userData.tcpLink = tcpLink;
      robot.traverse((child) => {
        if (child.isMesh) {
          child.castShadow = true;
          child.receiveShadow = true;
        }
      });
      ctx.robots.set(visualKey, robot);
      for (const [key, old] of ctx.robots) {
        if (ctx.robots.size <= ROBOT_CACHE_SIZE) break;
        if (old !== ctx.robot && key !== visualKey) { ctx.robots.delete(key); disposeObject(old); }
      }
      ctx.showRobot(robot);
      props.current.onReady(true);
    };
    // Fires once the URDF and every mesh it references have loaded.
    const manager = new THREE.LoadingManager(finish);
    manager.setURLModifier(url => url.includes("/tools/wingman/")
      ? `${url}?v=${url.includes('/attachments/') ? catalogue.revision : wingmanAssets.geometry_revision}` : url);
    const loader = new URDFLoader(manager);
    loader.workingPath = "/robot/urdf/";
    const loadError = error => { if (!cancelled && !ctx.disposed) props.current.onReady(false, String(error)); };
    if (toolConfiguration === 'wingman' && toolScene) {
      api('tool-scene/model', { tool: 'wingman', tool_scene: toolScene }).then(result => {
        if (cancelled || ctx.disposed) return;
        manager.itemStart('tool-scene');
        robot = loader.parse(result.urdf);
        manager.itemEnd('tool-scene');
      }).catch(loadError);
    } else loader.load(toolConfiguration === 'wingman' ? '/api/robot/wingman.urdf' : '/robot/urdf/ReBot_Arm_RS.urdf',
      (model) => { robot = model; }, undefined, loadError);
    return () => { cancelled = true; };
  }, [toolConfiguration, visualKey]);
  useEffect(() => {
    if (sceneRef.current?.robot) applyJointLimits(sceneRef.current.robot);
    sceneRef.current?.refreshGuide();
  }, [q, setupRevision, toolConfiguration, visualKey]);
  // Sleep when the scene is unchanged. Orbit inertia requests its own frames.
  useEffect(() => { sceneRef.current?.invalidate(); },
    [q, setupRevision, measuredPose, editable, cameraLocked, showJointLocks, selection, plan, obstacles, cameraView]);
  useEffect(() => {
    const controls = sceneRef.current?.controls;
    if (!controls) return;
    controls.enabled = !cameraLocked;
    if (cameraLocked) {
      // Flush inertial deltas once so a locked camera cannot drift or jump on unlock.
      const position = sceneRef.current.camera.position.clone();
      const rotation = sceneRef.current.camera.quaternion.clone();
      controls.enableDamping = false;
      controls.update();
      sceneRef.current.camera.position.copy(position);
      sceneRef.current.camera.quaternion.copy(rotation);
      controls.enableDamping = true;
    }
  }, [cameraLocked, toolConfiguration]);
  useEffect(() => {
    const g = sceneRef.current?.pathGroup;
    if (!g) return;
    while (g.children.length) {
      const o = g.children[0];
      g.remove(o);
      o.geometry?.dispose();
      o.material?.dispose();
    }
    if (!plan) return;
    const points = plan.frames
      .filter((_, i) => i % 3 === 0)
      .map((f) => new THREE.Vector3(...f.tcp));
    points.push(new THREE.Vector3(...plan.frames.at(-1).tcp));
    g.add(
      new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(points),
        new THREE.LineBasicMaterial({
          color: 0xd5ef77,
          transparent: true,
          opacity: 0.9,
        }),
      ),
    );
    plan.segments.forEach((s) => {
      if (s.method === "Delta XYZ") {
        const linePoints = plan.frames.filter(f => f.t >= s.start - 1e-9 && f.t <= s.end + 1e-9)
          .map(f => new THREE.Vector3(...f.tcp));
        g.add(new THREE.Line(new THREE.BufferGeometry().setFromPoints(linePoints),
          new THREE.LineBasicMaterial({ color: 0x88dbf4, depthTest: false })));
      }
      const f = plan.frames.find((f) => f.t >= s.end - 0.001);
      if (!f) return;
      const dot = new THREE.Mesh(
        new THREE.SphereGeometry(s.method === "Delta XYZ" ? 0.003 : 0.009, 12, 12),
        new THREE.MeshBasicMaterial({ color: s.method === "Delta XYZ" ? 0x88dbf4 : 0xd5ef77 }),
      );
      dot.position.set(...f.tcp);
      g.add(dot);
    });
  }, [plan, toolConfiguration]);
  useEffect(() => {
    const g = sceneRef.current?.boxes;
    if (!g) return;
    while (g.children.length) {
      const o = g.children[0];
      g.remove(o);
      o.geometry?.dispose();
      o.material?.dispose();
    }
    obstacles
      .filter((b) => b.enabled)
      .forEach((b) => {
        const box = new THREE.Mesh(
          new THREE.BoxGeometry(...b.size),
          new THREE.MeshStandardMaterial({
            color: 0xb17759,
            transparent: true,
            opacity: 0.55,
            roughness: 0.7,
          }),
        );
        box.position.set(...b.center);
        box.castShadow = true;
        g.add(box);
      });
  }, [obstacles, toolConfiguration]);
  useEffect(() => {
    const ctx = sceneRef.current;
    if (!ctx || props.current.cameraLocked) return;
    const pos =
      cameraView?.view === "top"
        ? [0, -0.001, 1.6]
        : cameraView?.view === "front"
          ? [0, -1.5, 0.4]
          : [0.95, -1.15, 0.85];
    ctx.camera.position.set(...pos);
    ctx.controls.target.set(0, 0, 0.25);
    ctx.controls.update();
  }, [cameraView]);
  return (
    <>
      <div className="scene" ref={mount} aria-label="Interactive 3D Rebot workspace" />
      {selection && editable && showJointLocks && <div className="joint-toolbar" ref={toolbar}>
        {selection.index === 6 ? <div className="gripper-drag-control" title="Drag either finger or this slider to open and close the gripper. Travel per finger, 0–50 mm.">
          <span aria-hidden="true">↔</span>
          <input type="range" min="0" max="0.05" step="0.0005" value={q[6]}
            aria-label="Gripper finger travel" aria-valuetext={`${(q[6] * 1000).toFixed(1)} millimeters per finger`}
            onPointerDown={() => onEditStart?.()} onPointerUp={() => onEditEnd?.()} onPointerCancel={() => onEditEnd?.()}
            onChange={e => onPoseChange(gripperPose(q, Number(e.target.value)))} />
        </div> : <button className={selection.locked ? "joint-lock engaged" : "joint-lock"} aria-label={`${selection.locked ? "Unlock" : "Lock"} joint ${selection.index + 1} orientation`}
          aria-pressed={selection.locked}
          title={`${selection.locked ? "Locked — click to unlock" : "Unlocked — click to lock"} (L). Hold this joint’s world orientation while editing. Loading another pose or starting a preview clears locks.`}
          onClick={() => sceneRef.current?.toggleLock()}>
          <svg viewBox="0 0 24 24" width="20" height="20" fill="none" stroke="currentColor" strokeWidth="2" aria-hidden="true">
            <rect x="5" y="10" width="14" height="11" rx="2" />
            <path d={selection.locked ? "M8 10V6a4 4 0 0 1 8 0v4" : "M8 10V6a4 4 0 0 1 8 0"} />
            <path d="M12 14v3" />
          </svg>
        </button>}
      </div>}
    </>
  );
}
