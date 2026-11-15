import React, { useEffect, useRef } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import URDFLoader from "urdf-loader";

export default function Scene({
  q,
  plan,
  obstacles,
  cameraView,
  onReady,
  onTcp,
}) {
  const mount = useRef(null),
    sceneRef = useRef(null),
    props = useRef({ q, onReady, onTcp });
  props.current = { q, onReady, onTcp };
  useEffect(() => {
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
    camera.position.set(0.95, -1.15, 0.85);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.target.set(0, 0, 0.25);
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
    const floor = new THREE.Mesh(
      new THREE.PlaneGeometry(4, 4),
      new THREE.MeshStandardMaterial({ color: "#22292d", roughness: 0.9 }),
    );
    floor.position.z = -0.005;
    floor.receiveShadow = true;
    scene.add(floor);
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
      pathGroup,
      boxes,
    };
    sceneRef.current = ctx;
    let disposed = false,
      frame;
    const loader = new URDFLoader();
    loader.workingPath = "/robot/urdf/";
    loader.load(
      "/robot/urdf/ReBot_Arm_RS.urdf",
      (robot) => {
        if (disposed) return;
        ctx.robot = robot;
        robot.traverse((child) => {
          if (child.isMesh) {
            child.castShadow = true;
            child.receiveShadow = true;
          }
        });
        scene.add(robot);
        props.current.onReady(true);
      },
      undefined,
      (error) => props.current.onReady(false, String(error)),
    );
    function animate() {
      frame = requestAnimationFrame(animate);
      if (ctx.robot) {
        props.current.q
          .slice(0, 6)
          .forEach((n, i) => ctx.robot.setJointValue(`joint${i + 1}`, n));
        ctx.robot.setJointValue("gripper_joint1", props.current.q[6]);
        ctx.robot.setJointValue("gripper_joint2", props.current.q[6]);
        ctx.robot.updateMatrixWorld(true);
        const tcp = new THREE.Vector3();
        ctx.robot.links.gripper_end.getWorldPosition(tcp);
        tool.position.copy(tcp);
        props.current.onTcp(tcp.toArray());
      }
      controls.update();
      renderer.render(scene, camera);
    }
    const resize = new ResizeObserver(() => {
      const w = host.clientWidth,
        h = host.clientHeight;
      if (!w || !h) return;
      renderer.setSize(w, h);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
    });
    resize.observe(host);
    animate();
    return () => {
      disposed = true;
      cancelAnimationFrame(frame);
      resize.disconnect();
      controls.dispose();
      scene.traverse((x) => {
        x.geometry?.dispose();
        if (x.material)
          (Array.isArray(x.material) ? x.material : [x.material]).forEach((m) =>
            m.dispose(),
          );
      });
      renderer.dispose();
      host.replaceChildren();
    };
  }, []);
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
      const f = plan.frames.find((f) => f.t >= s.end - 0.001);
      if (!f) return;
      const dot = new THREE.Mesh(
        new THREE.SphereGeometry(0.009, 12, 12),
        new THREE.MeshBasicMaterial({ color: 0xd5ef77 }),
      );
      dot.position.set(...f.tcp);
      g.add(dot);
    });
  }, [plan]);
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
  }, [obstacles]);
  useEffect(() => {
    const ctx = sceneRef.current;
    if (!ctx) return;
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
    <div
      className="scene"
      ref={mount}
      aria-label="Interactive 3D Rebot workspace"
    />
  );
}
