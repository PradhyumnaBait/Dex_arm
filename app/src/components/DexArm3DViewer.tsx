import React, { useEffect, useRef, useState } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { STLLoader } from "three/examples/jsm/loaders/STLLoader.js";
import URDFLoader from "urdf-loader";
import type { ArmStatus, DetectedBlock } from "../types";

interface Props {
  arm: ArmStatus;
  detections: Record<string, DetectedBlock[]>;
  placePositions: Record<string, [number, number, number]>;
}

const COLOR_HEX: Record<string, number> = {
  red: 0xdc2626,
  blue: 0x2563eb,
  yellow: 0xd97706,
  green: 0x16a34a,
};

export const DexArm3DViewer: React.FC<Props> = ({ arm, detections, placePositions }) => {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const robotRef = useRef<any>(null);
  const markersGroupRef = useRef<THREE.Group | null>(null);
  const targetJointsRef = useRef({
    a: 0,
    b: 0.4,
    c: 0.2,
    wrist: 0,
    finger: -0.12,
  });
  const currentJointsRef = useRef({ ...targetJointsRef.current });
  const [urdfLoaded, setUrdfLoaded] = useState(false);

  useEffect(() => {
    const deg2rad = (d: number) => (d * Math.PI) / 180;
    const fingerAngle =
      arm.gripper_state === "release"
        ? 0.0
        : arm.gripper_state === "pick"
          ? -0.28
          : -0.12;

    targetJointsRef.current = {
      a: deg2rad(arm.position.a || 0),
      b: deg2rad(arm.position.b || 0),
      c: deg2rad(arm.position.c || 0),
      wrist: deg2rad(arm.wrist_angle || 0),
      finger: fingerAngle,
    };
  }, [arm]);

  useEffect(() => {
    const group = markersGroupRef.current;
    if (!group) return;
    while (group.children.length > 0) {
      group.remove(group.children[0]);
    }

    Object.entries(placePositions).forEach(([color, [px, py]]) => {
      const ringGeo = new THREE.RingGeometry(0.016, 0.02, 28);
      const ringMat = new THREE.MeshBasicMaterial({
        color: COLOR_HEX[color] || 0x64748b,
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.85,
      });
      const ring = new THREE.Mesh(ringGeo, ringMat);
      ring.rotation.x = -Math.PI / 2;
      ring.position.set(px / 1000, 0.002, -py / 1000);
      group.add(ring);
    });

    Object.entries(detections).forEach(([color, items]) => {
      items.forEach((b) => {
        const boxGeo = new THREE.BoxGeometry(0.028, 0.028, 0.028);
        const boxMat = new THREE.MeshStandardMaterial({
          color: COLOR_HEX[color] || 0x334155,
          roughness: 0.35,
          metalness: 0.08,
        });
        const mesh = new THREE.Mesh(boxGeo, boxMat);
        mesh.position.set(b.arm_x / 1000, 0.014, -b.arm_y / 1000);
        mesh.rotation.y = (b.angle * Math.PI) / 180;
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        group.add(mesh);
      });
    });
  }, [detections, placePositions]);

  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0xeef1f5);
    scene.fog = new THREE.Fog(0xeef1f5, 1.4, 3.2);

    const camera = new THREE.PerspectiveCamera(
      40,
      container.clientWidth / Math.max(container.clientHeight, 1),
      0.02,
      20
    );
    camera.position.set(0.42, 0.36, 0.28);

    const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
    renderer.setSize(container.clientWidth, container.clientHeight);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    container.appendChild(renderer.domElement);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.target.set(0, 0.12, -0.18);
    controls.update();

    // Bright CAD Studio Lighting
    scene.add(new THREE.HemisphereLight(0xffffff, 0xcbd5e1, 0.95));
    const keyLight = new THREE.DirectionalLight(0xffffff, 1.25);
    keyLight.position.set(0.65, 1.25, 0.55);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.width = 1024;
    keyLight.shadow.mapSize.height = 1024;
    keyLight.shadow.bias = -0.0005;
    scene.add(keyLight);

    const fillLight = new THREE.DirectionalLight(0xe0f2fe, 0.5);
    fillLight.position.set(-0.6, 0.5, -0.6);
    scene.add(fillLight);

    // Subtle ground shadow plane + architectural CAD grid
    const planeGeo = new THREE.PlaneGeometry(2.4, 2.4);
    const planeMat = new THREE.ShadowMaterial({ opacity: 0.12 });
    const groundPlane = new THREE.Mesh(planeGeo, planeMat);
    groundPlane.rotation.x = -Math.PI / 2;
    groundPlane.receiveShadow = true;
    scene.add(groundPlane);

    const grid = new THREE.GridHelper(1.0, 20, 0xcbd5e1, 0xdbe2ea);
    scene.add(grid);

    // DexArm reachable workspace boundary (Rotrics Studio green arc)
    const arcPoints: THREE.Vector3[] = [];
    const rOuter = 0.37;
    const rInner = 0.14;
    for (let a = -110; a <= 110; a += 4) {
      const rad = (a * Math.PI) / 180;
      arcPoints.push(new THREE.Vector3(Math.sin(rad) * rOuter, 0.002, -Math.cos(rad) * rOuter));
    }
    for (let a = 110; a >= -110; a -= 4) {
      const rad = (a * Math.PI) / 180;
      arcPoints.push(new THREE.Vector3(Math.sin(rad) * rInner, 0.002, -Math.cos(rad) * rInner));
    }
    arcPoints.push(arcPoints[0].clone());
    const arcGeo = new THREE.BufferGeometry().setFromPoints(arcPoints);
    const arcLine = new THREE.Line(
      arcGeo,
      new THREE.LineBasicMaterial({ color: 0x16a34a, transparent: true, opacity: 0.85 })
    );
    scene.add(arcLine);

    const markersGroup = new THREE.Group();
    markersGroupRef.current = markersGroup;
    scene.add(markersGroup);

    const manager = new THREE.LoadingManager();
    const loader = new URDFLoader(manager);
    const stlLoader = new STLLoader(manager);

    loader.loadMeshCb = (path: string, _mgr: THREE.LoadingManager, onComplete: (mesh: THREE.Object3D) => void) => {
      stlLoader.load(
        path,
        (geometry) => {
          const isFinger = path.includes("Finger");
          const isWhiteBody = path.includes("00-B_Fix") || path.includes("05-EE");
          const isJoint = path.includes("03-Join") || path.includes("GripperAxis");
          const mat = new THREE.MeshStandardMaterial({
            color: isFinger
              ? 0x0284c7
              : isWhiteBody
                ? 0xf8fafc
                : isJoint
                  ? 0x475569
                  : 0x1e293b,
            roughness: isFinger ? 0.38 : isWhiteBody ? 0.32 : 0.45,
            metalness: isFinger ? 0.08 : isWhiteBody ? 0.08 : 0.25,
          });
          const mesh = new THREE.Mesh(geometry, mat);
          mesh.castShadow = true;
          mesh.receiveShadow = true;
          onComplete(mesh);
        },
        undefined,
        () => onComplete(new THREE.Group())
      );
    };

    loader.load("./urdf/DexArm.urdf", (robot: any) => {
      robot.rotation.order = "YXZ";
      robot.rotation.x = -Math.PI / 2;
      robot.rotation.y = Math.PI;
      robotRef.current = robot;
      scene.add(robot);
      setUrdfLoaded(true);
    });

    let raf = 0;
    const animate = () => {
      raf = requestAnimationFrame(animate);
      const cur = currentJointsRef.current;
      const tgt = targetJointsRef.current;
      const alpha = 0.18;

      cur.a += (tgt.a - cur.a) * alpha;
      cur.b += (tgt.b - cur.b) * alpha;
      cur.c += (tgt.c - cur.c) * alpha;
      cur.wrist += (tgt.wrist - cur.wrist) * alpha;
      cur.finger += (tgt.finger - cur.finger) * alpha;

      const r = robotRef.current;
      if (r && r.joints) {
        const setJ = (name: string, val: number) => {
          if (r.joints[name]) r.joints[name].setJointValue(val);
        };
        setJ("bases", cur.a);
        setJ("B_Rot->In_1", cur.b);
        setJ("In_1->Join", -cur.b);
        setJ("Join->Out_1", cur.b);
        setJ("Join->In_2", cur.c);
        setJ("In_2->EE", -cur.c);
        setJ("Join->Out_2", cur.c);
        setJ("GripperMount->GripperAxis", cur.wrist);

        ["A", "B", "C"].forEach((f) => {
          setJ(`GripperFinger${f}1->GripperFinger${f}2`, cur.finger);
          setJ(`GripperFinger${f}2->GripperFinger${f}3`, cur.finger);
          setJ(`GripperFinger${f}3->GripperFinger${f}4`, cur.finger);
          setJ(`GripperFinger${f}4->GripperFinger${f}5`, cur.finger);
        });
      }

      controls.update();
      renderer.render(scene, camera);
    };
    animate();

    const onResize = () => {
      if (!container) return;
      camera.aspect = container.clientWidth / Math.max(container.clientHeight, 1);
      camera.updateProjectionMatrix();
      renderer.setSize(container.clientWidth, container.clientHeight);
    };
    window.addEventListener("resize", onResize);

    return () => {
      cancelAnimationFrame(raf);
      window.removeEventListener("resize", onResize);
      controls.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
    };
  }, []);

  return (
    <div className="relative w-full h-full rounded-xl overflow-hidden border border-slate-200/90 bg-[#EEF1F5] shadow-sm">
      <div ref={containerRef} className="w-full h-full" />
      <div className="absolute top-3 left-3 flex items-center gap-2 pointer-events-none">
        <span className="px-2.5 py-1 rounded-md text-[11px] font-semibold bg-white/90 border border-slate-200/90 text-slate-700 shadow-xs backdrop-blur-md">
          3D Digital Twin · DexArm + Soft Gripper
        </span>
        {!urdfLoaded && (
          <span className="px-2 py-1 rounded-md text-[11px] font-medium bg-amber-50 border border-amber-200 text-amber-700">
            Loading STL meshes...
          </span>
        )}
      </div>
      <div className="absolute bottom-3 left-3 flex gap-3 text-[11px] font-mono tabular-nums text-slate-600 bg-white/90 px-3 py-1.5 rounded-lg border border-slate-200/90 shadow-xs backdrop-blur-md pointer-events-none">
        <span>θA {arm.position.a.toFixed(1)}°</span>
        <span className="text-slate-300">|</span>
        <span>θB {arm.position.b.toFixed(1)}°</span>
        <span className="text-slate-300">|</span>
        <span>θC {arm.position.c.toFixed(1)}°</span>
        <span className="text-slate-300">|</span>
        <span>Wrist {arm.wrist_angle.toFixed(1)}°</span>
      </div>
    </div>
  );
};
