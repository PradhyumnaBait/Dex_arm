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
  lockedTrackId?: number | null;
}

const COLOR_HEX: Record<string, number> = {
  red: 0xdc2626,
  blue: 0x2563eb,
  yellow: 0xd97706,
  green: 0x16a34a,
};

export const DexArm3DViewer: React.FC<Props> = ({
  arm,
  detections,
  placePositions,
  lockedTrackId = null,
}) => {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const robotRef = useRef<any>(null);
  const markersGroupRef = useRef<THREE.Group | null>(null);
  const tcpGroupRef = useRef<THREE.Group | null>(null);
  const targetJointsRef = useRef({
    a: 0,
    b: 0.09,
    c: -0.14,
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

    if (tcpGroupRef.current) {
      const tx = (arm.position.x || 0) / 1000;
      const tz = -(arm.position.y || 300) / 1000;
      const tipH = Math.max(0.005, (165 + (arm.position.z || 0)) / 1000);
      tcpGroupRef.current.position.set(tx, 0, tz);
      const line = tcpGroupRef.current.getObjectByName("tcpLine") as THREE.Line | undefined;
      if (line) {
        line.geometry.setFromPoints([
          new THREE.Vector3(0, tipH, 0),
          new THREE.Vector3(0, 0.002, 0),
        ]);
      }
    }
  }, [arm]);

  useEffect(() => {
    const group = markersGroupRef.current;
    if (!group) return;
    while (group.children.length > 0) {
      group.remove(group.children[0]);
    }

    // Place zone rings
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

    // Live detected/tracked blocks
    Object.entries(detections).forEach(([color, items]) => {
      items.forEach((b) => {
        const isLocked = lockedTrackId != null && b.track_id === lockedTrackId;
        const boxGeo = new THREE.BoxGeometry(0.026, 0.026, 0.026);
        const boxMat = new THREE.MeshStandardMaterial({
          color: COLOR_HEX[color] || 0x334155,
          roughness: 0.35,
          metalness: 0.08,
        });
        const mesh = new THREE.Mesh(boxGeo, boxMat);
        mesh.position.set(b.arm_x / 1000, 0.013, -b.arm_y / 1000);
        mesh.rotation.y = (b.angle * Math.PI) / 180;
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        group.add(mesh);

        if (isLocked) {
          const lockRing = new THREE.Mesh(
            new THREE.RingGeometry(0.024, 0.029, 32),
            new THREE.MeshBasicMaterial({
              color: 0x0284c7,
              side: THREE.DoubleSide,
            })
          );
          lockRing.rotation.x = -Math.PI / 2;
          lockRing.position.set(b.arm_x / 1000, 0.003, -b.arm_y / 1000);
          group.add(lockRing);
        }
      });
    });
  }, [detections, placePositions, lockedTrackId]);

  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0xeef1f5);
    scene.fog = new THREE.Fog(0xeef1f5, 1.5, 3.4);

    const camera = new THREE.PerspectiveCamera(
      40,
      container.clientWidth / Math.max(container.clientHeight, 1),
      0.02,
      20
    );
    camera.position.set(0.44, 0.36, 0.24);

    const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
    renderer.setSize(container.clientWidth, container.clientHeight);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    container.appendChild(renderer.domElement);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.target.set(0, 0.14, -0.18);
    controls.update();

    // Crisp CAD Studio Lighting + Tight Shadow Frustum (prevents base surface blur)
    scene.add(new THREE.HemisphereLight(0xffffff, 0xdbe2ea, 0.95));
    const keyLight = new THREE.DirectionalLight(0xffffff, 1.15);
    keyLight.position.set(0.6, 1.2, 0.5);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.width = 2048;
    keyLight.shadow.mapSize.height = 2048;
    keyLight.shadow.camera.left = -0.5;
    keyLight.shadow.camera.right = 0.5;
    keyLight.shadow.camera.top = 0.5;
    keyLight.shadow.camera.bottom = -0.5;
    keyLight.shadow.camera.near = 0.2;
    keyLight.shadow.camera.far = 2.5;
    keyLight.shadow.bias = -0.0004;
    scene.add(keyLight);

    const fillLight = new THREE.DirectionalLight(0xe0f2fe, 0.45);
    fillLight.position.set(-0.6, 0.5, -0.6);
    scene.add(fillLight);

    // Subtle ground contact shadow plane (offset slightly below grid to avoid z-fighting)
    const planeGeo = new THREE.PlaneGeometry(2.0, 2.0);
    const planeMat = new THREE.ShadowMaterial({ opacity: 0.05 });
    const groundPlane = new THREE.Mesh(planeGeo, planeMat);
    groundPlane.rotation.x = -Math.PI / 2;
    groundPlane.position.y = -0.001;
    groundPlane.receiveShadow = true;
    scene.add(groundPlane);

    const grid = new THREE.GridHelper(1.0, 20, 0xcbd5e1, 0xdbe2ea);
    scene.add(grid);

    // DexArm reachable workspace arc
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
    const arcLine = new THREE.Line(
      new THREE.BufferGeometry().setFromPoints(arcPoints),
      new THREE.LineBasicMaterial({ color: 0x16a34a, transparent: true, opacity: 0.85 })
    );
    scene.add(arcLine);

    // TCP Ground Projection Reticle
    const tcpGroup = new THREE.Group();
    const tcpRing = new THREE.Mesh(
      new THREE.RingGeometry(0.008, 0.011, 24),
      new THREE.MeshBasicMaterial({ color: 0x2563eb, side: THREE.DoubleSide })
    );
    tcpRing.rotation.x = -Math.PI / 2;
    tcpRing.position.y = 0.002;
    tcpGroup.add(tcpRing);

    const tcpLineGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(0, 0.16, 0),
      new THREE.Vector3(0, 0.002, 0),
    ]);
    const tcpLine = new THREE.Line(
      tcpLineGeo,
      new THREE.LineBasicMaterial({ color: 0x2563eb, transparent: true, opacity: 0.45 })
    );
    tcpLine.name = "tcpLine";
    tcpGroup.add(tcpLine);
    tcpGroupRef.current = tcpGroup;
    scene.add(tcpGroup);

    const markersGroup = new THREE.Group();
    markersGroupRef.current = markersGroup;
    scene.add(markersGroup);

    // Load DexArm URDF + Wrap meshes in Group so URDFLoader never overwrites our PBR materials
    const manager = new THREE.LoadingManager();
    const loader = new URDFLoader(manager);
    const stlLoader = new STLLoader(manager);

    loader.loadMeshCb = (path: string, _mgr: THREE.LoadingManager, onComplete: (obj: THREE.Object3D) => void) => {
      stlLoader.load(
        path,
        (geometry) => {
          geometry.computeVertexNormals();
          const isFinger = path.includes("Finger");
          const isWhite = path.includes("00-B_Fix") || path.includes("05-EE");
          const isAccent = path.includes("03-Join") || path.includes("06-Out") || path.includes("07-Out") || path.includes("GripperAxis");
          const mat = new THREE.MeshStandardMaterial({
            color: isFinger
              ? 0x0284c7
              : isWhite
                ? 0xf8fafc
                : isAccent
                  ? 0x475569
                  : 0x1e293b,
            roughness: isFinger ? 0.35 : isWhite ? 0.28 : 0.42,
            metalness: isFinger ? 0.08 : isWhite ? 0.05 : 0.25,
          });
          const mesh = new THREE.Mesh(geometry, mat);
          mesh.castShadow = true;
          mesh.receiveShadow = true;
          // Wrapping in Group prevents URDFLoader from resetting obj.material
          const wrapper = new THREE.Group();
          wrapper.add(mesh);
          onComplete(wrapper);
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
      const alpha = 0.2;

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
