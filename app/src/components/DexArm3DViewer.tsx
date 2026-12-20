import React, { useEffect, useRef, useState } from "react";
import * as THREE from "three";
import { OrbitControls } from "three/examples/jsm/controls/OrbitControls.js";
import { STLLoader } from "three/examples/jsm/loaders/STLLoader.js";
import URDFLoader from "urdf-loader";
import { Activity, Axis3d, Camera, Eye, Route, RotateCcw } from "lucide-react";
import type { AppConfig, ArmStatus, DetectedBlock } from "../types";

interface Props {
  arm: ArmStatus;
  detections: Record<string, DetectedBlock[]>;
  placePositions: Record<string, [number, number, number]>;
  lockedTrackId?: number | null;
  calibration?: AppConfig["calibration"];
}

type ViewPreset = "iso" | "top" | "front" | "side";

const VIEW_PRESETS: Record<ViewPreset, { pos: [number, number, number]; target: [number, number, number]; label: string }> = {
  iso: { pos: [0.43, 0.35, 0.22], target: [0, 0.13, -0.17], label: "Iso" },
  top: { pos: [0.0, 0.68, -0.18], target: [0, 0.02, -0.19], label: "Top" },
  front: { pos: [0.0, 0.24, 0.42], target: [0, 0.13, -0.15], label: "Front" },
  side: { pos: [0.56, 0.22, -0.17], target: [0, 0.13, -0.17], label: "Side" },
};

const COLOR_HEX: Record<string, number> = {
  red: 0xdc2626,
  blue: 0x2563eb,
  yellow: 0xd97706,
  green: 0x16a34a,
};

const MAX_TRAIL_POINTS = 90;
// Soft gripper fingertip distance below GripperAxis link origin in DexArm.urdf (-83.6mm)
const GRIPPER_TIP_Z_OFFSET = -0.0836;
// Official DexArm spec: 100 deg/s max joint speed
const MAX_JOINT_SPEED_DEG_S = 100.0;

export const DexArm3DViewer: React.FC<Props> = ({
  arm,
  detections,
  placePositions,
  lockedTrackId = null,
  calibration,
}) => {
  const containerRef = useRef<HTMLDivElement | null>(null);
  const robotRef = useRef<any>(null);
  const markersGroupRef = useRef<THREE.Group | null>(null);
  const tcpGroupRef = useRef<THREE.Group | null>(null);
  const camRigRef = useRef<THREE.Group | null>(null);
  const axesTriadRef = useRef<THREE.Group | null>(null);
  const fovConeRef = useRef<THREE.Mesh | null>(null);
  const trailLineRef = useRef<THREE.Line | null>(null);
  const trailPointsRef = useRef<THREE.Vector3[]>([]);
  const meshMaterialsRef = useRef<THREE.MeshStandardMaterial[]>([]);
  const trajRef = useRef<{
    active: boolean;
    q0: { a: number; b: number; c: number; wrist: number };
    q1: { a: number; b: number; c: number; wrist: number };
    t: number;
    tf: number;
  }>({
    active: false,
    q0: { a: 0, b: 0.53, c: 0.57, wrist: 0 },
    q1: { a: 0, b: 0.53, c: 0.57, wrist: 0 },
    t: 0,
    tf: 0.2,
  });
  const camAnimRef = useRef<{
    active: boolean;
    pos: THREE.Vector3;
    target: THREE.Vector3;
  } | null>(null);
  const cameraRef = useRef<THREE.PerspectiveCamera | null>(null);
  const controlsRef = useRef<OrbitControls | null>(null);

  const targetJointsRef = useRef({
    a: 0,
    b: 0.53,
    c: 0.57,
    wrist: 0,
    finger: -0.12,
  });
  const currentJointsRef = useRef({ ...targetJointsRef.current });

  const [urdfLoaded, setUrdfLoaded] = useState(false);
  const [activePreset, setActivePreset] = useState<ViewPreset | null>("iso");
  const [showFov, setShowFov] = useState(true);
  const [showTrail, setShowTrail] = useState(true);
  const [showAxes, setShowAxes] = useState(true);
  const [showDynamics, setShowDynamics] = useState(true);
  const [xrayMode, setXrayMode] = useState(false);
  const [jointVelDegS, setJointVelDegS] = useState<[number, number, number]>([0, 0, 0]);

  const showFovRef = useRef(showFov);
  const showTrailRef = useRef(showTrail);
  const showAxesRef = useRef(showAxes);
  const showDynamicsRef = useRef(showDynamics);
  showFovRef.current = showFov;
  showTrailRef.current = showTrail;
  showAxesRef.current = showAxes;
  showDynamicsRef.current = showDynamics;

  // Update target joint angles & schedule Section V-A cubic polynomial segment when discrete moves arrive
  useEffect(() => {
    const deg2rad = (d: number) => (d * Math.PI) / 180;
    const rad2deg = (r: number) => (r * 180) / Math.PI;
    const fingerAngle =
      arm.gripper_state === "release"
        ? 0.04
        : arm.gripper_state === "pick"
          ? -0.28
          : -0.12;

    const uA = arm.position.urdf_a ?? -(arm.position.a || 0);
    const uB = arm.position.urdf_b ?? (arm.position.b || 0);
    const uC = arm.position.urdf_c ?? (arm.position.c || 0);

    const nextTarget = {
      a: deg2rad(uA),
      b: deg2rad(uB),
      c: deg2rad(uC),
      wrist: deg2rad(arm.wrist_angle || 0),
      finger: fingerAngle,
    };

    const prev = targetJointsRef.current;
    const targetChanged =
      Math.abs(nextTarget.a - prev.a) > 1e-4 ||
      Math.abs(nextTarget.b - prev.b) > 1e-4 ||
      Math.abs(nextTarget.c - prev.c) > 1e-4 ||
      Math.abs(nextTarget.wrist - prev.wrist) > 1e-4;

    if (targetChanged) {
      const cur = currentJointsRef.current;
      const maxDeltaDeg = Math.max(
        Math.abs(rad2deg(nextTarget.a - cur.a)),
        Math.abs(rad2deg(nextTarget.b - cur.b)),
        Math.abs(rad2deg(nextTarget.c - cur.c)),
        Math.abs(rad2deg(nextTarget.wrist - cur.wrist))
      );
      // Use cubic S-curve trajectory for larger moves; fast exponential tracking for fine servoing
      if (maxDeltaDeg > 2.0) {
        const tf = Math.min(1.6, Math.max(0.14, (1.5 * maxDeltaDeg) / MAX_JOINT_SPEED_DEG_S));
        trajRef.current = {
          active: true,
          q0: { a: cur.a, b: cur.b, c: cur.c, wrist: cur.wrist },
          q1: { a: nextTarget.a, b: nextTarget.b, c: nextTarget.c, wrist: nextTarget.wrist },
          t: 0,
          tf,
        };
      } else {
        trajRef.current.active = false;
      }
    }

    targetJointsRef.current = nextTarget;
  }, [arm]);

  // Keep camera rig offset synced with configured Eye-in-Hand kinematic offset
  useEffect(() => {
    const rig = camRigRef.current;
    if (!rig) return;
    const dRad = calibration?.kinematic?.d_radial ?? -60.0;
    const dLat = calibration?.kinematic?.d_lateral ?? 0.0;
    // In URDF EE link: GripperAxis center is at (-0.002, -0.110, 0.010).
    // +d_radial goes along -Y_urdf; +d_lateral goes along -X_urdf.
    rig.position.set(-0.002 - dLat / 1000, -0.11 - dRad / 1000, -0.012);
  }, [calibration]);

  useEffect(() => {
    if (fovConeRef.current) {
      fovConeRef.current.visible = showFov;
    }
  }, [showFov]);

  useEffect(() => {
    if (trailLineRef.current) {
      trailLineRef.current.visible = showTrail;
    }
  }, [showTrail]);

  useEffect(() => {
    if (axesTriadRef.current) {
      axesTriadRef.current.visible = showAxes;
    }
  }, [showAxes]);

  // Toggle X-Ray translucent shading for inspecting internal parallel linkage
  useEffect(() => {
    meshMaterialsRef.current.forEach((mat) => {
      mat.transparent = xrayMode;
      mat.opacity = xrayMode ? 0.58 : 1.0;
      mat.depthWrite = !xrayMode;
      mat.needsUpdate = true;
    });
  }, [xrayMode]);

  // Render workspace drop zones and live detected blocks
  useEffect(() => {
    const group = markersGroupRef.current;
    if (!group) return;
    while (group.children.length > 0) {
      const child = group.children[0] as THREE.Mesh;
      if (child.geometry) child.geometry.dispose();
      if (child.material && !Array.isArray(child.material)) child.material.dispose();
      group.remove(child);
    }

    // Place zone rings
    Object.entries(placePositions).forEach(([color, [px, py]]) => {
      const ringGeo = new THREE.RingGeometry(0.016, 0.0205, 32);
      const ringMat = new THREE.MeshBasicMaterial({
        color: COLOR_HEX[color] || 0x64748b,
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.85,
      });
      const ring = new THREE.Mesh(ringGeo, ringMat);
      ring.rotation.x = -Math.PI / 2;
      ring.position.set(px / 1000, 0.0018, -py / 1000);
      group.add(ring);
    });

    // Live detected/tracked blocks
    Object.entries(detections).forEach(([color, items]) => {
      items.forEach((b) => {
        const isLocked = lockedTrackId != null && b.track_id === lockedTrackId;
        const boxGeo = new THREE.BoxGeometry(0.025, 0.025, 0.025);
        const boxMat = new THREE.MeshStandardMaterial({
          color: COLOR_HEX[color] || 0x334155,
          roughness: 0.32,
          metalness: 0.08,
        });
        const mesh = new THREE.Mesh(boxGeo, boxMat);
        mesh.position.set(b.arm_x / 1000, 0.0125, -b.arm_y / 1000);
        mesh.rotation.y = (-b.angle * Math.PI) / 180;
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        group.add(mesh);

        if (isLocked) {
          const lockRing = new THREE.Mesh(
            new THREE.RingGeometry(0.022, 0.027, 36),
            new THREE.MeshBasicMaterial({
              color: 0x0284c7,
              side: THREE.DoubleSide,
            })
          );
          lockRing.rotation.x = -Math.PI / 2;
          lockRing.position.set(b.arm_x / 1000, 0.0024, -b.arm_y / 1000);
          group.add(lockRing);
        }
      });
    });
  }, [detections, placePositions, lockedTrackId]);

  // Main Three.js scene & URDF setup
  useEffect(() => {
    const container = containerRef.current;
    if (!container) return;

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0xeef2f7);
    scene.fog = new THREE.Fog(0xeef2f7, 1.4, 3.2);

    const camera = new THREE.PerspectiveCamera(
      38,
      container.clientWidth / Math.max(container.clientHeight, 1),
      0.02,
      20
    );
    camera.position.set(...VIEW_PRESETS.iso.pos);
    cameraRef.current = camera;

    const renderer = new THREE.WebGLRenderer({ antialias: true, powerPreference: "high-performance" });
    renderer.setSize(container.clientWidth, container.clientHeight);
    renderer.setPixelRatio(Math.min(window.devicePixelRatio, 2));
    renderer.shadowMap.enabled = true;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.04;
    container.appendChild(renderer.domElement);

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.dampingFactor = 0.08;
    controls.minDistance = 0.22;
    controls.maxDistance = 1.4;
    controls.maxPolarAngle = Math.PI / 2 - 0.03;
    controls.target.set(...VIEW_PRESETS.iso.target);
    controls.update();
    controls.addEventListener("start", () => {
      camAnimRef.current = null;
      setActivePreset(null);
    });
    controlsRef.current = controls;

    // Three-point CAD studio lighting
    scene.add(new THREE.HemisphereLight(0xffffff, 0xcbd5e1, 0.92));

    const keyLight = new THREE.DirectionalLight(0xffffff, 1.18);
    keyLight.position.set(0.55, 1.15, 0.45);
    keyLight.castShadow = true;
    keyLight.shadow.mapSize.width = 2048;
    keyLight.shadow.mapSize.height = 2048;
    keyLight.shadow.camera.left = -0.5;
    keyLight.shadow.camera.right = 0.5;
    keyLight.shadow.camera.top = 0.5;
    keyLight.shadow.camera.bottom = -0.5;
    keyLight.shadow.camera.near = 0.2;
    keyLight.shadow.camera.far = 2.5;
    keyLight.shadow.bias = -0.00035;
    scene.add(keyLight);

    const fillLight = new THREE.DirectionalLight(0xe0f2fe, 0.48);
    fillLight.position.set(-0.6, 0.55, -0.55);
    scene.add(fillLight);

    const rimLight = new THREE.DirectionalLight(0xfef3c7, 0.28);
    rimLight.position.set(0.0, 0.45, -0.75);
    scene.add(rimLight);

    // Desk ground plane & crisp 50mm studio grid
    const planeGeo = new THREE.PlaneGeometry(2.2, 2.2);
    const planeMat = new THREE.ShadowMaterial({ opacity: 0.08 });
    const groundPlane = new THREE.Mesh(planeGeo, planeMat);
    groundPlane.rotation.x = -Math.PI / 2;
    groundPlane.position.y = -0.0008;
    groundPlane.receiveShadow = true;
    scene.add(groundPlane);

    const grid = new THREE.GridHelper(1.0, 20, 0xcbd5e1, 0xe2e8f0);
    scene.add(grid);

    // DexArm reachable workspace envelope (135mm..380mm radial, 220 deg / +/-110 deg official spec)
    const sectorPoints: THREE.Vector3[] = [];
    const rOuter = 0.38;
    const rInner = 0.135;
    for (let a = -110; a <= 110; a += 4) {
      const rad = (a * Math.PI) / 180;
      sectorPoints.push(new THREE.Vector3(Math.sin(rad) * rOuter, 0.0014, -Math.cos(rad) * rOuter));
    }
    for (let a = 110; a >= -110; a -= 4) {
      const rad = (a * Math.PI) / 180;
      sectorPoints.push(new THREE.Vector3(Math.sin(rad) * rInner, 0.0014, -Math.cos(rad) * rInner));
    }
    sectorPoints.push(sectorPoints[0].clone());
    scene.add(
      new THREE.Line(
        new THREE.BufferGeometry().setFromPoints(sectorPoints),
        new THREE.LineBasicMaterial({ color: 0x16a34a, transparent: true, opacity: 0.78 })
      )
    );

    // Concentric radial distance guide arcs (200mm, 250mm, 300mm, 350mm)
    [0.2, 0.25, 0.3, 0.35].forEach((r) => {
      const pts: THREE.Vector3[] = [];
      for (let a = -110; a <= 110; a += 5) {
        const rad = (a * Math.PI) / 180;
        pts.push(new THREE.Vector3(Math.sin(rad) * r, 0.0011, -Math.cos(rad) * r));
      }
      scene.add(
        new THREE.Line(
          new THREE.BufferGeometry().setFromPoints(pts),
          new THREE.LineBasicMaterial({
            color: r === 0.25 ? 0x0284c7 : 0x94a3b8,
            transparent: true,
            opacity: r === 0.25 ? 0.35 : 0.25,
          })
        )
      );
    });

    // Official Rotrics Coordinate System Origin (0,0,0) at Shoulder Center (+X Right, +Y Fwd, +Z Up)
    const axesTriad = new THREE.Group();
    axesTriad.position.set(0, 0.13, 0);
    axesTriad.add(
      new THREE.ArrowHelper(new THREE.Vector3(1, 0, 0), new THREE.Vector3(0, 0, 0), 0.11, 0xef4444, 0.02, 0.01),
      new THREE.ArrowHelper(new THREE.Vector3(0, 0, -1), new THREE.Vector3(0, 0, 0), 0.11, 0x10b981, 0.02, 0.01),
      new THREE.ArrowHelper(new THREE.Vector3(0, 1, 0), new THREE.Vector3(0, 0, 0), 0.11, 0x3b82f6, 0.02, 0.01)
    );
    axesTriad.visible = showAxesRef.current;
    axesTriadRef.current = axesTriad;
    scene.add(axesTriad);

    // Live TCP Ground Projection Reticle + Laser Drop Line
    const tcpGroup = new THREE.Group();
    const tcpRing = new THREE.Mesh(
      new THREE.RingGeometry(0.0065, 0.0095, 28),
      new THREE.MeshBasicMaterial({ color: 0x2563eb, side: THREE.DoubleSide })
    );
    tcpRing.rotation.x = -Math.PI / 2;
    tcpRing.position.y = 0.0018;
    tcpGroup.add(tcpRing);

    const tcpCrossGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(-0.014, 0.0019, 0),
      new THREE.Vector3(0.014, 0.0019, 0),
      new THREE.Vector3(0, 0.0019, -0.014),
      new THREE.Vector3(0, 0.0019, 0.014),
    ]);
    tcpGroup.add(
      new THREE.LineSegments(
        tcpCrossGeo,
        new THREE.LineBasicMaterial({ color: 0x2563eb, transparent: true, opacity: 0.65 })
      )
    );

    const tcpLineGeo = new THREE.BufferGeometry().setFromPoints([
      new THREE.Vector3(0, 0.065, 0),
      new THREE.Vector3(0, 0.002, 0),
    ]);
    const tcpLine = new THREE.Line(
      tcpLineGeo,
      new THREE.LineBasicMaterial({ color: 0x2563eb, transparent: true, opacity: 0.55 })
    );
    tcpLine.name = "tcpLine";
    tcpGroup.add(tcpLine);
    tcpGroupRef.current = tcpGroup;
    scene.add(tcpGroup);

    // Real-time 3D TCP Motion Trajectory Trail
    const trailGeo = new THREE.BufferGeometry();
    const trailLine = new THREE.Line(
      trailGeo,
      new THREE.LineBasicMaterial({
        color: 0x0284c7,
        transparent: true,
        opacity: 0.65,
      })
    );
    trailLine.visible = showTrailRef.current;
    trailLineRef.current = trailLine;
    scene.add(trailLine);

    const markersGroup = new THREE.Group();
    markersGroupRef.current = markersGroup;
    scene.add(markersGroup);

    // Load DexArm URDF + PBR Materials
    const manager = new THREE.LoadingManager();
    const loader = new URDFLoader(manager);
    const stlLoader = new STLLoader(manager);
    meshMaterialsRef.current = [];

    loader.loadMeshCb = (path: string, _mgr: THREE.LoadingManager, onComplete: (obj: THREE.Object3D) => void) => {
      stlLoader.load(
        path,
        (geometry) => {
          geometry.computeVertexNormals();
          const isFinger = path.includes("Finger");
          const isWhite = path.includes("00-B_Fix") || path.includes("05-EE");
          const isAccent =
            path.includes("03-Join") ||
            path.includes("06-Out") ||
            path.includes("07-Out") ||
            path.includes("GripperAxis") ||
            path.includes("GripperMount");
          const mat = new THREE.MeshStandardMaterial({
            color: isFinger
              ? 0x0284c7
              : isWhite
                ? 0xf8fafc
                : isAccent
                  ? 0x475569
                  : 0x1e293b,
            roughness: isFinger ? 0.34 : isWhite ? 0.25 : 0.4,
            metalness: isFinger ? 0.08 : isWhite ? 0.06 : 0.26,
          });
          meshMaterialsRef.current.push(mat);
          const mesh = new THREE.Mesh(geometry, mat);
          mesh.castShadow = true;
          mesh.receiveShadow = true;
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

      // Apply initial target angles immediately so arm doesn't pop from zero pose
      if (robot.joints) {
        const init = targetJointsRef.current;
        currentJointsRef.current = { ...init };
        const setJ = (name: string, val: number) => {
          if (robot.joints[name]) robot.joints[name].setJointValue(val);
        };
        setJ("bases", init.a);
        setJ("B_Rot->In_1", init.b);
        setJ("In_1->Join", -init.b);
        setJ("B_Rot->Out_1", init.b);
        setJ("Join->In_2", init.c);
        setJ("In_2->EE", -init.c);
        setJ("Join->Out_2", init.c);
        setJ("GripperMount->GripperAxis", init.wrist);
      }

      // Attach physical Eye-in-Hand USB Camera Model + FOV frustum cone to EE link
      const eeLink = robot.links?.EE;
      if (eeLink) {
        const camRig = new THREE.Group();
        const dRad = calibration?.kinematic?.d_radial ?? -60.0;
        const dLat = calibration?.kinematic?.d_lateral ?? 0.0;
        camRig.position.set(-0.002 - dLat / 1000, -0.11 - dRad / 1000, -0.012);

        const bodyMesh = new THREE.Mesh(
          new THREE.BoxGeometry(0.032, 0.032, 0.014),
          new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.45, metalness: 0.35 })
        );
        bodyMesh.castShadow = true;
        camRig.add(bodyMesh);

        const lensMesh = new THREE.Mesh(
          new THREE.CylinderGeometry(0.0085, 0.0095, 0.014, 20),
          new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.28, metalness: 0.65 })
        );
        lensMesh.rotation.x = Math.PI / 2; // Point along -Z_urdf (down toward table)
        lensMesh.position.set(0, 0, -0.012);
        camRig.add(lensMesh);

        const fovHeight = 0.16;
        const fovCone = new THREE.Mesh(
          new THREE.ConeGeometry(0.072, fovHeight, 4, 1, true),
          new THREE.MeshBasicMaterial({
            color: 0x0ea5e9,
            transparent: true,
            opacity: 0.09,
            side: THREE.DoubleSide,
            depthWrite: false,
          })
        );
        fovCone.rotation.set(Math.PI / 2, Math.PI / 4, 0);
        fovCone.position.set(0, 0, -0.019 - fovHeight / 2);
        fovCone.visible = showFovRef.current;
        fovConeRef.current = fovCone;
        camRig.add(fovCone);

        camRigRef.current = camRig;
        eeLink.add(camRig);
      }

      robotRef.current = robot;
      scene.add(robot);
      setUrdfLoaded(true);
    });

    const clock = new THREE.Clock();
    const tmpTipWorld = new THREE.Vector3();
    const localTipVec = new THREE.Vector3(0, 0, GRIPPER_TIP_Z_OFFSET);
    let raf = 0;
    let velHudAcc = 0;

    const animate = () => {
      raf = requestAnimationFrame(animate);
      const dt = Math.min(clock.getDelta(), 0.05);
      const alpha = 1 - Math.exp(-18.0 * dt);

      const cur = currentJointsRef.current;
      const tgt = targetJointsRef.current;
      const tr = trajRef.current;

      let vA = 0;
      let vB = 0;
      let vC = 0;

      if (tr.active) {
        tr.t = Math.min(tr.t + dt, tr.tf);
        const s = tr.t / tr.tf;
        const s2 = s * s;
        // Section V-A Cubic Polynomial: q(s) = q0 + dq*(3s^2 - 2s^3)
        const posW = 3 * s2 - 2 * s2 * s;
        const velW = (6 * s - 6 * s2) / tr.tf;
        const rad2deg = 180 / Math.PI;

        cur.a = tr.q0.a + (tr.q1.a - tr.q0.a) * posW;
        cur.b = tr.q0.b + (tr.q1.b - tr.q0.b) * posW;
        cur.c = tr.q0.c + (tr.q1.c - tr.q0.c) * posW;
        cur.wrist = tr.q0.wrist + (tr.q1.wrist - tr.q0.wrist) * posW;

        vA = (tr.q1.a - tr.q0.a) * velW * rad2deg;
        vB = (tr.q1.b - tr.q0.b) * velW * rad2deg;
        vC = (tr.q1.c - tr.q0.c) * velW * rad2deg;

        if (s >= 1) {
          tr.active = false;
        }
      } else {
        const invDt = dt > 1e-4 ? 180 / (Math.PI * dt) : 0;
        const da = (tgt.a - cur.a) * alpha;
        const db = (tgt.b - cur.b) * alpha;
        const dc = (tgt.c - cur.c) * alpha;
        cur.a += da;
        cur.b += db;
        cur.c += dc;
        cur.wrist += (tgt.wrist - cur.wrist) * alpha;
        vA = da * invDt;
        vB = db * invDt;
        vC = dc * invDt;
      }
      cur.finger += (tgt.finger - cur.finger) * alpha;

      velHudAcc += dt;
      if (showDynamicsRef.current && velHudAcc >= 0.1) {
        velHudAcc = 0;
        setJointVelDegS([vA, vB, vC]);
      }

      const r = robotRef.current;
      if (r && r.joints) {
        const setJ = (name: string, val: number) => {
          if (r.joints[name]) r.joints[name].setJointValue(val);
        };
        setJ("bases", cur.a);
        setJ("B_Rot->In_1", cur.b);
        setJ("In_1->Join", -cur.b);
        setJ("B_Rot->Out_1", cur.b);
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

        // Update live world-space TCP laser drop line + 3D motion trajectory trail
        const gripLink = r.links?.GripperAxis;
        if (gripLink && tcpGroupRef.current) {
          gripLink.updateWorldMatrix(true, false);
          tmpTipWorld.copy(localTipVec).applyMatrix4(gripLink.matrixWorld);
          const tipH = Math.max(0.004, tmpTipWorld.y);
          tcpGroupRef.current.position.set(tmpTipWorld.x, 0, tmpTipWorld.z);

          const line = tcpGroupRef.current.getObjectByName("tcpLine") as THREE.Line | undefined;
          if (line) {
            line.geometry.setFromPoints([
              new THREE.Vector3(0, tipH, 0),
              new THREE.Vector3(0, 0.002, 0),
            ]);
          }

          if (showTrailRef.current && trailLineRef.current) {
            const pts = trailPointsRef.current;
            const last = pts[pts.length - 1];
            const clampedPt = new THREE.Vector3(tmpTipWorld.x, Math.max(0.004, tmpTipWorld.y), tmpTipWorld.z);
            if (!last || last.distanceToSquared(clampedPt) > 0.000012) {
              pts.push(clampedPt);
              if (pts.length > MAX_TRAIL_POINTS) pts.shift();
              trailLineRef.current.geometry.setFromPoints(pts);
            }
          }
        }
      }

      // Smooth camera preset transitions
      const camAnim = camAnimRef.current;
      if (camAnim?.active) {
        const camAlpha = 1 - Math.exp(-10.0 * dt);
        camera.position.lerp(camAnim.pos, camAlpha);
        controls.target.lerp(camAnim.target, camAlpha);
        if (camera.position.distanceToSquared(camAnim.pos) < 1e-6) {
          camera.position.copy(camAnim.pos);
          controls.target.copy(camAnim.target);
          camAnimRef.current = null;
        }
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
    const resizeObs = new ResizeObserver(onResize);
    resizeObs.observe(container);

    return () => {
      cancelAnimationFrame(raf);
      resizeObs.disconnect();
      controls.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
    };
  }, []);

  const handlePreset = (preset: ViewPreset) => {
    const cfg = VIEW_PRESETS[preset];
    setActivePreset(preset);
    camAnimRef.current = {
      active: true,
      pos: new THREE.Vector3(...cfg.pos),
      target: new THREE.Vector3(...cfg.target),
    };
  };

  const handleClearTrail = () => {
    trailPointsRef.current = [];
    if (trailLineRef.current) {
      trailLineRef.current.geometry.setFromPoints([]);
    }
  };

  const radius = Math.hypot(arm.position.x || 0, arm.position.y || 0);
  const yawDeg = (Math.atan2(arm.position.x || 0, Math.max(arm.position.y || 0, 1)) * 180) / Math.PI;
  const nearLimit = radius < 150 || radius > 358 || Math.abs(yawDeg) > 98;
  const dyn = arm.dynamics;

  return (
    <div className="relative w-full h-full rounded-xl overflow-hidden border border-slate-200/90 bg-[#EEF2F7] shadow-sm select-none">
      <div ref={containerRef} className="w-full h-full" />

      {/* Top Left Badges */}
      <div className="absolute top-3 left-3 flex items-center gap-2 pointer-events-none">
        <span className="px-2.5 py-1 rounded-md text-[11px] font-semibold bg-white/90 border border-slate-200/90 text-slate-700 shadow-xs backdrop-blur-md">
          3D Digital Twin · DexArm + Soft Gripper
        </span>
        <span
          className={`px-2 py-1 rounded-md text-[10px] font-semibold border backdrop-blur-md ${
            nearLimit
              ? "bg-amber-50/95 border-amber-200 text-amber-700"
              : "bg-emerald-50/95 border-emerald-200 text-emerald-700"
          }`}
        >
          {nearLimit ? "Near Reach Limit" : "In Reach"} · R {radius.toFixed(0)} / 380mm
        </span>
        {!urdfLoaded && (
          <span className="px-2 py-1 rounded-md text-[11px] font-medium bg-amber-50 border border-amber-200 text-amber-700">
            Loading STL meshes...
          </span>
        )}
      </div>

      {/* Top Right Camera Presets & Overlay Toggles */}
      <div className="absolute top-3 right-3 flex flex-col items-end gap-1.5">
        <div className="flex items-center gap-0.5 p-0.5 rounded-lg bg-white/90 border border-slate-200/90 shadow-xs backdrop-blur-md">
          {(Object.keys(VIEW_PRESETS) as ViewPreset[]).map((key) => (
            <button
              key={key}
              onClick={() => handlePreset(key)}
              className={`px-2 py-1 rounded-md text-[10px] font-semibold transition ${
                activePreset === key
                  ? "bg-blue-600 text-white shadow-2xs"
                  : "text-slate-600 hover:bg-slate-100"
              }`}
            >
              {VIEW_PRESETS[key].label}
            </button>
          ))}
        </div>

        <div className="flex items-center gap-1 p-0.5 rounded-lg bg-white/90 border border-slate-200/90 shadow-xs backdrop-blur-md">
          <button
            onClick={() => setShowAxes((v) => !v)}
            title="Toggle Rotrics Origin Axes (+X/+Y/+Z)"
            className={`flex items-center gap-1 px-2 py-1 rounded-md text-[10px] font-semibold transition ${
              showAxes ? "bg-indigo-50 text-indigo-700 border border-indigo-200" : "text-slate-500 hover:bg-slate-100"
            }`}
          >
            <Axis3d className="w-3 h-3" />
            Axes
          </button>
          <button
            onClick={() => setShowFov((v) => !v)}
            title="Toggle Camera FOV Cone"
            className={`flex items-center gap-1 px-2 py-1 rounded-md text-[10px] font-semibold transition ${
              showFov ? "bg-sky-50 text-sky-700 border border-sky-200" : "text-slate-500 hover:bg-slate-100"
            }`}
          >
            <Camera className="w-3 h-3" />
            FOV
          </button>
          <button
            onClick={() => setShowTrail((v) => !v)}
            title="Toggle 3D Trajectory Trail"
            className={`flex items-center gap-1 px-2 py-1 rounded-md text-[10px] font-semibold transition ${
              showTrail ? "bg-blue-50 text-blue-700 border border-blue-200" : "text-slate-500 hover:bg-slate-100"
            }`}
          >
            <Route className="w-3 h-3" />
            Trail
          </button>
          {showTrail && (
            <button
              onClick={handleClearTrail}
              title="Clear Trajectory Trail"
              className="p-1 rounded-md text-slate-400 hover:text-slate-700 hover:bg-slate-100 transition"
            >
              <RotateCcw className="w-3 h-3" />
            </button>
          )}
          <button
            onClick={() => setXrayMode((v) => !v)}
            title="Toggle Translucent X-Ray View"
            className={`flex items-center gap-1 px-2 py-1 rounded-md text-[10px] font-semibold transition ${
              xrayMode ? "bg-slate-800 text-white" : "text-slate-500 hover:bg-slate-100"
            }`}
          >
            <Eye className="w-3 h-3" />
            X-Ray
          </button>
          <button
            onClick={() => setShowDynamics((v) => !v)}
            title="Toggle Jacobian & Euler-Lagrange Dynamics Telemetry"
            className={`flex items-center gap-1 px-2 py-1 rounded-md text-[10px] font-semibold transition ${
              showDynamics ? "bg-emerald-50 text-emerald-700 border border-emerald-200" : "text-slate-500 hover:bg-slate-100"
            }`}
          >
            <Activity className="w-3 h-3" />
            Dyn
          </button>
        </div>
      </div>

      {/* Kinematics, Jacobian & Euler-Lagrange Dynamics Overlay */}
      {showDynamics && dyn && (
        <div className="absolute bottom-13 left-3 w-[235px] bg-white/90 border border-slate-200/90 rounded-lg px-2.5 py-2 shadow-xs backdrop-blur-md pointer-events-none text-[10px] space-y-1.5">
          <div className="flex items-center justify-between">
            <span className="font-semibold text-slate-600 uppercase tracking-wider text-[9px]">
              Jacobian &amp; Dynamics
            </span>
            <span
              className={`px-1.5 py-0.5 rounded font-semibold uppercase text-[9px] ${
                dyn.singularity_status === "optimal"
                  ? "bg-emerald-50 text-emerald-700"
                  : dyn.singularity_status === "boundary"
                    ? "bg-amber-50 text-amber-700"
                    : "bg-red-50 text-red-700"
              }`}
            >
              {dyn.singularity_status === "optimal"
                ? `Dex ${dyn.dexterity_pct}%`
                : dyn.singularity_status === "boundary"
                  ? `Edge ${dyn.dexterity_pct}%`
                  : `Singular ${dyn.dexterity_pct}%`}
            </span>
          </div>

          <div className="grid grid-cols-3 gap-1 font-mono tabular-nums text-slate-700">
            <div className="bg-slate-50/90 rounded px-1.5 py-0.5 border border-slate-200/60">
              <div className="text-[8.5px] text-slate-400">τB Shldr</div>
              <div className="font-semibold">{dyn.torques_nm.b.toFixed(2)} Nm</div>
            </div>
            <div className="bg-slate-50/90 rounded px-1.5 py-0.5 border border-slate-200/60">
              <div className="text-[8.5px] text-slate-400">τC Elbow</div>
              <div className="font-semibold">{dyn.torques_nm.c.toFixed(2)} Nm</div>
            </div>
            <div className="bg-slate-50/90 rounded px-1.5 py-0.5 border border-slate-200/60">
              <div className="text-[8.5px] text-slate-400">Load / Pay</div>
              <div className="font-semibold">{dyn.torque_load_pct.toFixed(0)}% · {dyn.payload_g}g</div>
            </div>
          </div>

          <div className="flex items-center justify-between font-mono tabular-nums text-[9.5px] text-slate-500">
            <span>
              q̇: {Math.abs(jointVelDegS[0]).toFixed(0)} / {Math.abs(jointVelDegS[1]).toFixed(0)} / {Math.abs(jointVelDegS[2]).toFixed(0)} °/s
            </span>
            <span className="text-slate-400">max 100°/s</span>
          </div>
        </div>
      )}

      {/* Bottom Telemetry Bar */}
      <div className="absolute bottom-3 left-3 right-3 flex items-center justify-between gap-2 pointer-events-none">
        <div className="flex items-center gap-2.5 text-[11px] font-mono tabular-nums text-slate-600 bg-white/90 px-3 py-1.5 rounded-lg border border-slate-200/90 shadow-xs backdrop-blur-md">
          <span>X {arm.position.x.toFixed(1)}</span>
          <span className="text-slate-300">|</span>
          <span>Y {arm.position.y.toFixed(1)}</span>
          <span className="text-slate-300">|</span>
          <span>Z {arm.position.z.toFixed(1)}</span>
        </div>

        <div className="flex items-center gap-2.5 text-[11px] font-mono tabular-nums text-slate-600 bg-white/90 px-3 py-1.5 rounded-lg border border-slate-200/90 shadow-xs backdrop-blur-md">
          <span>θA {arm.position.a.toFixed(1)}°</span>
          <span className="text-slate-300">|</span>
          <span>θB {arm.position.b.toFixed(1)}°</span>
          <span className="text-slate-300">|</span>
          <span>θC {arm.position.c.toFixed(1)}°</span>
          <span className="text-slate-300">|</span>
          <span>Wrist {arm.wrist_angle.toFixed(1)}°</span>
        </div>
      </div>
    </div>
  );
};
