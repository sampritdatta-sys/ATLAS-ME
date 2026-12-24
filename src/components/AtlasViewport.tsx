import { useEffect, useRef } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import {
  ATLAS_URDF,
  LIDAR_SPEC,
  type Nav2Config,
} from '../sim/constants.ts';
import {
  CHARACTER_RADIUS,
  stepCharacter,
  type CharacterState,
} from '../sim/character.ts';
import type { OccupancyGrid } from '../sim/occupancyGrid.ts';
import type { PidConfig } from '../sim/pidController.ts';
import {
  computeFollowCommand,
  computeNavCommand,
  type Waypoint,
} from '../sim/planner.ts';
import {
  buildTelemetrySnapshot,
  stepSimulation,
  type RobotState,
  type TelemetrySnapshot,
} from '../sim/simulation.ts';
import type { CylinderObstacle, WorldDefinition } from '../sim/worlds.ts';

export type CameraMode = 'orbit' | 'follow' | 'top';

export interface ViewportOptions {
  world: WorldDefinition;
  startPoint: Waypoint;
  finishPoint: Waypoint;
  runActive: boolean;
  exploring: boolean;
  followMode: boolean;
  followDistance: number;
  scanRateHz: number;
  dynamicObstacles: CylinderObstacle[];
  navPath: Waypoint[];
  navGoal: Waypoint | null;
  navConfig: Nav2Config;
  pidConfig: PidConfig;
  watchdogTest: boolean;
  paused: boolean;
  showLidarRays: boolean;
  showLidarPoints: boolean;
  showTfFrames: boolean;
  showOdomTrail: boolean;
  cameraMode: CameraMode;
  resetToken: number;
}

export interface FollowTelemetry {
  distance: number;
  status: 'following' | 'holding' | 'backing' | 'avoiding';
  x: number;
  y: number;
}

interface AtlasViewportProps {
  robotStateRef: React.MutableRefObject<RobotState>;
  characterStateRef: React.MutableRefObject<CharacterState>;
  occupancyGridRef: React.MutableRefObject<OccupancyGrid>;
  options: ViewportOptions;
  onTelemetry: (snap: TelemetrySnapshot) => void;
  onScanUpdate: () => void;
  onGoalReached: (collidedDuringNav: boolean) => void;
  onNavBlocked: () => void;
  onFloorClick?: (pt: Waypoint) => void;
  onFollowTelemetry?: (info: FollowTelemetry) => void;
}

const MAX_TRAIL_POINTS = 700;

function detectSoftwareGl(): boolean {
  const probe = document.createElement('canvas');
  const gl = probe.getContext('webgl2');
  if (!gl) return true;
  const ext = gl.getExtension('WEBGL_debug_renderer_info');
  const param = ext ? ext.UNMASKED_RENDERER_WEBGL : gl.RENDERER;
  const gpu = String(gl.getParameter(param));
  gl.getExtension('WEBGL_lose_context')?.loseContext();
  return /SwiftShader|llvmpipe|softpipe|Software|Basic Render/i.test(gpu);
}

function createGroundTexture(
  maxAnisotropy: number,
  groundSize: number
): THREE.CanvasTexture {
  const size = 512;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#c8ced6';
  ctx.fillRect(0, 0, size, size);

  for (let i = 0; i < 3000; i++) {
    const x = (i * 73) % size;
    const y = (i * 197 + Math.floor(i / 8) * 13) % size;
    const shade = 192 + ((i * 29) % 18);
    ctx.fillStyle = `rgb(${shade}, ${shade + 4}, ${shade + 10})`;
    ctx.fillRect(x, y, 2, 2);
  }

  ctx.strokeStyle = 'rgba(71, 85, 105, 0.2)';
  ctx.lineWidth = 2;
  for (let i = 0; i <= 4; i++) {
    const p = (i * size) / 4;
    ctx.beginPath();
    ctx.moveTo(p, 0);
    ctx.lineTo(p, size);
    ctx.stroke();
    ctx.beginPath();
    ctx.moveTo(0, p);
    ctx.lineTo(size, p);
    ctx.stroke();
  }

  ctx.strokeStyle = 'rgba(51, 65, 85, 0.42)';
  ctx.lineWidth = 4;
  ctx.strokeRect(0, 0, size, size);

  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(groundSize, groundSize);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = maxAnisotropy;
  return tex;
}

function createWallTexture(maxAnisotropy: number): THREE.CanvasTexture {
  const size = 256;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#dde2e8';
  ctx.fillRect(0, 0, size, size);

  ctx.strokeStyle = 'rgba(100, 116, 139, 0.24)';
  ctx.lineWidth = 2;
  for (let y = 0; y <= size; y += 64) {
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(size, y);
    ctx.stroke();
  }
  ctx.fillStyle = 'rgba(30, 41, 59, 0.14)';
  ctx.fillRect(0, size - 22, size, 22);

  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.ClampToEdgeWrapping;
  tex.repeat.set(3, 1);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = maxAnisotropy;
  return tex;
}

function createCleanGroundTexture(
  maxAnisotropy: number,
  groundSize: number
): THREE.CanvasTexture {
  const size = 512;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#eef2f6';
  ctx.fillRect(0, 0, size, size);

  ctx.strokeStyle = 'rgba(148, 163, 184, 0.28)';
  ctx.lineWidth = 2;
  ctx.strokeRect(0, 0, size, size);

  ctx.strokeStyle = 'rgba(148, 163, 184, 0.14)';
  ctx.lineWidth = 1;
  ctx.beginPath();
  ctx.moveTo(size * 0.5, 0);
  ctx.lineTo(size * 0.5, size);
  ctx.moveTo(0, size * 0.5);
  ctx.lineTo(size, size * 0.5);
  ctx.stroke();

  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(groundSize, groundSize);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = maxAnisotropy;
  return tex;
}

function createCleanWallTexture(maxAnisotropy: number): THREE.CanvasTexture {
  const size = 256;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#f8fafc';
  ctx.fillRect(0, 0, size, size);
  ctx.fillStyle = '#cbd5e1';
  ctx.fillRect(0, size - 20, size, 20);
  ctx.fillStyle = 'rgba(99, 102, 241, 0.25)';
  ctx.fillRect(0, 0, size, 10);

  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.ClampToEdgeWrapping;
  tex.repeat.set(3, 1);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = maxAnisotropy;
  return tex;
}

function buildCharacterMesh(): {
  root: THREE.Group;
  leftLeg: THREE.Group;
  rightLeg: THREE.Group;
  leftArm: THREE.Group;
  rightArm: THREE.Group;
} {
  const root = new THREE.Group();
  root.name = 'follow_character';

  const skinMat = new THREE.MeshStandardMaterial({ color: 0xf1c27d, roughness: 0.6 });
  const jacketMat = new THREE.MeshStandardMaterial({ color: 0x6366f1, roughness: 0.5 });
  const pantsMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.72 });
  const shoeMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.55 });
  const hairMat = new THREE.MeshStandardMaterial({ color: 0x1e293b, roughness: 0.7 });
  const packMat = new THREE.MeshStandardMaterial({ color: 0x0f172a, roughness: 0.65 });

  // Ground tracking ring so character position is unmistakable
  const ring = new THREE.Mesh(
    new THREE.RingGeometry(0.24, 0.31, 32),
    new THREE.MeshBasicMaterial({
      color: 0x7c3aed,
      side: THREE.DoubleSide,
      transparent: true,
      opacity: 0.85,
    })
  );
  ring.position.z = 0.012;
  root.add(ring);

  // Legs pivoted at hip z = 0.68
  const makeLeg = (sideY: number) => {
    const pivot = new THREE.Group();
    pivot.position.set(0, sideY, 0.68);
    const leg = new THREE.Mesh(new THREE.CylinderGeometry(0.068, 0.056, 0.58, 12), pantsMat);
    leg.rotation.x = Math.PI / 2;
    leg.position.z = -0.31;
    leg.castShadow = true;
    pivot.add(leg);
    const shoe = new THREE.Mesh(new THREE.BoxGeometry(0.18, 0.095, 0.08), shoeMat);
    shoe.position.set(0.035, 0, -0.63);
    shoe.castShadow = true;
    pivot.add(shoe);
    return pivot;
  };
  const leftLeg = makeLeg(0.095);
  const rightLeg = makeLeg(-0.095);
  root.add(leftLeg, rightLeg);

  // Torso jacket
  const torso = new THREE.Mesh(new THREE.BoxGeometry(0.22, 0.34, 0.52), jacketMat);
  torso.position.set(0, 0, 0.94);
  torso.castShadow = true;
  torso.receiveShadow = true;
  root.add(torso);

  // Small backpack on rear (-X) so facing direction is immediately obvious
  const backpack = new THREE.Mesh(new THREE.BoxGeometry(0.1, 0.24, 0.34), packMat);
  backpack.position.set(-0.15, 0, 0.96);
  backpack.castShadow = true;
  root.add(backpack);

  // Arms pivoted at shoulder z = 1.15
  const makeArm = (sideY: number) => {
    const pivot = new THREE.Group();
    pivot.position.set(0, sideY, 1.15);
    const sleeve = new THREE.Mesh(new THREE.CylinderGeometry(0.048, 0.042, 0.42, 10), jacketMat);
    sleeve.rotation.x = Math.PI / 2;
    sleeve.position.z = -0.22;
    sleeve.castShadow = true;
    pivot.add(sleeve);
    const hand = new THREE.Mesh(new THREE.SphereGeometry(0.045, 10, 10), skinMat);
    hand.position.set(0, 0, -0.44);
    pivot.add(hand);
    return pivot;
  };
  const leftArm = makeArm(0.22);
  const rightArm = makeArm(-0.22);
  root.add(leftArm, rightArm);

  // Head + cap visor pointing +X
  const neck = new THREE.Mesh(new THREE.CylinderGeometry(0.055, 0.06, 0.08, 10), skinMat);
  neck.rotation.x = Math.PI / 2;
  neck.position.set(0, 0, 1.24);
  root.add(neck);

  const head = new THREE.Mesh(new THREE.SphereGeometry(0.135, 18, 16), skinMat);
  head.position.set(0, 0, 1.38);
  head.castShadow = true;
  root.add(head);

  const cap = new THREE.Mesh(new THREE.SphereGeometry(0.142, 16, 10, 0, Math.PI * 2, 0, Math.PI * 0.55), hairMat);
  cap.rotation.x = Math.PI / 2;
  cap.position.set(0, 0, 1.39);
  root.add(cap);

  const visor = new THREE.Mesh(new THREE.BoxGeometry(0.11, 0.16, 0.02), hairMat);
  visor.position.set(0.11, 0, 1.41);
  root.add(visor);

  return { root, leftLeg, rightLeg, leftArm, rightArm };
}

function buildAxesGroup(length: number, thickness: number): THREE.Group {
  const group = new THREE.Group();
  const xMesh = new THREE.Mesh(
    new THREE.CylinderGeometry(thickness, thickness, length, 8),
    new THREE.MeshBasicMaterial({ color: 0xef4444 })
  );
  xMesh.rotation.z = -Math.PI / 2;
  xMesh.position.x = length / 2;
  group.add(xMesh);

  const yMesh = new THREE.Mesh(
    new THREE.CylinderGeometry(thickness, thickness, length, 8),
    new THREE.MeshBasicMaterial({ color: 0x22c55e })
  );
  yMesh.position.y = length / 2;
  group.add(yMesh);

  const zMesh = new THREE.Mesh(
    new THREE.CylinderGeometry(thickness, thickness, length, 8),
    new THREE.MeshBasicMaterial({ color: 0x3b82f6 })
  );
  zMesh.rotation.x = Math.PI / 2;
  zMesh.position.z = length / 2;
  group.add(zMesh);

  return group;
}

function buildAtlasRobot(): {
  root: THREE.Group;
  leftWheel: THREE.Group;
  rightWheel: THREE.Group;
  lidarSpinner: THREE.Group;
  baseAxes: THREE.Group;
  lidarAxes: THREE.Group;
} {
  const root = new THREE.Group();
  root.name = 'atlas_base_link';

  const bodyMat = new THREE.MeshPhysicalMaterial({
    color: 0x1a4dcc,
    roughness: 0.34,
    metalness: 0.25,
    clearcoat: 0.45,
    clearcoatRoughness: 0.22,
  });
  const deckMat = new THREE.MeshStandardMaterial({
    color: 0x1e293b,
    roughness: 0.68,
    metalness: 0.35,
  });
  const accentMat = new THREE.MeshStandardMaterial({
    color: 0x38bdf8,
    roughness: 0.25,
    metalness: 0.15,
    emissive: 0x0c4a6e,
    emissiveIntensity: 0.35,
  });
  const metalMat = new THREE.MeshStandardMaterial({
    color: 0xcbd5e1,
    roughness: 0.26,
    metalness: 0.85,
  });
  const tireMat = new THREE.MeshStandardMaterial({
    color: 0x18181b,
    roughness: 0.88,
    metalness: 0.05,
  });
  const hubMat = new THREE.MeshStandardMaterial({
    color: 0x94a3b8,
    roughness: 0.32,
    metalness: 0.8,
  });
  const lidarMat = new THREE.MeshPhysicalMaterial({
    color: 0xcc1a1a,
    roughness: 0.3,
    metalness: 0.3,
    clearcoat: 0.6,
  });
  const opticMat = new THREE.MeshStandardMaterial({
    color: 0x0f172a,
    roughness: 0.12,
    metalness: 0.9,
  });

  const chassis = new THREE.Mesh(
    new THREE.BoxGeometry(ATLAS_URDF.bodyX, ATLAS_URDF.bodyY, ATLAS_URDF.bodyZ),
    bodyMat
  );
  chassis.position.set(0, 0, ATLAS_URDF.bodyOffsetZ);
  chassis.castShadow = true;
  chassis.receiveShadow = true;
  root.add(chassis);

  const upperDeck = new THREE.Mesh(
    new THREE.BoxGeometry(ATLAS_URDF.bodyX * 0.9, ATLAS_URDF.bodyY * 0.88, 0.008),
    deckMat
  );
  upperDeck.position.set(0, 0, ATLAS_URDF.bodyOffsetZ + ATLAS_URDF.bodyZ * 0.5 + 0.004);
  upperDeck.castShadow = true;
  root.add(upperDeck);

  const frontStrip = new THREE.Mesh(
    new THREE.BoxGeometry(0.012, ATLAS_URDF.bodyY * 0.68, 0.014),
    accentMat
  );
  frontStrip.position.set(ATLAS_URDF.bodyX * 0.5 + 0.002, 0, ATLAS_URDF.bodyOffsetZ + 0.006);
  root.add(frontStrip);

  for (const side of [-1, 1]) {
    const rail = new THREE.Mesh(
      new THREE.BoxGeometry(ATLAS_URDF.bodyX * 0.72, 0.008, 0.012),
      metalMat
    );
    rail.position.set(0, side * (ATLAS_URDF.bodyY * 0.5 + 0.001), ATLAS_URDF.bodyOffsetZ + 0.012);
    root.add(rail);
  }

  const lidarDeckZ = ATLAS_URDF.lidarOffsetZ - ATLAS_URDF.lidarLength * 0.5;
  const pillarBottomZ = ATLAS_URDF.bodyOffsetZ + ATLAS_URDF.bodyZ * 0.5 + 0.008;
  const pillarH = Math.max(0.01, lidarDeckZ - pillarBottomZ);
  const pillarGeo = new THREE.CylinderGeometry(0.004, 0.004, pillarH, 10);
  for (const sx of [-0.042, 0.042]) {
    for (const sy of [-0.042, 0.042]) {
      const pillar = new THREE.Mesh(pillarGeo, metalMat);
      pillar.rotation.x = Math.PI / 2;
      pillar.position.set(sx, sy, pillarBottomZ + pillarH * 0.5);
      pillar.castShadow = true;
      root.add(pillar);
    }
  }

  const lidarPlate = new THREE.Mesh(
    new THREE.BoxGeometry(0.1, 0.1, 0.006),
    deckMat
  );
  lidarPlate.position.set(0, 0, lidarDeckZ - 0.003);
  root.add(lidarPlate);

  const buildWheel = (yPos: number) => {
    const wheelGroup = new THREE.Group();
    wheelGroup.position.set(0, yPos, 0);
    const tire = new THREE.Mesh(
      new THREE.CylinderGeometry(ATLAS_URDF.wheelR, ATLAS_URDF.wheelR, ATLAS_URDF.wheelW, 24),
      tireMat
    );
    tire.castShadow = true;
    tire.receiveShadow = true;
    wheelGroup.add(tire);

    const hub = new THREE.Mesh(
      new THREE.CylinderGeometry(ATLAS_URDF.wheelR * 0.58, ATLAS_URDF.wheelR * 0.58, ATLAS_URDF.wheelW + 0.003, 16),
      hubMat
    );
    wheelGroup.add(hub);

    const spoke = new THREE.Mesh(
      new THREE.BoxGeometry(ATLAS_URDF.wheelR * 0.95, ATLAS_URDF.wheelW + 0.005, 0.005),
      deckMat
    );
    wheelGroup.add(spoke);
    return wheelGroup;
  };

  const leftWheel = buildWheel(ATLAS_URDF.wheelY);
  const rightWheel = buildWheel(-ATLAS_URDF.wheelY);
  root.add(leftWheel);
  root.add(rightWheel);

  for (const cx of [ATLAS_URDF.casterX, -ATLAS_URDF.casterX]) {
    const fork = new THREE.Mesh(
      new THREE.CylinderGeometry(0.011, 0.009, 0.028, 10),
      metalMat
    );
    fork.rotation.x = Math.PI / 2;
    fork.position.set(cx, 0, ATLAS_URDF.casterOffsetZ + 0.016);
    root.add(fork);

    const caster = new THREE.Mesh(
      new THREE.SphereGeometry(ATLAS_URDF.casterR, 16, 12),
      metalMat
    );
    caster.position.set(cx, 0, ATLAS_URDF.casterOffsetZ);
    caster.castShadow = true;
    root.add(caster);
  }

  const lidarBase = new THREE.Mesh(
    new THREE.CylinderGeometry(ATLAS_URDF.lidarRadius * 1.05, ATLAS_URDF.lidarRadius * 1.08, ATLAS_URDF.lidarLength * 0.35, 24),
    deckMat
  );
  lidarBase.rotation.x = Math.PI / 2;
  lidarBase.position.set(0, 0, ATLAS_URDF.lidarOffsetZ - ATLAS_URDF.lidarLength * 0.32);
  root.add(lidarBase);

  const lidarSpinner = new THREE.Group();
  lidarSpinner.position.set(0, 0, ATLAS_URDF.lidarOffsetZ + ATLAS_URDF.lidarLength * 0.08);
  const turret = new THREE.Mesh(
    new THREE.CylinderGeometry(ATLAS_URDF.lidarRadius, ATLAS_URDF.lidarRadius, ATLAS_URDF.lidarLength * 0.72, 24),
    lidarMat
  );
  turret.rotation.x = Math.PI / 2;
  turret.castShadow = true;
  lidarSpinner.add(turret);

  const lensWindow = new THREE.Mesh(
    new THREE.BoxGeometry(0.014, 0.022, 0.014),
    opticMat
  );
  lensWindow.position.set(ATLAS_URDF.lidarRadius - 0.003, 0, 0);
  lidarSpinner.add(lensWindow);
  root.add(lidarSpinner);

  const shadowCanvas = document.createElement('canvas');
  shadowCanvas.width = 64;
  shadowCanvas.height = 64;
  const sCtx = shadowCanvas.getContext('2d')!;
  const grad = sCtx.createRadialGradient(32, 32, 6, 32, 32, 30);
  grad.addColorStop(0, 'rgba(15, 23, 42, 0.45)');
  grad.addColorStop(1, 'rgba(15, 23, 42, 0.0)');
  sCtx.fillStyle = grad;
  sCtx.fillRect(0, 0, 64, 64);
  const contactShadow = new THREE.Mesh(
    new THREE.PlaneGeometry(0.38, 0.3),
    new THREE.MeshBasicMaterial({
      map: new THREE.CanvasTexture(shadowCanvas),
      transparent: true,
      depthWrite: false,
      polygonOffset: true,
      polygonOffsetFactor: -2,
    })
  );
  contactShadow.position.set(0, 0, -ATLAS_URDF.wheelR + 0.002);
  root.add(contactShadow);

  const baseAxes = buildAxesGroup(0.24, 0.004);
  baseAxes.position.set(0, 0, 0.002);
  root.add(baseAxes);

  const lidarAxes = buildAxesGroup(0.14, 0.003);
  lidarAxes.position.set(0, 0, ATLAS_URDF.lidarOffsetZ + ATLAS_URDF.lidarLength * 0.55);
  root.add(lidarAxes);

  return { root, leftWheel, rightWheel, lidarSpinner, baseAxes, lidarAxes };
}

function disposeGroup(group: THREE.Group): void {
  group.traverse((obj) => {
    if (obj instanceof THREE.Mesh) {
      obj.geometry.dispose();
      if (Array.isArray(obj.material)) {
        obj.material.forEach((m) => m.dispose());
      } else {
        obj.material.dispose();
      }
    }
  });
  group.clear();
}

const _camTarget = new THREE.Vector3();
const _desiredCamPos = new THREE.Vector3();
const _prevRobotPos = new THREE.Vector3();
const _curRobotPos = new THREE.Vector3();
const _deltaPos = new THREE.Vector3();
const _raycaster = new THREE.Raycaster();
const _pointerNdc = new THREE.Vector2();
const _floorPlane = new THREE.Plane(new THREE.Vector3(0, 1, 0), 0);
const _hitPoint = new THREE.Vector3();

export function AtlasViewport({
  robotStateRef,
  characterStateRef,
  occupancyGridRef,
  options,
  onTelemetry,
  onScanUpdate,
  onGoalReached,
  onNavBlocked,
  onFloorClick,
  onFollowTelemetry,
}: AtlasViewportProps) {
  const mountRef = useRef<HTMLDivElement | null>(null);
  const optionsRef = useRef(options);
  optionsRef.current = options;

  const callbacksRef = useRef({
    onTelemetry,
    onScanUpdate,
    onGoalReached,
    onNavBlocked,
    onFloorClick,
    onFollowTelemetry,
  });
  callbacksRef.current = {
    onTelemetry,
    onScanUpdate,
    onGoalReached,
    onNavBlocked,
    onFloorClick,
    onFollowTelemetry,
  };

  const lastResetRef = useRef(options.resetToken);
  const cameraModePrevRef = useRef<CameraMode>(options.cameraMode);

  useEffect(() => {
    const container = mountRef.current;
    if (!container) return;

    const isSoftwareGl = detectSoftwareGl();

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0f172a);
    scene.fog = new THREE.Fog(0x0f172a, 13, 34);

    const width = Math.max(container.clientWidth, 1);
    const height = Math.max(container.clientHeight, 1);

    const camera = new THREE.PerspectiveCamera(45, width / height, 0.05, 90);
    camera.position.set(5.2, 4.8, 5.4);

    const renderer = new THREE.WebGLRenderer({
      antialias: !isSoftwareGl,
      powerPreference: 'high-performance',
    });
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.08;
    renderer.setPixelRatio(isSoftwareGl ? 1 : Math.min(window.devicePixelRatio, 2));
    renderer.setSize(width, height);
    renderer.shadowMap.enabled = !isSoftwareGl;
    renderer.shadowMap.type = THREE.PCFSoftShadowMap;
    container.appendChild(renderer.domElement);

    const pmremGenerator = new THREE.PMREMGenerator(renderer);
    const envTarget = pmremGenerator.fromScene(new RoomEnvironment(), 0.04);
    scene.environment = envTarget.texture;
    pmremGenerator.dispose();

    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = !isSoftwareGl;
    controls.dampingFactor = 0.07;
    controls.minDistance = 0.6;
    controls.maxDistance = 24;
    controls.maxPolarAngle = Math.PI * 0.485;
    controls.target.set(0, 0.1, 0);
    controls.update();

    const rosWorld = new THREE.Group();
    rosWorld.rotation.x = -Math.PI / 2;
    scene.add(rosWorld);

    const hemi = new THREE.HemisphereLight(0xdbeafe, 0x334155, 0.85);
    scene.add(hemi);

    const sun = new THREE.DirectionalLight(0xfff7ed, 2.2);
    sun.position.set(6, 11, 3);
    sun.castShadow = !isSoftwareGl;
    sun.shadow.mapSize.set(2048, 2048);
    sun.shadow.camera.left = -7;
    sun.shadow.camera.right = 7;
    sun.shadow.camera.top = 7;
    sun.shadow.camera.bottom = -7;
    sun.shadow.camera.near = 1;
    sun.shadow.camera.far = 28;
    sun.shadow.bias = -0.0005;
    sun.shadow.normalBias = 0.02;
    scene.add(sun);

    const rimLight = new THREE.DirectionalLight(0x93c5fd, 0.55);
    rimLight.position.set(-6, 4, -6);
    scene.add(rimLight);

    const maxAniso = renderer.capabilities.getMaxAnisotropy();
    const wallTex = createWallTexture(maxAniso);
    const cleanWallTex = createCleanWallTexture(maxAniso);

    const worldGroup = new THREE.Group();
    rosWorld.add(worldGroup);

    const dynamicGroup = new THREE.Group();
    rosWorld.add(dynamicGroup);

    const odomAxes = buildAxesGroup(0.45, 0.006);
    odomAxes.position.set(0, 0, 0.004);
    rosWorld.add(odomAxes);

    const rebuildWorldMesh = (world: WorldDefinition) => {
      disposeGroup(worldGroup);

      const isCleanRoom = world.id === 'follow_room';
      scene.background = new THREE.Color(isCleanRoom ? 0xdbe4ee : 0x0f172a);
      scene.fog = new THREE.Fog(isCleanRoom ? 0xdbe4ee : 0x0f172a, 15, 38);

      const gTex = isCleanRoom
        ? createCleanGroundTexture(maxAniso, world.groundSize)
        : createGroundTexture(maxAniso, world.groundSize);
      const ground = new THREE.Mesh(
        new THREE.PlaneGeometry(world.groundSize, world.groundSize),
        new THREE.MeshStandardMaterial({
          map: gTex,
          roughness: isCleanRoom ? 0.72 : 0.9,
          metalness: 0.02,
          polygonOffset: true,
          polygonOffsetFactor: 1,
        })
      );
      ground.receiveShadow = true;
      worldGroup.add(ground);

      for (const box of world.boxes) {
        const mesh = new THREE.Mesh(
          new THREE.BoxGeometry(box.sx, box.sy, box.sz),
          box.kind === 'wall'
            ? new THREE.MeshStandardMaterial({
                map: isCleanRoom ? cleanWallTex : wallTex,
                roughness: isCleanRoom ? 0.65 : 0.82,
                metalness: 0.04,
              })
            : new THREE.MeshStandardMaterial({
                color: box.color ?? 0xd97706,
                roughness: 0.58,
                metalness: 0.08,
              })
        );
        mesh.position.set(box.x, box.y, box.z);
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        worldGroup.add(mesh);

        if (box.kind === 'wall') {
          const cap = new THREE.Mesh(
            new THREE.BoxGeometry(box.sx, box.sy, 0.025),
            new THREE.MeshStandardMaterial({
              color: isCleanRoom ? 0x6366f1 : 0x475569,
              roughness: isCleanRoom ? 0.45 : 0.7,
              metalness: 0.25,
            })
          );
          cap.position.set(box.x, box.y, box.z + box.sz * 0.5 + 0.012);
          worldGroup.add(cap);
        }
      }

      for (const cyl of world.cylinders) {
        const mesh = new THREE.Mesh(
          new THREE.CylinderGeometry(cyl.radius, cyl.radius, cyl.length, 28),
          new THREE.MeshStandardMaterial({
            color: cyl.color ?? 0x0d9488,
            roughness: 0.45,
            metalness: 0.15,
          })
        );
        mesh.rotation.x = Math.PI / 2;
        mesh.position.set(cyl.x, cyl.y, cyl.z);
        mesh.castShadow = true;
        mesh.receiveShadow = true;
        worldGroup.add(mesh);
      }
    };

    const rebuildDynamicObstacles = (obstacles: CylinderObstacle[]) => {
      disposeGroup(dynamicGroup);
      for (const d of obstacles) {
        const coneGroup = new THREE.Group();
        coneGroup.position.set(d.x, d.y, 0);

        const body = new THREE.Mesh(
          new THREE.CylinderGeometry(d.radius * 0.85, d.radius, d.length, 20),
          new THREE.MeshStandardMaterial({
            color: d.color ?? 0xe11d48,
            roughness: 0.42,
            metalness: 0.08,
          })
        );
        body.rotation.x = Math.PI / 2;
        body.position.z = d.length * 0.5;
        body.castShadow = true;
        coneGroup.add(body);

        const stripe = new THREE.Mesh(
          new THREE.CylinderGeometry(d.radius * 0.9, d.radius * 0.93, 0.07, 20),
          new THREE.MeshStandardMaterial({
            color: 0xf8fafc,
            roughness: 0.4,
            metalness: 0.1,
          })
        );
        stripe.rotation.x = Math.PI / 2;
        stripe.position.z = d.length * 0.65;
        coneGroup.add(stripe);

        dynamicGroup.add(coneGroup);
      }
    };

    let currentWorldId = optionsRef.current.world.id;
    let currentDynSig = '';
    rebuildWorldMesh(optionsRef.current.world);

    const robot = buildAtlasRobot();
    robot.root.position.set(
      robotStateRef.current.x,
      robotStateRef.current.y,
      ATLAS_URDF.wheelR
    );
    rosWorld.add(robot.root);

    // Articulated 3D character for Follow Room & follow mode
    const characterMesh = buildCharacterMesh();
    characterMesh.root.visible = false;
    rosWorld.add(characterMesh.root);

    // Subtle tether line between ATLAS and the followed character
    const followLinePositions = new Float32Array(2 * 3);
    const followLineGeo = new THREE.BufferGeometry();
    followLineGeo.setAttribute('position', new THREE.BufferAttribute(followLinePositions, 3));
    const followLine = new THREE.Line(
      followLineGeo,
      new THREE.LineBasicMaterial({
        color: 0x7c3aed,
        transparent: true,
        opacity: 0.72,
      })
    );
    followLine.visible = false;
    followLine.frustumCulled = false;
    rosWorld.add(followLine);

    // Floor click target marker for manual character walk
    const charTargetMarker = new THREE.Mesh(
      new THREE.RingGeometry(0.11, 0.17, 28),
      new THREE.MeshBasicMaterial({
        color: 0x7c3aed,
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.85,
      })
    );
    charTargetMarker.position.z = 0.014;
    charTargetMarker.visible = false;
    rosWorld.add(charTargetMarker);

    // Lidar 3D ray fan & hits
    const rayPositions = new Float32Array(LIDAR_SPEC.samples * 2 * 3);
    const rayGeo = new THREE.BufferGeometry();
    rayGeo.setAttribute('position', new THREE.BufferAttribute(rayPositions, 3));
    const rayLines = new THREE.LineSegments(
      rayGeo,
      new THREE.LineBasicMaterial({
        color: 0x38bdf8,
        transparent: true,
        opacity: 0.24,
        depthWrite: false,
      })
    );
    rayLines.frustumCulled = false;
    rosWorld.add(rayLines);

    const hitPositions = new Float32Array(LIDAR_SPEC.samples * 3);
    const hitGeo = new THREE.BufferGeometry();
    hitGeo.setAttribute('position', new THREE.BufferAttribute(hitPositions, 3));
    const hitPoints = new THREE.Points(
      hitGeo,
      new THREE.PointsMaterial({
        color: 0xff3b30,
        size: 0.06,
        sizeAttenuation: true,
        depthWrite: false,
      })
    );
    hitPoints.frustumCulled = false;
    rosWorld.add(hitPoints);

    // Odometry trail
    const trailPositions = new Float32Array(MAX_TRAIL_POINTS * 3);
    const trailGeo = new THREE.BufferGeometry();
    trailGeo.setAttribute('position', new THREE.BufferAttribute(trailPositions, 3));
    trailGeo.setDrawRange(0, 0);
    const trailLine = new THREE.Line(
      trailGeo,
      new THREE.LineBasicMaterial({ color: 0x34d399, transparent: true, opacity: 0.8 })
    );
    trailLine.frustumCulled = false;
    rosWorld.add(trailLine);

    // Nav2 global path line + goal marker
    const pathPositions = new Float32Array(400 * 3);
    const pathGeo = new THREE.BufferGeometry();
    pathGeo.setAttribute('position', new THREE.BufferAttribute(pathPositions, 3));
    pathGeo.setDrawRange(0, 0);
    const navPathLine = new THREE.Line(
      pathGeo,
      new THREE.LineBasicMaterial({ color: 0xfacc15, linewidth: 2 })
    );
    navPathLine.frustumCulled = false;
    rosWorld.add(navPathLine);

    const goalMarker = new THREE.Mesh(
      new THREE.RingGeometry(0.11, 0.19, 28),
      new THREE.MeshBasicMaterial({
        color: 0xfacc15,
        side: THREE.DoubleSide,
        transparent: true,
        opacity: 0.9,
      })
    );
    goalMarker.position.z = 0.015;
    goalMarker.visible = false;
    rosWorld.add(goalMarker);

    // 3D Start Pad (emerald disc + ring + crisp canvas label)
    const makePadTexture = (label: string, bg: string, fg: string, checkered = false) => {
      const c = document.createElement('canvas');
      c.width = 256;
      c.height = 256;
      const ctx = c.getContext('2d')!;
      if (checkered) {
        const s = 32;
        for (let y = 0; y < 8; y++) {
          for (let x = 0; x < 8; x++) {
            ctx.fillStyle = (x + y) % 2 === 0 ? '#f8fafc' : '#0f172a';
            ctx.fillRect(x * s, y * s, s, s);
          }
        }
        ctx.fillStyle = 'rgba(245, 158, 11, 0.88)';
        ctx.fillRect(16, 96, 224, 64);
      } else {
        ctx.fillStyle = bg;
        ctx.fillRect(0, 0, 256, 256);
        ctx.strokeStyle = 'rgba(255,255,255,0.85)';
        ctx.lineWidth = 14;
        ctx.strokeRect(14, 14, 228, 228);
      }
      ctx.fillStyle = fg;
      ctx.font = 'bold 46px ui-sans-serif, system-ui, sans-serif';
      ctx.textAlign = 'center';
      ctx.textBaseline = 'middle';
      ctx.fillText(label, 128, 130);
      const tex = new THREE.CanvasTexture(c);
      tex.colorSpace = THREE.SRGBColorSpace;
      tex.anisotropy = maxAniso;
      return tex;
    };

    const startPadGroup = new THREE.Group();
    const startTex = makePadTexture('START', '#059669', '#ecfdf5', false);
    const startDisc = new THREE.Mesh(
      new THREE.PlaneGeometry(0.68, 0.68),
      new THREE.MeshStandardMaterial({
        map: startTex,
        roughness: 0.7,
        metalness: 0.1,
        polygonOffset: true,
        polygonOffsetFactor: -1,
      })
    );
    startDisc.position.z = 0.008;
    startPadGroup.add(startDisc);
    const startPostMat = new THREE.MeshStandardMaterial({ color: 0x10b981, roughness: 0.35, metalness: 0.4 });
    for (const py of [-0.34, 0.34]) {
      const p = new THREE.Mesh(new THREE.CylinderGeometry(0.022, 0.022, 0.28, 12), startPostMat);
      p.rotation.x = Math.PI / 2;
      p.position.set(0, py, 0.14);
      p.castShadow = true;
      startPadGroup.add(p);
    }
    rosWorld.add(startPadGroup);

    // 3D Finish Pad + Arch Gate
    const finishGateGroup = new THREE.Group();
    const finishTex = makePadTexture('FINISH', '#f59e0b', '#0f172a', true);
    const finishPad = new THREE.Mesh(
      new THREE.PlaneGeometry(0.72, 0.72),
      new THREE.MeshStandardMaterial({
        map: finishTex,
        roughness: 0.65,
        metalness: 0.1,
        polygonOffset: true,
        polygonOffsetFactor: -1,
      })
    );
    finishPad.position.z = 0.008;
    finishGateGroup.add(finishPad);

    const postMat = new THREE.MeshStandardMaterial({ color: 0x334155, roughness: 0.3, metalness: 0.8 });
    const barMat = new THREE.MeshStandardMaterial({ color: 0xf59e0b, roughness: 0.35, metalness: 0.3 });
    for (const py of [-0.36, 0.36]) {
      const post = new THREE.Mesh(new THREE.CylinderGeometry(0.026, 0.03, 0.72, 14), postMat);
      post.rotation.x = Math.PI / 2;
      post.position.set(0, py, 0.36);
      post.castShadow = true;
      finishGateGroup.add(post);
    }
    const crossbar = new THREE.Mesh(new THREE.BoxGeometry(0.06, 0.82, 0.11), barMat);
    crossbar.position.set(0, 0, 0.72);
    crossbar.castShadow = true;
    finishGateGroup.add(crossbar);

    const bannerTex = makePadTexture('FINISH', '#f59e0b', '#0f172a', false);
    const bannerMat = new THREE.MeshBasicMaterial({ map: bannerTex });
    const bannerPlaneF = new THREE.Mesh(new THREE.PlaneGeometry(0.62, 0.11), bannerMat);
    bannerPlaneF.rotation.x = Math.PI / 2;
    bannerPlaneF.rotation.y = Math.PI / 2;
    bannerPlaneF.position.set(0.032, 0, 0.72);
    finishGateGroup.add(bannerPlaneF);
    const bannerPlaneB = bannerPlaneF.clone();
    bannerPlaneB.rotation.y = -Math.PI / 2;
    bannerPlaneB.position.set(-0.032, 0, 0.72);
    finishGateGroup.add(bannerPlaneB);
    rosWorld.add(finishGateGroup);

    let trailCount = 0;
    let lastTrailX = 999;
    let lastTrailY = 999;
    let collidedDuringNav = false;
    let blockedCooldown = 0;

    const resetTrail = () => {
      trailCount = 0;
      lastTrailX = 999;
      lastTrailY = 999;
      trailGeo.setDrawRange(0, 0);
    };

    const syncLidarVisuals = (state: RobotState) => {
      const lz = ATLAS_URDF.wheelR + ATLAS_URDF.lidarOffsetZ;
      for (let i = 0; i < LIDAR_SPEC.samples; i++) {
        const valid = state.scanHitValid[i] === 1;
        const hx = state.scanHitX[i];
        const hy = state.scanHitY[i];
        const base = i * 6;
        rayPositions[base] = state.x;
        rayPositions[base + 1] = state.y;
        rayPositions[base + 2] = lz;
        rayPositions[base + 3] = hx;
        rayPositions[base + 4] = hy;
        rayPositions[base + 5] = lz;

        const pBase = i * 3;
        hitPositions[pBase] = valid ? hx : 0;
        hitPositions[pBase + 1] = valid ? hy : 0;
        hitPositions[pBase + 2] = valid ? lz : -100;
      }
      (rayGeo.attributes.position as THREE.BufferAttribute).needsUpdate = true;
      (hitGeo.attributes.position as THREE.BufferAttribute).needsUpdate = true;
    };

    syncLidarVisuals(robotStateRef.current);
    occupancyGridRef.current.integrateScan(robotStateRef.current);

    let frameId = 0;
    let disposed = false;
    let lastNow = performance.now();
    let lastUiPush = 0;
    let lastScanUiPush = 0;
    let userTransitionActive = false;
    const charCollider: CylinderObstacle = {
      id: 'follow_character_collider',
      x: 0,
      y: 0,
      z: 0.25,
      radius: CHARACTER_RADIUS,
      length: 1.5,
      color: 0x7c3aed,
      dynamic: true,
    };
    const simObstaclesScratch: CylinderObstacle[] = [];

    const stopAutoTransition = () => {
      userTransitionActive = false;
    };
    controls.addEventListener('start', stopAutoTransition);

    if (!isSoftwareGl) {
      renderer.compile(scene, camera);
    }

    const onResize = () => {
      if (!container || disposed) return;
      const w = Math.max(container.clientWidth, 1);
      const h = Math.max(container.clientHeight, 1);
      camera.aspect = w / h;
      camera.updateProjectionMatrix();
      renderer.setSize(w, h);
    };
    const resizeObserver = new ResizeObserver(onResize);
    resizeObserver.observe(container);

    // Click on the 3D floor (ignoring orbit drags) to walk the character there
    let downX = 0;
    let downY = 0;
    const onPointerDown = (e: PointerEvent) => {
      downX = e.clientX;
      downY = e.clientY;
    };
    const onPointerUp = (e: PointerEvent) => {
      if (Math.hypot(e.clientX - downX, e.clientY - downY) > 6) return;
      const opts = optionsRef.current;
      if (opts.world.id !== 'follow_room' && !opts.followMode) return;
      const rect = renderer.domElement.getBoundingClientRect();
      _pointerNdc.x = ((e.clientX - rect.left) / rect.width) * 2 - 1;
      _pointerNdc.y = -((e.clientY - rect.top) / rect.height) * 2 + 1;
      _raycaster.setFromCamera(_pointerNdc, camera);
      if (_raycaster.ray.intersectPlane(_floorPlane, _hitPoint)) {
        // Convert Three.js Y-up (x, 0, z) back to ROS Z-up (x, -z)
        callbacksRef.current.onFloorClick?.({ x: _hitPoint.x, y: -_hitPoint.z });
      }
    };
    renderer.domElement.addEventListener('pointerdown', onPointerDown);
    renderer.domElement.addEventListener('pointerup', onPointerUp);

    function afterDraw(cb: () => void) {
      const gl = renderer.getContext() as WebGL2RenderingContext;
      const sync = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0);
      gl.flush();
      const poll = () => {
        if (disposed) {
          if (sync) gl.deleteSync(sync);
          return;
        }
        const st = sync && gl.getSyncParameter(sync, gl.SYNC_STATUS);
        if (st === gl.UNSIGNALED) {
          frameId = window.setTimeout(poll, 5);
        } else {
          if (sync) gl.deleteSync(sync);
          frameId = window.setTimeout(cb, 80);
        }
      };
      frameId = window.setTimeout(poll, 5);
    }

    function tick() {
      if (disposed) return;

      const now = performance.now();
      const dt = Math.min((now - lastNow) / 1000, 0.05);
      lastNow = now;

      const opts = optionsRef.current;
      const state = robotStateRef.current;

      if (opts.world.id !== currentWorldId) {
        currentWorldId = opts.world.id;
        rebuildWorldMesh(opts.world);
        resetTrail();
        collidedDuringNav = false;
        syncLidarVisuals(state);
        callbacksRef.current.onScanUpdate();
      }

      const dynSig = opts.dynamicObstacles
        .map((d) => `${d.id}:${d.x.toFixed(2)},${d.y.toFixed(2)}`)
        .join('|');
      if (dynSig !== currentDynSig) {
        currentDynSig = dynSig;
        rebuildDynamicObstacles(opts.dynamicObstacles);
      }

      if (opts.resetToken !== lastResetRef.current) {
        lastResetRef.current = opts.resetToken;
        resetTrail();
        collidedDuringNav = false;
        blockedCooldown = 0;
        syncLidarVisuals(state);
        callbacksRef.current.onScanUpdate();
        callbacksRef.current.onTelemetry(buildTelemetrySnapshot(state));
      }

      if (opts.cameraMode !== cameraModePrevRef.current) {
        cameraModePrevRef.current = opts.cameraMode;
        if (opts.cameraMode === 'top') userTransitionActive = true;
        else if (opts.cameraMode === 'orbit') userTransitionActive = false;
      }

      const char = characterStateRef.current;
      const showCharacter = opts.world.id === 'follow_room' || opts.followMode;
      characterMesh.root.visible = showCharacter;

      if (!opts.paused && showCharacter) {
        stepCharacter(char, dt, opts.world);
      }

      if (showCharacter) {
        characterMesh.root.position.set(char.x, char.y, 0);
        characterMesh.root.rotation.z = char.yaw;
        const walkingSpeed = Math.hypot(char.vx, char.vy);
        const swing = walkingSpeed > 0.02 ? Math.sin(char.walkPhase) * 0.48 : 0;
        characterMesh.leftLeg.rotation.y = swing;
        characterMesh.rightLeg.rotation.y = -swing;
        characterMesh.leftArm.rotation.y = -swing * 0.78;
        characterMesh.rightArm.rotation.y = swing * 0.78;

        charTargetMarker.visible =
          char.pattern === 'click' &&
          Math.hypot(char.targetX - char.x, char.targetY - char.y) > 0.12;
        if (charTargetMarker.visible) {
          charTargetMarker.position.set(char.targetX, char.targetY, 0.014);
        }
      } else {
        charTargetMarker.visible = false;
      }

      // Autonomous character following mode
      let followInfo: FollowTelemetry | null = null;
      if (!opts.paused && opts.followMode && showCharacter && !opts.watchdogTest) {
        const cmd = computeFollowCommand(
          state.x,
          state.y,
          state.yaw,
          char.x,
          char.y,
          opts.followDistance,
          opts.navConfig,
          state.sectors
        );
        state.cmdVx = cmd.vx;
        state.cmdWz = cmd.wz;
        state.lastCmdSimTime = state.simTime;
        followInfo = {
          distance: cmd.distance,
          status: cmd.status,
          x: char.x,
          y: char.y,
        };
      } else if (
        !opts.paused &&
        opts.navGoal &&
        opts.navPath.length > 0 &&
        !opts.watchdogTest
      ) {
        // Nav2 autonomous goal follower (uses 6-sector lidar clearances)
        const navCmd = computeNavCommand(
          state.x,
          state.y,
          state.yaw,
          opts.navPath,
          opts.navConfig,
          state.sectors
        );
        if (navCmd.reached) {
          state.cmdVx = 0;
          state.cmdWz = 0;
          state.lastCmdSimTime = state.simTime;
          const hadCol = collidedDuringNav;
          collidedDuringNav = false;
          callbacksRef.current.onGoalReached(hadCol);
        } else {
          state.cmdVx = navCmd.vx;
          state.cmdWz = navCmd.wz;
          state.lastCmdSimTime = state.simTime;
          if (navCmd.blockedFront) {
            blockedCooldown += dt;
            if (blockedCooldown > 1.2) {
              blockedCooldown = 0;
              callbacksRef.current.onNavBlocked();
            }
          } else {
            blockedCooldown = 0;
          }
        }
      } else if (
        !opts.paused &&
        !opts.watchdogTest &&
        state.cmdVx === 0 &&
        state.cmdWz === 0
      ) {
        // Keep a normal zero-velocity heartbeat while intentionally idle/parked
        // so the ESP32 watchdog only trips on real dropouts or the test button.
        state.lastCmdSimTime = state.simTime;
      }

      // Sync 3D Start Pad and Finish Gate positions (hide in clean Follow mode)
      startPadGroup.visible = !showCharacter || opts.runActive;
      finishGateGroup.visible = !showCharacter || opts.runActive;
      startPadGroup.position.set(opts.startPoint.x, opts.startPoint.y, 0);
      finishGateGroup.position.set(opts.finishPoint.x, opts.finishPoint.y, 0);

      // Tether line connecting ATLAS to character while following
      followLine.visible = showCharacter && opts.followMode;
      if (followLine.visible) {
        followLinePositions[0] = state.x;
        followLinePositions[1] = state.y;
        followLinePositions[2] = 0.08;
        followLinePositions[3] = char.x;
        followLinePositions[4] = char.y;
        followLinePositions[5] = 0.55;
        (followLineGeo.attributes.position as THREE.BufferAttribute).needsUpdate = true;
      }

      // Manual drive arrival check when a Start->Finish run is active without Nav2
      if (
        !opts.paused &&
        opts.runActive &&
        !opts.exploring &&
        !opts.followMode &&
        !opts.navGoal
      ) {
        const distFinish = Math.hypot(
          state.x - opts.finishPoint.x,
          state.y - opts.finishPoint.y
        );
        if (distFinish <= Math.max(0.28, opts.navConfig.goalTolerance + 0.08)) {
          state.cmdVx = 0;
          state.cmdWz = 0;
          const hadCol = collidedDuringNav;
          collidedDuringNav = false;
          callbacksRef.current.onGoalReached(hadCol);
        }
      }

      _prevRobotPos.set(state.x, 0, -state.y);

      if (!opts.paused) {
        let simObstacles: CylinderObstacle[];
        if (showCharacter) {
          charCollider.x = char.x;
          charCollider.y = char.y;
          simObstaclesScratch.length = 0;
          for (let i = 0; i < opts.dynamicObstacles.length; i++) {
            simObstaclesScratch.push(opts.dynamicObstacles[i]);
          }
          simObstaclesScratch.push(charCollider);
          simObstacles = simObstaclesScratch;
        } else {
          simObstacles = opts.dynamicObstacles;
        }

        const { didScan } = stepSimulation(
          state,
          dt,
          opts.world,
          simObstacles,
          opts.pidConfig,
          opts.watchdogTest,
          opts.scanRateHz
        );
        if (state.colliding && (opts.navGoal || opts.runActive)) {
          collidedDuringNav = true;
        }
        if (didScan) {
          occupancyGridRef.current.integrateScan(state);
          if (state.scanCount % 8 === 0) {
            occupancyGridRef.current.detectFrontiers(state.x, state.y);
          }
          syncLidarVisuals(state);
          if (now - lastScanUiPush >= 125) {
            lastScanUiPush = now;
            callbacksRef.current.onScanUpdate();
          }
        }
      }

      robot.root.position.set(state.x, state.y, ATLAS_URDF.wheelR);
      robot.root.rotation.z = state.yaw;
      robot.leftWheel.rotation.y = state.leftWheelAngle;
      robot.rightWheel.rotation.y = state.rightWheelAngle;
      if (!opts.paused) {
        robot.lidarSpinner.rotation.z += dt * 10;
      }

      rayLines.visible = opts.showLidarRays;
      hitPoints.visible = opts.showLidarPoints;
      odomAxes.visible = opts.showTfFrames;
      robot.baseAxes.visible = opts.showTfFrames;
      robot.lidarAxes.visible = opts.showTfFrames;
      trailLine.visible = opts.showOdomTrail;

      // Sync Nav2 path + goal marker
      if (opts.navGoal) {
        goalMarker.visible = true;
        goalMarker.position.set(opts.navGoal.x, opts.navGoal.y, 0.015);
      } else {
        goalMarker.visible = false;
      }
      const pLen = Math.min(opts.navPath.length, 400);
      for (let i = 0; i < pLen; i++) {
        pathPositions[i * 3] = opts.navPath[i].x;
        pathPositions[i * 3 + 1] = opts.navPath[i].y;
        pathPositions[i * 3 + 2] = 0.025;
      }
      pathGeo.setDrawRange(0, pLen);
      (pathGeo.attributes.position as THREE.BufferAttribute).needsUpdate = true;

      if (Math.hypot(state.x - lastTrailX, state.y - lastTrailY) >= 0.03) {
        lastTrailX = state.x;
        lastTrailY = state.y;
        if (trailCount < MAX_TRAIL_POINTS) {
          const idx = trailCount * 3;
          trailPositions[idx] = state.x;
          trailPositions[idx + 1] = state.y;
          trailPositions[idx + 2] = 0.008;
          trailCount += 1;
        } else {
          trailPositions.copyWithin(0, 3);
          const idx = (MAX_TRAIL_POINTS - 1) * 3;
          trailPositions[idx] = state.x;
          trailPositions[idx + 1] = state.y;
          trailPositions[idx + 2] = 0.008;
        }
        trailGeo.setDrawRange(0, trailCount);
        (trailGeo.attributes.position as THREE.BufferAttribute).needsUpdate = true;
      }

      _curRobotPos.set(state.x, 0, -state.y);
      if (opts.cameraMode === 'follow') {
        _deltaPos.subVectors(_curRobotPos, _prevRobotPos);
        camera.position.add(_deltaPos);
        controls.target.add(_deltaPos);
        _camTarget.set(state.x, 0.08, -state.y);
        controls.target.lerp(_camTarget, 1 - Math.exp(-8 * dt));
      } else if (opts.cameraMode === 'top' && userTransitionActive) {
        _camTarget.set(0, 0, 0);
        _desiredCamPos.set(0, opts.world.mapExtent * 1.15, 0.05);
        camera.position.lerp(_desiredCamPos, 1 - Math.exp(-6 * dt));
        controls.target.lerp(_camTarget, 1 - Math.exp(-6 * dt));
        if (camera.position.distanceTo(_desiredCamPos) < 0.05) {
          userTransitionActive = false;
        }
      }

      controls.update();
      renderer.render(scene, camera);

      if (now - lastUiPush >= 150) {
        lastUiPush = now;
        callbacksRef.current.onTelemetry(buildTelemetrySnapshot(state));
        if (followInfo) {
          callbacksRef.current.onFollowTelemetry?.(followInfo);
        }
      }

      if (isSoftwareGl) afterDraw(tick);
      else frameId = requestAnimationFrame(tick);
    }

    frameId = requestAnimationFrame(tick);

    return () => {
      disposed = true;
      cancelAnimationFrame(frameId);
      clearTimeout(frameId);
      resizeObserver.disconnect();
      renderer.domElement.removeEventListener('pointerdown', onPointerDown);
      renderer.domElement.removeEventListener('pointerup', onPointerUp);
      controls.removeEventListener('start', stopAutoTransition);
      controls.dispose();
      disposeGroup(worldGroup);
      disposeGroup(dynamicGroup);
      disposeGroup(startPadGroup);
      disposeGroup(finishGateGroup);
      disposeGroup(characterMesh.root);
      startTex.dispose();
      finishTex.dispose();
      bannerTex.dispose();
      envTarget.dispose();
      wallTex.dispose();
      cleanWallTex.dispose();
      followLineGeo.dispose();
      rayGeo.dispose();
      hitGeo.dispose();
      trailGeo.dispose();
      pathGeo.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
    };
  }, [robotStateRef, characterStateRef, occupancyGridRef]);

  return (
    <div
      ref={mountRef}
      className="absolute inset-0 w-full h-full cursor-grab active:cursor-grabbing"
    />
  );
}
