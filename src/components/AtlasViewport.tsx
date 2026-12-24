import { useEffect, useRef } from 'react';
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { RoomEnvironment } from 'three/addons/environments/RoomEnvironment.js';
import {
  ATLAS_URDF,
  BOX_OBSTACLES,
  CYLINDER_OBSTACLES,
  LIDAR_SPEC,
  WORLD_SPEC,
} from '../sim/constants.ts';
import type { OccupancyGrid } from '../sim/occupancyGrid.ts';
import {
  buildTelemetrySnapshot,
  stepSimulation,
  type RobotState,
  type TelemetrySnapshot,
} from '../sim/simulation.ts';

export type CameraMode = 'orbit' | 'follow' | 'top';

export interface ViewportOptions {
  paused: boolean;
  showLidarRays: boolean;
  showLidarPoints: boolean;
  showTfFrames: boolean;
  showOdomTrail: boolean;
  cameraMode: CameraMode;
  resetToken: number;
}

interface AtlasViewportProps {
  robotStateRef: React.MutableRefObject<RobotState>;
  occupancyGridRef: React.MutableRefObject<OccupancyGrid>;
  options: ViewportOptions;
  onTelemetry: (snap: TelemetrySnapshot) => void;
  onScanUpdate: () => void;
}

const MAX_TRAIL_POINTS = 600;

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

function createGroundTexture(maxAnisotropy: number): THREE.CanvasTexture {
  const size = 512;
  const canvas = document.createElement('canvas');
  canvas.width = size;
  canvas.height = size;
  const ctx = canvas.getContext('2d')!;

  ctx.fillStyle = '#c8ced6';
  ctx.fillRect(0, 0, size, size);

  // Subtle concrete grain
  for (let i = 0; i < 3200; i++) {
    const x = (i * 73) % size;
    const y = (i * 197 + Math.floor(i / 8) * 13) % size;
    const shade = 192 + ((i * 29) % 18);
    ctx.fillStyle = `rgb(${shade}, ${shade + 4}, ${shade + 10})`;
    ctx.fillRect(x, y, 2, 2);
  }

  // Minor grid (0.25m when repeated 20x over 20m -> 4 cells per tile)
  ctx.strokeStyle = 'rgba(71, 85, 105, 0.22)';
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

  // Major 1m border
  ctx.strokeStyle = 'rgba(51, 65, 85, 0.45)';
  ctx.lineWidth = 4;
  ctx.strokeRect(0, 0, size, size);

  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.RepeatWrapping;
  tex.repeat.set(WORLD_SPEC.groundSize, WORLD_SPEC.groundSize);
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

  ctx.strokeStyle = 'rgba(100, 116, 139, 0.25)';
  ctx.lineWidth = 2;
  for (let y = 0; y <= size; y += 64) {
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(size, y);
    ctx.stroke();
  }
  ctx.fillStyle = 'rgba(30, 41, 59, 0.12)';
  ctx.fillRect(0, size - 22, size, 22);

  const tex = new THREE.CanvasTexture(canvas);
  tex.wrapS = THREE.RepeatWrapping;
  tex.wrapT = THREE.ClampToEdgeWrapping;
  tex.repeat.set(3, 1);
  tex.colorSpace = THREE.SRGBColorSpace;
  tex.anisotropy = maxAnisotropy;
  return tex;
}

function buildAxesGroup(length: number, thickness: number): THREE.Group {
  const group = new THREE.Group();
  const xMat = new THREE.MeshBasicMaterial({ color: 0xef4444 });
  const yMat = new THREE.MeshBasicMaterial({ color: 0x22c55e });
  const zMat = new THREE.MeshBasicMaterial({ color: 0x3b82f6 });

  const xGeo = new THREE.CylinderGeometry(thickness, thickness, length, 8);
  const xMesh = new THREE.Mesh(xGeo, xMat);
  xMesh.rotation.z = -Math.PI / 2;
  xMesh.position.x = length / 2;
  group.add(xMesh);

  const yGeo = new THREE.CylinderGeometry(thickness, thickness, length, 8);
  const yMesh = new THREE.Mesh(yGeo, yMat);
  yMesh.position.y = length / 2;
  group.add(yMesh);

  const zGeo = new THREE.CylinderGeometry(thickness, thickness, length, 8);
  const zMesh = new THREE.Mesh(zGeo, zMat);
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

  // Primary chassis body (exact URDF dimensions: 0.26 x 0.18 x 0.05 at z=0.03)
  const chassis = new THREE.Mesh(
    new THREE.BoxGeometry(ATLAS_URDF.bodyX, ATLAS_URDF.bodyY, ATLAS_URDF.bodyZ),
    bodyMat
  );
  chassis.position.set(0, 0, ATLAS_URDF.bodyOffsetZ);
  chassis.castShadow = true;
  chassis.receiveShadow = true;
  root.add(chassis);

  // Subtle upper mounting deck plate
  const upperDeck = new THREE.Mesh(
    new THREE.BoxGeometry(ATLAS_URDF.bodyX * 0.9, ATLAS_URDF.bodyY * 0.88, 0.008),
    deckMat
  );
  upperDeck.position.set(
    0,
    0,
    ATLAS_URDF.bodyOffsetZ + ATLAS_URDF.bodyZ * 0.5 + 0.004
  );
  upperDeck.castShadow = true;
  root.add(upperDeck);

  // Forward heading bumper strip (+X is forward in ROS)
  const frontStrip = new THREE.Mesh(
    new THREE.BoxGeometry(0.012, ATLAS_URDF.bodyY * 0.68, 0.014),
    accentMat
  );
  frontStrip.position.set(
    ATLAS_URDF.bodyX * 0.5 + 0.002,
    0,
    ATLAS_URDF.bodyOffsetZ + 0.006
  );
  root.add(frontStrip);

  // Side bevel trim bars
  for (const side of [-1, 1]) {
    const rail = new THREE.Mesh(
      new THREE.BoxGeometry(ATLAS_URDF.bodyX * 0.72, 0.008, 0.012),
      metalMat
    );
    rail.position.set(
      0,
      side * (ATLAS_URDF.bodyY * 0.5 + 0.001),
      ATLAS_URDF.bodyOffsetZ + 0.012
    );
    root.add(rail);
  }

  // Stand-off pillars supporting lidar deck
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

  // Lidar mounting plate
  const lidarPlate = new THREE.Mesh(
    new THREE.BoxGeometry(0.10, 0.10, 0.006),
    deckMat
  );
  lidarPlate.position.set(0, 0, lidarDeckZ - 0.003);
  root.add(lidarPlate);

  // Drive wheels (axis along ROS Y)
  const buildWheel = (yPos: number) => {
    const wheelGroup = new THREE.Group();
    wheelGroup.position.set(0, yPos, 0);

    const tire = new THREE.Mesh(
      new THREE.CylinderGeometry(
        ATLAS_URDF.wheelR,
        ATLAS_URDF.wheelR,
        ATLAS_URDF.wheelW,
        24
      ),
      tireMat
    );
    tire.castShadow = true;
    tire.receiveShadow = true;
    wheelGroup.add(tire);

    const hub = new THREE.Mesh(
      new THREE.CylinderGeometry(
        ATLAS_URDF.wheelR * 0.58,
        ATLAS_URDF.wheelR * 0.58,
        ATLAS_URDF.wheelW + 0.003,
        16
      ),
      hubMat
    );
    wheelGroup.add(hub);

    // Rotation indicator spoke
    const spoke = new THREE.Mesh(
      new THREE.BoxGeometry(
        ATLAS_URDF.wheelR * 0.95,
        ATLAS_URDF.wheelW + 0.005,
        0.005
      ),
      deckMat
    );
    wheelGroup.add(spoke);

    return wheelGroup;
  };

  const leftWheel = buildWheel(ATLAS_URDF.wheelY);
  const rightWheel = buildWheel(-ATLAS_URDF.wheelY);
  root.add(leftWheel);
  root.add(rightWheel);

  // Front & back free-rolling casters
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

  // Lidar turret (exact URDF cylinder radius 0.035, length 0.04 at z=0.10)
  const lidarBase = new THREE.Mesh(
    new THREE.CylinderGeometry(
      ATLAS_URDF.lidarRadius * 1.05,
      ATLAS_URDF.lidarRadius * 1.08,
      ATLAS_URDF.lidarLength * 0.35,
      24
    ),
    deckMat
  );
  lidarBase.rotation.x = Math.PI / 2;
  lidarBase.position.set(0, 0, ATLAS_URDF.lidarOffsetZ - ATLAS_URDF.lidarLength * 0.32);
  lidarBase.castShadow = true;
  root.add(lidarBase);

  const lidarSpinner = new THREE.Group();
  lidarSpinner.position.set(0, 0, ATLAS_URDF.lidarOffsetZ + ATLAS_URDF.lidarLength * 0.08);
  const turret = new THREE.Mesh(
    new THREE.CylinderGeometry(
      ATLAS_URDF.lidarRadius,
      ATLAS_URDF.lidarRadius,
      ATLAS_URDF.lidarLength * 0.72,
      24
    ),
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

  // Soft contact shadow directly underneath chassis
  const shadowCanvas = document.createElement('canvas');
  shadowCanvas.width = 64;
  shadowCanvas.height = 64;
  const sCtx = shadowCanvas.getContext('2d')!;
  const grad = sCtx.createRadialGradient(32, 32, 6, 32, 32, 30);
  grad.addColorStop(0, 'rgba(15, 23, 42, 0.45)');
  grad.addColorStop(1, 'rgba(15, 23, 42, 0.0)');
  sCtx.fillStyle = grad;
  sCtx.fillRect(0, 0, 64, 64);
  const shadowTex = new THREE.CanvasTexture(shadowCanvas);
  const contactShadow = new THREE.Mesh(
    new THREE.PlaneGeometry(0.38, 0.30),
    new THREE.MeshBasicMaterial({
      map: shadowTex,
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

const _camTarget = new THREE.Vector3();
const _desiredCamPos = new THREE.Vector3();
const _prevRobotPos = new THREE.Vector3();
const _curRobotPos = new THREE.Vector3();
const _deltaPos = new THREE.Vector3();

export function AtlasViewport({
  robotStateRef,
  occupancyGridRef,
  options,
  onTelemetry,
  onScanUpdate,
}: AtlasViewportProps) {
  const mountRef = useRef<HTMLDivElement | null>(null);
  const optionsRef = useRef(options);
  optionsRef.current = options;

  const callbacksRef = useRef({ onTelemetry, onScanUpdate });
  callbacksRef.current = { onTelemetry, onScanUpdate };

  const lastResetRef = useRef(options.resetToken);
  const cameraModePrevRef = useRef<CameraMode>(options.cameraMode);

  useEffect(() => {
    const container = mountRef.current;
    if (!container) return;

    const isSoftwareGl = detectSoftwareGl();

    const scene = new THREE.Scene();
    scene.background = new THREE.Color(0x0f172a);
    scene.fog = new THREE.Fog(0x0f172a, 10, 26);

    const width = Math.max(container.clientWidth, 1);
    const height = Math.max(container.clientHeight, 1);

    const camera = new THREE.PerspectiveCamera(45, width / height, 0.05, 80);
    camera.position.set(4.1, 3.6, 4.3);

    const renderer = new THREE.WebGLRenderer({
      antialias: !isSoftwareGl,
      powerPreference: 'high-performance',
    });
    renderer.outputColorSpace = THREE.SRGBColorSpace;
    renderer.toneMapping = THREE.ACESFilmicToneMapping;
    renderer.toneMappingExposure = 1.08;
    renderer.setPixelRatio(
      isSoftwareGl ? 1 : Math.min(window.devicePixelRatio, 2)
    );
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
    controls.maxDistance = 18;
    controls.maxPolarAngle = Math.PI * 0.485;
    controls.target.set(0, 0.1, 0);
    controls.update();

    // ROS Z-up world container rotated into Three.js Y-up
    const rosWorld = new THREE.Group();
    rosWorld.rotation.x = -Math.PI / 2;
    scene.add(rosWorld);

    // Lighting rig matching atlas_world.sdf directional sun + studio sky fill
    const hemi = new THREE.HemisphereLight(0xdbeafe, 0x334155, 0.85);
    scene.add(hemi);

    const sun = new THREE.DirectionalLight(0xfff7ed, 2.2);
    // Sun direction (-0.5, 0.1, -0.9) in ROS Z-up -> light comes from (5, 9, 1) in Three Y-up
    sun.position.set(5, 9, 2);
    sun.castShadow = !isSoftwareGl;
    sun.shadow.mapSize.set(2048, 2048);
    sun.shadow.camera.left = -4.5;
    sun.shadow.camera.right = 4.5;
    sun.shadow.camera.top = 4.5;
    sun.shadow.camera.bottom = -4.5;
    sun.shadow.camera.near = 1;
    sun.shadow.camera.far = 22;
    sun.shadow.bias = -0.0005;
    sun.shadow.normalBias = 0.02;
    scene.add(sun);

    const rimLight = new THREE.DirectionalLight(0x93c5fd, 0.55);
    rimLight.position.set(-5, 4, -5);
    scene.add(rimLight);

    const maxAniso = renderer.capabilities.getMaxAnisotropy();
    const groundTex = createGroundTexture(maxAniso);
    const wallTex = createWallTexture(maxAniso);

    // Ground plane (20x20 m)
    const groundMat = new THREE.MeshStandardMaterial({
      map: groundTex,
      roughness: 0.9,
      metalness: 0.02,
      polygonOffset: true,
      polygonOffsetFactor: 1,
    });
    const ground = new THREE.Mesh(
      new THREE.PlaneGeometry(WORLD_SPEC.groundSize, WORLD_SPEC.groundSize),
      groundMat
    );
    ground.receiveShadow = true;
    rosWorld.add(ground);

    // odom origin TF frame
    const odomAxes = buildAxesGroup(0.45, 0.006);
    odomAxes.position.set(0, 0, 0.004);
    rosWorld.add(odomAxes);

    // Walls and box obstacle from atlas_world.sdf
    const wallMat = new THREE.MeshStandardMaterial({
      map: wallTex,
      roughness: 0.82,
      metalness: 0.05,
    });
    const boxObsMat = new THREE.MeshStandardMaterial({
      color: 0xd97706,
      roughness: 0.58,
      metalness: 0.08,
    });
    const cylObsMat = new THREE.MeshStandardMaterial({
      color: 0x0d9488,
      roughness: 0.45,
      metalness: 0.15,
    });

    for (const box of BOX_OBSTACLES) {
      const geo = new THREE.BoxGeometry(box.sx, box.sy, box.sz);
      const mesh = new THREE.Mesh(
        geo,
        box.kind === 'wall' ? wallMat : boxObsMat
      );
      mesh.position.set(box.x, box.y, box.z);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      rosWorld.add(mesh);

      if (box.kind === 'wall') {
        const cap = new THREE.Mesh(
          new THREE.BoxGeometry(box.sx, box.sy, 0.025),
          new THREE.MeshStandardMaterial({
            color: 0x475569,
            roughness: 0.7,
            metalness: 0.25,
          })
        );
        cap.position.set(box.x, box.y, box.z + box.sz * 0.5 + 0.012);
        rosWorld.add(cap);
      }
    }

    for (const cyl of CYLINDER_OBSTACLES) {
      const geo = new THREE.CylinderGeometry(
        cyl.radius,
        cyl.radius,
        cyl.length,
        32
      );
      const mesh = new THREE.Mesh(geo, cylObsMat);
      mesh.rotation.x = Math.PI / 2;
      mesh.position.set(cyl.x, cyl.y, cyl.z);
      mesh.castShadow = true;
      mesh.receiveShadow = true;
      rosWorld.add(mesh);
    }

    // Build composite ATLAS robot model
    const robot = buildAtlasRobot();
    robot.root.position.set(0, 0, ATLAS_URDF.wheelR);
    rosWorld.add(robot.root);

    // Lidar 3D ray fan (LineSegments)
    const rayPositions = new Float32Array(LIDAR_SPEC.samples * 2 * 3);
    const rayGeo = new THREE.BufferGeometry();
    rayGeo.setAttribute('position', new THREE.BufferAttribute(rayPositions, 3));
    const rayMat = new THREE.LineBasicMaterial({
      color: 0x38bdf8,
      transparent: true,
      opacity: 0.28,
      depthWrite: false,
    });
    const rayLines = new THREE.LineSegments(rayGeo, rayMat);
    rayLines.frustumCulled = false;
    rosWorld.add(rayLines);

    // Lidar 3D hit points (RViz style)
    const hitPositions = new Float32Array(LIDAR_SPEC.samples * 3);
    const hitGeo = new THREE.BufferGeometry();
    hitGeo.setAttribute('position', new THREE.BufferAttribute(hitPositions, 3));
    const hitMat = new THREE.PointsMaterial({
      color: 0xff3b30,
      size: 0.06,
      sizeAttenuation: true,
      depthWrite: false,
    });
    const hitPoints = new THREE.Points(hitGeo, hitMat);
    hitPoints.frustumCulled = false;
    rosWorld.add(hitPoints);

    // Odometry trail line
    const trailPositions = new Float32Array(MAX_TRAIL_POINTS * 3);
    const trailGeo = new THREE.BufferGeometry();
    trailGeo.setAttribute(
      'position',
      new THREE.BufferAttribute(trailPositions, 3)
    );
    trailGeo.setDrawRange(0, 0);
    const trailMat = new THREE.LineBasicMaterial({
      color: 0x34d399,
      transparent: true,
      opacity: 0.85,
    });
    const trailLine = new THREE.Line(trailGeo, trailMat);
    trailLine.frustumCulled = false;
    rosWorld.add(trailLine);

    let trailCount = 0;
    let lastTrailX = 999;
    let lastTrailY = 999;

    const resetTrail = () => {
      trailCount = 0;
      lastTrailX = 999;
      lastTrailY = 999;
      trailGeo.setDrawRange(0, 0);
    };

    const syncLidarVisuals = (state: RobotState) => {
      const lz = ATLAS_URDF.wheelR + ATLAS_URDF.lidarOffsetZ;
      const rAttr = rayGeo.attributes.position as THREE.BufferAttribute;
      const hAttr = hitGeo.attributes.position as THREE.BufferAttribute;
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
      rAttr.needsUpdate = true;
      hAttr.needsUpdate = true;
    };

    syncLidarVisuals(robotStateRef.current);
    occupancyGridRef.current.integrateScan(robotStateRef.current);

    let frameId = 0;
    let disposed = false;
    let lastNow = performance.now();
    let lastUiPush = 0;
    let userTransitionActive = false;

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

    function afterDraw(cb: () => void) {
      const gl = renderer.getContext() as WebGL2RenderingContext;
      const sync = gl.fenceSync(gl.SYNC_GPU_COMMANDS_COMPLETE, 0);
      gl.flush();
      const poll = () => {
        if (disposed) {
          if (sync) gl.deleteSync(sync);
          return;
        }
        const state = sync && gl.getSyncParameter(sync, gl.SYNC_STATUS);
        if (state === gl.UNSIGNALED) {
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

      if (opts.resetToken !== lastResetRef.current) {
        lastResetRef.current = opts.resetToken;
        resetTrail();
        syncLidarVisuals(state);
        callbacksRef.current.onScanUpdate();
        callbacksRef.current.onTelemetry(buildTelemetrySnapshot(state));
      }

      if (opts.cameraMode !== cameraModePrevRef.current) {
        cameraModePrevRef.current = opts.cameraMode;
        if (opts.cameraMode === 'top') {
          userTransitionActive = true;
        } else if (opts.cameraMode === 'orbit') {
          userTransitionActive = false;
        }
      }

      _prevRobotPos.set(state.x, 0, -state.y);

      if (!opts.paused) {
        const { didScan } = stepSimulation(state, dt);
        if (didScan) {
          occupancyGridRef.current.integrateScan(state);
          syncLidarVisuals(state);
          callbacksRef.current.onScanUpdate();
        }
      }

      // Sync composite robot mesh transforms in ROS Z-up coordinates
      robot.root.position.set(state.x, state.y, ATLAS_URDF.wheelR);
      robot.root.rotation.z = state.yaw;
      robot.leftWheel.rotation.y = state.leftWheelAngle;
      robot.rightWheel.rotation.y = state.rightWheelAngle;
      if (!opts.paused) {
        // RPLIDAR A1M8 spins continuously (~10 Hz visual speed slowed slightly for readability)
        robot.lidarSpinner.rotation.z += dt * 10;
      }

      // Toggle overlays
      rayLines.visible = opts.showLidarRays;
      hitPoints.visible = opts.showLidarPoints;
      odomAxes.visible = opts.showTfFrames;
      robot.baseAxes.visible = opts.showTfFrames;
      robot.lidarAxes.visible = opts.showTfFrames;
      trailLine.visible = opts.showOdomTrail;

      // Append trail point when robot moves >= 0.03 m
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
        (trailGeo.attributes.position as THREE.BufferAttribute).needsUpdate =
          true;
      }

      // Camera mode handling
      _curRobotPos.set(state.x, 0, -state.y);
      if (opts.cameraMode === 'follow') {
        _deltaPos.subVectors(_curRobotPos, _prevRobotPos);
        camera.position.add(_deltaPos);
        controls.target.add(_deltaPos);
        _camTarget.set(state.x, 0.08, -state.y);
        controls.target.lerp(_camTarget, 1 - Math.exp(-8 * dt));
      } else if (opts.cameraMode === 'top' && userTransitionActive) {
        _camTarget.set(0, 0, 0);
        _desiredCamPos.set(0, 8.8, 0.05);
        camera.position.lerp(_desiredCamPos, 1 - Math.exp(-6 * dt));
        controls.target.lerp(_camTarget, 1 - Math.exp(-6 * dt));
        if (camera.position.distanceTo(_desiredCamPos) < 0.04) {
          userTransitionActive = false;
        }
      }

      controls.update();
      renderer.render(scene, camera);

      if (now - lastUiPush >= 90) {
        lastUiPush = now;
        callbacksRef.current.onTelemetry(buildTelemetrySnapshot(state));
      }

      if (isSoftwareGl) {
        afterDraw(tick);
      } else {
        frameId = requestAnimationFrame(tick);
      }
    }

    frameId = requestAnimationFrame(tick);

    return () => {
      disposed = true;
      cancelAnimationFrame(frameId);
      clearTimeout(frameId);
      resizeObserver.disconnect();
      controls.removeEventListener('start', stopAutoTransition);
      controls.dispose();
      envTarget.dispose();
      groundTex.dispose();
      wallTex.dispose();
      rayGeo.dispose();
      rayMat.dispose();
      hitGeo.dispose();
      hitMat.dispose();
      trailGeo.dispose();
      trailMat.dispose();
      renderer.dispose();
      if (renderer.domElement.parentNode === container) {
        container.removeChild(renderer.domElement);
      }
    };
  }, [robotStateRef, occupancyGridRef]);

  return (
    <div
      ref={mountRef}
      className="absolute inset-0 w-full h-full cursor-grab active:cursor-grabbing"
    />
  );
}
