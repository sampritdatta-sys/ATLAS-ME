import {
  ATLAS_URDF,
  BOX_OBSTACLES,
  CYLINDER_OBSTACLES,
  LIDAR_SPEC,
} from './constants.ts';

export interface RobotState {
  simTime: number;
  x: number;
  y: number;
  yaw: number;
  vx: number;
  wz: number;
  cmdVx: number;
  cmdWz: number;
  leftWheelAngle: number;
  rightWheelAngle: number;
  leftWheelVel: number;
  rightWheelVel: number;
  colliding: boolean;
  scanRanges: Float32Array;
  scanHitX: Float32Array;
  scanHitY: Float32Array;
  scanHitValid: Uint8Array;
  scanCount: number;
  odomCount: number;
  lastScanTime: number;
  lastOdomTime: number;
}

export interface TelemetrySnapshot {
  simTime: number;
  x: number;
  y: number;
  yaw: number;
  vx: number;
  wz: number;
  cmdVx: number;
  cmdWz: number;
  leftWheelAngle: number;
  rightWheelAngle: number;
  leftWheelVel: number;
  rightWheelVel: number;
  colliding: boolean;
  minRange: number;
  maxValidRange: number;
  validRays: number;
  scanCount: number;
  odomCount: number;
}

const ROBOT_COLLISION_RADIUS = Math.hypot(
  ATLAS_URDF.bodyX * 0.5,
  ATLAS_URDF.bodyY * 0.5
) * 0.88;

export function createInitialRobotState(): RobotState {
  const n = LIDAR_SPEC.samples;
  const state: RobotState = {
    simTime: 0,
    x: 0,
    y: 0,
    yaw: 0,
    vx: 0,
    wz: 0,
    cmdVx: 0,
    cmdWz: 0,
    leftWheelAngle: 0,
    rightWheelAngle: 0,
    leftWheelVel: 0,
    rightWheelVel: 0,
    colliding: false,
    scanRanges: new Float32Array(n),
    scanHitX: new Float32Array(n),
    scanHitY: new Float32Array(n),
    scanHitValid: new Uint8Array(n),
    scanCount: 0,
    odomCount: 0,
    lastScanTime: -1,
    lastOdomTime: -1,
  };
  computeLidarScan(state);
  return state;
}

export function resetRobotState(state: RobotState): void {
  state.simTime = 0;
  state.x = 0;
  state.y = 0;
  state.yaw = 0;
  state.vx = 0;
  state.wz = 0;
  state.cmdVx = 0;
  state.cmdWz = 0;
  state.leftWheelAngle = 0;
  state.rightWheelAngle = 0;
  state.leftWheelVel = 0;
  state.rightWheelVel = 0;
  state.colliding = false;
  state.scanCount = 0;
  state.odomCount = 0;
  state.lastScanTime = -1;
  state.lastOdomTime = -1;
  computeLidarScan(state);
}

function resolveCircleVsBox(
  px: number,
  py: number,
  r: number,
  bx: number,
  by: number,
  hx: number,
  hy: number
): [number, number, boolean] {
  const closestX = Math.max(bx - hx, Math.min(px, bx + hx));
  const closestY = Math.max(by - hy, Math.min(py, by + hy));
  const dx = px - closestX;
  const dy = py - closestY;
  const distSq = dx * dx + dy * dy;

  if (distSq >= r * r) {
    return [px, py, false];
  }

  if (distSq > 1e-10) {
    const dist = Math.sqrt(distSq);
    const push = r - dist;
    return [px + (dx / dist) * push, py + (dy / dist) * push, true];
  }

  const overlapX = hx - Math.abs(px - bx) + r;
  const overlapY = hy - Math.abs(py - by) + r;
  if (overlapX < overlapY) {
    return [px + (px >= bx ? overlapX : -overlapX), py, true];
  }
  return [px, py + (py >= by ? overlapY : -overlapY), true];
}

function resolveCircleVsCylinder(
  px: number,
  py: number,
  r: number,
  cx: number,
  cy: number,
  cr: number
): [number, number, boolean] {
  const dx = px - cx;
  const dy = py - cy;
  const minDist = r + cr;
  const distSq = dx * dx + dy * dy;
  if (distSq >= minDist * minDist) {
    return [px, py, false];
  }
  const dist = Math.max(Math.sqrt(distSq), 1e-5);
  const push = minDist - dist;
  return [px + (dx / dist) * push, py + (dy / dist) * push, true];
}

function rayIntersectAABB(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  minX: number,
  minY: number,
  maxX: number,
  maxY: number,
  maxT: number
): number {
  let tmin = 0;
  let tmax = maxT;

  if (Math.abs(dx) < 1e-8) {
    if (ox < minX || ox > maxX) return Infinity;
  } else {
    const inv = 1 / dx;
    let t1 = (minX - ox) * inv;
    let t2 = (maxX - ox) * inv;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
    }
    tmin = Math.max(tmin, t1);
    tmax = Math.min(tmax, t2);
    if (tmin > tmax) return Infinity;
  }

  if (Math.abs(dy) < 1e-8) {
    if (oy < minY || oy > maxY) return Infinity;
  } else {
    const inv = 1 / dy;
    let t1 = (minY - oy) * inv;
    let t2 = (maxY - oy) * inv;
    if (t1 > t2) {
      const tmp = t1;
      t1 = t2;
      t2 = tmp;
    }
    tmin = Math.max(tmin, t1);
    tmax = Math.min(tmax, t2);
    if (tmin > tmax) return Infinity;
  }

  return tmin > 0 ? tmin : Infinity;
}

function rayIntersectCircle(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  cx: number,
  cy: number,
  radius: number,
  maxT: number
): number {
  const fx = ox - cx;
  const fy = oy - cy;
  const b = fx * dx + fy * dy;
  const c = fx * fx + fy * fy - radius * radius;
  const disc = b * b - c;
  if (disc < 0) return Infinity;
  const sqrtD = Math.sqrt(disc);
  const t1 = -b - sqrtD;
  if (t1 > 0 && t1 <= maxT) return t1;
  const t2 = -b + sqrtD;
  if (t2 > 0 && t2 <= maxT) return t2;
  return Infinity;
}

export function computeLidarScan(state: RobotState): void {
  const { samples, minAngle, maxAngle, minRange, maxRange, resolution } =
    LIDAR_SPEC;
  const angleStep = (maxAngle - minAngle) / samples;
  const ox = state.x;
  const oy = state.y;

  for (let i = 0; i < samples; i++) {
    const localAngle = minAngle + i * angleStep;
    const worldAngle = state.yaw + localAngle;
    const dx = Math.cos(worldAngle);
    const dy = Math.sin(worldAngle);

    let best: number = maxRange;
    let hit = false;

    for (let b = 0; b < BOX_OBSTACLES.length; b++) {
      const box = BOX_OBSTACLES[b];
      const hx = box.sx * 0.5;
      const hy = box.sy * 0.5;
      const t = rayIntersectAABB(
        ox,
        oy,
        dx,
        dy,
        box.x - hx,
        box.y - hy,
        box.x + hx,
        box.y + hy,
        best
      );
      if (t < best) {
        best = t;
        hit = true;
      }
    }

    for (let c = 0; c < CYLINDER_OBSTACLES.length; c++) {
      const cyl = CYLINDER_OBSTACLES[c];
      const t = rayIntersectCircle(ox, oy, dx, dy, cyl.x, cyl.y, cyl.radius, best);
      if (t < best) {
        best = t;
        hit = true;
      }
    }

    if (hit && best >= minRange && best <= maxRange) {
      const quantized = Math.round(best / resolution) * resolution;
      state.scanRanges[i] = quantized;
      state.scanHitX[i] = ox + dx * quantized;
      state.scanHitY[i] = oy + dy * quantized;
      state.scanHitValid[i] = 1;
    } else {
      state.scanRanges[i] = Infinity;
      state.scanHitX[i] = ox + dx * maxRange;
      state.scanHitY[i] = oy + dy * maxRange;
      state.scanHitValid[i] = 0;
    }
  }

  state.scanCount += 1;
  state.lastScanTime = state.simTime;
}

export function stepSimulation(
  state: RobotState,
  dt: number
): { didScan: boolean; didOdom: boolean } {
  const clampedDt = Math.min(Math.max(dt, 0), 0.05);
  state.simTime += clampedDt;

  // First-order wheel motor response smoothing (matches physical inertia without jitter)
  const alpha = 1 - Math.exp(-16 * clampedDt);
  state.vx += (state.cmdVx - state.vx) * alpha;
  state.wz += (state.cmdWz - state.wz) * alpha;

  if (Math.abs(state.cmdVx) < 1e-4 && Math.abs(state.vx) < 1e-4) state.vx = 0;
  if (Math.abs(state.cmdWz) < 1e-4 && Math.abs(state.wz) < 1e-4) state.wz = 0;

  // Midpoint integration for differential drive kinematics
  const midYaw = state.yaw + state.wz * clampedDt * 0.5;
  let nextX = state.x + state.vx * Math.cos(midYaw) * clampedDt;
  let nextY = state.y + state.vx * Math.sin(midYaw) * clampedDt;
  let nextYaw = state.yaw + state.wz * clampedDt;

  // Normalize yaw to [-pi, pi]
  while (nextYaw > Math.PI) nextYaw -= Math.PI * 2;
  while (nextYaw < -Math.PI) nextYaw += Math.PI * 2;

  let collided = false;
  for (let b = 0; b < BOX_OBSTACLES.length; b++) {
    const box = BOX_OBSTACLES[b];
    const [rx, ry, hit] = resolveCircleVsBox(
      nextX,
      nextY,
      ROBOT_COLLISION_RADIUS,
      box.x,
      box.y,
      box.sx * 0.5,
      box.sy * 0.5
    );
    nextX = rx;
    nextY = ry;
    if (hit) collided = true;
  }

  for (let c = 0; c < CYLINDER_OBSTACLES.length; c++) {
    const cyl = CYLINDER_OBSTACLES[c];
    const [rx, ry, hit] = resolveCircleVsCylinder(
      nextX,
      nextY,
      ROBOT_COLLISION_RADIUS,
      cyl.x,
      cyl.y,
      cyl.radius
    );
    nextX = rx;
    nextY = ry;
    if (hit) collided = true;
  }

  state.x = nextX;
  state.y = nextY;
  state.yaw = nextYaw;
  state.colliding = collided;

  // DiffDrive wheel velocities: v_r = v + w * L/2, v_l = v - w * L/2
  const halfSep = ATLAS_URDF.wheelSeparation * 0.5;
  const vLeft = state.vx - state.wz * halfSep;
  const vRight = state.vx + state.wz * halfSep;
  state.leftWheelVel = vLeft / ATLAS_URDF.wheelR;
  state.rightWheelVel = vRight / ATLAS_URDF.wheelR;
  state.leftWheelAngle += state.leftWheelVel * clampedDt;
  state.rightWheelAngle += state.rightWheelVel * clampedDt;

  let didOdom = false;
  const odomPeriod = 1 / ATLAS_URDF.odomPublishHz;
  if (state.simTime - state.lastOdomTime >= odomPeriod) {
    state.lastOdomTime = state.simTime;
    state.odomCount += 1;
    didOdom = true;
  }

  let didScan = false;
  const scanPeriod = 1 / LIDAR_SPEC.updateRateHz;
  if (state.simTime - state.lastScanTime >= scanPeriod) {
    computeLidarScan(state);
    didScan = true;
  }

  return { didScan, didOdom };
}

export function buildTelemetrySnapshot(state: RobotState): TelemetrySnapshot {
  let minRange = Infinity;
  let maxValidRange = 0;
  let validRays = 0;

  for (let i = 0; i < state.scanRanges.length; i++) {
    if (state.scanHitValid[i]) {
      const r = state.scanRanges[i];
      validRays += 1;
      if (r < minRange) minRange = r;
      if (r > maxValidRange) maxValidRange = r;
    }
  }

  return {
    simTime: state.simTime,
    x: state.x,
    y: state.y,
    yaw: state.yaw,
    vx: state.vx,
    wz: state.wz,
    cmdVx: state.cmdVx,
    cmdWz: state.cmdWz,
    leftWheelAngle: state.leftWheelAngle,
    rightWheelAngle: state.rightWheelAngle,
    leftWheelVel: state.leftWheelVel,
    rightWheelVel: state.rightWheelVel,
    colliding: state.colliding,
    minRange: Number.isFinite(minRange) ? minRange : LIDAR_SPEC.maxRange,
    maxValidRange,
    validRays,
    scanCount: state.scanCount,
    odomCount: state.odomCount,
  };
}
