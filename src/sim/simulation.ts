import { LIDAR_SPEC } from './constants.ts';
import {
  DEFAULT_PID_CONFIG,
  Esp32ControllerSim,
  type PidConfig,
  type PidSample,
} from './pidController.ts';
import type { CylinderObstacle, WorldDefinition } from './worlds.ts';

export interface SectorClearance {
  front: number;
  frontLeft: number;
  frontRight: number;
  left: number;
  right: number;
  rear: number;
}

export interface RobotState {
  simTime: number;
  x: number;
  y: number;
  yaw: number;
  vx: number;
  wz: number;
  cmdVx: number;
  cmdWz: number;
  lastCmdSimTime: number;
  leftWheelAngle: number;
  rightWheelAngle: number;
  leftWheelVel: number;
  rightWheelVel: number;
  leftPwm: number;
  rightPwm: number;
  leftTicks: number;
  rightTicks: number;
  watchdogTripped: boolean;
  imuAngVelZ: number;
  imuAccelX: number;
  colliding: boolean;
  scanRanges: Float32Array;
  scanHitX: Float32Array;
  scanHitY: Float32Array;
  scanHitValid: Uint8Array;
  sectors: SectorClearance;
  lastScanMs: number;
  scanCount: number;
  odomCount: number;
  imuCount: number;
  totalDistance: number;
  lastScanTime: number;
  lastOdomTime: number;
  lastImuTime: number;
  prevVx: number;
  esp32: Esp32ControllerSim;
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
  leftPwm: number;
  rightPwm: number;
  leftTicks: number;
  rightTicks: number;
  watchdogTripped: boolean;
  imuAngVelZ: number;
  imuAccelX: number;
  colliding: boolean;
  minRange: number;
  minFrontRange: number;
  sectors: SectorClearance;
  lastScanMs: number;
  maxValidRange: number;
  validRays: number;
  scanCount: number;
  odomCount: number;
  imuCount: number;
  totalDistance: number;
  pidHistory: PidSample[];
}

const ROBOT_COLLISION_RADIUS =
  Math.hypot(0.26 * 0.5, 0.18 * 0.5) * 0.88;

const WHEEL_RADIUS = 0.0325;
const WHEEL_SEPARATION = 0.22;
const ODOM_HZ = 30;
const IMU_HZ = 50;

// Precomputed local unit vectors for zero-trig fast lidar rotation
const LOCAL_COS = new Float32Array(LIDAR_SPEC.samples);
const LOCAL_SIN = new Float32Array(LIDAR_SPEC.samples);
const LOCAL_SECTOR = new Uint8Array(LIDAR_SPEC.samples);
// Sector IDs: 0=front, 1=frontLeft, 2=left, 3=rear, 4=right, 5=frontRight
(() => {
  const step = (LIDAR_SPEC.maxAngle - LIDAR_SPEC.minAngle) / LIDAR_SPEC.samples;
  for (let i = 0; i < LIDAR_SPEC.samples; i++) {
    const a = LIDAR_SPEC.minAngle + i * step;
    LOCAL_COS[i] = Math.cos(a);
    LOCAL_SIN[i] = Math.sin(a);
    if (a >= -0.45 && a <= 0.45) LOCAL_SECTOR[i] = 0;
    else if (a > 0.45 && a <= 1.2) LOCAL_SECTOR[i] = 1;
    else if (a > 1.2 && a <= 2.2) LOCAL_SECTOR[i] = 2;
    else if (a < -0.45 && a >= -1.2) LOCAL_SECTOR[i] = 5;
    else if (a < -1.2 && a >= -2.2) LOCAL_SECTOR[i] = 4;
    else LOCAL_SECTOR[i] = 3;
  }
})();

// Pre-cached box bounds for each active world to eliminate per-ray arithmetic
interface CachedBoxBounds {
  minX: number;
  maxX: number;
  minY: number;
  maxY: number;
}
const worldBoxCache = new WeakMap<WorldDefinition, CachedBoxBounds[]>();

function getBoxBounds(world: WorldDefinition): CachedBoxBounds[] {
  let cached = worldBoxCache.get(world);
  if (!cached) {
    cached = world.boxes.map((b) => ({
      minX: b.x - b.sx * 0.5,
      maxX: b.x + b.sx * 0.5,
      minY: b.y - b.sy * 0.5,
      maxY: b.y + b.sy * 0.5,
    }));
    worldBoxCache.set(world, cached);
  }
  return cached;
}

function emptySectors(): SectorClearance {
  return {
    front: LIDAR_SPEC.maxRange,
    frontLeft: LIDAR_SPEC.maxRange,
    frontRight: LIDAR_SPEC.maxRange,
    left: LIDAR_SPEC.maxRange,
    right: LIDAR_SPEC.maxRange,
    rear: LIDAR_SPEC.maxRange,
  };
}

export function createInitialRobotState(world: WorldDefinition): RobotState {
  const n = LIDAR_SPEC.samples;
  const state: RobotState = {
    simTime: 0,
    x: world.spawnX,
    y: world.spawnY,
    yaw: world.spawnYaw,
    vx: 0,
    wz: 0,
    cmdVx: 0,
    cmdWz: 0,
    lastCmdSimTime: 0,
    leftWheelAngle: 0,
    rightWheelAngle: 0,
    leftWheelVel: 0,
    rightWheelVel: 0,
    leftPwm: 0,
    rightPwm: 0,
    leftTicks: 0,
    rightTicks: 0,
    watchdogTripped: false,
    imuAngVelZ: 0,
    imuAccelX: 0,
    colliding: false,
    scanRanges: new Float32Array(n),
    scanHitX: new Float32Array(n),
    scanHitY: new Float32Array(n),
    scanHitValid: new Uint8Array(n),
    sectors: emptySectors(),
    lastScanMs: 0,
    scanCount: 0,
    odomCount: 0,
    imuCount: 0,
    totalDistance: 0,
    lastScanTime: -1,
    lastOdomTime: -1,
    lastImuTime: -1,
    prevVx: 0,
    esp32: new Esp32ControllerSim(),
  };
  computeLidarScan(state, world, []);
  return state;
}

export function resetRobotState(
  state: RobotState,
  world: WorldDefinition
): void {
  state.simTime = 0;
  state.x = world.spawnX;
  state.y = world.spawnY;
  state.yaw = world.spawnYaw;
  state.vx = 0;
  state.wz = 0;
  state.cmdVx = 0;
  state.cmdWz = 0;
  state.lastCmdSimTime = 0;
  state.leftWheelAngle = 0;
  state.rightWheelAngle = 0;
  state.leftWheelVel = 0;
  state.rightWheelVel = 0;
  state.leftPwm = 0;
  state.rightPwm = 0;
  state.leftTicks = 0;
  state.rightTicks = 0;
  state.watchdogTripped = false;
  state.imuAngVelZ = 0;
  state.imuAccelX = 0;
  state.colliding = false;
  state.sectors = emptySectors();
  state.scanCount = 0;
  state.odomCount = 0;
  state.imuCount = 0;
  state.totalDistance = 0;
  state.lastScanTime = -1;
  state.lastOdomTime = -1;
  state.lastImuTime = -1;
  state.prevVx = 0;
  state.esp32.reset();
  computeLidarScan(state, world, []);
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

function rayIntersectCircle(
  ox: number,
  oy: number,
  dx: number,
  dy: number,
  cx: number,
  cy: number,
  rSq: number,
  maxT: number
): number {
  const fx = ox - cx;
  const fy = oy - cy;
  const b = fx * dx + fy * dy;
  // Early reject circles completely behind ray or farther than best hit
  if (b > 0 && fx * fx + fy * fy > rSq) return Infinity;
  const c = fx * fx + fy * fy - rSq;
  const disc = b * b - c;
  if (disc < 0) return Infinity;
  const t1 = -b - Math.sqrt(disc);
  return t1 > 0 && t1 < maxT ? t1 : Infinity;
}

export function computeLidarScan(
  state: RobotState,
  world: WorldDefinition,
  dynamicObstacles: CylinderObstacle[]
): void {
  const tStart = performance.now();
  const { samples, minRange, maxRange, resolution } = LIDAR_SPEC;
  const invRes = 1 / resolution;
  const ox = state.x;
  const oy = state.y;
  const cosY = Math.cos(state.yaw);
  const sinY = Math.sin(state.yaw);
  const boxes = getBoxBounds(world);
  const bLen = boxes.length;
  const cyls = world.cylinders;
  const cLen = cyls.length;
  const dLen = dynamicObstacles.length;

  let sFront: number = maxRange;
  let sFL: number = maxRange;
  let sL: number = maxRange;
  let sRear: number = maxRange;
  let sR: number = maxRange;
  let sFR: number = maxRange;

  for (let i = 0; i < samples; i++) {
    const lc = LOCAL_COS[i];
    const ls = LOCAL_SIN[i];
    const dx = cosY * lc - sinY * ls;
    const dy = sinY * lc + cosY * ls;
    const invDx = Math.abs(dx) < 1e-8 ? 1e30 : 1 / dx;
    const invDy = Math.abs(dy) < 1e-8 ? 1e30 : 1 / dy;

    let best: number = maxRange;
    let hit = false;

    for (let b = 0; b < bLen; b++) {
      const box = boxes[b];
      let tmin = 0;
      let tmax = best;

      let t1 = (box.minX - ox) * invDx;
      let t2 = (box.maxX - ox) * invDx;
      if (t1 > t2) {
        const tmp = t1;
        t1 = t2;
        t2 = tmp;
      }
      if (t1 > tmin) tmin = t1;
      if (t2 < tmax) tmax = t2;
      if (tmin > tmax) continue;

      t1 = (box.minY - oy) * invDy;
      t2 = (box.maxY - oy) * invDy;
      if (t1 > t2) {
        const tmp = t1;
        t1 = t2;
        t2 = tmp;
      }
      if (t1 > tmin) tmin = t1;
      if (t2 < tmax) tmax = t2;
      if (tmin > tmax) continue;

      if (tmin > 0 && tmin < best) {
        best = tmin;
        hit = true;
      }
    }

    for (let c = 0; c < cLen; c++) {
      const cyl = cyls[c];
      const t = rayIntersectCircle(ox, oy, dx, dy, cyl.x, cyl.y, cyl.radius * cyl.radius, best);
      if (t < best) {
        best = t;
        hit = true;
      }
    }

    for (let d = 0; d < dLen; d++) {
      const dyn = dynamicObstacles[d];
      const t = rayIntersectCircle(ox, oy, dx, dy, dyn.x, dyn.y, dyn.radius * dyn.radius, best);
      if (t < best) {
        best = t;
        hit = true;
      }
    }

    let rangeOut: number = maxRange;
    if (hit && best >= minRange && best <= maxRange) {
      const quantized = Math.round(best * invRes) * resolution;
      rangeOut = quantized;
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

    // Track minimum clearance across 6 directional sectors in the same single pass
    const sec = LOCAL_SECTOR[i];
    if (sec === 0) {
      if (rangeOut < sFront) sFront = rangeOut;
    } else if (sec === 1) {
      if (rangeOut < sFL) sFL = rangeOut;
    } else if (sec === 2) {
      if (rangeOut < sL) sL = rangeOut;
    } else if (sec === 3) {
      if (rangeOut < sRear) sRear = rangeOut;
    } else if (sec === 4) {
      if (rangeOut < sR) sR = rangeOut;
    } else {
      if (rangeOut < sFR) sFR = rangeOut;
    }
  }

  state.sectors.front = sFront;
  state.sectors.frontLeft = sFL;
  state.sectors.left = sL;
  state.sectors.rear = sRear;
  state.sectors.right = sR;
  state.sectors.frontRight = sFR;

  state.lastScanMs = performance.now() - tStart;
  state.scanCount += 1;
  state.lastScanTime = state.simTime;
}

export function getMinFrontScanRange(state: RobotState): number {
  return state.sectors.front;
}

export function stepSimulation(
  state: RobotState,
  dt: number,
  world: WorldDefinition,
  dynamicObstacles: CylinderObstacle[],
  pidConfig: PidConfig = DEFAULT_PID_CONFIG,
  watchdogActiveTest = false,
  scanRateHz = 20
): { didScan: boolean; didOdom: boolean } {
  const clampedDt = Math.min(Math.max(dt, 0), 0.05);
  state.simTime += clampedDt;

  const halfSep = WHEEL_SEPARATION * 0.5;
  const targetLeftRad = (state.cmdVx - state.cmdWz * halfSep) / WHEEL_RADIUS;
  const targetRightRad = (state.cmdVx + state.cmdWz * halfSep) / WHEEL_RADIUS;

  const timeSinceCmdMs = watchdogActiveTest
    ? pidConfig.watchdogMs + 100
    : Math.max(0, (state.simTime - state.lastCmdSimTime) * 1000);

  const { leftRad, rightRad } = state.esp32.step(
    state.simTime,
    clampedDt,
    targetLeftRad,
    targetRightRad,
    timeSinceCmdMs,
    pidConfig
  );

  state.leftWheelVel = leftRad;
  state.rightWheelVel = rightRad;
  state.leftPwm = state.esp32.left.pwm;
  state.rightPwm = state.esp32.right.pwm;
  state.leftTicks = state.esp32.left.encoderTicks;
  state.rightTicks = state.esp32.right.encoderTicks;
  state.watchdogTripped = state.esp32.watchdogTripped;

  const vLeft = leftRad * WHEEL_RADIUS;
  const vRight = rightRad * WHEEL_RADIUS;
  state.prevVx = state.vx;
  state.vx = (vRight + vLeft) * 0.5;
  state.wz = (vRight - vLeft) / WHEEL_SEPARATION;

  const midYaw = state.yaw + state.wz * clampedDt * 0.5;
  let nextX = state.x + state.vx * Math.cos(midYaw) * clampedDt;
  let nextY = state.y + state.vx * Math.sin(midYaw) * clampedDt;
  let nextYaw = state.yaw + state.wz * clampedDt;

  while (nextYaw > Math.PI) nextYaw -= Math.PI * 2;
  while (nextYaw < -Math.PI) nextYaw += Math.PI * 2;

  let collided = false;
  for (let b = 0; b < world.boxes.length; b++) {
    const box = world.boxes[b];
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

  for (let c = 0; c < world.cylinders.length; c++) {
    const cyl = world.cylinders[c];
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

  for (let d = 0; d < dynamicObstacles.length; d++) {
    const dyn = dynamicObstacles[d];
    const [rx, ry, hit] = resolveCircleVsCylinder(
      nextX,
      nextY,
      ROBOT_COLLISION_RADIUS,
      dyn.x,
      dyn.y,
      dyn.radius
    );
    nextX = rx;
    nextY = ry;
    if (hit) collided = true;
  }

  state.totalDistance += Math.hypot(nextX - state.x, nextY - state.y);
  state.x = nextX;
  state.y = nextY;
  state.yaw = nextYaw;
  state.colliding = collided;
  state.leftWheelAngle += state.leftWheelVel * clampedDt;
  state.rightWheelAngle += state.rightWheelVel * clampedDt;

  if (state.simTime - state.lastImuTime >= 1 / IMU_HZ) {
    state.lastImuTime = state.simTime;
    state.imuAngVelZ = state.wz;
    state.imuAccelX = clampedDt > 1e-4 ? (state.vx - state.prevVx) / clampedDt : 0;
    state.imuCount += 1;
  }

  let didOdom = false;
  if (state.simTime - state.lastOdomTime >= 1 / ODOM_HZ) {
    state.lastOdomTime = state.simTime;
    state.odomCount += 1;
    didOdom = true;
  }

  let didScan = false;
  const effectiveRate = Math.max(5, Math.min(40, scanRateHz));
  if (state.simTime - state.lastScanTime >= 1 / effectiveRate) {
    computeLidarScan(state, world, dynamicObstacles);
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
    leftPwm: state.leftPwm,
    rightPwm: state.rightPwm,
    leftTicks: state.leftTicks,
    rightTicks: state.rightTicks,
    watchdogTripped: state.watchdogTripped,
    imuAngVelZ: state.imuAngVelZ,
    imuAccelX: state.imuAccelX,
    colliding: state.colliding,
    minRange: Number.isFinite(minRange) ? minRange : LIDAR_SPEC.maxRange,
    minFrontRange: state.sectors.front,
    sectors: { ...state.sectors },
    lastScanMs: state.lastScanMs,
    maxValidRange,
    validRays,
    scanCount: state.scanCount,
    odomCount: state.odomCount,
    imuCount: state.imuCount,
    totalDistance: state.totalDistance,
    pidHistory: state.esp32.history.slice(-100),
  };
}
