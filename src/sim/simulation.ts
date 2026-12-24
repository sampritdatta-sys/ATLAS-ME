import { ATLAS_URDF, LIDAR_SPEC } from './constants.ts';
import {
  DEFAULT_PID_CONFIG,
  Esp32ControllerSim,
  type PidConfig,
  type PidSample,
} from './pidController.ts';
import type { CylinderObstacle, WorldDefinition } from './worlds.ts';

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
  maxValidRange: number;
  validRays: number;
  scanCount: number;
  odomCount: number;
  imuCount: number;
  totalDistance: number;
  pidHistory: PidSample[];
}

const ROBOT_COLLISION_RADIUS =
  Math.hypot(ATLAS_URDF.bodyX * 0.5, ATLAS_URDF.bodyY * 0.5) * 0.88;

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

export function computeLidarScan(
  state: RobotState,
  world: WorldDefinition,
  dynamicObstacles: CylinderObstacle[]
): void {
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

    for (let b = 0; b < world.boxes.length; b++) {
      const box = world.boxes[b];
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

    for (let c = 0; c < world.cylinders.length; c++) {
      const cyl = world.cylinders[c];
      const t = rayIntersectCircle(ox, oy, dx, dy, cyl.x, cyl.y, cyl.radius, best);
      if (t < best) {
        best = t;
        hit = true;
      }
    }

    for (let d = 0; d < dynamicObstacles.length; d++) {
      const dyn = dynamicObstacles[d];
      const t = rayIntersectCircle(ox, oy, dx, dy, dyn.x, dyn.y, dyn.radius, best);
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

export function getMinFrontScanRange(state: RobotState): number {
  const { samples, minAngle, maxAngle, maxRange } = LIDAR_SPEC;
  const step = (maxAngle - minAngle) / samples;
  let minFront: number = maxRange;
  for (let i = 0; i < samples; i++) {
    if (!state.scanHitValid[i]) continue;
    const localAngle = minAngle + i * step;
    if (Math.abs(localAngle) <= 0.55) {
      const r = state.scanRanges[i];
      if (r < minFront) minFront = r;
    }
  }
  return minFront;
}

export function stepSimulation(
  state: RobotState,
  dt: number,
  world: WorldDefinition,
  dynamicObstacles: CylinderObstacle[],
  pidConfig: PidConfig = DEFAULT_PID_CONFIG,
  watchdogActiveTest = false
): { didScan: boolean; didOdom: boolean } {
  const clampedDt = Math.min(Math.max(dt, 0), 0.05);
  state.simTime += clampedDt;

  // Compute desired left/right wheel angular velocity from /cmd_vel
  const halfSep = ATLAS_URDF.wheelSeparation * 0.5;
  const targetLeftRad = (state.cmdVx - state.cmdWz * halfSep) / ATLAS_URDF.wheelR;
  const targetRightRad = (state.cmdVx + state.cmdWz * halfSep) / ATLAS_URDF.wheelR;

  // Run closed-loop ESP32 PID controller (including watchdog timeout)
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

  // Forward differential drive kinematics from actual wheel speeds
  const vLeft = leftRad * ATLAS_URDF.wheelR;
  const vRight = rightRad * ATLAS_URDF.wheelR;
  state.prevVx = state.vx;
  state.vx = (vRight + vLeft) * 0.5;
  state.wz = (vRight - vLeft) / ATLAS_URDF.wheelSeparation;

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

  const stepDist = Math.hypot(nextX - state.x, nextY - state.y);
  state.totalDistance += stepDist;
  state.x = nextX;
  state.y = nextY;
  state.yaw = nextYaw;
  state.colliding = collided;
  state.leftWheelAngle += state.leftWheelVel * clampedDt;
  state.rightWheelAngle += state.rightWheelVel * clampedDt;

  // Simulated MPU6050 IMU update (50 Hz)
  if (state.simTime - state.lastImuTime >= 1 / ATLAS_URDF.imuPublishHz) {
    state.lastImuTime = state.simTime;
    state.imuAngVelZ = state.wz;
    state.imuAccelX = clampedDt > 1e-4 ? (state.vx - state.prevVx) / clampedDt : 0;
    state.imuCount += 1;
  }

  let didOdom = false;
  if (state.simTime - state.lastOdomTime >= 1 / ATLAS_URDF.odomPublishHz) {
    state.lastOdomTime = state.simTime;
    state.odomCount += 1;
    didOdom = true;
  }

  let didScan = false;
  if (state.simTime - state.lastScanTime >= 1 / LIDAR_SPEC.updateRateHz) {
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
    minFrontRange: getMinFrontScanRange(state),
    maxValidRange,
    validRays,
    scanCount: state.scanCount,
    odomCount: state.odomCount,
    imuCount: state.imuCount,
    totalDistance: state.totalDistance,
    pidHistory: state.esp32.history.slice(-100),
  };
}
