import type { Nav2Config } from './constants.ts';
import type { FrontierTarget } from './occupancyGrid.ts';
import type { SectorClearance } from './simulation.ts';
import type { CylinderObstacle, WorldDefinition } from './worlds.ts';

export interface Waypoint {
  x: number;
  y: number;
}

export interface NavBenchmarkEntry {
  id: number;
  goalX: number;
  goalY: number;
  result: 'reached' | 'collision' | 'aborted';
  durationSec: number;
}

const PLAN_RES = 0.12;

function minObstacleClearance(
  px: number,
  py: number,
  world: WorldDefinition,
  dynamicObstacles: CylinderObstacle[]
): number {
  let minDist = Infinity;

  for (let i = 0; i < world.boxes.length; i++) {
    const b = world.boxes[i];
    const dx = Math.max(0, Math.abs(px - b.x) - b.sx * 0.5);
    const dy = Math.max(0, Math.abs(py - b.y) - b.sy * 0.5);
    const d = Math.hypot(dx, dy);
    if (d < minDist) minDist = d;
  }
  for (let i = 0; i < world.cylinders.length; i++) {
    const c = world.cylinders[i];
    const d = Math.hypot(px - c.x, py - c.y) - c.radius;
    if (d < minDist) minDist = d;
  }
  for (let i = 0; i < dynamicObstacles.length; i++) {
    const dyn = dynamicObstacles[i];
    const d = Math.hypot(px - dyn.x, py - dyn.y) - dyn.radius;
    if (d < minDist) minDist = d;
  }
  return minDist;
}

/**
 * Clearance-weighted A* global planner on an inflated costmap.
 * Adds a smooth penalty near walls/obstacles so ATLAS naturally picks
 * wider, safer, faster corridors across the entire field.
 */
export function planGlobalPath(
  startX: number,
  startY: number,
  goalX: number,
  goalY: number,
  world: WorldDefinition,
  dynamicObstacles: CylinderObstacle[],
  inflation: number
): Waypoint[] | null {
  const half = world.mapExtent * 0.5;
  const cols = Math.ceil(world.mapExtent / PLAN_RES);
  const rows = cols;

  const toGrid = (wx: number, wy: number): [number, number] => [
    Math.max(0, Math.min(cols - 1, Math.floor((wx + half) / PLAN_RES))),
    Math.max(0, Math.min(rows - 1, Math.floor((wy + half) / PLAN_RES))),
  ];
  const toWorld = (gx: number, gy: number): Waypoint => ({
    x: -half + (gx + 0.5) * PLAN_RES,
    y: -half + (gy + 0.5) * PLAN_RES,
  });

  const [sx, sy] = toGrid(startX, startY);
  const [gx, gy] = toGrid(goalX, goalY);

  const total = cols * rows;
  const blocked = new Uint8Array(total);
  const penalty = new Float32Array(total);
  const softMargin = inflation + 0.35;

  for (let y = 0; y < rows; y++) {
    for (let x = 0; x < cols; x++) {
      const wp = toWorld(x, y);
      const clearance = minObstacleClearance(wp.x, wp.y, world, dynamicObstacles);
      const idx = y * cols + x;
      if (clearance <= inflation) {
        blocked[idx] = 1;
      } else if (clearance < softMargin) {
        // Smooth quadratic cost bias favoring corridor centers
        const ratio = (softMargin - clearance) / (softMargin - inflation);
        penalty[idx] = ratio * ratio * 2.4;
      }
    }
  }

  // Keep start escapable even when tight against inflation radius
  blocked[sy * cols + sx] = 0;

  if (blocked[gy * cols + gx]) {
    return null;
  }

  const gScore = new Float32Array(total);
  gScore.fill(Infinity);
  const fScore = new Float32Array(total);
  fScore.fill(Infinity);
  const cameFrom = new Int32Array(total);
  cameFrom.fill(-1);
  const closed = new Uint8Array(total);
  const inOpen = new Uint8Array(total);

  const startIdx = sy * cols + sx;
  const goalIdx = gy * cols + gx;
  gScore[startIdx] = 0;
  fScore[startIdx] = Math.hypot(gx - sx, gy - sy);

  const open: number[] = [startIdx];
  inOpen[startIdx] = 1;

  const dirs = [
    [1, 0, 1],
    [-1, 0, 1],
    [0, 1, 1],
    [0, -1, 1],
    [1, 1, 1.4142],
    [-1, 1, 1.4142],
    [1, -1, 1.4142],
    [-1, -1, 1.4142],
  ];

  let found = false;
  let guard = 0;
  while (open.length > 0 && guard++ < total * 2) {
    let bestPos = 0;
    let bestIdx = open[0];
    let bestF = fScore[bestIdx];
    for (let i = 1; i < open.length; i++) {
      const idx = open[i];
      if (fScore[idx] < bestF) {
        bestF = fScore[idx];
        bestIdx = idx;
        bestPos = i;
      }
    }

    if (bestIdx === goalIdx) {
      found = true;
      break;
    }

    open[bestPos] = open[open.length - 1];
    open.pop();
    inOpen[bestIdx] = 0;
    closed[bestIdx] = 1;

    const cx = bestIdx % cols;
    const cy = (bestIdx - cx) / cols;

    for (let d = 0; d < dirs.length; d++) {
      const [dx, dy, cost] = dirs[d];
      const nx = cx + dx;
      const ny = cy + dy;
      if (nx < 0 || nx >= cols || ny < 0 || ny >= rows) continue;
      const nIdx = ny * cols + nx;
      if (closed[nIdx] || blocked[nIdx]) continue;
      if (dx !== 0 && dy !== 0) {
        if (blocked[cy * cols + nx] || blocked[ny * cols + cx]) continue;
      }

      const tentative = gScore[bestIdx] + cost + penalty[nIdx];
      if (tentative < gScore[nIdx]) {
        cameFrom[nIdx] = bestIdx;
        gScore[nIdx] = tentative;
        fScore[nIdx] = tentative + Math.hypot(gx - nx, gy - ny);
        if (!inOpen[nIdx]) {
          open.push(nIdx);
          inOpen[nIdx] = 1;
        }
      }
    }
  }

  if (!found) return null;

  const raw: Waypoint[] = [];
  let cur = goalIdx;
  while (cur !== -1 && cur !== startIdx) {
    const cx = cur % cols;
    const cy = (cur - cx) / cols;
    raw.push(toWorld(cx, cy));
    cur = cameFrom[cur];
  }
  raw.reverse();
  if (raw.length > 0) {
    raw[raw.length - 1] = { x: goalX, y: goalY };
  }

  const smoothed: Waypoint[] = [];
  for (let i = 0; i < raw.length; i++) {
    if (i === 0 || i === raw.length - 1 || i % 2 === 0) {
      smoothed.push(raw[i]);
    }
  }
  return smoothed;
}

/**
 * Selects the highest-scoring frontier cluster that has a valid collision-free path.
 */
export function pickBestReachableFrontier(
  robotX: number,
  robotY: number,
  frontiers: FrontierTarget[],
  world: WorldDefinition,
  dynamicObstacles: CylinderObstacle[],
  inflation: number
): { target: Waypoint; path: Waypoint[] } | null {
  const maxTry = Math.min(frontiers.length, 10);
  for (let i = 0; i < maxTry; i++) {
    const f = frontiers[i];
    if (Math.hypot(f.x - robotX, f.y - robotY) < 0.35) continue;
    const path = planGlobalPath(
      robotX,
      robotY,
      f.x,
      f.y,
      world,
      dynamicObstacles,
      inflation
    );
    if (path && path.length > 0) {
      return { target: { x: f.x, y: f.y }, path };
    }
  }
  return null;
}

/**
 * Pure-pursuit lookahead controller enhanced with 6-sector lidar avoidance.
 */
export function computeNavCommand(
  robotX: number,
  robotY: number,
  robotYaw: number,
  path: Waypoint[],
  cfg: Nav2Config,
  sectors: SectorClearance
): { vx: number; wz: number; reached: boolean; blockedFront: boolean } {
  if (path.length === 0) {
    return { vx: 0, wz: 0, reached: true, blockedFront: false };
  }

  const goal = path[path.length - 1];
  const distGoal = Math.hypot(goal.x - robotX, goal.y - robotY);
  if (distGoal <= cfg.goalTolerance) {
    return { vx: 0, wz: 0, reached: true, blockedFront: false };
  }

  // Pure pursuit lookahead: find closest waypoint first, then search forward
  let closestIdx = 0;
  let closestDistSq = Infinity;
  for (let i = 0; i < path.length; i++) {
    const dx = path[i].x - robotX;
    const dy = path[i].y - robotY;
    const dSq = dx * dx + dy * dy;
    if (dSq < closestDistSq) {
      closestDistSq = dSq;
      closestIdx = i;
    }
  }

  let target = goal;
  const lookahead = 0.42;
  for (let i = closestIdx; i < path.length; i++) {
    const d = Math.hypot(path[i].x - robotX, path[i].y - robotY);
    if (d >= lookahead) {
      target = path[i];
      break;
    }
  }

  const desiredYaw = Math.atan2(target.y - robotY, target.x - robotX);
  let errYaw = desiredYaw - robotYaw;
  while (errYaw > Math.PI) errYaw -= Math.PI * 2;
  while (errYaw < -Math.PI) errYaw += Math.PI * 2;

  const stopDist = cfg.footprintRadius + 0.08;
  const slowDist = cfg.footprintRadius + 0.32;
  const blockedFront = sectors.front < stopDist;

  // Bias steering away from close front-left / front-right obstacles
  const leftClear = sectors.frontLeft * 0.7 + sectors.left * 0.3;
  const rightClear = sectors.frontRight * 0.7 + sectors.right * 0.3;
  let avoidBias = 0;
  if (sectors.frontLeft < slowDist && sectors.frontRight >= slowDist) {
    avoidBias = -0.35 * (1 - sectors.frontLeft / slowDist);
  } else if (sectors.frontRight < slowDist && sectors.frontLeft >= slowDist) {
    avoidBias = 0.35 * (1 - sectors.frontRight / slowDist);
  }

  const wz = Math.max(
    -cfg.maxAngularSpeed,
    Math.min(cfg.maxAngularSpeed, errYaw * 2.1 + avoidBias)
  );

  // Rotate cleanly toward wider side if obstacle blocks the nose
  if (blockedFront) {
    const turnDir = leftClear >= rightClear ? 1 : -1;
    return {
      vx: 0,
      wz: turnDir * Math.max(0.55, cfg.maxAngularSpeed * 0.75),
      reached: false,
      blockedFront: true,
    };
  }

  // Rotate in place for sharp turns
  if (Math.abs(errYaw) > 0.72) {
    return { vx: 0, wz, reached: false, blockedFront: false };
  }

  let speedScale = Math.max(0.3, 1 - Math.abs(errYaw) / 0.9);
  if (distGoal < 0.45) {
    speedScale *= Math.max(0.32, distGoal / 0.45);
  }
  // Smooth proportional braking when approaching an obstacle
  if (sectors.front < slowDist) {
    speedScale *= Math.max(0.3, (sectors.front - stopDist) / (slowDist - stopDist));
  }

  const vx = cfg.maxLinearSpeed * speedScale;
  return { vx, wz, reached: false, blockedFront: false };
}

/**
 * Smooth person-following controller: turns continuously toward the character,
 * keeps a comfortable follow distance, and uses 6-sector lidar clearances for safety.
 */
export function computeFollowCommand(
  robotX: number,
  robotY: number,
  robotYaw: number,
  targetX: number,
  targetY: number,
  desiredDistance: number,
  cfg: Nav2Config,
  sectors: SectorClearance
): { vx: number; wz: number; distance: number; status: 'following' | 'holding' | 'backing' | 'avoiding' } {
  const dx = targetX - robotX;
  const dy = targetY - robotY;
  const distance = Math.hypot(dx, dy);
  const desiredYaw = Math.atan2(dy, dx);

  let errYaw = desiredYaw - robotYaw;
  while (errYaw > Math.PI) errYaw -= Math.PI * 2;
  while (errYaw < -Math.PI) errYaw += Math.PI * 2;

  const holdBand = 0.08;
  const hardStopDist = Math.max(0.55, desiredDistance * 0.68);

  // Rotate cleanly to keep facing the character even while stationary
  const rawWz = errYaw * 2.2;
  if (distance < hardStopDist) {
    const wz =
      Math.abs(errYaw) < 0.05
        ? 0
        : Math.max(-cfg.maxAngularSpeed, Math.min(cfg.maxAngularSpeed, rawWz));
    const backSpeed = -Math.min(
      cfg.maxLinearSpeed * 0.65,
      Math.max(0.1, (hardStopDist - distance) * 0.8)
    );
    return { vx: backSpeed, wz, distance, status: 'backing' };
  }

  if (distance <= desiredDistance + holdBand) {
    const wz =
      Math.abs(errYaw) < 0.05
        ? 0
        : Math.max(-cfg.maxAngularSpeed, Math.min(cfg.maxAngularSpeed, rawWz));
    return { vx: 0, wz, distance, status: 'holding' };
  }

  // Only treat the front sector as a non-target obstacle if it is closer than the person
  const frontBlocked =
    sectors.front < 0.34 && sectors.front < Math.max(0.3, distance - 0.25);

  const leftClear = sectors.frontLeft * 0.7 + sectors.left * 0.3;
  const rightClear = sectors.frontRight * 0.7 + sectors.right * 0.3;
  let avoidBias = 0;
  const avoidMargin = 0.52;
  if (sectors.frontLeft < avoidMargin && sectors.frontRight >= avoidMargin) {
    avoidBias = -0.45 * (1 - sectors.frontLeft / avoidMargin);
  } else if (sectors.frontRight < avoidMargin && sectors.frontLeft >= avoidMargin) {
    avoidBias = 0.45 * (1 - sectors.frontRight / avoidMargin);
  }

  const wz = Math.max(
    -cfg.maxAngularSpeed,
    Math.min(cfg.maxAngularSpeed, rawWz + avoidBias)
  );

  if (frontBlocked || distance < hardStopDist) {
    const turnDir = leftClear >= rightClear ? 1 : -1;
    return {
      vx: 0,
      wz: frontBlocked ? turnDir * Math.max(0.55, cfg.maxAngularSpeed * 0.75) : wz,
      distance,
      status: 'avoiding',
    };
  }

  if (Math.abs(errYaw) > 0.85) {
    return { vx: 0, wz, distance, status: 'following' };
  }

  // Proportional speed ramp so ATLAS catches up briskly and eases softly into follow distance
  const distErr = distance - desiredDistance;
  const distScale = Math.min(1, Math.max(0.28, distErr / 0.85));
  const headingScale = Math.max(0.32, 1 - Math.abs(errYaw) / 0.95);
  const vx = cfg.maxLinearSpeed * distScale * headingScale;

  return { vx, wz, distance, status: 'following' };
}
