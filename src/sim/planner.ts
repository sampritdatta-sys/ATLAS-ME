import type { Nav2Config } from './constants.ts';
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

function isPointBlocked(
  px: number,
  py: number,
  inflation: number,
  world: WorldDefinition,
  dynamicObstacles: CylinderObstacle[]
): boolean {
  for (let i = 0; i < world.boxes.length; i++) {
    const b = world.boxes[i];
    const hx = b.sx * 0.5 + inflation;
    const hy = b.sy * 0.5 + inflation;
    if (Math.abs(px - b.x) <= hx && Math.abs(py - b.y) <= hy) {
      return true;
    }
  }
  for (let i = 0; i < world.cylinders.length; i++) {
    const c = world.cylinders[i];
    const r = c.radius + inflation;
    if ((px - c.x) ** 2 + (py - c.y) ** 2 <= r * r) {
      return true;
    }
  }
  for (let i = 0; i < dynamicObstacles.length; i++) {
    const d = dynamicObstacles[i];
    const r = d.radius + inflation;
    if ((px - d.x) ** 2 + (py - d.y) ** 2 <= r * r) {
      return true;
    }
  }
  return false;
}

/**
 * A* global planner on an inflated costmap built from world geometry + dynamic obstacles.
 * Mirrors Nav2 NavfnPlanner + inflation_layer behavior.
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
  for (let y = 0; y < rows; y++) {
    for (let x = 0; x < cols; x++) {
      const wp = toWorld(x, y);
      if (isPointBlocked(wp.x, wp.y, inflation, world, dynamicObstacles)) {
        blocked[y * cols + x] = 1;
      }
    }
  }

  // Ensure start cell is escapable if robot sits close to inflation margin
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
    // Pick lowest fScore node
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
      // Avoid diagonal corner cutting
      if (dx !== 0 && dy !== 0) {
        if (blocked[cy * cols + nx] || blocked[ny * cols + cx]) continue;
      }

      const tentative = gScore[bestIdx] + cost;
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

  // Downsample path slightly for smoother tracking
  const smoothed: Waypoint[] = [];
  for (let i = 0; i < raw.length; i++) {
    if (i === 0 || i === raw.length - 1 || i % 2 === 0) {
      smoothed.push(raw[i]);
    }
  }
  return smoothed;
}

export function computeNavCommand(
  robotX: number,
  robotY: number,
  robotYaw: number,
  path: Waypoint[],
  cfg: Nav2Config,
  minFrontScanRange: number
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

  const blockedFront = minFrontScanRange < cfg.footprintRadius + 0.08;
  const wz = Math.max(
    -cfg.maxAngularSpeed,
    Math.min(cfg.maxAngularSpeed, errYaw * 1.9)
  );

  // Rotate in place if facing sharply away from target
  if (Math.abs(errYaw) > 0.72) {
    return { vx: 0, wz, reached: false, blockedFront };
  }

  let speedScale = Math.max(0.25, 1 - Math.abs(errYaw) / 0.85);
  if (distGoal < 0.45) {
    speedScale *= Math.max(0.3, distGoal / 0.45);
  }
  if (blockedFront) {
    return { vx: 0, wz: Math.abs(wz) > 0.2 ? wz : 0.4, reached: false, blockedFront: true };
  }

  const vx = cfg.maxLinearSpeed * speedScale;
  return { vx, wz, reached: false, blockedFront: false };
}
