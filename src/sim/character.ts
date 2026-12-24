import type { WorldDefinition } from './worlds.ts';

export type CharacterPattern = 'patrol' | 'figure8' | 'circle' | 'click' | 'idle';

export interface CharacterState {
  x: number;
  y: number;
  yaw: number;
  vx: number;
  vy: number;
  speed: number;
  walkPhase: number;
  pattern: CharacterPattern;
  patternTime: number;
  targetX: number;
  targetY: number;
  patrolIndex: number;
}

export const CHARACTER_RADIUS = 0.22;

const PATROL_WAYPOINTS: Array<{ x: number; y: number }> = [
  { x: 2.3, y: -2.0 },
  { x: 2.3, y: 2.0 },
  { x: -2.3, y: 2.0 },
  { x: -2.3, y: -2.0 },
];

export function createInitialCharacterState(world: WorldDefinition): CharacterState {
  if (world.id === 'follow_room') {
    return {
      x: 0.2,
      y: -0.4,
      yaw: 0.35,
      vx: 0,
      vy: 0,
      speed: 0.22,
      walkPhase: 0,
      pattern: 'patrol',
      patternTime: 0,
      targetX: 2.0,
      targetY: 1.5,
      patrolIndex: 0,
    };
  }
  return {
    x: world.defaultFinish.x * 0.4,
    y: world.defaultFinish.y * 0.4,
    yaw: 0,
    vx: 0,
    vy: 0,
    speed: 0.22,
    walkPhase: 0,
    pattern: 'idle',
    patternTime: 0,
    targetX: 0,
    targetY: 0,
    patrolIndex: 0,
  };
}

function getRoomInnerLimit(world: WorldDefinition): { maxX: number; maxY: number } {
  // Keep character comfortably inside the outer room walls
  let maxX = world.mapExtent * 0.5 - 0.8;
  let maxY = world.mapExtent * 0.5 - 0.8;
  if (world.id === 'follow_room') {
    maxX = 3.35;
    maxY = 3.35;
  }
  return { maxX, maxY };
}

function clampToObstacles(
  x: number,
  y: number,
  world: WorldDefinition
): { x: number; y: number } {
  const { maxX, maxY } = getRoomInnerLimit(world);
  let rx = Math.max(-maxX, Math.min(maxX, x));
  let ry = Math.max(-maxY, Math.min(maxY, y));

  for (let i = 0; i < world.boxes.length; i++) {
    const b = world.boxes[i];
    if (b.kind === 'wall') continue;
    const hw = b.sx * 0.5 + CHARACTER_RADIUS;
    const hh = b.sy * 0.5 + CHARACTER_RADIUS;
    const dx = rx - b.x;
    const dy = ry - b.y;
    if (Math.abs(dx) < hw && Math.abs(dy) < hh) {
      if (hw - Math.abs(dx) < hh - Math.abs(dy)) {
        rx = b.x + (dx >= 0 ? hw : -hw);
      } else {
        ry = b.y + (dy >= 0 ? hh : -hh);
      }
    }
  }

  for (let i = 0; i < world.cylinders.length; i++) {
    const c = world.cylinders[i];
    const dx = rx - c.x;
    const dy = ry - c.y;
    const dist = Math.hypot(dx, dy);
    const minDist = c.radius + CHARACTER_RADIUS;
    if (dist < minDist) {
      if (dist > 1e-4) {
        rx = c.x + (dx / dist) * minDist;
        ry = c.y + (dy / dist) * minDist;
      } else {
        rx = c.x + minDist;
      }
    }
  }

  return { x: rx, y: ry };
}

function normalizeAngle(rad: number): number {
  let a = rad;
  while (a > Math.PI) a -= Math.PI * 2;
  while (a < -Math.PI) a += Math.PI * 2;
  return a;
}

export function stepCharacter(
  char: CharacterState,
  dt: number,
  world: WorldDefinition
): void {
  const clampedDt = Math.min(Math.max(dt, 0), 0.05);
  const { maxX, maxY } = getRoomInnerLimit(world);

  let goalX = char.x;
  let goalY = char.y;
  let shouldMove = false;

  if (char.pattern === 'patrol') {
    const wp = PATROL_WAYPOINTS[char.patrolIndex % PATROL_WAYPOINTS.length];
    goalX = Math.max(-maxX, Math.min(maxX, wp.x));
    goalY = Math.max(-maxY, Math.min(maxY, wp.y));
    if (Math.hypot(goalX - char.x, goalY - char.y) < 0.25) {
      char.patrolIndex = (char.patrolIndex + 1) % PATROL_WAYPOINTS.length;
      const nextWp = PATROL_WAYPOINTS[char.patrolIndex];
      goalX = Math.max(-maxX, Math.min(maxX, nextWp.x));
      goalY = Math.max(-maxY, Math.min(maxY, nextWp.y));
    }
    shouldMove = true;
  } else if (char.pattern === 'figure8') {
    char.patternTime += clampedDt * (char.speed / 0.22) * 0.22;
    const t = char.patternTime;
    const ax = Math.min(2.6, maxX * 0.82);
    const ay = Math.min(2.4, maxY * 0.82);
    goalX = ax * Math.sin(t);
    goalY = ay * Math.sin(2 * t) * 0.72;
    shouldMove = true;
  } else if (char.pattern === 'circle') {
    char.patternTime += clampedDt * (char.speed / 0.22) * 0.16;
    const r = Math.min(2.25, Math.min(maxX, maxY) * 0.72);
    goalX = Math.cos(char.patternTime) * r;
    goalY = Math.sin(char.patternTime) * r;
    shouldMove = true;
  } else if (char.pattern === 'click') {
    goalX = Math.max(-maxX, Math.min(maxX, char.targetX));
    goalY = Math.max(-maxY, Math.min(maxY, char.targetY));
    shouldMove = Math.hypot(goalX - char.x, goalY - char.y) > 0.08;
  }

  if (!shouldMove) {
    char.vx = 0;
    char.vy = 0;
    return;
  }

  const dx = goalX - char.x;
  const dy = goalY - char.y;
  const dist = Math.hypot(dx, dy);

  if (dist < 1e-4) {
    char.vx = 0;
    char.vy = 0;
    return;
  }

  const step = Math.min(dist, char.speed * clampedDt);
  const nx = char.x + (dx / dist) * step;
  const ny = char.y + (dy / dist) * step;
  const clamped = clampToObstacles(nx, ny, world);

  const actualDx = clamped.x - char.x;
  const actualDy = clamped.y - char.y;
  const moved = Math.hypot(actualDx, actualDy);

  char.vx = clampedDt > 1e-4 ? actualDx / clampedDt : 0;
  char.vy = clampedDt > 1e-4 ? actualDy / clampedDt : 0;
  char.x = clamped.x;
  char.y = clamped.y;

  if (moved > 1e-4) {
    const desiredYaw = Math.atan2(actualDy, actualDx);
    const err = normalizeAngle(desiredYaw - char.yaw);
    char.yaw = normalizeAngle(char.yaw + err * Math.min(1, clampedDt * 8));
    char.walkPhase += moved * 7.5;
  }
}
