"""
ATLAS Character Controller — Pure Python walking target for Follow Room mode.
Supports patrol, figure-8, circle, click-to-walk, and hold/idle patterns.
"""
from dataclasses import dataclass
import math
from typing import Tuple

from atlas_worlds import WorldDef

CHARACTER_RADIUS = 0.22

PATROL_WAYPOINTS = [
    (2.3, -2.0),
    (2.3, 2.0),
    (-2.3, 2.0),
    (-2.3, -2.0),
]


def _normalize_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def _inner_limit(world: WorldDef) -> Tuple[float, float]:
    if world.world_id == "follow_room":
        return 3.35, 3.35
    lim = world.extent * 0.5 - 0.85
    return lim, lim


@dataclass
class CharacterState:
    x: float = 0.2
    y: float = -0.4
    yaw: float = 0.35
    vx: float = 0.0
    vy: float = 0.0
    speed: float = 0.22
    walk_phase: float = 0.0
    pattern: str = "patrol"  # patrol | figure8 | circle | click | idle
    pattern_time: float = 0.0
    target_x: float = 2.0
    target_y: float = 1.5
    patrol_index: int = 0

    @classmethod
    def for_world(cls, world: WorldDef, speed: float = 0.22) -> "CharacterState":
        if world.world_id == "follow_room":
            return cls(x=0.2, y=-0.4, yaw=0.35, speed=speed, pattern="patrol")
        return cls(
            x=world.finish[0] * 0.4,
            y=world.finish[1] * 0.4,
            yaw=0.0,
            speed=speed,
            pattern="idle",
        )

    def _clamp_to_world(self, rx: float, ry: float, world: WorldDef) -> Tuple[float, float]:
        max_x, max_y = _inner_limit(world)
        rx = max(-max_x, min(max_x, rx))
        ry = max(-max_y, min(max_y, ry))

        for b in world.boxes:
            if b.kind == "wall":
                continue
            hw = b.sx * 0.5 + CHARACTER_RADIUS
            hh = b.sy * 0.5 + CHARACTER_RADIUS
            dx = rx - b.x
            dy = ry - b.y
            if abs(dx) < hw and abs(dy) < hh:
                if hw - abs(dx) < hh - abs(dy):
                    rx = b.x + (hw if dx >= 0 else -hw)
                else:
                    ry = b.y + (hh if dy >= 0 else -hh)

        for c in world.cylinders:
            dx = rx - c.x
            dy = ry - c.y
            dist = math.hypot(dx, dy)
            min_dist = c.radius + CHARACTER_RADIUS
            if dist < min_dist:
                if dist > 1e-4:
                    rx = c.x + (dx / dist) * min_dist
                    ry = c.y + (dy / dist) * min_dist
                else:
                    rx = c.x + min_dist
        return rx, ry

    def step(self, dt: float, world: WorldDef) -> None:
        clamped_dt = min(max(dt, 0.0), 0.05)
        max_x, max_y = _inner_limit(world)

        goal_x, goal_y = self.x, self.y
        should_move = False

        if self.pattern == "patrol":
            wx, wy = PATROL_WAYPOINTS[self.patrol_index % len(PATROL_WAYPOINTS)]
            goal_x = max(-max_x, min(max_x, wx))
            goal_y = max(-max_y, min(max_y, wy))
            if math.hypot(goal_x - self.x, goal_y - self.y) < 0.25:
                self.patrol_index = (self.patrol_index + 1) % len(PATROL_WAYPOINTS)
                wx, wy = PATROL_WAYPOINTS[self.patrol_index]
                goal_x = max(-max_x, min(max_x, wx))
                goal_y = max(-max_y, min(max_y, wy))
            should_move = True
        elif self.pattern == "figure8":
            self.pattern_time += clamped_dt * (self.speed / 0.22) * 0.22
            t = self.pattern_time
            ax = min(2.6, max_x * 0.82)
            ay = min(2.4, max_y * 0.82)
            goal_x = ax * math.sin(t)
            goal_y = ay * math.sin(2.0 * t) * 0.72
            should_move = True
        elif self.pattern == "circle":
            self.pattern_time += clamped_dt * (self.speed / 0.22) * 0.16
            r = min(2.25, min(max_x, max_y) * 0.72)
            goal_x = math.cos(self.pattern_time) * r
            goal_y = math.sin(self.pattern_time) * r
            should_move = True
        elif self.pattern == "click":
            goal_x = max(-max_x, min(max_x, self.target_x))
            goal_y = max(-max_y, min(max_y, self.target_y))
            should_move = math.hypot(goal_x - self.x, goal_y - self.y) > 0.08

        if not should_move:
            self.vx = 0.0
            self.vy = 0.0
            return

        dx = goal_x - self.x
        dy = goal_y - self.y
        dist = math.hypot(dx, dy)
        if dist < 1e-4:
            self.vx = 0.0
            self.vy = 0.0
            return

        move_len = min(dist, self.speed * clamped_dt)
        nx = self.x + (dx / dist) * move_len
        ny = self.y + (dy / dist) * move_len
        rx, ry = self._clamp_to_world(nx, ny, world)

        actual_dx = rx - self.x
        actual_dy = ry - self.y
        moved = math.hypot(actual_dx, actual_dy)
        self.vx = actual_dx / clamped_dt if clamped_dt > 1e-4 else 0.0
        self.vy = actual_dy / clamped_dt if clamped_dt > 1e-4 else 0.0
        self.x, self.y = rx, ry

        if moved > 1e-4:
            desired_yaw = math.atan2(actual_dy, actual_dx)
            err = _normalize_angle(desired_yaw - self.yaw)
            self.yaw = _normalize_angle(self.yaw + err * min(1.0, clamped_dt * 8.0))
            self.walk_phase += moved * 7.5
