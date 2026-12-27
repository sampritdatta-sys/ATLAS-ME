"""
ATLAS Core Robotics Engine — Pure Python (stdlib only, no ROS 2 required).
Includes:
- Precomputed-trig 360-degree lidar scanner (RPLIDAR A1M8 specs)
- 6-sector clearance evaluation + scan latency timing
- Occupancy grid mapping (free + hit rays) with PGM + YAML ROS 2 map export
- BFS frontier detection & scoring for autonomous full-field exploration
- Clearance-weighted A* global path planner
- Pure-pursuit + 6-sector reactive obstacle avoidance
- Person-following controller with comfortable hold distance & safety checks
- Closed-loop ESP32 PID wheel controller + encoder ticks + PWM + watchdog
- Differential-drive kinematics, IMU, odometry, and collision resolution
"""
from collections import deque
from dataclasses import dataclass, field
import heapq
import math
import time
from typing import Dict, List, Optional, Sequence, Tuple

from atlas_worlds import CylinderDef, WorldDef

WHEEL_RADIUS = 0.0325
WHEEL_SEPARATION = 0.22
BODY_RADIUS = 0.15
LIDAR_SAMPLES = 360
LIDAR_MIN = 0.15
LIDAR_MAX = 12.0
ODOM_HZ = 30.0
IMU_HZ = 50.0

SECTOR_NAMES = ("front", "front_left", "left", "rear", "right", "front_right")

# Precomputed local unit vectors and sector indices for zero-trig fast lidar rotation
_STEP = (2.0 * math.pi) / LIDAR_SAMPLES
LOCAL_COS = [math.cos(-math.pi + i * _STEP) for i in range(LIDAR_SAMPLES)]
LOCAL_SIN = [math.sin(-math.pi + i * _STEP) for i in range(LIDAR_SAMPLES)]


def _sector_for_angle(ang: float) -> int:
    deg = math.degrees(ang)
    if -30.0 <= deg <= 30.0:
        return 0  # front
    if 30.0 < deg <= 75.0:
        return 1  # front_left
    if 75.0 < deg <= 135.0:
        return 2  # left
    if -75.0 <= deg < -30.0:
        return 5  # front_right
    if -135.0 <= deg < -75.0:
        return 4  # right
    return 3  # rear


LOCAL_SECTOR = [_sector_for_angle(-math.pi + i * _STEP) for i in range(LIDAR_SAMPLES)]


def normalize_angle(rad: float) -> float:
    return (rad + math.pi) % (2.0 * math.pi) - math.pi


def build_box_bounds(world: WorldDef) -> List[Tuple[float, float, float, float]]:
    return [
        (b.x - b.sx * 0.5, b.x + b.sx * 0.5, b.y - b.sy * 0.5, b.y + b.sy * 0.5)
        for b in world.boxes
    ]


def min_obstacle_clearance(
    x: float,
    y: float,
    world: WorldDef,
    extra_cylinders: Sequence[CylinderDef] = (),
) -> float:
    best = float("inf")
    for b in world.boxes:
        dx = max(0.0, abs(x - b.x) - b.sx * 0.5)
        dy = max(0.0, abs(y - b.y) - b.sy * 0.5)
        d = math.hypot(dx, dy)
        if d < best:
            best = d
    for c in world.cylinders:
        d = math.hypot(x - c.x, y - c.y) - c.radius
        if d < best:
            best = d
    for c in extra_cylinders:
        d = math.hypot(x - c.x, y - c.y) - c.radius
        if d < best:
            best = d
    return best


def is_blocked(
    x: float,
    y: float,
    world: WorldDef,
    inflation: float,
    extra_cylinders: Sequence[CylinderDef] = (),
) -> bool:
    return min_obstacle_clearance(x, y, world, extra_cylinders) <= inflation


def astar_plan(
    start: Tuple[float, float],
    finish: Tuple[float, float],
    world: WorldDef,
    extra_cylinders: Sequence[CylinderDef] = (),
    res: float = 0.14,
    inflation: float = 0.28,
) -> Optional[List[Tuple[float, float]]]:
    half = world.extent * 0.5
    size = int(math.ceil(world.extent / res))
    soft_margin = inflation + 0.35

    def to_grid(wx: float, wy: float) -> Tuple[int, int]:
        gx = max(0, min(size - 1, int((wx + half) / res)))
        gy = max(0, min(size - 1, int((wy + half) / res)))
        return gx, gy

    def to_world(gx: int, gy: int) -> Tuple[float, float]:
        return -half + (gx + 0.5) * res, -half + (gy + 0.5) * res

    sx, sy = to_grid(*start)
    fx, fy = to_grid(*finish)

    blocked = [False] * (size * size)
    penalty = [0.0] * (size * size)
    for gy in range(size):
        wy = -half + (gy + 0.5) * res
        row_off = gy * size
        for gx in range(size):
            wx = -half + (gx + 0.5) * res
            clr = min_obstacle_clearance(wx, wy, world, extra_cylinders)
            idx = row_off + gx
            if clr <= inflation:
                blocked[idx] = True
            elif clr < soft_margin:
                t = (soft_margin - clr) / (soft_margin - inflation)
                penalty[idx] = 2.6 * t * t

    blocked[sy * size + sx] = False
    if blocked[fy * size + fx]:
        return None

    open_heap: List[Tuple[float, Tuple[int, int]]] = [(0.0, (sx, sy))]
    came_from: Dict[Tuple[int, int], Tuple[int, int]] = {}
    g_score: Dict[Tuple[int, int], float] = {(sx, sy): 0.0}
    moves = (
        (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (-1, -1, 1.414),
    )

    while open_heap:
        _, current = heapq.heappop(open_heap)
        if current == (fx, fy):
            path: List[Tuple[float, float]] = []
            while current in came_from:
                path.append(to_world(*current))
                current = came_from[current]
            path.reverse()
            path.append(finish)
            return path

        cx, cy = current
        cur_g = g_score[current]
        for dx, dy, cost in moves:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < size and 0 <= ny < size):
                continue
            n_idx = ny * size + nx
            if blocked[n_idx]:
                continue
            if dx != 0 and dy != 0:
                if blocked[cy * size + nx] or blocked[ny * size + cx]:
                    continue
            tentative = cur_g + cost + penalty[n_idx]
            if tentative < g_score.get((nx, ny), float("inf")):
                came_from[(nx, ny)] = current
                g_score[(nx, ny)] = tentative
                h = math.hypot(fx - nx, fy - ny)
                heapq.heappush(open_heap, (tentative + h, (nx, ny)))
    return None


def _ray_hit(
    ox: float,
    oy: float,
    dx: float,
    dy: float,
    box_bounds: Sequence[Tuple[float, float, float, float]],
    cylinders: Sequence[Tuple[float, float, float]],
) -> float:
    best = LIDAR_MAX
    inv_dx = 1.0 / dx if abs(dx) > 1e-8 else None
    inv_dy = 1.0 / dy if abs(dy) > 1e-8 else None

    for minx, maxx, miny, maxy in box_bounds:
        tmin = 0.0
        tmax = best
        if inv_dx is None:
            if ox < minx or ox > maxx:
                continue
        else:
            t1 = (minx - ox) * inv_dx
            t2 = (maxx - ox) * inv_dx
            if t1 > t2:
                t1, t2 = t2, t1
            if t1 > tmin:
                tmin = t1
            if t2 < tmax:
                tmax = t2
            if tmin > tmax:
                continue

        if inv_dy is None:
            if oy < miny or oy > maxy:
                continue
        else:
            t1 = (miny - oy) * inv_dy
            t2 = (maxy - oy) * inv_dy
            if t1 > t2:
                t1, t2 = t2, t1
            if t1 > tmin:
                tmin = t1
            if t2 < tmax:
                tmax = t2
            if tmin > tmax:
                continue

        if 0.0 < tmin < best:
            best = tmin

    for cx, cy, r in cylinders:
        fx = ox - cx
        fy = oy - cy
        b = fx * dx + fy * dy
        if b > 0.0:
            continue
        c = fx * fx + fy * fy - r * r
        if c <= 0.0 or c > best * best:
            continue
        disc = b * b - c
        if disc >= 0.0:
            t = -b - math.sqrt(disc)
            if 0.0 < t < best:
                best = t

    return best if LIDAR_MIN <= best <= LIDAR_MAX else float("inf")


def lidar_scan(
    x: float,
    y: float,
    yaw: float,
    box_bounds: Sequence[Tuple[float, float, float, float]],
    world_cylinders: Sequence[CylinderDef],
    extra_cylinders: Sequence[CylinderDef] = (),
    samples: int = LIDAR_SAMPLES,
):
    t0 = time.perf_counter()
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    stride = max(1, LIDAR_SAMPLES // samples)

    cyl_tuples = [(c.x, c.y, c.radius) for c in world_cylinders]
    if extra_cylinders:
        cyl_tuples.extend((c.x, c.y, c.radius) for c in extra_cylinders)

    hits: List[Tuple[float, float]] = []
    rays: List[Tuple[float, float, bool]] = []
    sectors: Dict[str, float] = {name: float("inf") for name in SECTOR_NAMES}

    for i in range(0, LIDAR_SAMPLES, stride):
        lc = LOCAL_COS[i]
        ls = LOCAL_SIN[i]
        dx = lc * cos_y - ls * sin_y
        dy = lc * sin_y + ls * cos_y
        r = _ray_hit(x, y, dx, dy, box_bounds, cyl_tuples)
        sec_name = SECTOR_NAMES[LOCAL_SECTOR[i]]
        if r < sectors[sec_name]:
            sectors[sec_name] = r
        if r < float("inf"):
            hx = x + dx * r
            hy = y + dy * r
            hits.append((hx, hy))
            rays.append((hx, hy, True))
        else:
            rays.append((x + dx * LIDAR_MAX, y + dy * LIDAR_MAX, False))

    scan_ms = (time.perf_counter() - t0) * 1000.0
    return hits, rays, sectors, scan_ms


class OccupancyGrid:
    """2D occupancy grid (-1 unknown, 0 free, 1 occupied) with BFS frontier clustering & PGM export."""

    def __init__(self, extent: float, cell_size: float = 0.10):
        self.extent = extent
        self.half = extent * 0.5
        self.cell_size = cell_size
        self.size = int(math.ceil(extent / cell_size))
        self.cells: List[int] = [-1] * (self.size * self.size)
        self.frontiers: List[Tuple[float, float, int, float]] = []

    def reset(self, extent: Optional[float] = None) -> None:
        if extent is not None:
            self.extent = extent
            self.half = extent * 0.5
            self.size = int(math.ceil(extent / self.cell_size))
        self.cells = [-1] * (self.size * self.size)
        self.frontiers = []

    def to_cell(self, wx: float, wy: float) -> Tuple[int, int]:
        gx = max(0, min(self.size - 1, int((wx + self.half) / self.cell_size)))
        gy = max(0, min(self.size - 1, int((wy + self.half) / self.cell_size)))
        return gx, gy

    def to_world(self, gx: int, gy: int) -> Tuple[float, float]:
        return -self.half + (gx + 0.5) * self.cell_size, -self.half + (gy + 0.5) * self.cell_size

    def integrate_scan(self, ox: float, oy: float, rays: Sequence[Tuple[float, float, bool]]) -> None:
        sx, sy = self.to_cell(ox, oy)
        size = self.size
        cells = self.cells
        for ex, ey, is_hit in rays:
            gx, gy = self.to_cell(ex, ey)
            dx = abs(gx - sx)
            dy = abs(gy - sy)
            step_x = 1 if sx < gx else -1
            step_y = 1 if sy < gy else -1
            err = dx - dy
            cx, cy = sx, sy
            while True:
                if cx == gx and cy == gy:
                    if is_hit:
                        cells[cy * size + cx] = 1
                    elif cells[cy * size + cx] == -1:
                        cells[cy * size + cx] = 0
                    break
                idx = cy * size + cx
                if cells[idx] != 1:
                    cells[idx] = 0
                e2 = 2 * err
                if e2 > -dy:
                    err -= dy
                    cx += step_x
                if e2 < dx:
                    err += dx
                    cy += step_y

    def explored_ratio(self) -> float:
        known = sum(1 for v in self.cells if v != -1)
        return known / max(1, len(self.cells))

    def detect_frontiers(self, robot_x: float, robot_y: float) -> List[Tuple[float, float, int, float]]:
        size = self.size
        cells = self.cells
        is_frontier = [False] * (size * size)
        for y in range(1, size - 1):
            row = y * size
            for x in range(1, size - 1):
                idx = row + x
                if cells[idx] != 0:
                    continue
                has_unknown = False
                near_wall = False
                for dy in (-1, 0, 1):
                    nrow = (y + dy) * size
                    for dx in (-1, 0, 1):
                        if dx == 0 and dy == 0:
                            continue
                        val = cells[nrow + x + dx]
                        if val == -1:
                            has_unknown = True
                        elif val == 1:
                            near_wall = True
                if has_unknown and not near_wall:
                    is_frontier[idx] = True

        visited = [False] * (size * size)
        clusters: List[Tuple[float, float, float, int]] = []
        for y in range(1, size - 1):
            for x in range(1, size - 1):
                start = y * size + x
                if not is_frontier[start] or visited[start]:
                    continue
                queue = deque([(x, y)])
                visited[start] = True
                sum_x = 0.0
                sum_y = 0.0
                count = 0
                while queue:
                    cx, cy = queue.popleft()
                    wx, wy = self.to_world(cx, cy)
                    sum_x += wx
                    sum_y += wy
                    count += 1
                    for dy in (-1, 0, 1):
                        ny = cy + dy
                        if ny <= 0 or ny >= size - 1:
                            continue
                        for dx in (-1, 0, 1):
                            nx = cx + dx
                            if nx <= 0 or nx >= size - 1:
                                continue
                            nidx = ny * size + nx
                            if is_frontier[nidx] and not visited[nidx]:
                                visited[nidx] = True
                                queue.append((nx, ny))
                if count >= 4:
                    fx = sum_x / count
                    fy = sum_y / count
                    dist = math.hypot(fx - robot_x, fy - robot_y)
                    score = (math.sqrt(count) * 1.4) / max(0.6, dist)
                    clusters.append((score, fx, fy, count))

        clusters.sort(reverse=True)
        self.frontiers = [(fx, fy, count, score) for score, fx, fy, count in clusters]
        return self.frontiers

    def export_pgm_yaml(self, pgm_path: str, yaml_path: str) -> None:
        """Export ROS 2 nav2_map_server compatible PGM image + YAML metadata (pure stdlib)."""
        size = self.size
        header = f"P5\n{size} {size}\n255\n".encode("ascii")
        pixels = bytearray()
        for gy in range(size - 1, -1, -1):
            row_off = gy * size
            for gx in range(size):
                val = self.cells[row_off + gx]
                if val == 1:
                    pixels.append(0)    # occupied = black
                elif val == 0:
                    pixels.append(254)  # free = white
                else:
                    pixels.append(205)  # unknown = gray
        with open(pgm_path, "wb") as f:
            f.write(header + bytes(pixels))
        yaml_text = (
            f"image: {pgm_path.split('/')[-1]}\n"
            f"resolution: {self.cell_size}\n"
            f"origin: [{-self.half:.3f}, {-self.half:.3f}, 0.0]\n"
            "negate: 0\n"
            "occupied_thresh: 0.65\n"
            "free_thresh: 0.25\n"
        )
        with open(yaml_path, "w", encoding="utf-8") as f:
            f.write(yaml_text)


def pick_best_frontier(
    robot_x: float,
    robot_y: float,
    frontiers: Sequence[Tuple[float, float, int, float]],
    world: WorldDef,
    extra_cylinders: Sequence[CylinderDef] = (),
    inflation: float = 0.28,
) -> Tuple[Optional[Tuple[float, float]], Optional[List[Tuple[float, float]]]]:
    for fx, fy, _, _ in frontiers[:10]:
        if math.hypot(fx - robot_x, fy - robot_y) < 0.35:
            continue
        path = astar_plan((robot_x, robot_y), (fx, fy), world, extra_cylinders, inflation=inflation)
        if path:
            return (fx, fy), path
    return None, None


def compute_nav_command(
    x: float,
    y: float,
    yaw: float,
    path: Sequence[Tuple[float, float]],
    max_speed: float,
    sectors: Dict[str, float],
    max_angular: float = 0.95,
) -> Tuple[float, float, bool]:
    if not path:
        return 0.0, 0.0, False

    closest_idx = min(
        range(len(path)),
        key=lambda i: (path[i][0] - x) ** 2 + (path[i][1] - y) ** 2,
    )
    target = path[-1]
    for wx, wy in path[closest_idx:]:
        if math.hypot(wx - x, wy - y) >= 0.42:
            target = (wx, wy)
            break

    desired_yaw = math.atan2(target[1] - y, target[0] - x)
    err = normalize_angle(desired_yaw - yaw)

    stop_dist = 0.28
    slow_dist = 0.58
    front = sectors["front"]
    fl = sectors["front_left"]
    fr = sectors["front_right"]
    left = sectors["left"]
    right = sectors["right"]

    avoid_bias = 0.0
    if fr < 0.55 and fr < fl:
        avoid_bias += (0.55 - fr) * 1.35
    if fl < 0.55 and fl < fr:
        avoid_bias -= (0.55 - fl) * 1.35

    wz = max(-max_angular, min(max_angular, err * 2.0 + avoid_bias))
    if front < stop_dist:
        turn_dir = 1.0 if (fl + left) >= (fr + right) else -1.0
        return 0.0, turn_dir * 0.75, True

    vx = 0.0 if abs(err) > 0.90 else max_speed * max(0.38, 1.0 - abs(err) / 1.05)
    if front < slow_dist:
        vx *= max(0.25, (front - stop_dist) / (slow_dist - stop_dist))
    return vx, wz, False


def compute_follow_command(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    target_x: float,
    target_y: float,
    desired_distance: float,
    max_speed: float,
    sectors: Dict[str, float],
    max_angular: float = 1.55,
    target_vx: float = 0.0,
    target_vy: float = 0.0,
) -> Tuple[float, float, float, str]:
    """Smooth predictive person-following controller returning (vx, wz, distance, status)."""
    dx = target_x - robot_x
    dy = target_y - robot_y
    distance = math.hypot(dx, dy)
    target_speed = math.hypot(target_vx, target_vy)

    # Predictive look-ahead: aim slightly ahead of where a moving person is heading
    # so ATLAS cuts corners smoothly instead of chasing old positions.
    aim_x, aim_y = target_x, target_y
    if target_speed > 0.04 and distance > desired_distance * 0.9:
        lead_t = min(0.42, max(0.16, (distance - desired_distance) * 0.25 + 0.16))
        aim_x = target_x + target_vx * lead_t
        aim_y = target_y + target_vy * lead_t
    desired_yaw = math.atan2(aim_y - robot_y, aim_x - robot_x)
    err = normalize_angle(desired_yaw - robot_yaw)

    hold_band = 0.12
    hard_stop = max(0.62, desired_distance * 0.78)
    raw_wz = err * 2.8

    front = sectors["front"]
    fl = sectors["front_left"]
    fr = sectors["front_right"]
    left = sectors["left"]
    right = sectors["right"]

    # Exclude the tracked person's own body (radius 0.22m) from obstacle checks
    person_margin = 0.38
    obs_fl = fl if fl < distance - person_margin else 9.0
    obs_fr = fr if fr < distance - person_margin else 9.0
    obs_front = front if front < max(0.28, distance - person_margin) else 9.0

    # Symmetric obstacle repulsion so narrow gaps stay centered
    avoid_bias = 0.0
    if obs_fr < 0.56:
        avoid_bias += 0.65 * (1.0 - obs_fr / 0.56)
    if obs_fl < 0.56:
        avoid_bias -= 0.65 * (1.0 - obs_fl / 0.56)
    if left < 0.32:
        avoid_bias -= 0.30 * (1.0 - left / 0.32)
    if right < 0.32:
        avoid_bias += 0.30 * (1.0 - right / 0.32)

    wz = 0.0 if (abs(err) < 0.04 and abs(avoid_bias) < 0.05) else max(-max_angular, min(max_angular, raw_wz + avoid_bias))

    if distance < hard_stop:
        direct_yaw = math.atan2(dy, dx)
        direct_err = normalize_angle(direct_yaw - robot_yaw)
        wz_hold = 0.0 if abs(direct_err) < 0.04 else max(-max_angular, min(max_angular, direct_err * 2.8))
        rear = sectors.get("rear", 9.0)
        if rear < 0.28:
            return 0.0, wz_hold, distance, "holding"
        back_speed = -min(max_speed * 0.75, max(0.16, (hard_stop - distance) * 1.4))
        return back_speed, wz_hold, distance, "backing"

    # Inside the comfort band: match the person's forward velocity component instead
    # of jerky stop-go pulsing!
    if distance <= desired_distance + hold_band:
        if obs_front < 0.34:
            return 0.0, wz, distance, "holding"
        heading_proj = target_vx * math.cos(robot_yaw) + target_vy * math.sin(robot_yaw)
        if target_speed > 0.04 and heading_proj > 0.02 and abs(err) < 0.95:
            # Blend velocity matching smoothly so distance stays near desired_distance
            gap_err = distance - desired_distance
            cruise = heading_proj * max(0.45, 1.0 - abs(err) / 1.2) + gap_err * 0.55
            vx = max(0.0, min(max_speed * 0.9, cruise))
            return vx, wz, distance, "tracking"
        return 0.0, wz, distance, "holding"

    if obs_front < 0.34:
        turn_dir = 1.0 if (fl * 0.65 + left * 0.35) >= (fr * 0.65 + right * 0.35) else -1.0
        return 0.0, turn_dir * 0.95, distance, "avoiding"

    if abs(err) > 1.20:
        return 0.0, wz, distance, "following"

    # Feedforward + proportional closing speed for tight, smooth gap control
    heading_proj = max(0.0, target_vx * math.cos(robot_yaw) + target_vy * math.sin(robot_yaw))
    gap_err = distance - desired_distance
    dist_speed = min(max_speed, max(max_speed * 0.35, heading_proj * 0.85 + gap_err * 0.82))
    heading_scale = max(0.48, 1.0 - abs(err) / 1.45)
    vx = dist_speed * heading_scale
    if obs_front < 0.60:
        vx *= max(0.32, (obs_front - 0.34) / 0.26)
    return vx, wz, distance, "following"


def compute_search_step_command(
    robot_x: float,
    robot_y: float,
    robot_yaw: float,
    goal_x: float,
    goal_y: float,
    sectors: Dict[str, float],
    wander_angle: float,
    max_speed: float,
    max_angular: float = 1.25,
) -> Tuple[float, float, bool]:
    """Collision-free exploratory/random-step controller used when A* has no path yet."""
    front = sectors["front"]
    fl = sectors["front_left"]
    fr = sectors["front_right"]
    left = sectors["left"]
    right = sectors["right"]
    rear = sectors.get("rear", 9.0)

    # Blend the current random wander heading gently toward the goal direction
    goal_yaw = math.atan2(goal_y - robot_y, goal_x - robot_x)
    goal_delta = normalize_angle(goal_yaw - wander_angle)
    desired_yaw = normalize_angle(wander_angle + goal_delta * 0.25)
    err = normalize_angle(desired_yaw - robot_yaw)

    avoid_bias = 0.0
    if fr < 0.62:
        avoid_bias += 0.95 * (1.0 - fr / 0.62)
    if fl < 0.62:
        avoid_bias -= 0.95 * (1.0 - fl / 0.62)
    if right < 0.36:
        avoid_bias += 0.45 * (1.0 - right / 0.36)
    if left < 0.36:
        avoid_bias -= 0.45 * (1.0 - left / 0.36)

    # Tight box-in escape: reverse gently if clear behind
    if front < 0.26 and fl < 0.34 and fr < 0.34:
        turn_dir = 1.0 if (fl + left) >= (fr + right) else -1.0
        vx = -min(0.14, max_speed * 0.4) if rear > 0.38 else 0.0
        return vx, turn_dir * 1.0, True

    if front < 0.38:
        turn_dir = 1.0 if (fl * 0.65 + left * 0.35) >= (fr * 0.65 + right * 0.35) else -1.0
        return 0.0, turn_dir * 0.95, True

    wz = max(-max_angular, min(max_angular, err * 1.7 + avoid_bias))
    if abs(err) > 1.05:
        return 0.0, wz, False

    vx = max_speed * 0.85 * max(0.35, 1.0 - abs(err) / 1.25)
    if front < 0.68:
        vx *= max(0.28, (front - 0.38) / 0.30)
    return vx, wz, False


@dataclass
class WheelPidState:
    integral: float = 0.0
    prev_error: float = 0.0
    target_rpm: float = 0.0
    actual_rpm: float = 0.0
    pwm: int = 0
    ticks: int = 0
    tick_accum: float = 0.0


@dataclass
class Esp32PidSim:
    kp: float = 1.8
    ki: float = 2.6
    kd: float = 0.06
    gear_ratio: float = 30.0
    encoder_ppr: int = 11
    watchdog_ms: float = 500.0
    max_rpm: float = 150.0
    watchdog_tripped: bool = False
    left: WheelPidState = field(default_factory=WheelPidState)
    right: WheelPidState = field(default_factory=WheelPidState)
    history: List[Tuple[float, float, float, float]] = field(default_factory=list)

    def reset(self) -> None:
        self.watchdog_tripped = False
        self.left = WheelPidState()
        self.right = WheelPidState()
        self.history.clear()

    def _step_wheel(self, w: WheelPidState, target_rpm: float, dt: float) -> None:
        w.target_rpm = target_rpm
        err = target_rpm - w.actual_rpm
        w.integral = max(-80.0, min(80.0, w.integral + err * dt))
        deriv = (err - w.prev_error) / max(dt, 1e-4)
        w.prev_error = err

        cmd = self.kp * err + self.ki * w.integral + self.kd * deriv + target_rpm * 1.15
        w.pwm = int(max(-255, min(255, round(cmd))))

        driven_rpm = (w.pwm / 255.0) * self.max_rpm
        w.actual_rpm += (driven_rpm - w.actual_rpm) * min(1.0, dt * 11.0)
        if abs(target_rpm) < 0.5 and abs(w.actual_rpm) < 0.8:
            w.actual_rpm = 0.0

        ticks_per_rev = self.encoder_ppr * self.gear_ratio * 4.0
        w.tick_accum += (w.actual_rpm / 60.0) * ticks_per_rev * dt
        delta_ticks = int(w.tick_accum)
        w.tick_accum -= delta_ticks
        w.ticks += delta_ticks

    def step(self, dt: float, target_left_rad: float, target_right_rad: float, since_cmd_ms: float) -> Tuple[float, float]:
        self.watchdog_tripped = since_cmd_ms > self.watchdog_ms
        if self.watchdog_tripped:
            target_l_rpm = 0.0
            target_r_rpm = 0.0
        else:
            rad_to_rpm = 60.0 / (2.0 * math.pi)
            target_l_rpm = max(-self.max_rpm, min(self.max_rpm, target_left_rad * rad_to_rpm))
            target_r_rpm = max(-self.max_rpm, min(self.max_rpm, target_right_rad * rad_to_rpm))

        self._step_wheel(self.left, target_l_rpm, dt)
        self._step_wheel(self.right, target_r_rpm, dt)
        self.history.append((self.left.target_rpm, self.left.actual_rpm, self.right.target_rpm, self.right.actual_rpm))
        if len(self.history) > 120:
            self.history.pop(0)

        rpm_to_rad = (2.0 * math.pi) / 60.0
        return self.left.actual_rpm * rpm_to_rad, self.right.actual_rpm * rpm_to_rad


def _resolve_circle_box(x: float, y: float, r: float, bx: float, by: float, hw: float, hh: float):
    cx = max(bx - hw, min(bx + hw, x))
    cy = max(by - hh, min(by + hh, y))
    dx = x - cx
    dy = y - cy
    dist_sq = dx * dx + dy * dy
    if dist_sq >= r * r:
        return x, y, False
    if dist_sq > 1e-10:
        d = math.sqrt(dist_sq)
        push = r - d
        return x + (dx / d) * push, y + (dy / d) * push, True
    return x + r, y, True


def _resolve_circle_cyl(x: float, y: float, r: float, cx: float, cy: float, cr: float):
    dx = x - cx
    dy = y - cy
    min_d = r + cr
    dist_sq = dx * dx + dy * dy
    if dist_sq >= min_d * min_d:
        return x, y, False
    if dist_sq > 1e-10:
        d = math.sqrt(dist_sq)
        push = min_d - d
        return x + (dx / d) * push, y + (dy / d) * push, True
    return x + min_d, y, True


@dataclass
class AtlasRobotState:
    sim_time: float = 0.0
    x: float = -2.0
    y: float = -2.0
    yaw: float = 0.78
    vx: float = 0.0
    wz: float = 0.0
    cmd_vx: float = 0.0
    cmd_wz: float = 0.0
    last_cmd_time: float = 0.0
    total_distance: float = 0.0
    colliding: bool = False
    imu_gyro_z: float = 0.0
    imu_accel_x: float = 0.0
    prev_vx: float = 0.0
    last_scan_time: float = -1.0
    last_odom_time: float = -1.0
    last_imu_time: float = -1.0
    scan_count: int = 0
    odom_count: int = 0
    imu_count: int = 0
    last_scan_ms: float = 0.0
    hits: List[Tuple[float, float]] = field(default_factory=list)
    rays: List[Tuple[float, float, bool]] = field(default_factory=list)
    sectors: Dict[str, float] = field(default_factory=lambda: {n: float("inf") for n in SECTOR_NAMES})
    esp32: Esp32PidSim = field(default_factory=Esp32PidSim)

    @classmethod
    def for_world(cls, world: WorldDef) -> "AtlasRobotState":
        return cls(
            x=world.start[0],
            y=world.start[1],
            yaw=world.spawn_yaw,
        )

    def reset(self, world: WorldDef) -> None:
        self.sim_time = 0.0
        self.x, self.y = world.start
        self.yaw = world.spawn_yaw
        self.vx = 0.0
        self.wz = 0.0
        self.cmd_vx = 0.0
        self.cmd_wz = 0.0
        self.last_cmd_time = 0.0
        self.total_distance = 0.0
        self.colliding = False
        self.imu_gyro_z = 0.0
        self.imu_accel_x = 0.0
        self.prev_vx = 0.0
        self.last_scan_time = -1.0
        self.last_odom_time = -1.0
        self.last_imu_time = -1.0
        self.scan_count = 0
        self.odom_count = 0
        self.imu_count = 0
        self.last_scan_ms = 0.0
        self.hits.clear()
        self.rays.clear()
        self.sectors = {n: float("inf") for n in SECTOR_NAMES}
        self.esp32.reset()


def step_robot(
    state: AtlasRobotState,
    dt: float,
    world: WorldDef,
    box_bounds: Sequence[Tuple[float, float, float, float]],
    extra_cylinders: Sequence[CylinderDef] = (),
    scan_rate_hz: float = 20.0,
    watchdog_test: bool = False,
) -> bool:
    clamped_dt = min(max(dt, 0.0), 0.05)
    state.sim_time += clamped_dt

    target_l = (state.cmd_vx - state.cmd_wz * WHEEL_SEPARATION * 0.5) / WHEEL_RADIUS
    target_r = (state.cmd_vx + state.cmd_wz * WHEEL_SEPARATION * 0.5) / WHEEL_RADIUS
    since_cmd_ms = (
        state.esp32.watchdog_ms + 200.0
        if watchdog_test
        else (state.sim_time - state.last_cmd_time) * 1000.0
    )
    actual_l, actual_r = state.esp32.step(clamped_dt, target_l, target_r, since_cmd_ms)

    v_left = actual_l * WHEEL_RADIUS
    v_right = actual_r * WHEEL_RADIUS
    state.prev_vx = state.vx
    state.vx = (v_right + v_left) * 0.5
    state.wz = (v_right - v_left) / WHEEL_SEPARATION

    mid_yaw = state.yaw + state.wz * clamped_dt * 0.5
    nx = state.x + state.vx * math.cos(mid_yaw) * clamped_dt
    ny = state.y + state.vx * math.sin(mid_yaw) * clamped_dt
    nyaw = normalize_angle(state.yaw + state.wz * clamped_dt)

    collided = False
    for b in world.boxes:
        nx, ny, hit = _resolve_circle_box(nx, ny, BODY_RADIUS, b.x, b.y, b.sx * 0.5, b.sy * 0.5)
        if hit:
            collided = True
    for c in world.cylinders:
        nx, ny, hit = _resolve_circle_cyl(nx, ny, BODY_RADIUS, c.x, c.y, c.radius)
        if hit:
            collided = True
    for c in extra_cylinders:
        nx, ny, hit = _resolve_circle_cyl(nx, ny, BODY_RADIUS, c.x, c.y, c.radius)
        if hit:
            collided = True

    state.total_distance += math.hypot(nx - state.x, ny - state.y)
    state.x, state.y, state.yaw = nx, ny, nyaw
    state.colliding = collided

    if state.sim_time - state.last_imu_time >= 1.0 / IMU_HZ:
        state.last_imu_time = state.sim_time
        state.imu_gyro_z = state.wz
        state.imu_accel_x = (state.vx - state.prev_vx) / max(clamped_dt, 1e-4)
        state.imu_count += 1

    if state.sim_time - state.last_odom_time >= 1.0 / ODOM_HZ:
        state.last_odom_time = state.sim_time
        state.odom_count += 1

    effective_rate = max(5.0, min(40.0, scan_rate_hz))
    if state.last_scan_time < 0.0 or (state.sim_time - state.last_scan_time >= 1.0 / effective_rate):
        hits, rays, sectors, scan_ms = lidar_scan(
            state.x, state.y, state.yaw, box_bounds, world.cylinders, extra_cylinders
        )
        state.hits = hits
        state.rays = rays
        state.sectors = sectors
        state.last_scan_ms = scan_ms
        state.last_scan_time = state.sim_time
        state.scan_count += 1
        return True
    return False
