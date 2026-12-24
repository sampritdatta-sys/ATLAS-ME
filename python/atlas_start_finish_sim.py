#!/usr/bin/env python3
"""
ATLAS Standalone Python Simulation (Start -> Finish & Full-Field Explore)
No ROS 2 or Gazebo required — run directly on your laptop or Raspberry Pi 5!

Features:
- All 4 ATLAS worlds (atlas_world, warehouse, hospital, campus)
- Fast 360-degree 2D lidar with precomputed trig tables & cached AABB bounds
- 6-sector clearance evaluation (front, front_left, left, rear, right, front_right)
- Configurable scan rate (--scan-rate 10 / 20 / 30 Hz) + live scan latency readout
- Clearance-weighted A* global path planner (prefers wide corridor centers)
- Full-field occupancy mapping + BFS frontier exploration (--explore)
- Pure-pursuit lookahead with 6-sector reactive obstacle avoidance
- Live matplotlib visualization (falls back cleanly to terminal mode if missing)

Usage:
    python3 atlas_start_finish_sim.py --world warehouse
    python3 atlas_start_finish_sim.py --world hospital --scan-rate 20 --headless
    python3 atlas_start_finish_sim.py --world atlas_world --explore --headless
"""
import argparse
from collections import deque
import heapq
import math
import time

WHEEL_RADIUS = 0.0325
WHEEL_SEPARATION = 0.22
BODY_RADIUS = 0.15
LIDAR_SAMPLES = 360
LIDAR_MIN = 0.15
LIDAR_MAX = 12.0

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

WORLDS = {
    "atlas_world": {
        "extent": 7.0,
        "start": (-2.0, -2.0),
        "finish": (2.0, 1.9),
        "boxes": [
            (0.0, 3.0, 6.1, 0.1), (0.0, -3.0, 6.1, 0.1),
            (3.0, 0.0, 0.1, 6.1), (-3.0, 0.0, 0.1, 6.1),
            (1.2, 0.8, 0.5, 0.5),
        ],
        "cylinders": [(-1.0, -1.0, 0.25)],
    },
    "warehouse": {
        "extent": 11.2,
        "start": (-4.0, -3.0),
        "finish": (4.1, 3.1),
        "boxes": [
            (0.0, 4.0, 10.1, 0.14), (0.0, -4.0, 10.1, 0.14),
            (5.0, 0.0, 0.14, 8.1), (-5.0, 0.0, 0.14, 8.1),
            (-2.0, 2.0, 2.8, 0.65), (2.0, 2.0, 2.8, 0.65),
            (-2.0, -2.0, 2.8, 0.65), (2.0, -2.0, 2.8, 0.65),
            (3.4, 0.2, 0.65, 0.65), (-3.6, -0.3, 0.55, 0.55),
        ],
        "cylinders": [(-0.2, 3.1, 0.26), (0.5, -3.1, 0.26), (-4.2, 3.2, 0.25)],
    },
    "hospital": {
        "extent": 12.2,
        "start": (-4.5, 0.0),
        "finish": (4.6, 0.0),
        "boxes": [
            (0.0, 3.5, 11.1, 0.14), (0.0, -3.5, 11.1, 0.14),
            (5.5, 0.0, 0.14, 7.1), (-5.5, 0.0, 0.14, 7.1),
            (-3.5, 1.25, 2.8, 0.12), (0.4, 1.25, 2.4, 0.12), (4.0, 1.25, 2.0, 0.12),
            (-3.5, -1.25, 2.8, 0.12), (0.4, -1.25, 2.4, 0.12), (4.0, -1.25, 2.0, 0.12),
            (-1.4, 2.35, 0.12, 2.2), (2.2, 2.35, 0.12, 2.2),
            (-1.4, -2.35, 0.12, 2.2), (2.2, -2.35, 0.12, 2.2),
            (1.8, 0.55, 0.55, 0.42),
        ],
        "cylinders": [(-2.6, 0.5, 0.18), (4.4, 2.4, 0.22)],
    },
    "campus": {
        "extent": 13.2,
        "start": (-4.5, 0.0),
        "finish": (4.5, 0.0),
        "boxes": [
            (0.0, 5.0, 12.1, 0.16), (0.0, -5.0, 12.1, 0.16),
            (6.0, 0.0, 0.16, 10.1), (-6.0, 0.0, 0.16, 10.1),
            (-2.5, 2.2, 1.6, 0.5), (2.5, 2.2, 1.6, 0.5),
            (-2.5, -2.2, 1.6, 0.5), (2.5, -2.2, 1.6, 0.5),
            (4.3, 3.4, 1.6, 1.4),
        ],
        "cylinders": [(0.0, 0.0, 0.9), (-4.2, 3.5, 0.28), (-4.2, -3.5, 0.28), (4.2, -3.5, 0.28)],
    },
}


def build_box_bounds(world: dict):
    return [
        (bx - sx * 0.5, bx + sx * 0.5, by - sy * 0.5, by + sy * 0.5)
        for bx, by, sx, sy in world["boxes"]
    ]


def min_obstacle_clearance(x: float, y: float, world: dict) -> float:
    best = float("inf")
    for bx, by, sx, sy in world["boxes"]:
        dx = max(0.0, abs(x - bx) - sx * 0.5)
        dy = max(0.0, abs(y - by) - sy * 0.5)
        d = math.hypot(dx, dy)
        if d < best:
            best = d
    for cx, cy, r in world["cylinders"]:
        d = math.hypot(x - cx, y - cy) - r
        if d < best:
            best = d
    return best


def is_blocked(x: float, y: float, world: dict, inflation: float) -> bool:
    return min_obstacle_clearance(x, y, world) <= inflation


def astar_plan(start, finish, world, res=0.14, inflation=0.28):
    half = world["extent"] * 0.5
    size = int(math.ceil(world["extent"] / res))
    soft_margin = inflation + 0.35

    def to_grid(wx, wy):
        gx = max(0, min(size - 1, int((wx + half) / res)))
        gy = max(0, min(size - 1, int((wy + half) / res)))
        return gx, gy

    def to_world(gx, gy):
        return -half + (gx + 0.5) * res, -half + (gy + 0.5) * res

    sx, sy = to_grid(*start)
    fx, fy = to_grid(*finish)

    # Precompute blocked cells and quadratic clearance penalty so A* favors corridor centers
    blocked = [False] * (size * size)
    penalty = [0.0] * (size * size)
    for gy in range(size):
        wy = -half + (gy + 0.5) * res
        row_off = gy * size
        for gx in range(size):
            wx = -half + (gx + 0.5) * res
            clr = min_obstacle_clearance(wx, wy, world)
            idx = row_off + gx
            if clr <= inflation:
                blocked[idx] = True
            elif clr < soft_margin:
                t = (soft_margin - clr) / (soft_margin - inflation)
                penalty[idx] = 2.6 * t * t

    blocked[sy * size + sx] = False
    if blocked[fy * size + fx]:
        return None

    open_heap = [(0.0, (sx, sy))]
    came_from = {}
    g_score = {(sx, sy): 0.0}
    moves = [
        (1, 0, 1.0), (-1, 0, 1.0), (0, 1, 1.0), (0, -1, 1.0),
        (1, 1, 1.414), (-1, 1, 1.414), (1, -1, 1.414), (-1, -1, 1.414),
    ]

    while open_heap:
        _, current = heapq.heappop(open_heap)
        if current == (fx, fy):
            path = []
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


def ray_hit(ox, oy, dx, dy, box_bounds, cylinders):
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


def lidar_scan(x, y, yaw, box_bounds, cylinders, samples=LIDAR_SAMPLES):
    t0 = time.perf_counter()
    cos_y = math.cos(yaw)
    sin_y = math.sin(yaw)
    stride = max(1, LIDAR_SAMPLES // samples)

    hits = []
    rays = []
    sectors = {name: float("inf") for name in SECTOR_NAMES}

    for i in range(0, LIDAR_SAMPLES, stride):
        lc = LOCAL_COS[i]
        ls = LOCAL_SIN[i]
        dx = lc * cos_y - ls * sin_y
        dy = lc * sin_y + ls * cos_y
        r = ray_hit(x, y, dx, dy, box_bounds, cylinders)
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
    """Fast 2D occupancy grid (-1 unknown, 0 free, 1 occupied) with BFS frontier clustering."""

    def __init__(self, extent: float, cell_size: float = 0.10):
        self.extent = extent
        self.half = extent * 0.5
        self.cell_size = cell_size
        self.size = int(math.ceil(extent / cell_size))
        self.cells = [-1] * (self.size * self.size)
        self.frontiers = []

    def to_cell(self, wx: float, wy: float):
        gx = max(0, min(self.size - 1, int((wx + self.half) / self.cell_size)))
        gy = max(0, min(self.size - 1, int((wy + self.half) / self.cell_size)))
        return gx, gy

    def to_world(self, gx: int, gy: int):
        return -self.half + (gx + 0.5) * self.cell_size, -self.half + (gy + 0.5) * self.cell_size

    def integrate_scan(self, ox: float, oy: float, rays):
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
                    else:
                        if cells[cy * size + cx] == -1:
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

    def detect_frontiers(self, robot_x: float, robot_y: float):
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
        clusters = []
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


def pick_best_frontier(robot_x: float, robot_y: float, frontiers, world, inflation=0.28):
    for fx, fy, _, _ in frontiers[:10]:
        if math.hypot(fx - robot_x, fy - robot_y) < 0.35:
            continue
        path = astar_plan((robot_x, robot_y), (fx, fy), world, inflation=inflation)
        if path:
            return (fx, fy), path
    return None, None


def compute_nav_command(x, y, yaw, path, max_speed, sectors):
    closest_idx = min(range(len(path)), key=lambda i: (path[i][0] - x) ** 2 + (path[i][1] - y) ** 2)
    target = path[-1]
    for wx, wy in path[closest_idx:]:
        if math.hypot(wx - x, wy - y) >= 0.42:
            target = (wx, wy)
            break

    desired_yaw = math.atan2(target[1] - y, target[0] - x)
    err = (desired_yaw - yaw + math.pi) % (2.0 * math.pi) - math.pi

    stop_dist = 0.28
    slow_dist = 0.58
    front = sectors["front"]
    front_left = sectors["front_left"]
    front_right = sectors["front_right"]
    left = sectors["left"]
    right = sectors["right"]

    # Reactive 6-sector obstacle avoidance bias
    avoid_bias = 0.0
    if front_right < 0.55 and front_right < front_left:
        avoid_bias += (0.55 - front_right) * 1.35
    if front_left < 0.55 and front_left < front_right:
        avoid_bias -= (0.55 - front_left) * 1.35

    wz = max(-0.95, min(0.95, err * 2.0 + avoid_bias))
    if front < stop_dist:
        turn_dir = 1.0 if (front_left + left) >= (front_right + right) else -1.0
        return 0.0, turn_dir * 0.75

    vx = 0.0 if abs(err) > 0.75 else max_speed * max(0.3, 1.0 - abs(err) / 0.85)
    if front < slow_dist:
        scale = max(0.2, (front - stop_dist) / (slow_dist - stop_dist))
        vx *= scale
    return vx, wz


def run_simulation(world_name: str, max_speed: float, scan_rate_hz: float, explore: bool, headless: bool):
    world = WORLDS[world_name]
    box_bounds = build_box_bounds(world)
    cylinders = world["cylinders"]
    grid = OccupancyGrid(world["extent"], cell_size=0.10)

    start = world["start"]
    finish = world["finish"]
    x, y = start
    yaw = math.atan2(finish[1] - start[1], finish[0] - start[0])

    # Initial 360-degree scan
    hits, rays, sectors, last_scan_ms = lidar_scan(x, y, yaw, box_bounds, cylinders)
    grid.integrate_scan(x, y, rays)
    grid.detect_frontiers(x, y)

    if explore:
        goal, path = pick_best_frontier(x, y, grid.frontiers, world)
        if not path:
            print(f"Field already mapped ({grid.explored_ratio() * 100:.1f}% explored)")
            return
    else:
        goal = finish
        path = astar_plan(start, finish, world)
        if not path:
            raise RuntimeError(f"No collision-free path found in {world_name}")

    dt = 0.05
    scan_interval = 1.0 / max(5.0, min(40.0, scan_rate_hz))
    last_scan_time = 0.0
    sim_time = 0.0
    distance = 0.0
    trail = [(x, y)]
    collided = False
    scan_count = 1
    avg_scan_ms = last_scan_ms

    plt = None
    ax = None
    if not headless:
        try:
            import matplotlib.pyplot as plt_mod
            import matplotlib.patches as patches
            plt = plt_mod
            plt.ion()
            fig, ax = plt.subplots(figsize=(7, 6))
            ax.set_aspect("equal")
            half = world["extent"] * 0.5
            ax.set_xlim(-half, half)
            ax.set_ylim(-half, half)
            mode_label = "Full-Field Explore" if explore else "Start -> Finish"
            ax.set_title(f"ATLAS {mode_label} ({world_name} @ {scan_rate_hz:.0f}Hz)")
            for bx, by, sx, sy in world["boxes"]:
                ax.add_patch(patches.Rectangle((bx - sx / 2, by - sy / 2), sx, sy, color="#475569"))
            for cx, cy, r in world["cylinders"]:
                ax.add_patch(patches.Circle((cx, cy), r, color="#0d9488"))
            path_line, = ax.plot([p[0] for p in path], [p[1] for p in path], "--", color="#eab308", linewidth=1.6, label="A* Path")
            ax.scatter([start[0]], [start[1]], s=110, color="#059669", label="Start", zorder=5)
            if not explore:
                ax.scatter([finish[0]], [finish[1]], s=130, color="#f59e0b", marker="s", label="Finish", zorder=5)
            frontier_dots, = ax.plot([], [], "o", color="#06b6d4", markersize=5, label="Frontiers")
            robot_dot, = ax.plot([x], [y], "o", color="#2563eb", markersize=10, label="ATLAS")
            trail_line, = ax.plot([], [], "-", color="#10b981", linewidth=1.6)
            lidar_dots, = ax.plot([], [], ".", color="#ef4444", markersize=2)
            ax.legend(loc="upper right", fontsize=8)
        except ImportError:
            print("matplotlib not installed — running in terminal mode.")

    mode_str = "EXPLORE" if explore else f"Start={start} -> Finish={finish}"
    print(f"Starting ATLAS ({world_name}, {scan_rate_hz:.0f}Hz): {mode_str} | init scan={last_scan_ms:.2f}ms")

    while sim_time < 180.0:
        if sim_time - last_scan_time >= scan_interval:
            hits, rays, sectors, last_scan_ms = lidar_scan(x, y, yaw, box_bounds, cylinders)
            grid.integrate_scan(x, y, rays)
            scan_count += 1
            avg_scan_ms += (last_scan_ms - avg_scan_ms) / scan_count
            last_scan_time = sim_time
            if explore or scan_count % 4 == 0:
                grid.detect_frontiers(x, y)

        dist_goal = math.hypot(goal[0] - x, goal[1] - y)
        if dist_goal <= 0.22:
            if explore:
                grid.detect_frontiers(x, y)
                next_goal, next_path = pick_best_frontier(x, y, grid.frontiers, world)
                if next_path:
                    goal, path = next_goal, next_path
                else:
                    print(
                        f"EXPLORE COMPLETE! time={sim_time:.1f}s | dist={distance:.2f}m "
                        f"| coverage={grid.explored_ratio()*100:.1f}% | avg_scan={avg_scan_ms:.2f}ms | collided={collided}"
                    )
                    break
            else:
                print(
                    f"FINISHED! time={sim_time:.1f}s | distance={distance:.2f}m "
                    f"| coverage={grid.explored_ratio()*100:.1f}% | avg_scan={avg_scan_ms:.2f}ms | collided={collided}"
                )
                break

        vx, wz = compute_nav_command(x, y, yaw, path, max_speed, sectors)

        mid_yaw = yaw + wz * dt * 0.5
        nx = x + vx * math.cos(mid_yaw) * dt
        ny = y + vx * math.sin(mid_yaw) * dt
        yaw = (yaw + wz * dt + math.pi) % (2.0 * math.pi) - math.pi

        if is_blocked(nx, ny, world, BODY_RADIUS):
            collided = True
        else:
            distance += math.hypot(nx - x, ny - y)
            x, y = nx, ny
            trail.append((x, y))

        sim_time += dt

        if plt is not None and int(sim_time / dt) % 2 == 0:
            robot_dot.set_data([x], [y])
            trail_line.set_data([p[0] for p in trail], [p[1] for p in trail])
            path_line.set_data([p[0] for p in path], [p[1] for p in path])
            lidar_dots.set_data([p[0] for p in hits], [p[1] for p in hits])
            frontier_dots.set_data([f[0] for f in grid.frontiers], [f[1] for f in grid.frontiers])
            ax.set_xlabel(
                f"t={sim_time:.1f}s | cov={grid.explored_ratio()*100:.0f}% "
                f"| scan={last_scan_ms:.2f}ms | F={sectors['front']:.2f}m"
            )
            plt.pause(0.001)
        elif headless and int(sim_time / dt) % 40 == 0:
            print(
                f"  t={sim_time:5.1f}s  pos=({x:5.2f}, {y:5.2f})  dist={distance:5.2f}m "
                f" cov={grid.explored_ratio()*100:4.1f}%  scan={last_scan_ms:4.2f}ms  frontiers={len(grid.frontiers)}"
            )

    if plt is not None:
        plt.ioff()
        plt.show()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ATLAS standalone Python Start -> Finish & Explore simulation")
    parser.add_argument("--world", choices=list(WORLDS.keys()), default="atlas_world")
    parser.add_argument("--speed", type=float, default=0.25)
    parser.add_argument("--scan-rate", type=float, default=20.0, help="Lidar scan rate in Hz (default: 20)")
    parser.add_argument("--explore", action="store_true", help="Autonomously explore entire field via frontiers")
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()
    run_simulation(args.world, args.speed, args.scan_rate, args.explore, args.headless)
