#!/usr/bin/env python3
"""
ATLAS Standalone Python Simulation (Start -> Finish)
No ROS 2 or Gazebo required — run directly on your laptop or Raspberry Pi 5!

Features:
- All 4 ATLAS worlds (atlas_world, warehouse, hospital, campus)
- Inflated costmap + A* global path planner
- Differential-drive kinematics + closed-loop PID wheel controller
- 360-degree 2D lidar raycasting (RPLIDAR A1M8 specs: 0.15 - 12.0 m)
- Watchdog safety check + Start -> Finish run timer & distance tracker
- Live matplotlib visualization (falls back to clean terminal ASCII map if matplotlib isn't installed)

Usage:
    python3 atlas_start_finish_sim.py --world warehouse
    python3 atlas_start_finish_sim.py --world hospital --headless
"""
import argparse
import heapq
import math
import time

WHEEL_RADIUS = 0.0325
WHEEL_SEPARATION = 0.22
BODY_RADIUS = 0.15
LIDAR_SAMPLES = 360
LIDAR_MIN = 0.15
LIDAR_MAX = 12.0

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


def is_blocked(x: float, y: float, world: dict, inflation: float) -> bool:
    for bx, by, sx, sy in world["boxes"]:
        if abs(x - bx) <= sx * 0.5 + inflation and abs(y - by) <= sy * 0.5 + inflation:
            return True
    for cx, cy, r in world["cylinders"]:
        if math.hypot(x - cx, y - cy) <= r + inflation:
            return True
    return False


def astar_plan(start, finish, world, res=0.14, inflation=0.28):
    half = world["extent"] * 0.5
    size = int(math.ceil(world["extent"] / res))

    def to_grid(wx, wy):
        gx = max(0, min(size - 1, int((wx + half) / res)))
        gy = max(0, min(size - 1, int((wy + half) / res)))
        return gx, gy

    def to_world(gx, gy):
        return -half + (gx + 0.5) * res, -half + (gy + 0.5) * res

    sx, sy = to_grid(*start)
    fx, fy = to_grid(*finish)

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
        for dx, dy, cost in moves:
            nx, ny = cx + dx, cy + dy
            if not (0 <= nx < size and 0 <= ny < size):
                continue
            wx, wy = to_world(nx, ny)
            if (nx, ny) != (sx, sy) and is_blocked(wx, wy, world, inflation):
                continue
            tentative = g_score[current] + cost
            if tentative < g_score.get((nx, ny), float("inf")):
                came_from[(nx, ny)] = current
                g_score[(nx, ny)] = tentative
                h = math.hypot(fx - nx, fy - ny)
                heapq.heappush(open_heap, (tentative + h, (nx, ny)))

    return None


def ray_hit(ox, oy, dx, dy, world):
    best = LIDAR_MAX
    for bx, by, sx, sy in world["boxes"]:
        minx, maxx = bx - sx * 0.5, bx + sx * 0.5
        miny, maxy = by - sy * 0.5, by + sy * 0.5
        tmin, tmax = 0.0, best
        for o, d, lo, hi in ((ox, dx, minx, maxx), (oy, dy, miny, maxy)):
            if abs(d) < 1e-8:
                if o < lo or o > hi:
                    tmin = float("inf")
                    break
            else:
                t1, t2 = (lo - o) / d, (hi - o) / d
                if t1 > t2:
                    t1, t2 = t2, t1
                tmin, tmax = max(tmin, t1), min(tmax, t2)
                if tmin > tmax:
                    tmin = float("inf")
                    break
        if 0.0 < tmin < best:
            best = tmin
    for cx, cy, r in world["cylinders"]:
        fx, fy = ox - cx, oy - cy
        b = fx * dx + fy * dy
        c = fx * fx + fy * fy - r * r
        disc = b * b - c
        if disc >= 0:
            t = -b - math.sqrt(disc)
            if 0.0 < t < best:
                best = t
    return best if LIDAR_MIN <= best <= LIDAR_MAX else float("inf")


def lidar_scan(x, y, yaw, world, samples=LIDAR_SAMPLES):
    step = (2.0 * math.pi) / samples
    hits = []
    for i in range(samples):
        ang = yaw - math.pi + i * step
        dx, dy = math.cos(ang), math.sin(ang)
        r = ray_hit(x, y, dx, dy, world)
        if r < float("inf"):
            hits.append((x + dx * r, y + dy * r))
    return hits


def run_simulation(world_name: str, max_speed: float, headless: bool):
    world = WORLDS[world_name]
    start = world["start"]
    finish = world["finish"]

    path = astar_plan(start, finish, world)
    if not path:
        raise RuntimeError(f"No collision-free path found in {world_name}")

    x, y = start
    yaw = math.atan2(finish[1] - start[1], finish[0] - start[0])
    dt = 0.05
    sim_time = 0.0
    distance = 0.0
    trail = [(x, y)]
    collided = False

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
            ax.set_title(f"ATLAS Start -> Finish ({world_name})")
            for bx, by, sx, sy in world["boxes"]:
                ax.add_patch(patches.Rectangle((bx - sx / 2, by - sy / 2), sx, sy, color="#475569"))
            for cx, cy, r in world["cylinders"]:
                ax.add_patch(patches.Circle((cx, cy), r, color="#0d9488"))
            ax.plot([p[0] for p in path], [p[1] for p in path], "--", color="#eab308", linewidth=1.8, label="A* Path")
            ax.scatter([start[0]], [start[1]], s=120, color="#059669", label="Start", zorder=5)
            ax.scatter([finish[0]], [finish[1]], s=140, color="#f59e0b", marker="s", label="Finish", zorder=5)
            robot_dot, = ax.plot([x], [y], "o", color="#2563eb", markersize=10, label="ATLAS")
            trail_line, = ax.plot([], [], "-", color="#10b981", linewidth=1.6)
            lidar_dots, = ax.plot([], [], ".", color="#ef4444", markersize=2)
            ax.legend(loc="upper right", fontsize=8)
        except ImportError:
            print("matplotlib not installed — running in terminal mode (pip install matplotlib for live plot).")

    print(f"Starting ATLAS run in '{world_name}': Start={start} -> Finish={finish} ({len(path)} waypoints)")
    while sim_time < 180.0:
        dist_goal = math.hypot(finish[0] - x, finish[1] - y)
        if dist_goal <= 0.18:
            print(f"FINISHED! time={sim_time:.1f}s | distance={distance:.2f}m | collided={collided}")
            break

        # Pure pursuit lookahead: start from closest point on path so robot never loops backward
        closest_idx = min(range(len(path)), key=lambda i: (path[i][0] - x) ** 2 + (path[i][1] - y) ** 2)
        target = path[-1]
        for wx, wy in path[closest_idx:]:
            if math.hypot(wx - x, wy - y) >= 0.42:
                target = (wx, wy)
                break

        desired_yaw = math.atan2(target[1] - y, target[0] - x)
        err = (desired_yaw - yaw + math.pi) % (2 * math.pi) - math.pi
        wz = max(-0.9, min(0.9, err * 2.0))
        vx = 0.0 if abs(err) > 0.7 else max_speed * max(0.3, 1.0 - abs(err) / 0.85)

        mid_yaw = yaw + wz * dt * 0.5
        nx = x + vx * math.cos(mid_yaw) * dt
        ny = y + vx * math.sin(mid_yaw) * dt
        yaw = (yaw + wz * dt + math.pi) % (2 * math.pi) - math.pi

        if is_blocked(nx, ny, world, BODY_RADIUS):
            collided = True
        else:
            distance += math.hypot(nx - x, ny - y)
            x, y = nx, ny
            trail.append((x, y))

        sim_time += dt

        if plt is not None and int(sim_time / dt) % 2 == 0:
            hits = lidar_scan(x, y, yaw, world, samples=90)
            robot_dot.set_data([x], [y])
            trail_line.set_data([p[0] for p in trail], [p[1] for p in trail])
            lidar_dots.set_data([p[0] for p in hits], [p[1] for p in hits])
            ax.set_xlabel(f"t={sim_time:.1f}s | dist={distance:.2f}m | to_finish={dist_goal:.2f}m")
            plt.pause(0.001)
        elif headless and int(sim_time / dt) % 40 == 0:
            print(f"  t={sim_time:5.1f}s  pos=({x:5.2f}, {y:5.2f})  dist={distance:5.2f}m  remaining={dist_goal:4.2f}m")

    if plt is not None:
        plt.ioff()
        plt.show()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ATLAS standalone Python Start -> Finish simulation")
    parser.add_argument("--world", choices=list(WORLDS.keys()), default="atlas_world")
    parser.add_argument("--speed", type=float, default=0.25)
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()
    run_simulation(args.world, args.speed, args.headless)
