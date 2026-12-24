#!/usr/bin/env python3
"""
ATLAS Standalone Python CLI Simulation (Start -> Finish, Explore, Follow Character)
Uses the shared modular Python engine (atlas_worlds, atlas_character, atlas_core).

Usage:
    python3 python/atlas_start_finish_sim.py --world warehouse --headless
    python3 python/atlas_start_finish_sim.py --world atlas_world --explore --headless
    python3 python/atlas_start_finish_sim.py --world follow_room --follow --headless
"""
import argparse
import math
import os
import sys

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)

from atlas_character import CHARACTER_RADIUS, CharacterState
from atlas_core import (
    AtlasRobotState,
    OccupancyGrid,
    astar_plan,
    build_box_bounds,
    compute_follow_command,
    compute_nav_command,
    pick_best_frontier,
    step_robot,
)
from atlas_worlds import CylinderDef, WORLDS


def run_simulation(
    world_name: str,
    max_speed: float,
    scan_rate_hz: float,
    explore: bool,
    follow: bool,
    pattern: str,
    follow_dist: float,
    headless: bool,
):
    if follow and world_name == "atlas_world":
        world_name = "follow_room"

    world = WORLDS[world_name]
    bounds = build_box_bounds(world)
    robot = AtlasRobotState.for_world(world)
    char = CharacterState.for_world(world, speed=0.22)
    char.pattern = pattern
    grid = OccupancyGrid(world.extent, cell_size=0.10)

    extras = (
        [CylinderDef("character", char.x, char.y, CHARACTER_RADIUS, 1.5, "#7c3aed", True)]
        if follow
        else []
    )
    step_robot(robot, 0.0, world, bounds, extras, scan_rate_hz)
    grid.integrate_scan(robot.x, robot.y, robot.rays)
    grid.detect_frontiers(robot.x, robot.y)

    goal = None
    path = None
    if follow:
        mode_str = f"FOLLOW (pattern={pattern}, dist={follow_dist:.2f}m)"
    elif explore:
        goal, path = pick_best_frontier(robot.x, robot.y, grid.frontiers, world)
        if not path:
            print(f"Field already mapped ({grid.explored_ratio() * 100:.1f}% explored)")
            return
        mode_str = "EXPLORE"
    else:
        goal = world.finish
        path = astar_plan(world.start, world.finish, world)
        if not path:
            raise RuntimeError(f"No collision-free path found in {world_name}")
        mode_str = f"Start={world.start} -> Finish={world.finish}"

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
            half = world.extent * 0.5
            ax.set_xlim(-half, half)
            ax.set_ylim(-half, half)
            ax.set_title(f"ATLAS {mode_str} ({world_name} @ {scan_rate_hz:.0f}Hz)")
            if world.clean_style:
                ax.set_facecolor("#eef2f6")
            for b in world.boxes:
                ax.add_patch(patches.Rectangle((b.x - b.sx / 2, b.y - b.sy / 2), b.sx, b.sy, color=b.color))
            for cyl in world.cylinders:
                ax.add_patch(patches.Circle((cyl.x, cyl.y), cyl.radius, color=cyl.color))
            path_line, = ax.plot([], [], "--", color="#eab308", linewidth=1.6, label="A* Path")
            frontier_dots, = ax.plot([], [], "o", color="#06b6d4", markersize=5, label="Frontiers")
            char_dot, = ax.plot([], [], "o", color="#7c3aed", markersize=11, label="Character")
            robot_dot, = ax.plot([robot.x], [robot.y], "o", color="#2563eb", markersize=10, label="ATLAS")
            trail_line, = ax.plot([], [], "-", color="#10b981", linewidth=1.6)
            lidar_dots, = ax.plot([], [], ".", color="#ef4444", markersize=2)
            ax.legend(loc="upper right", fontsize=8)
        except ImportError:
            print("matplotlib not installed — running in terminal mode (or launch python3 python/atlas_app.py for the native GUI).")

    dt = 0.05
    trail = [(robot.x, robot.y)]
    max_time = 25.0 if follow else 180.0
    avg_scan_ms = robot.last_scan_ms
    print(f"Starting ATLAS ({world_name}, {scan_rate_hz:.0f}Hz): {mode_str} | init scan={avg_scan_ms:.2f}ms")

    while robot.sim_time < max_time:
        if follow:
            char.step(dt, world)
            extras = [CylinderDef("character", char.x, char.y, CHARACTER_RADIUS, 1.5, "#7c3aed", True)]
            vx, wz, dist_char, status = compute_follow_command(
                robot.x, robot.y, robot.yaw, char.x, char.y, follow_dist, max_speed, robot.sectors
            )
            robot.cmd_vx, robot.cmd_wz, robot.last_cmd_time = vx, wz, robot.sim_time
        else:
            extras = []
            dist_goal = math.hypot(goal[0] - robot.x, goal[1] - robot.y)
            if dist_goal <= 0.22:
                if explore:
                    grid.detect_frontiers(robot.x, robot.y)
                    nxt_goal, nxt_path = pick_best_frontier(robot.x, robot.y, grid.frontiers, world)
                    if nxt_path:
                        goal, path = nxt_goal, nxt_path
                    else:
                        print(
                            f"EXPLORE COMPLETE! time={robot.sim_time:.1f}s | dist={robot.total_distance:.2f}m "
                            f"| coverage={grid.explored_ratio()*100:.1f}% | avg_scan={avg_scan_ms:.2f}ms | collided={robot.colliding}"
                        )
                        break
                else:
                    print(
                        f"FINISHED! time={robot.sim_time:.1f}s | distance={robot.total_distance:.2f}m "
                        f"| coverage={grid.explored_ratio()*100:.1f}% | avg_scan={avg_scan_ms:.2f}ms | collided={robot.colliding}"
                    )
                    break

            vx, wz, _ = compute_nav_command(robot.x, robot.y, robot.yaw, path, max_speed, robot.sectors)
            robot.cmd_vx, robot.cmd_wz, robot.last_cmd_time = vx, wz, robot.sim_time

        did_scan = step_robot(robot, dt, world, bounds, extras, scan_rate_hz)
        if did_scan:
            grid.integrate_scan(robot.x, robot.y, robot.rays)
            avg_scan_ms += (robot.last_scan_ms - avg_scan_ms) / max(1, robot.scan_count)
            if explore or robot.scan_count % 4 == 0:
                grid.detect_frontiers(robot.x, robot.y)

        if math.hypot(robot.x - trail[-1][0], robot.y - trail[-1][1]) >= 0.04:
            trail.append((robot.x, robot.y))

        if plt is not None and int(robot.sim_time / dt) % 2 == 0:
            robot_dot.set_data([robot.x], [robot.y])
            trail_line.set_data([p[0] for p in trail], [p[1] for p in trail])
            path_line.set_data([p[0] for p in (path or [])], [p[1] for p in (path or [])])
            lidar_dots.set_data([p[0] for p in robot.hits], [p[1] for p in robot.hits])
            frontier_dots.set_data([f[0] for f in grid.frontiers], [f[1] for f in grid.frontiers])
            if follow:
                char_dot.set_data([char.x], [char.y])
            ax.set_xlabel(
                f"t={robot.sim_time:.1f}s | cov={grid.explored_ratio()*100:.0f}% "
                f"| scan={robot.last_scan_ms:.2f}ms | F={robot.sectors['front']:.2f}m"
            )
            plt.pause(0.001)
        elif headless and int(robot.sim_time / dt) % 40 == 0:
            if follow:
                print(
                    f"  t={robot.sim_time:5.1f}s  robot=({robot.x:5.2f}, {robot.y:5.2f}) "
                    f" char=({char.x:5.2f}, {char.y:5.2f})  gap={dist_char:4.2f}m  status={status}  scan={robot.last_scan_ms:4.2f}ms"
                )
            else:
                print(
                    f"  t={robot.sim_time:5.1f}s  pos=({robot.x:5.2f}, {robot.y:5.2f})  dist={robot.total_distance:5.2f}m "
                    f" cov={grid.explored_ratio()*100:4.1f}%  scan={robot.last_scan_ms:4.2f}ms  frontiers={len(grid.frontiers)}"
                )

    if follow:
        print(
            f"FOLLOW COMPLETE! time={robot.sim_time:.1f}s | robot_dist={robot.total_distance:.2f}m "
            f"| final_gap={dist_char:.2f}m | avg_scan={avg_scan_ms:.2f}ms | collided={robot.colliding}"
        )

    if plt is not None:
        plt.ioff()
        plt.show()


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="ATLAS standalone Python simulation (Start->Finish, Explore, Follow)")
    parser.add_argument("--world", choices=list(WORLDS.keys()), default="atlas_world")
    parser.add_argument("--speed", type=float, default=0.28)
    parser.add_argument("--scan-rate", type=float, default=20.0)
    parser.add_argument("--explore", action="store_true")
    parser.add_argument("--follow", action="store_true")
    parser.add_argument("--pattern", choices=["patrol", "figure8", "circle", "idle"], default="patrol")
    parser.add_argument("--follow-dist", type=float, default=0.95)
    parser.add_argument("--headless", action="store_true")
    args = parser.parse_args()
    run_simulation(
        args.world, args.speed, args.scan_rate, args.explore, args.follow, args.pattern, args.follow_dist, args.headless
    )
