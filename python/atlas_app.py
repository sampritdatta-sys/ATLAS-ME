#!/usr/bin/env python3
"""
ATLAS Native Desktop Application (Pure Python + Tkinter — NO Browser Required!)

Runs as a standalone desktop window on Windows, macOS, Linux, and Raspberry Pi 5.
Features:
- All 5 rooms: Test Room, Follow Room (clean open studio), Warehouse, Hospital Corridor, Campus Courtyard
- Start -> Finish autonomous runs (clearance-weighted A* planner, timer, distance, best times)
- Autonomous Full-Field Exploration (360° occupancy mapping + BFS frontier targets)
- Follow Character mode inside the clean Follow Room (Patrol / Fig-8 / Circle / Click / Hold)
- Click directly on the room floor to walk the character (Follow mode) or move Finish/Start
- Fast 360° lidar (precomputed trig tables, 10 / 20 / 30 Hz, 6-sector clearance readouts)
- Manual teleop (W/A/S/D, Arrow keys, i/,/j/l, Space to stop, or clickable D-pad)
- Closed-loop ESP32 PID simulator with PWM, encoder ticks, live RPM chart & Watchdog test
- ROS 2 nav2_map_server compatible PGM + YAML map export (pure stdlib)

Usage:
    python3 python/atlas_app.py
    python3 python/atlas_app.py --world follow_room --follow
    python3 python/atlas_app.py --world warehouse --explore --headless
"""
import argparse
import math
import os
import sys
import time
from typing import List, Optional, Tuple

# Ensure sibling modules import cleanly regardless of current working directory
_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)

from atlas_character import CHARACTER_RADIUS, CharacterState
from atlas_core import (
    BODY_RADIUS,
    AtlasRobotState,
    OccupancyGrid,
    astar_plan,
    build_box_bounds,
    compute_follow_command,
    compute_nav_command,
    pick_best_frontier,
    step_robot,
)
from atlas_worlds import CylinderDef, WORLD_LIST, WORLDS, WorldDef


def run_headless_smoke(world_id: str, mode: str, scan_rate_hz: float, pattern: str, follow_dist: float) -> None:
    world = WORLDS[world_id]
    bounds = build_box_bounds(world)
    robot = AtlasRobotState.for_world(world)
    char = CharacterState.for_world(world, speed=0.22)
    char.pattern = pattern
    grid = OccupancyGrid(world.extent, cell_size=0.10)
    dt = 0.05

    extra_cyl = (
        [CylinderDef("character", char.x, char.y, CHARACTER_RADIUS, 1.5, "#7c3aed", True)]
        if mode == "follow"
        else []
    )
    step_robot(robot, dt, world, bounds, extra_cyl, scan_rate_hz)
    grid.integrate_scan(robot.x, robot.y, robot.rays)
    grid.detect_frontiers(robot.x, robot.y)

    path: Optional[List[Tuple[float, float]]] = None
    goal: Optional[Tuple[float, float]] = None

    if mode == "auto":
        goal = world.finish
        path = astar_plan(world.start, goal, world)
        if not path:
            raise RuntimeError(f"No path found in {world_id}")
    elif mode == "explore":
        goal, path = pick_best_frontier(robot.x, robot.y, grid.frontiers, world)
        if not path:
            print(f"Field already mapped ({grid.explored_ratio() * 100:.1f}%)")
            return

    max_time = 25.0 if mode == "follow" else 180.0
    print(f"ATLAS headless ({world_id}, mode={mode}, {scan_rate_hz:.0f}Hz): init scan={robot.last_scan_ms:.2f}ms")

    while robot.sim_time < max_time:
        if mode == "follow":
            char.step(dt, world)
            extra = [CylinderDef("character", char.x, char.y, CHARACTER_RADIUS, 1.5, "#7c3aed", True)]
            vx, wz, dist_char, status = compute_follow_command(
                robot.x, robot.y, robot.yaw, char.x, char.y, follow_dist, 0.35, robot.sectors
            )
            robot.cmd_vx, robot.cmd_wz, robot.last_cmd_time = vx, wz, robot.sim_time
        else:
            extra = []
            if goal and path:
                if math.hypot(goal[0] - robot.x, goal[1] - robot.y) <= 0.22:
                    if mode == "explore":
                        grid.detect_frontiers(robot.x, robot.y)
                        goal, path = pick_best_frontier(robot.x, robot.y, grid.frontiers, world)
                        if not path:
                            print(
                                f"EXPLORE COMPLETE! t={robot.sim_time:.1f}s dist={robot.total_distance:.2f}m "
                                f"cov={grid.explored_ratio()*100:.1f}% scan={robot.last_scan_ms:.2f}ms collided={robot.colliding}"
                            )
                            return
                    else:
                        print(
                            f"FINISHED! t={robot.sim_time:.1f}s dist={robot.total_distance:.2f}m "
                            f"cov={grid.explored_ratio()*100:.1f}% scan={robot.last_scan_ms:.2f}ms collided={robot.colliding}"
                        )
                        return
                vx, wz, _ = compute_nav_command(robot.x, robot.y, robot.yaw, path, 0.28, robot.sectors)
                robot.cmd_vx, robot.cmd_wz, robot.last_cmd_time = vx, wz, robot.sim_time

        did_scan = step_robot(robot, dt, world, bounds, extra, scan_rate_hz)
        if did_scan:
            grid.integrate_scan(robot.x, robot.y, robot.rays)
            if mode == "explore" or robot.scan_count % 4 == 0:
                grid.detect_frontiers(robot.x, robot.y)

        if int(robot.sim_time / dt) % 40 == 0:
            if mode == "follow":
                print(
                    f"  t={robot.sim_time:5.1f}s  robot=({robot.x:5.2f},{robot.y:5.2f})  "
                    f"char=({char.x:5.2f},{char.y:5.2f})  dist={dist_char:4.2f}m  status={status}  scan={robot.last_scan_ms:4.2f}ms"
                )
            else:
                print(
                    f"  t={robot.sim_time:5.1f}s  pos=({robot.x:5.2f},{robot.y:5.2f})  "
                    f"cov={grid.explored_ratio()*100:4.1f}%  frontiers={len(grid.frontiers)}  scan={robot.last_scan_ms:4.2f}ms"
                )

    if mode == "follow":
        print(f"FOLLOW DEMO DONE! t={robot.sim_time:.1f}s robot_dist={robot.total_distance:.2f}m final_gap={dist_char:.2f}m")


def launch_desktop_app(initial_world: str, start_mode: Optional[str], scan_rate_hz: float) -> None:
    try:
        import tkinter as tk
        from tkinter import messagebox, ttk
    except ImportError:
        print(
            "Tkinter is not installed on this Python build.\n"
            "• On Ubuntu / Debian / Raspberry Pi OS: sudo apt install python3-tk\n"
            "• Or run headless right now: python3 python/atlas_app.py --headless\n"
            "• On Windows and macOS, tkinter is normally bundled with Python automatically."
        )
        sys.exit(1)

    class AtlasDesktopApp:
        def __init__(self, root: tk.Tk):
            self.root = root
            self.root.title("ATLAS Robotics Suite — Python Desktop")
            self.root.geometry("1160x760")
            self.root.minsize(980, 660)
            self.root.configure(bg="#0f172a")

            self.world_id = initial_world if initial_world in WORLDS else "atlas_world"
            self.world: WorldDef = WORLDS[self.world_id]
            self.box_bounds = build_box_bounds(self.world)
            self.robot = AtlasRobotState.for_world(self.world)
            self.char = CharacterState.for_world(self.world)
            self.grid = OccupancyGrid(self.world.extent, cell_size=0.10)
            self.dynamic_obstacles: List[CylinderDef] = []
            self.trail: List[Tuple[float, float]] = [(self.robot.x, self.robot.y)]

            self.mode = "idle"  # idle | auto | explore | follow | manual
            self.paused = False
            self.watchdog_test = False
            self.scan_rate_hz = scan_rate_hz
            self.follow_distance = 0.95
            self.max_speed = 0.28
            self.manual_linear = 0.24
            self.manual_angular = 0.90
            self.nav_goal: Optional[Tuple[float, float]] = None
            self.nav_path: List[Tuple[float, float]] = []
            self.start_point = self.world.start
            self.finish_point = self.world.finish
            self.map_click_mode = "finish"  # finish | start
            self.best_times = {}
            self.run_start_time = 0.0
            self.run_start_dist = 0.0
            self.follow_status = "idle"
            self.follow_gap = 0.0
            self.held_keys = set()
            self.status_text = "Ready — choose Auto Run, Explore, Follow, or drive with WASD / Arrows"

            self.show_rays = tk.BooleanVar(value=True)
            self.show_hits = tk.BooleanVar(value=True)
            self.show_slam = tk.BooleanVar(value=True)
            self._slam_photo = None
            self._slam_dirty = True
            self._last_slam_paint = 0.0
            self._last_ui_paint = 0.0
            self._slam_img_size = 0

            self._build_ui(tk, ttk, messagebox)
            self._bind_keys()
            self._initial_scan()
            self.last_tick = time.perf_counter()

            if start_mode == "follow":
                self.start_follow()
            elif start_mode == "explore":
                self.start_explore()
            elif start_mode == "auto":
                self.start_auto_run()

            self._loop()

        def _build_ui(self, tk, ttk, messagebox):
            self.tk = tk
            self.messagebox = messagebox

            # Root layout: left canvas, right sidebar
            main = tk.Frame(self.root, bg="#0f172a")
            main.pack(fill=tk.BOTH, expand=True, padx=10, pady=10)

            left_col = tk.Frame(main, bg="#0f172a")
            left_col.pack(side=tk.LEFT, fill=tk.BOTH, expand=True)

            # Top status bar
            header = tk.Frame(left_col, bg="#1e293b", padx=10, pady=6)
            header.pack(fill=tk.X, pady=(0, 8))

            tk.Label(
                header, text="ATLAS Robotics Suite", fg="#f8fafc", bg="#1e293b",
                font=("Segoe UI", 12, "bold")
            ).pack(side=tk.LEFT)

            self.world_var = tk.StringVar(value=self.world_id)
            world_menu = ttk.Combobox(
                header, textvariable=self.world_var, state="readonly", width=18,
                values=[w.world_id for w in WORLD_LIST]
            )
            world_menu.pack(side=tk.LEFT, padx=12)
            world_menu.bind("<<ComboboxSelected>>", lambda _e: self.switch_world(self.world_var.get()))

            self.header_stats = tk.Label(
                header, text="t=0.0s | x=0.00 y=0.00", fg="#cbd5e1", bg="#1e293b",
                font=("Consolas", 10)
            )
            self.header_stats.pack(side=tk.RIGHT)

            # Main 2D interactive simulation canvas
            self.canvas = tk.Canvas(left_col, bg="#0b1220", highlightthickness=1, highlightbackground="#334155")
            self.canvas.pack(fill=tk.BOTH, expand=True)
            self.canvas.bind("<Button-1>", self._on_canvas_click)

            self.status_label = tk.Label(
                left_col, text=self.status_text, fg="#38bdf8", bg="#0f172a",
                anchor="w", font=("Segoe UI", 10)
            )
            self.status_label.pack(fill=tk.X, pady=(6, 0))

            # Right Control Sidebar
            sidebar = tk.Frame(main, bg="#1e293b", width=335, padx=12, pady=10)
            sidebar.pack(side=tk.RIGHT, fill=tk.Y, padx=(10, 0))
            sidebar.pack_propagate(False)

            def section(title: str):
                tk.Label(
                    sidebar, text=title, fg="#94a3b8", bg="#1e293b",
                    font=("Segoe UI", 9, "bold"), anchor="w"
                ).pack(fill=tk.X, pady=(8, 3))

            section("MISSIONS")
            btn_row1 = tk.Frame(sidebar, bg="#1e293b")
            btn_row1.pack(fill=tk.X)
            tk.Button(btn_row1, text="Auto Run", bg="#059669", fg="white", relief=tk.FLAT,
                      command=self.start_auto_run).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 2), ipady=4)
            tk.Button(btn_row1, text="Explore", bg="#0891b2", fg="white", relief=tk.FLAT,
                      command=self.start_explore).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2, ipady=4)
            tk.Button(btn_row1, text="Follow", bg="#7c3aed", fg="white", relief=tk.FLAT,
                      command=self.start_follow).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(2, 0), ipady=4)

            btn_row2 = tk.Frame(sidebar, bg="#1e293b")
            btn_row2.pack(fill=tk.X, pady=(4, 0))
            self.pause_btn = tk.Button(btn_row2, text="Pause", bg="#334155", fg="white", relief=tk.FLAT,
                                       command=self.toggle_pause)
            self.pause_btn.pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 2), ipady=3)
            tk.Button(btn_row2, text="Stop", bg="#be123c", fg="white", relief=tk.FLAT,
                      command=self.stop_all).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2, ipady=3)
            tk.Button(btn_row2, text="Reset", bg="#334155", fg="white", relief=tk.FLAT,
                      command=self.reset_world).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(2, 0), ipady=3)

            section("CHARACTER FOLLOW (CLEAN FOLLOW ROOM)")
            pat_row = tk.Frame(sidebar, bg="#1e293b")
            pat_row.pack(fill=tk.X)
            for label, pat in [("Patrol", "patrol"), ("Fig-8", "figure8"), ("Circle", "circle"), ("Click", "click"), ("Hold", "idle")]:
                tk.Button(
                    pat_row, text=label, bg="#334155", fg="#e2e8f0", relief=tk.FLAT, font=("Segoe UI", 8),
                    command=lambda p=pat: self.set_char_pattern(p)
                ).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=1, ipady=2)

            self.follow_dist_var = tk.DoubleVar(value=self.follow_distance)
            tk.Scale(
                sidebar, from_=0.6, to=1.8, resolution=0.05, orient=tk.HORIZONTAL,
                label="Follow Distance (m)", variable=self.follow_dist_var,
                bg="#1e293b", fg="#cbd5e1", troughcolor="#0f172a", highlightthickness=0,
                command=lambda v: setattr(self, "follow_distance", float(v))
            ).pack(fill=tk.X)

            self.char_speed_var = tk.DoubleVar(value=self.char.speed)
            tk.Scale(
                sidebar, from_=0.10, to=0.32, resolution=0.02, orient=tk.HORIZONTAL,
                label="Character Walk Speed (m/s)", variable=self.char_speed_var,
                bg="#1e293b", fg="#cbd5e1", troughcolor="#0f172a", highlightthickness=0,
                command=lambda v: setattr(self.char, "speed", float(v))
            ).pack(fill=tk.X)

            section("LIDAR & MAPPING")
            hz_row = tk.Frame(sidebar, bg="#1e293b")
            hz_row.pack(fill=tk.X)
            for hz in (10, 20, 30):
                tk.Button(
                    hz_row, text=f"{hz} Hz", bg="#0e7490" if hz == int(self.scan_rate_hz) else "#334155",
                    fg="white", relief=tk.FLAT, font=("Consolas", 9),
                    command=lambda h=hz: self.set_scan_rate(h)
                ).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=1, ipady=2)

            chk_row = tk.Frame(sidebar, bg="#1e293b")
            chk_row.pack(fill=tk.X, pady=(4, 0))
            for label, var in [("Rays", self.show_rays), ("Hits", self.show_hits), ("SLAM", self.show_slam)]:
                tk.Checkbutton(
                    chk_row, text=label, variable=var, bg="#1e293b", fg="#cbd5e1",
                    selectcolor="#0f172a", activebackground="#1e293b"
                ).pack(side=tk.LEFT, padx=(0, 8))

            obs_row = tk.Frame(sidebar, bg="#1e293b")
            obs_row.pack(fill=tk.X, pady=(4, 0))
            tk.Button(obs_row, text="Drop Obstacle", bg="#9f1239", fg="white", relief=tk.FLAT, font=("Segoe UI", 8),
                      command=self.drop_obstacle_ahead).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(0, 2), ipady=2)
            tk.Button(obs_row, text="Clear", bg="#334155", fg="white", relief=tk.FLAT, font=("Segoe UI", 8),
                      command=self.clear_obstacles).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=2, ipady=2)
            tk.Button(obs_row, text="Export Map", bg="#065f46", fg="white", relief=tk.FLAT, font=("Segoe UI", 8),
                      command=self.export_map).pack(side=tk.LEFT, expand=True, fill=tk.X, padx=(2, 0), ipady=2)

            section("TELEOP (WASD / ARROWS / i , j l)")
            dpad = tk.Frame(sidebar, bg="#1e293b")
            dpad.pack(pady=2)
            tk.Button(dpad, text="↑", width=4, bg="#334155", fg="white", relief=tk.FLAT,
                      command=lambda: self.pulse_cmd(self.manual_linear, 0.0)).grid(row=0, column=1, padx=2, pady=1)
            tk.Button(dpad, text="←", width=4, bg="#334155", fg="white", relief=tk.FLAT,
                      command=lambda: self.pulse_cmd(0.0, self.manual_angular)).grid(row=1, column=0, padx=2, pady=1)
            tk.Button(dpad, text="■", width=4, bg="#be123c", fg="white", relief=tk.FLAT,
                      command=self.stop_all).grid(row=1, column=1, padx=2, pady=1)
            tk.Button(dpad, text="→", width=4, bg="#334155", fg="white", relief=tk.FLAT,
                      command=lambda: self.pulse_cmd(0.0, -self.manual_angular)).grid(row=1, column=2, padx=2, pady=1)
            tk.Button(dpad, text="↓", width=4, bg="#334155", fg="white", relief=tk.FLAT,
                      command=lambda: self.pulse_cmd(-self.manual_linear, 0.0)).grid(row=2, column=1, padx=2, pady=1)

            section("TELEMETRY & ESP32 PID")
            self.telemetry_label = tk.Label(
                sidebar, text="", fg="#e2e8f0", bg="#0f172a", justify=tk.LEFT,
                anchor="nw", font=("Consolas", 9), padx=8, pady=6
            )
            self.telemetry_label.pack(fill=tk.X)

            self.pid_canvas = tk.Canvas(sidebar, height=82, bg="#0b1220", highlightthickness=1, highlightbackground="#334155")
            self.pid_canvas.pack(fill=tk.X, pady=(6, 4))

            self.watchdog_btn = tk.Button(
                sidebar, text="Test Watchdog Cutoff", bg="#7f1d1d", fg="#fecaca",
                relief=tk.FLAT, command=self.toggle_watchdog
            )
            self.watchdog_btn.pack(fill=tk.X, ipady=3)

        def _bind_keys(self):
            def key_action(keysym: str) -> Optional[str]:
                k = keysym.lower()
                if k in ("w", "i", "up"):
                    return "fwd"
                if k in ("s", "comma", "down"):
                    return "back"
                if k in ("a", "j", "left"):
                    return "left"
                if k in ("d", "l", "right"):
                    return "right"
                return None

            def on_down(e):
                if e.keysym.lower() in ("space", "k"):
                    self.stop_all()
                    return
                act = key_action(e.keysym)
                if act:
                    self.held_keys.add(act)
                    self.mode = "manual"
                    self.nav_goal = None
                    self.nav_path = []

            def on_up(e):
                act = key_action(e.keysym)
                if act and act in self.held_keys:
                    self.held_keys.discard(act)

            self.root.bind("<KeyPress>", on_down)
            self.root.bind("<KeyRelease>", on_up)

        def _initial_scan(self):
            extra = self._active_extra_cylinders()
            step_robot(self.robot, 0.0, self.world, self.box_bounds, extra, self.scan_rate_hz)
            self.grid.integrate_scan(self.robot.x, self.robot.y, self.robot.rays)
            self.grid.detect_frontiers(self.robot.x, self.robot.y)

        def _active_extra_cylinders(self) -> List[CylinderDef]:
            extras = list(self.dynamic_obstacles)
            if self.world.world_id == "follow_room" or self.mode == "follow":
                extras.append(CylinderDef("character", self.char.x, self.char.y, CHARACTER_RADIUS, 1.5, "#7c3aed", True))
            return extras

        def _set_status(self, msg: str):
            self.status_text = msg
            self.status_label.config(text=msg)

        def switch_world(self, world_id: str):
            if world_id not in WORLDS:
                return
            self.world_id = world_id
            self.world = WORLDS[world_id]
            self.world_var.set(world_id)
            self.box_bounds = build_box_bounds(self.world)
            self.start_point = self.world.start
            self.finish_point = self.world.finish
            self.dynamic_obstacles.clear()
            self.reset_world()

        def reset_world(self):
            self.mode = "idle"
            self.watchdog_test = False
            self.nav_goal = None
            self.nav_path = []
            self.held_keys.clear()
            self.robot.reset(self.world)
            self.char = CharacterState.for_world(self.world, speed=float(self.char_speed_var.get()))
            self.trail = [(self.robot.x, self.robot.y)]
            self.grid.reset(self.world.extent)
            self._slam_photo = None
            self._slam_dirty = True
            self._initial_scan()
            if self.world.world_id == "follow_room":
                self._set_status("Clean Follow Room ready — click Follow or click the floor to walk character")
            else:
                self._set_status(f"Loaded {self.world.name} — ready")

        def toggle_pause(self):
            self.paused = not self.paused
            self.pause_btn.config(text="Play" if self.paused else "Pause")

        def toggle_watchdog(self):
            self.watchdog_test = not self.watchdog_test
            self.watchdog_btn.config(
                text="Resume from Watchdog" if self.watchdog_test else "Test Watchdog Cutoff"
            )

        def set_scan_rate(self, hz: int):
            self.scan_rate_hz = float(hz)
            self._set_status(f"Lidar scan rate set to {hz} Hz")

        def set_char_pattern(self, pattern: str):
            self.char.pattern = pattern
            if pattern == "click":
                self._set_status("Click anywhere on the room floor to walk the character there")
            else:
                self._set_status(f"Character pattern: {pattern}")

        def stop_all(self):
            self.mode = "idle"
            self.nav_goal = None
            self.nav_path = []
            self.held_keys.clear()
            self.robot.cmd_vx = 0.0
            self.robot.cmd_wz = 0.0
            self._set_status("Stopped")

        def pulse_cmd(self, vx: float, wz: float):
            self.mode = "manual"
            self.nav_goal = None
            self.nav_path = []
            self.robot.cmd_vx = vx
            self.robot.cmd_wz = wz
            self.robot.last_cmd_time = self.robot.sim_time
            self.root.after(350, self._stop_if_no_hold)

        def _stop_if_no_hold(self):
            if self.mode == "manual" and not self.held_keys:
                self.robot.cmd_vx = 0.0
                self.robot.cmd_wz = 0.0

        def start_auto_run(self):
            self.paused = False
            self.watchdog_test = False
            self.robot.reset(self.world)
            self.robot.x, self.robot.y = self.start_point
            self.robot.yaw = math.atan2(
                self.finish_point[1] - self.start_point[1],
                self.finish_point[0] - self.start_point[0],
            )
            self.robot.esp32.watchdog_tripped = False
            self.robot.last_cmd_time = self.robot.sim_time
            self.trail = [(self.robot.x, self.robot.y)]
            self.grid.reset(self.world.extent)
            self._slam_photo = None
            self._slam_dirty = True
            self._initial_scan()
            extras = self._active_extra_cylinders()
            path = astar_plan(self.start_point, self.finish_point, self.world, extras)
            if not path:
                self._set_status("Finish path blocked — move Finish or clear obstacles")
                return
            self.nav_goal = self.finish_point
            self.nav_path = path
            self.mode = "auto"
            self.run_start_time = self.robot.sim_time
            self.run_start_dist = 0.0
            self._set_status(f"Auto Run: Start → Finish ({len(path)} waypoints)")

        def start_explore(self):
            self.paused = False
            self.watchdog_test = False
            self._initial_scan()
            goal, path = pick_best_frontier(self.robot.x, self.robot.y, self.grid.frontiers, self.world, self.dynamic_obstacles)
            if not path:
                self._set_status(f"Field already mapped ({self.grid.explored_ratio()*100:.0f}%)")
                return
            self.nav_goal = goal
            self.nav_path = path
            self.mode = "explore"
            self.run_start_time = self.robot.sim_time
            self.run_start_dist = self.robot.total_distance
            self._set_status(f"Exploring field — {len(self.grid.frontiers)} frontiers left")

        def start_follow(self):
            self.paused = False
            self.watchdog_test = False
            if self.world_id != "follow_room":
                self.switch_world("follow_room")
            self.char = CharacterState.for_world(self.world, speed=float(self.char_speed_var.get()))
            self.nav_goal = None
            self.nav_path = []
            self.mode = "follow"
            self._set_status("Following character in clean Follow Room — click floor to steer them")

        def drop_obstacle_ahead(self):
            ox = self.robot.x + math.cos(self.robot.yaw) * 0.85
            oy = self.robot.y + math.sin(self.robot.yaw) * 0.85
            self.dynamic_obstacles.append(
                CylinderDef(f"dyn_{len(self.dynamic_obstacles)}", ox, oy, 0.22, 0.5, "#e11d48", True)
            )
            if self.nav_goal and self.mode in ("auto", "explore"):
                replanned = astar_plan((self.robot.x, self.robot.y), self.nav_goal, self.world, self.dynamic_obstacles)
                if replanned:
                    self.nav_path = replanned
                    self._set_status("Obstacle dropped — replanned around it")
                else:
                    self._set_status("Obstacle blocks corridor")

        def clear_obstacles(self):
            self.dynamic_obstacles.clear()
            self._set_status("Dynamic obstacles cleared")

        def export_map(self):
            out_dir = os.path.join(_THIS_DIR, "maps")
            os.makedirs(out_dir, exist_ok=True)
            pgm = os.path.join(out_dir, f"{self.world_id}_map.pgm")
            yml = os.path.join(out_dir, f"{self.world_id}_map.yaml")
            self.grid.export_pgm_yaml(pgm, yml)
            self._set_status(f"Exported ROS 2 map to python/maps/{self.world_id}_map.pgm + .yaml")

        def _world_to_canvas(self, wx: float, wy: float, cw: float, ch: float) -> Tuple[float, float]:
            size_px = min(cw, ch) - 24
            off_x = (cw - size_px) * 0.5
            off_y = (ch - size_px) * 0.5
            half = self.world.extent * 0.5
            sx = off_x + ((wx + half) / self.world.extent) * size_px
            sy = off_y + ((half - wy) / self.world.extent) * size_px
            return sx, sy

        def _canvas_to_world(self, sx: float, sy: float) -> Tuple[float, float]:
            cw = max(1, self.canvas.winfo_width())
            ch = max(1, self.canvas.winfo_height())
            size_px = min(cw, ch) - 24
            off_x = (cw - size_px) * 0.5
            off_y = (ch - size_px) * 0.5
            half = self.world.extent * 0.5
            wx = -half + ((sx - off_x) / max(1, size_px)) * self.world.extent
            wy = half - ((sy - off_y) / max(1, size_px)) * self.world.extent
            return wx, wy

        def _on_canvas_click(self, e):
            wx, wy = self._canvas_to_world(e.x, e.y)
            if self.mode == "follow" or self.world_id == "follow_room":
                self.char.pattern = "click"
                self.char.target_x = wx
                self.char.target_y = wy
                self._set_status(f"Walking character to ({wx:.2f}, {wy:.2f})")
                return

            self.finish_point = (wx, wy)
            path = astar_plan((self.robot.x, self.robot.y), self.finish_point, self.world, self.dynamic_obstacles)
            if not path:
                self._set_status("Goal blocked — click an open floor spot")
                return
            self.nav_goal = self.finish_point
            self.nav_path = path
            self.mode = "auto"
            self.run_start_time = self.robot.sim_time
            self.run_start_dist = self.robot.total_distance
            self._set_status(f"Navigating to ({wx:.2f}, {wy:.2f})")

        def _step(self, dt: float):
            if self.paused:
                return

            show_char = self.world_id == "follow_room" or self.mode == "follow"
            if show_char:
                self.char.step(dt, self.world)

            if self.mode == "manual" and self.held_keys:
                vx = 0.0
                wz = 0.0
                if "fwd" in self.held_keys:
                    vx += self.manual_linear
                if "back" in self.held_keys:
                    vx -= self.manual_linear
                if "left" in self.held_keys:
                    wz += self.manual_angular
                if "right" in self.held_keys:
                    wz -= self.manual_angular
                self.robot.cmd_vx = vx
                self.robot.cmd_wz = wz
                self.robot.last_cmd_time = self.robot.sim_time
            elif self.mode == "follow" and not self.watchdog_test:
                vx, wz, gap, status = compute_follow_command(
                    self.robot.x, self.robot.y, self.robot.yaw,
                    self.char.x, self.char.y, self.follow_distance, 0.35, self.robot.sectors
                )
                self.robot.cmd_vx = vx
                self.robot.cmd_wz = wz
                self.robot.last_cmd_time = self.robot.sim_time
                self.follow_gap = gap
                self.follow_status = status
            elif self.mode in ("auto", "explore") and self.nav_goal and self.nav_path and not self.watchdog_test:
                if math.hypot(self.nav_goal[0] - self.robot.x, self.nav_goal[1] - self.robot.y) <= 0.22:
                    if self.mode == "explore":
                        self.grid.detect_frontiers(self.robot.x, self.robot.y)
                        nxt_g, nxt_p = pick_best_frontier(
                            self.robot.x, self.robot.y, self.grid.frontiers, self.world, self._active_extra_cylinders()
                        )
                        if nxt_p:
                            self.nav_goal, self.nav_path = nxt_g, nxt_p
                            self._set_status(
                                f"Scanning ({self.grid.explored_ratio()*100:.0f}%) — {len(self.grid.frontiers)} frontiers left"
                            )
                        else:
                            dur = self.robot.sim_time - self.run_start_time
                            self.mode = "idle"
                            self.nav_goal = None
                            self.nav_path = []
                            self.robot.cmd_vx = 0.0
                            self.robot.cmd_wz = 0.0
                            self.robot.last_cmd_time = self.robot.sim_time
                            self._set_status(f"Field scan complete: {self.grid.explored_ratio()*100:.0f}% in {dur:.1f}s")
                    else:
                        dur = self.robot.sim_time - self.run_start_time
                        self.mode = "idle"
                        self.nav_goal = None
                        self.nav_path = []
                        self.robot.cmd_vx = 0.0
                        self.robot.cmd_wz = 0.0
                        self.robot.last_cmd_time = self.robot.sim_time
                        self._set_status(f"Clean Finish in {dur:.1f}s!")
                else:
                    vx, wz, _ = compute_nav_command(
                        self.robot.x, self.robot.y, self.robot.yaw,
                        self.nav_path, self.max_speed, self.robot.sectors
                    )
                    self.robot.cmd_vx = vx
                    self.robot.cmd_wz = wz
                    self.robot.last_cmd_time = self.robot.sim_time
            elif (
                not self.watchdog_test
                and self.robot.cmd_vx == 0.0
                and self.robot.cmd_wz == 0.0
            ):
                # Zero-velocity heartbeat while intentionally idle/stopped
                self.robot.last_cmd_time = self.robot.sim_time

            extras = self._active_extra_cylinders()
            did_scan = step_robot(
                self.robot, dt, self.world, self.box_bounds, extras, self.scan_rate_hz, self.watchdog_test
            )
            if did_scan:
                self.grid.integrate_scan(self.robot.x, self.robot.y, self.robot.rays)
                self._slam_dirty = True
                if self.robot.scan_count % 10 == 0:
                    self.grid.detect_frontiers(self.robot.x, self.robot.y)

            if not self.trail or math.hypot(self.robot.x - self.trail[-1][0], self.robot.y - self.trail[-1][1]) >= 0.05:
                self.trail.append((self.robot.x, self.robot.y))
                if len(self.trail) > 500:
                    self.trail.pop(0)

        def _render(self):
            c = self.canvas
            c.delete("all")
            cw = max(1, c.winfo_width())
            ch = max(1, c.winfo_height())
            size_px = min(cw, ch) - 24
            scale = size_px / self.world.extent
            off_x = (cw - size_px) * 0.5
            off_y = (ch - size_px) * 0.5

            # Background (bright spotless studio for Follow Room)
            is_clean = self.world.clean_style
            c.create_rectangle(
                off_x, off_y, off_x + size_px, off_y + size_px,
                fill="#eef2f6" if is_clean else "#111827",
                outline="#6366f1" if is_clean else "#334155",
                width=2
            )

            # Occupancy grid overlay via single cached PhotoImage (100x faster than 12,000 rectangles)
            now = time.perf_counter()
            if self.show_slam.get():
                gs = self.grid.size
                target_px = max(1, int(size_px))
                if (
                    self._slam_photo is None
                    or self._slam_dirty
                    or self._slam_img_size != target_px
                ) and (self._slam_photo is None or now - self._last_slam_paint >= 0.16):
                    self._last_slam_paint = now
                    self._slam_dirty = False
                    self._slam_img_size = target_px
                    zoom = max(1, target_px // gs)
                    bg = (238, 242, 246) if is_clean else (17, 24, 39)
                    free_rgb = (226, 232, 240) if is_clean else (51, 65, 85)
                    occ_rgb = (15, 23, 42)
                    buf = bytearray(gs * gs * 3)
                    cells = self.grid.cells
                    pos = 0
                    for gy in range(gs - 1, -1, -1):
                        row_off = gy * gs
                        for gx in range(gs):
                            v = cells[row_off + gx]
                            if v == 1:
                                r, g, b = occ_rgb
                            elif v == 0:
                                r, g, b = free_rgb
                            else:
                                r, g, b = bg
                            buf[pos] = r
                            buf[pos + 1] = g
                            buf[pos + 2] = b
                            pos += 3
                    ppm = f"P6\n{gs} {gs}\n255\n".encode("ascii") + bytes(buf)
                    raw_img = self.tk.PhotoImage(data=ppm)
                    self._slam_photo = raw_img.zoom(zoom, zoom) if zoom > 1 else raw_img
                if self._slam_photo is not None:
                    c.create_image(
                        off_x + size_px * 0.5,
                        off_y + size_px * 0.5,
                        image=self._slam_photo,
                    )

            # Subtle grid lines
            half_int = int(self.world.extent * 0.5)
            line_col = "#cbd5e1" if is_clean else "#1e293b"
            for m in range(-half_int, half_int + 1):
                x1, y1 = self._world_to_canvas(m, -self.world.extent * 0.5, cw, ch)
                x2, y2 = self._world_to_canvas(m, self.world.extent * 0.5, cw, ch)
                c.create_line(x1, y1, x2, y2, fill=line_col)
                x1, y1 = self._world_to_canvas(-self.world.extent * 0.5, m, cw, ch)
                x2, y2 = self._world_to_canvas(self.world.extent * 0.5, m, cw, ch)
                c.create_line(x1, y1, x2, y2, fill=line_col)

            # Static boxes & walls
            for b in self.world.boxes:
                x1, y1 = self._world_to_canvas(b.x - b.sx * 0.5, b.y + b.sy * 0.5, cw, ch)
                x2, y2 = self._world_to_canvas(b.x + b.sx * 0.5, b.y - b.sy * 0.5, cw, ch)
                fill = "#f8fafc" if (is_clean and b.kind == "wall") else b.color
                outline = "#6366f1" if (is_clean and b.kind == "wall") else "#0f172a"
                c.create_rectangle(x1, y1, x2, y2, fill=fill, outline=outline, width=1.5)

            # Static + dynamic cylinders
            for cyl in list(self.world.cylinders) + self.dynamic_obstacles:
                px, py = self._world_to_canvas(cyl.x, cyl.y, cw, ch)
                r_px = cyl.radius * scale
                c.create_oval(px - r_px, py - r_px, px + r_px, py + r_px, fill=cyl.color, outline="#0f172a", width=1.5)

            # Frontier dots
            for i, (fx, fy, _cnt, _sc) in enumerate(self.grid.frontiers):
                px, py = self._world_to_canvas(fx, fy, cw, ch)
                r = 5 if i == 0 else 3.2
                c.create_oval(px - r, py - r, px + r, py + r, fill="#06b6d4", outline="")

            # Start & Finish pads when not in follow mode
            if self.mode != "follow":
                sx, sy = self._world_to_canvas(self.start_point[0], self.start_point[1], cw, ch)
                c.create_oval(sx - 11, sy - 11, sx + 11, sy + 11, fill="#059669", outline="white", width=1.5)
                c.create_text(sx, sy, text="S", fill="white", font=("Segoe UI", 8, "bold"))
                fx, fy = self._world_to_canvas(self.finish_point[0], self.finish_point[1], cw, ch)
                c.create_oval(fx - 11, fy - 11, fx + 11, fy + 11, fill="#f59e0b", outline="#0f172a", width=1.5)
                c.create_text(fx, fy, text="F", fill="#0f172a", font=("Segoe UI", 8, "bold"))

            # Lidar rays & hits (lightweight stride keeps Tkinter snappy at 60 FPS)
            rx, ry = self._world_to_canvas(self.robot.x, self.robot.y, cw, ch)
            if self.show_rays.get():
                ray_col = "#93c5fd" if is_clean else "#1e40af"
                for i in range(0, len(self.robot.rays), 10):
                    hx, hy, _hit = self.robot.rays[i]
                    px, py = self._world_to_canvas(hx, hy, cw, ch)
                    c.create_line(rx, ry, px, py, fill=ray_col)
            if self.show_hits.get():
                for i in range(0, len(self.robot.hits), 2):
                    hx, hy = self.robot.hits[i]
                    px, py = self._world_to_canvas(hx, hy, cw, ch)
                    c.create_rectangle(px - 1.5, py - 1.5, px + 1.5, py + 1.5, fill="#ef4444", outline="")

            # Odometry trail
            if len(self.trail) > 1:
                pts = []
                for tx, ty in self.trail:
                    px, py = self._world_to_canvas(tx, ty, cw, ch)
                    pts.extend((px, py))
                c.create_line(*pts, fill="#10b981", width=2)

            # A* global path
            if len(self.nav_path) > 1:
                pts = []
                for wx, wy in self.nav_path:
                    px, py = self._world_to_canvas(wx, wy, cw, ch)
                    pts.extend((px, py))
                c.create_line(*pts, fill="#eab308", width=2.2, dash=(6, 4))

            # Character in Follow Room / Follow mode
            if self.world_id == "follow_room" or self.mode == "follow":
                cx, cy = self._world_to_canvas(self.char.x, self.char.y, cw, ch)
                cr = max(10, CHARACTER_RADIUS * scale)
                if self.mode == "follow":
                    c.create_line(rx, ry, cx, cy, fill="#7c3aed", width=2, dash=(5, 4))
                c.create_oval(cx - cr - 3, cy - cr - 3, cx + cr + 3, cy + cr + 3, outline="#7c3aed", width=2)
                c.create_oval(cx - cr, cy - cr, cx + cr, cy + cr, fill="#6366f1", outline="#f5f3ff", width=1.5)
                # Facing arrow
                ax = cx + math.cos(self.char.yaw) * (cr + 8)
                ay = cy - math.sin(self.char.yaw) * (cr + 8)
                c.create_line(cx, cy, ax, ay, fill="#1e293b" if is_clean else "#f8fafc", width=2.5, arrow=self.tk.LAST)
                c.create_text(cx, cy, text="P", fill="white", font=("Segoe UI", 8, "bold"))
                if self.char.pattern == "click" and math.hypot(self.char.target_x - self.char.x, self.char.target_y - self.char.y) > 0.1:
                    tx, ty = self._world_to_canvas(self.char.target_x, self.char.target_y, cw, ch)
                    c.create_oval(tx - 6, ty - 6, tx + 6, ty + 6, outline="#7c3aed", width=2)

            # ATLAS robot chassis
            rr = max(10, BODY_RADIUS * scale)
            c.create_oval(rx - rr, ry - rr, rx + rr, ry + rr, fill="#1d4ed8", outline="white", width=1.5)
            nx = rx + math.cos(self.robot.yaw) * (rr + 7)
            ny = ry - math.sin(self.robot.yaw) * (rr + 7)
            c.create_line(rx, ry, nx, ny, fill="#38bdf8", width=3, arrow=self.tk.LAST)
            c.create_oval(rx - 4, ry - 4, rx + 4, ry + 4, fill="#ef4444", outline="")

            # Update telemetry labels & PID chart at ~7 Hz (prevents widget churn)
            if now - self._last_ui_paint >= 0.14:
                self._last_ui_paint = now
                deg = math.degrees(self.robot.yaw)
                self.header_stats.config(
                    text=f"t={self.robot.sim_time:.1f}s | x={self.robot.x:.2f} y={self.robot.y:.2f} | yaw={deg:.0f}°"
                )
                s = self.robot.sectors
                f_txt = f"{s['front']:.2f}" if math.isfinite(s["front"]) else "∞"
                fl_txt = f"{s['front_left']:.2f}" if math.isfinite(s["front_left"]) else "∞"
                fr_txt = f"{s['front_right']:.2f}" if math.isfinite(s["front_right"]) else "∞"
                wd = "TRIPPED" if self.robot.esp32.watchdog_tripped else "OK"
                extra_line = f"Follow: {self.follow_status} ({self.follow_gap:.2f}m)\n" if self.mode == "follow" else ""
                self.telemetry_label.config(
                    text=(
                        f"{extra_line}"
                        f"Cov: {self.grid.explored_ratio()*100:.0f}%  Frontiers: {len(self.grid.frontiers)}  Scan: {self.robot.last_scan_ms:.2f}ms\n"
                        f"Sectors FL:{fl_txt}  F:{f_txt}  FR:{fr_txt} m\n"
                        f"L/R PWM: {self.robot.esp32.left.pwm:4d} / {self.robot.esp32.right.pwm:4d}  WD: {wd}\n"
                        f"Ticks:   {self.robot.esp32.left.ticks} / {self.robot.esp32.right.ticks}\n"
                        f"/imu gz={self.robot.imu_gyro_z:+.2f} ax={self.robot.imu_accel_x:+.2f}"
                    )
                )

                pc = self.pid_canvas
                pc.delete("all")
                pw = max(1, pc.winfo_width())
                ph = max(1, pc.winfo_height())
                pc.create_line(0, ph * 0.5, pw, ph * 0.5, fill="#334155")
                hist = self.robot.esp32.history
                if len(hist) > 1:
                    max_r = max(40.0, max(abs(x[0]) for x in hist) + 10.0)

                    def plot_series(idx: int, color: str, width: int = 1):
                        pts = []
                        for i, row in enumerate(hist):
                            px = (i / (len(hist) - 1)) * pw
                            py = ph * 0.5 - (row[idx] / max_r) * (ph * 0.42)
                            pts.extend((px, py))
                        pc.create_line(*pts, fill=color, width=width)

                    plot_series(0, "#38bdf8", 1)
                    plot_series(1, "#0ea5e9", 2)
                    plot_series(3, "#10b981", 2)

        def _loop(self):
            now = time.perf_counter()
            dt = min(0.05, now - self.last_tick)
            self.last_tick = now
            self._step(dt)
            self._render()
            self.root.after(16, self._loop)

    root = tk.Tk()
    AtlasDesktopApp(root)
    root.mainloop()


def main():
    parser = argparse.ArgumentParser(description="ATLAS Native Python Desktop Application")
    parser.add_argument("--world", choices=list(WORLDS.keys()), default="atlas_world")
    parser.add_argument("--mode", choices=["auto", "explore", "follow"], default=None)
    parser.add_argument("--follow", action="store_true", help="Launch directly in clean Follow Room following the character")
    parser.add_argument("--explore", action="store_true", help="Launch directly in autonomous field exploration")
    parser.add_argument("--auto", action="store_true", help="Launch directly in Start -> Finish auto run")
    parser.add_argument("--pattern", choices=["patrol", "figure8", "circle", "idle"], default="patrol")
    parser.add_argument("--follow-dist", type=float, default=0.95)
    parser.add_argument("--scan-rate", type=float, default=20.0)
    parser.add_argument("--headless", action="store_true", help="Run without opening a desktop window")
    args = parser.parse_args()

    mode = args.mode
    if args.follow:
        mode = "follow"
    elif args.explore:
        mode = "explore"
    elif args.auto:
        mode = "auto"

    if mode == "follow" and args.world == "atlas_world":
        args.world = "follow_room"

    if args.headless:
        run_headless_smoke(args.world, mode or "auto", args.scan_rate, args.pattern, args.follow_dist)
    else:
        launch_desktop_app(args.world, mode, args.scan_rate)


if __name__ == "__main__":
    main()
