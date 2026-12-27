#!/usr/bin/env python3
"""
ATLAS Native 3D Desktop Simulator — Single Resizable Window (MuJoCo + Tkinter UI)

Setup on Windows / macOS / Linux:
    pip install mujoco

Run:
    python python/atlas_3d.py
    python python/atlas_3d.py --world follow_room --mode follow --pattern figure8
    python python/atlas_3d.py --world warehouse --mode explore
    python python/atlas_3d.py --export-xml atlas.xml   # Export standalone MuJoCo XML
    python python/atlas_3d.py --headless --mode auto   # Validate MJCF XML without a window
"""
import argparse
from collections import deque
import math
import os
import random
import sys
import time
from typing import Deque, Dict, List, Optional, Tuple
import xml.etree.ElementTree as ET

_THIS_DIR = os.path.dirname(os.path.abspath(__file__))
if _THIS_DIR not in sys.path:
    sys.path.insert(0, _THIS_DIR)

from atlas_character import CHARACTER_RADIUS, CharacterState
from atlas_core import (
    OccupancyGrid,
    WHEEL_RADIUS,
    WHEEL_SEPARATION,
    astar_plan,
    build_box_bounds,
    compute_follow_command,
    compute_nav_command,
    compute_search_step_command,
    lidar_scan,
    min_obstacle_clearance,
    pick_best_frontier,
)
from atlas_worlds import CylinderDef, WORLDS, WorldDef

CASTER_RADIUS = 0.015
CASTER_X = 0.09
BODY_X = 0.26
BODY_Y = 0.18
BODY_Z = 0.07
BODY_OFFSET_Z = 0.045
WHEEL_W = 0.024
WHEEL_Y = WHEEL_SEPARATION * 0.5
LIDAR_OFFSET_Z = 0.105
LIDAR_RADIUS = 0.035
LIDAR_HEIGHT = 0.038

MAX_OFF_W = 1920
MAX_OFF_H = 1080
INIT_RENDER_W = 780
INIT_RENDER_H = 560
PHYSICS_SUBSTEPS = 8  # 8 * 0.004s = 32ms sim time per frame (~30 FPS, 1x real time)
MAX_WHEEL_RAD = 18.0  # 18 * 0.0325 = 0.585 m/s max speed (plenty of follow headroom)
WATCHDOG_SEC = 0.50
ENCODER_TICKS_PER_REV = 11 * 30 * 4


def _hex_to_rgba(hex_color: str, alpha: float = 1.0) -> str:
    h = hex_color.lstrip("#")
    if len(h) != 6:
        return f"0.5 0.5 0.5 {alpha:.2f}"
    r = int(h[0:2], 16) / 255.0
    g = int(h[2:4], 16) / 255.0
    b = int(h[4:6], 16) / 255.0
    return f"{r:.3f} {g:.3f} {b:.3f} {alpha:.2f}"


def _yaw_to_quat(yaw: float) -> Tuple[float, float, float, float]:
    half = yaw * 0.5
    return (math.cos(half), 0.0, 0.0, math.sin(half))


def _quat_to_yaw(qw: float, qx: float, qy: float, qz: float) -> float:
    return math.atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))


def build_mjcf_xml(
    world: WorldDef,
    start_xy: Tuple[float, float],
    finish_xy: Tuple[float, float],
    start_yaw: float,
    include_character: bool = False,
    char_xy: Tuple[float, float] = (0.2, -0.4),
    show_gates: bool = True,
    dynamic_obstacles: Optional[List[CylinderDef]] = None,
) -> str:
    """Build a stable, critically damped MuJoCo MJCF 3D world XML from a WorldDef."""
    is_clean = world.clean_style
    half_ground = world.extent * 0.55

    sky_top = "0.94 0.96 0.99" if is_clean else "0.18 0.24 0.34"
    sky_bot = "0.84 0.88 0.94" if is_clean else "0.08 0.11 0.16"
    floor_rgb1 = "0.95 0.96 0.98" if is_clean else "0.72 0.75 0.79"
    floor_rgb2 = "0.89 0.91 0.95" if is_clean else "0.66 0.69 0.73"
    headlight_diff = "0.75 0.75 0.75" if is_clean else "0.55 0.55 0.60"
    ambient = "0.45 0.46 0.48" if is_clean else "0.30 0.32 0.35"

    world_geoms: List[str] = []
    for b in world.boxes:
        rgba = _hex_to_rgba(b.color)
        world_geoms.append(
            f'    <geom name="{b.box_id}" type="box" '
            f'pos="{b.x:.3f} {b.y:.3f} {b.sz * 0.5:.3f}" '
            f'size="{b.sx * 0.5:.3f} {b.sy * 0.5:.3f} {b.sz * 0.5:.3f}" '
            f'rgba="{rgba}" friction="0.9 0.01 0.001" solref="0.02 1"/>'
        )
    for c in world.cylinders:
        rgba = _hex_to_rgba(c.color)
        world_geoms.append(
            f'    <geom name="{c.cyl_id}" type="cylinder" '
            f'pos="{c.x:.3f} {c.y:.3f} {c.length * 0.5:.3f}" '
            f'size="{c.radius:.3f} {c.length * 0.5:.3f}" '
            f'rgba="{rgba}" friction="0.9 0.01 0.001" solref="0.02 1"/>'
        )
    if dynamic_obstacles:
        for i, d in enumerate(dynamic_obstacles):
            rgba = _hex_to_rgba(d.color)
            world_geoms.append(
                f'    <geom name="dyn_obs_{i}" type="cylinder" '
                f'pos="{d.x:.3f} {d.y:.3f} {d.length * 0.5:.3f}" '
                f'size="{d.radius:.3f} {d.length * 0.5:.3f}" '
                f'rgba="{rgba}" friction="0.9 0.01 0.001" solref="0.02 1"/>'
            )

    gate_xml = ""
    if show_gates:
        sx, sy = start_xy
        fx, fy = finish_xy
        gate_xml = f"""
    <geom name="start_pad" type="cylinder" pos="{sx:.3f} {sy:.3f} 0.004"
          size="0.30 0.004" rgba="0.06 0.73 0.51 0.85" contype="0" conaffinity="0"/>
    <geom name="finish_pad" type="cylinder" pos="{fx:.3f} {fy:.3f} 0.004"
          size="0.32 0.004" rgba="0.96 0.62 0.04 0.85" contype="0" conaffinity="0"/>
    <geom name="finish_post_l" type="cylinder" pos="{fx - 0.34:.3f} {fy:.3f} 0.35"
          size="0.025 0.35" rgba="0.15 0.17 0.22 1" contype="0" conaffinity="0"/>
    <geom name="finish_post_r" type="cylinder" pos="{fx + 0.34:.3f} {fy:.3f} 0.35"
          size="0.025 0.35" rgba="0.15 0.17 0.22 1" contype="0" conaffinity="0"/>
    <geom name="finish_bar" type="box" pos="{fx:.3f} {fy:.3f} 0.70"
          size="0.37 0.028 0.045" rgba="0.96 0.62 0.04 1" contype="0" conaffinity="0"/>
"""

    char_xml = ""
    if include_character:
        cx, cy = char_xy
        char_xml = f"""
    <body name="character" mocap="true" pos="{cx:.3f} {cy:.3f} 0">
      <geom name="char_collider" type="cylinder" pos="0 0 0.45" size="{CHARACTER_RADIUS:.3f} 0.45"
            rgba="0.49 0.23 0.93 0.0" contype="1" conaffinity="1" solref="0.02 1"/>
      <geom name="char_leg_l" type="capsule" fromto="0 0.09 0.06 0 0.09 0.68" size="0.065"
            rgba="0.18 0.22 0.32 1" contype="0" conaffinity="0"/>
      <geom name="char_leg_r" type="capsule" fromto="0 -0.09 0.06 0 -0.09 0.68" size="0.065"
            rgba="0.18 0.22 0.32 1" contype="0" conaffinity="0"/>
      <geom name="char_torso" type="box" pos="0 0 0.96" size="0.11 0.19 0.28"
            rgba="0.49 0.23 0.93 1" contype="0" conaffinity="0"/>
      <geom name="char_arm_l" type="capsule" fromto="0 0.25 0.78 0 0.25 1.18" size="0.045"
            rgba="0.42 0.18 0.85 1" contype="0" conaffinity="0"/>
      <geom name="char_arm_r" type="capsule" fromto="0 -0.25 0.78 0 -0.25 1.18" size="0.045"
            rgba="0.42 0.18 0.85 1" contype="0" conaffinity="0"/>
      <geom name="char_head" type="sphere" pos="0 0 1.38" size="0.12"
            rgba="0.96 0.80 0.66 1" contype="0" conaffinity="0"/>
      <geom name="char_nose" type="sphere" pos="0.11 0 1.38" size="0.025"
            rgba="0.20 0.18 0.22 1" contype="0" conaffinity="0"/>
    </body>
"""

    qw, qx, qy, qz = _yaw_to_quat(start_yaw)
    sx, sy = start_xy
    caster_z = -(WHEEL_RADIUS - CASTER_RADIUS)
    spawn_z = WHEEL_RADIUS + 0.0005

    xml = f"""<mujoco model="atlas_{world.world_id}">
  <compiler angle="degree" coordinate="local"/>
  <option timestep="0.004" gravity="0 0 -9.81" integrator="implicitfast"/>

  <visual>
    <global offwidth="{MAX_OFF_W}" offheight="{MAX_OFF_H}"/>
    <headlight diffuse="{headlight_diff}" ambient="{ambient}" specular="0.2 0.2 0.2"/>
    <quality shadowsize="2048"/>
  </visual>

  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1="{sky_top}" rgb2="{sky_bot}" width="512" height="512"/>
    <texture name="grid" type="2d" builtin="checker" rgb1="{floor_rgb1}" rgb2="{floor_rgb2}" width="512" height="512"/>
    <material name="floor_mat" texture="grid" texrepeat="{max(6, int(world.extent * 2))} {max(6, int(world.extent * 2))}" reflectance="0.04"/>
  </asset>

  <worldbody>
    <light pos="0 0 6.5" dir="0.15 -0.15 -1" diffuse="0.95 0.96 0.98" specular="0.3 0.3 0.3" castshadow="true"/>
    <light pos="-3 3 5" dir="0.4 -0.4 -1" diffuse="0.35 0.38 0.42" castshadow="false"/>

    <geom name="floor" type="plane" size="{half_ground:.2f} {half_ground:.2f} 0.1"
          material="floor_mat" friction="1.0 0.005 0.001" solref="0.02 1"/>

{chr(10).join(world_geoms)}
{gate_xml}
{char_xml}

    <!-- ATLAS Differential-Drive Robot (critically damped wheels + armature) -->
    <body name="atlas_base" pos="{sx:.3f} {sy:.3f} {spawn_z:.4f}" quat="{qw:.5f} {qx:.5f} {qy:.5f} {qz:.5f}">
      <freejoint name="atlas_free"/>

      <geom name="chassis" type="box" pos="0 0 {BODY_OFFSET_Z:.3f}"
            size="{BODY_X * 0.5:.3f} {BODY_Y * 0.5:.3f} {BODY_Z * 0.5:.3f}"
            rgba="0.10 0.32 0.80 1" mass="1.8" solref="0.02 1"/>

      <geom name="nose_bar" type="box" pos="{BODY_X * 0.5 + 0.003:.3f} 0 {BODY_OFFSET_Z:.3f}"
            size="0.006 {BODY_Y * 0.36:.3f} 0.012"
            rgba="0.13 0.83 0.93 1" contype="0" conaffinity="0"/>

      <geom name="lidar_base" type="cylinder" pos="0 0 {LIDAR_OFFSET_Z - 0.012:.3f}"
            size="{LIDAR_RADIUS + 0.004:.3f} 0.010"
            rgba="0.12 0.14 0.18 1" contype="0" conaffinity="0"/>
      <geom name="lidar_puck" type="cylinder" pos="0 0 {LIDAR_OFFSET_Z:.3f}"
            size="{LIDAR_RADIUS:.3f} {LIDAR_HEIGHT * 0.5:.3f}"
            rgba="0.86 0.15 0.15 1" mass="0.15" contype="0" conaffinity="0"/>

      <geom name="front_caster" type="sphere" pos="{CASTER_X:.3f} 0 {caster_z:.4f}"
            size="{CASTER_RADIUS:.3f}" rgba="0.25 0.28 0.34 1"
            mass="0.03" friction="0.0 0.0 0.0" solref="0.02 1"/>
      <geom name="back_caster" type="sphere" pos="{-CASTER_X:.3f} 0 {caster_z:.4f}"
            size="{CASTER_RADIUS:.3f}" rgba="0.25 0.28 0.34 1"
            mass="0.03" friction="0.0 0.0 0.0" solref="0.02 1"/>

      <body name="left_wheel" pos="0 {WHEEL_Y:.3f} 0">
        <joint name="left_wheel_j" type="hinge" axis="0 1 0" damping="0.01" armature="0.004"/>
        <geom name="left_wheel_g" type="cylinder" size="{WHEEL_RADIUS:.4f} {WHEEL_W * 0.5:.4f}"
              euler="90 0 0" rgba="0.10 0.11 0.14 1" mass="0.15"
              friction="1.2 0.005 0.001" solref="0.02 1"/>
        <geom name="left_hub" type="box" pos="0 {WHEEL_W * 0.52:.4f} 0"
              size="0.016 0.002 0.006" rgba="0.85 0.88 0.92 1" contype="0" conaffinity="0"/>
      </body>

      <body name="right_wheel" pos="0 {-WHEEL_Y:.3f} 0">
        <joint name="right_wheel_j" type="hinge" axis="0 1 0" damping="0.01" armature="0.004"/>
        <geom name="right_wheel_g" type="cylinder" size="{WHEEL_RADIUS:.4f} {WHEEL_W * 0.5:.4f}"
              euler="90 0 0" rgba="0.10 0.11 0.14 1" mass="0.15"
              friction="1.2 0.005 0.001" solref="0.02 1"/>
        <geom name="right_hub" type="box" pos="0 {-WHEEL_W * 0.52:.4f} 0"
              size="0.016 0.002 0.006" rgba="0.85 0.88 0.92 1" contype="0" conaffinity="0"/>
      </body>
    </body>
  </worldbody>

  <actuator>
    <velocity name="left_motor" joint="left_wheel_j" kv="0.35" forcerange="-1.2 1.2" ctrlrange="-{MAX_WHEEL_RAD:.0f} {MAX_WHEEL_RAD:.0f}"/>
    <velocity name="right_motor" joint="right_wheel_j" kv="0.35" forcerange="-1.2 1.2" ctrlrange="-{MAX_WHEEL_RAD:.0f} {MAX_WHEEL_RAD:.0f}"/>
  </actuator>
</mujoco>
"""
    ET.fromstring(xml)
    return xml


def _append_overlays(
    mujoco,
    np,
    scn,
    hits: List[Tuple[float, float]],
    path: List[Tuple[float, float]],
    robot_xy: Tuple[float, float],
    char_xy: Optional[Tuple[float, float]],
    show_lidar: bool,
    show_rays: bool,
    show_path: bool,
) -> None:
    """Append lidar rays, hit dots, A* path beads, and the follow tether onto an MjvScene."""
    identity = np.eye(3, dtype=np.float64).ravel()
    z_lidar = LIDAR_OFFSET_Z + WHEEL_RADIUS

    if show_rays and hits:
        ray_step = max(1, len(hits) // 24)
        p_origin = np.array([robot_xy[0], robot_xy[1], z_lidar], dtype=np.float64)
        ray_rgba = np.array([0.06, 0.73, 0.85, 0.28], dtype=np.float64)
        for i in range(0, len(hits), ray_step):
            if scn.ngeom >= scn.maxgeom:
                return
            hx, hy = hits[i]
            geom = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(
                geom,
                mujoco.mjtGeom.mjGEOM_CAPSULE,
                np.zeros(3, dtype=np.float64),
                np.zeros(3, dtype=np.float64),
                identity,
                ray_rgba,
            )
            p_hit = np.array([hx, hy, z_lidar], dtype=np.float64)
            mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.004, p_origin, p_hit)
            scn.ngeom += 1

    if show_lidar and hits:
        step = max(1, len(hits) // 60)
        dot_size = np.array([0.024, 0.024, 0.024], dtype=np.float64)
        dot_rgba = np.array([0.13, 0.83, 0.93, 0.92], dtype=np.float64)
        for i in range(0, len(hits), step):
            if scn.ngeom >= scn.maxgeom:
                return
            hx, hy = hits[i]
            geom = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(
                geom,
                mujoco.mjtGeom.mjGEOM_SPHERE,
                dot_size,
                np.array([hx, hy, z_lidar], dtype=np.float64),
                identity,
                dot_rgba,
            )
            scn.ngeom += 1

    if show_path and path:
        wp_size = np.array([0.035, 0.035, 0.012], dtype=np.float64)
        wp_rgba = np.array([0.06, 0.73, 0.51, 0.95], dtype=np.float64)
        for wx, wy in path[:: max(1, len(path) // 30)]:
            if scn.ngeom >= scn.maxgeom:
                return
            geom = scn.geoms[scn.ngeom]
            mujoco.mjv_initGeom(
                geom,
                mujoco.mjtGeom.mjGEOM_CYLINDER,
                wp_size,
                np.array([wx, wy, 0.025], dtype=np.float64),
                identity,
                wp_rgba,
            )
            scn.ngeom += 1

    if char_xy is not None and scn.ngeom < scn.maxgeom:
        geom = scn.geoms[scn.ngeom]
        mujoco.mjv_initGeom(
            geom,
            mujoco.mjtGeom.mjGEOM_CAPSULE,
            np.zeros(3, dtype=np.float64),
            np.zeros(3, dtype=np.float64),
            identity,
            np.array([0.49, 0.23, 0.93, 0.90], dtype=np.float64),
        )
        p1 = np.array([robot_xy[0], robot_xy[1], 0.14], dtype=np.float64)
        p2 = np.array([char_xy[0], char_xy[1], 0.85], dtype=np.float64)
        mujoco.mjv_connector(geom, mujoco.mjtGeom.mjGEOM_CAPSULE, 0.016, p1, p2)
        scn.ngeom += 1


class Atlas3DApp:
    """Single resizable/maximizable MuJoCo 3D + full ATLAS dashboard window."""

    def __init__(
        self,
        world_id: str = "atlas_world",
        start_mode: str = "idle",
        pattern: str = "patrol",
        follow_dist: float = 0.95,
        scan_rate_hz: float = 20.0,
    ) -> None:
        try:
            import mujoco
            import numpy as np
        except ImportError:
            print("MuJoCo is not installed yet. Run:")
            print("    pip install mujoco")
            sys.exit(1)

        import tkinter as tk
        from tkinter import ttk

        self.mujoco = mujoco
        self.np = np
        self.tk = tk
        self.ttk = ttk

        self.world_id = world_id
        self.mode = start_mode
        self.pattern = pattern
        self.follow_dist = follow_dist
        self.char_speed = 0.22
        self.max_speed = 0.28
        self.scan_rate_hz = scan_rate_hz
        self.paused = False
        self.fullscreen = False
        self.cam_mode = "orbit"  # orbit | follow | top
        self.map_click_mode = "finish"  # start | finish | walk
        self.watchdog_test = False
        self.watchdog_tripped = False
        self.last_cmd_time = 0.0
        self.last_scan_ms = 0.0
        self.show_lidar = True
        self.show_rays = True
        self.show_path = True
        self.status_text = "Ready — click Auto Run, Explore, Follow, or drive with WASD / Arrows"
        self.follow_status = "idle"
        self.follow_gap = 0.0
        self.total_dist = 0.0
        self.run_start = 0.0
        self.best_times: Dict[str, float] = {}
        self.dynamic_obstacles: List[CylinderDef] = []
        self.held_keys = set()
        self.trail: List[Tuple[float, float]] = []
        self.rpm_hist: Deque[Tuple[float, float, float, float]] = deque(maxlen=90)
        self._last_xy: Optional[Tuple[float, float]] = None
        self._progress_xy: Optional[Tuple[float, float]] = None
        self._progress_t = 0.0
        self._blocked_t = 0.0
        self.auto_searching = False
        self._wander_angle = 0.0
        self._wander_until = 0.0
        self._last_replan_t = 0.0
        self._search_frontier: Optional[Tuple[float, float]] = None
        self._follow_detour: List[Tuple[float, float]] = []
        self._follow_blocked_t = 0.0
        self._follow_detour_t = 0.0
        self._rng = random.Random()
        self._last_ui = 0.0
        self._photo = None
        self._map_photo = None
        self._map_dirty = True
        self._drag_xy: Optional[Tuple[int, int]] = None
        self._render_w = INIT_RENDER_W
        self._render_h = INIT_RENDER_H
        self._resize_job = None
        self._pending_size: Optional[Tuple[int, int]] = None
        self.left_ticks = 0.0
        self.right_ticks = 0.0
        self.start_point: Tuple[float, float] = WORLDS[world_id].start
        self.finish_point: Tuple[float, float] = WORLDS[world_id].finish

        self.model = None
        self.data = None
        self.renderer = None
        self.cam = mujoco.MjvCamera()
        self.cam.type = mujoco.mjtCamera.mjCAMERA_FREE

        self._build_ui()
        self.load_world(world_id, start_mode=start_mode)
        self._bind_keys()
        self.root.protocol("WM_DELETE_WINDOW", self.on_close)
        self.root.after(20, self._tick)
        self.root.mainloop()

    def _build_ui(self) -> None:
        tk = self.tk
        ttk = self.ttk

        self.root = tk.Tk()
        self.root.title("ATLAS 3D Simulator")
        self.root.configure(bg="#0f172a")
        self.root.geometry("1120x620")
        self.root.minsize(920, 540)
        self.root.resizable(True, True)

        style = ttk.Style(self.root)
        try:
            style.theme_use("clam")
        except Exception:
            pass
        style.configure("TNotebook", background="#0f172a", borderwidth=0)
        style.configure("TNotebook.Tab", background="#1e293b", foreground="#cbd5e1", padding=(10, 4))
        style.map("TNotebook.Tab", background=[("selected", "#0284c7")], foreground=[("selected", "#ffffff")])

        main = tk.Frame(self.root, bg="#0f172a")
        main.pack(fill=tk.BOTH, expand=True)

        # LEFT: Expanding 3D MuJoCo viewport (fills maximize/fullscreen cleanly!)
        self.left_frame = tk.Frame(main, bg="#020617")
        self.left_frame.pack(side=tk.LEFT, fill=tk.BOTH, expand=True, padx=(8, 4), pady=8)

        self.view_canvas = tk.Canvas(
            self.left_frame,
            width=INIT_RENDER_W,
            height=INIT_RENDER_H,
            bg="#020617",
            highlightthickness=0,
        )
        self.view_canvas.pack(fill=tk.BOTH, expand=True)
        self._img_item = self.view_canvas.create_image(
            INIT_RENDER_W // 2, INIT_RENDER_H // 2, anchor="center"
        )
        self.view_canvas.bind("<Configure>", self._on_canvas_resize)

        hint = tk.Label(
            self.left_frame,
            text="Drag: orbit · Scroll: zoom · WASD/Arrows: drive · Space: stop · F11: fullscreen",
            bg="#020617",
            fg="#94a3b8",
            font=("Segoe UI", 8),
        )
        hint.place(x=10, rely=1.0, y=-22)

        self.view_canvas.bind("<ButtonPress-1>", self._on_drag_start)
        self.view_canvas.bind("<B1-Motion>", self._on_drag_move)
        self.view_canvas.bind("<MouseWheel>", self._on_wheel)
        self.view_canvas.bind("<Button-4>", lambda _e: self._zoom(-0.6))
        self.view_canvas.bind("<Button-5>", lambda _e: self._zoom(0.6))

        # RIGHT: Fixed-width tabbed Control Sidebar
        side = tk.Frame(main, bg="#0f172a", width=310)
        side.pack(side=tk.RIGHT, fill=tk.Y, padx=(4, 8), pady=8)
        side.pack_propagate(False)

        # Header + Maximize/Fullscreen toggle
        hdr = tk.Frame(side, bg="#0f172a")
        hdr.pack(fill=tk.X, pady=(0, 6))
        hdr_top = tk.Frame(hdr, bg="#0f172a")
        hdr_top.pack(fill=tk.X)
        tk.Label(hdr_top, text="ATLAS 3D", bg="#0f172a", fg="#f8fafc", font=("Segoe UI", 14, "bold")).pack(
            side=tk.LEFT
        )
        self.fs_btn = tk.Button(
            hdr_top, text="Fullscreen", bg="#334155", fg="#f1f5f9", relief=tk.FLAT,
            font=("Segoe UI", 8, "bold"), command=self.toggle_fullscreen
        )
        self.fs_btn.pack(side=tk.RIGHT, ipadx=6, ipady=2)

        self.status_lbl = tk.Label(
            hdr, text=self.status_text, bg="#0f172a", fg="#38bdf8",
            font=("Segoe UI", 8), wraplength=296, justify="left"
        )
        self.status_lbl.pack(anchor="w", pady=(2, 0))

        # Room selector always visible
        w_sec = tk.Frame(side, bg="#1e293b", padx=9, pady=6)
        w_sec.pack(fill=tk.X, pady=(0, 6))
        tk.Label(w_sec, text="ROOM / WORLD", bg="#1e293b", fg="#94a3b8", font=("Segoe UI", 8, "bold")).pack(anchor="w")
        self.world_var = tk.StringVar(value=self.world_id)
        combo = ttk.Combobox(w_sec, textvariable=self.world_var, values=list(WORLDS.keys()), state="readonly")
        combo.pack(fill=tk.X, pady=(3, 0))
        combo.bind("<<ComboboxSelected>>", lambda _e: self.load_world(self.world_var.get(), start_mode="idle"))

        # Tabbed workspace (Drive | Map | PID) so every feature fits cleanly without scrolling
        nb = ttk.Notebook(side)
        nb.pack(fill=tk.BOTH, expand=True)

        drive_tab = tk.Frame(nb, bg="#0f172a")
        map_tab = tk.Frame(nb, bg="#0f172a")
        pid_tab = tk.Frame(nb, bg="#0f172a")
        nb.add(drive_tab, text="Drive")
        nb.add(map_tab, text="Map / SLAM")
        nb.add(pid_tab, text="PID / Safety")

        def section(parent, title: str):
            f = tk.Frame(parent, bg="#1e293b", padx=8, pady=6)
            f.pack(fill=tk.X, pady=(6, 0))
            tk.Label(f, text=title, bg="#1e293b", fg="#94a3b8", font=("Segoe UI", 8, "bold")).pack(anchor="w")
            return f

        # ----- TAB 1: DRIVE -----
        m_sec = section(drive_tab, "MISSIONS")
        r1 = tk.Frame(m_sec, bg="#1e293b")
        r1.pack(fill=tk.X, pady=(3, 3))
        tk.Button(
            r1, text="Auto Run", bg="#059669", fg="white", relief=tk.FLAT,
            font=("Segoe UI", 9, "bold"), command=self.start_auto
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=3, padx=(0, 2))
        tk.Button(
            r1, text="Explore", bg="#0e7490", fg="white", relief=tk.FLAT,
            font=("Segoe UI", 9, "bold"), command=self.start_explore
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=3, padx=(2, 0))

        r2 = tk.Frame(m_sec, bg="#1e293b")
        r2.pack(fill=tk.X, pady=(0, 3))
        tk.Button(
            r2, text="Follow Person", bg="#7c3aed", fg="white", relief=tk.FLAT,
            font=("Segoe UI", 9, "bold"), command=self.start_follow
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=3, padx=(0, 2))
        self.pause_btn = tk.Button(
            r2, text="Pause", bg="#334155", fg="#f1f5f9", relief=tk.FLAT,
            font=("Segoe UI", 9, "bold"), command=self.toggle_pause
        )
        self.pause_btn.pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=3, padx=(2, 0))

        r3 = tk.Frame(m_sec, bg="#1e293b")
        r3.pack(fill=tk.X)
        tk.Button(
            r3, text="Stop", bg="#b91c1c", fg="white", relief=tk.FLAT,
            font=("Segoe UI", 9, "bold"), command=self.stop_all
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=2, padx=(0, 2))
        tk.Button(
            r3, text="Reset", bg="#475569", fg="white", relief=tk.FLAT,
            font=("Segoe UI", 9, "bold"), command=self.reset_robot
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, ipady=2, padx=(2, 0))

        # Follow controls
        f_sec = section(drive_tab, "FOLLOW CHARACTER")
        pat_row = tk.Frame(f_sec, bg="#1e293b")
        pat_row.pack(fill=tk.X, pady=(3, 3))
        for label, pat in [("Patrol", "patrol"), ("Fig-8", "figure8"), ("Circle", "circle"), ("Click", "click"), ("Hold", "idle")]:
            tk.Button(
                pat_row, text=label, bg="#334155", fg="#e2e8f0", relief=tk.FLAT,
                font=("Segoe UI", 7, "bold"), command=lambda p=pat: self.set_pattern(p)
            ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=1, ipady=2)

        dist_scale = tk.Scale(
            f_sec, from_=0.6, to=2.0, resolution=0.05, orient=tk.HORIZONTAL,
            label="Follow Distance (m)", bg="#1e293b", fg="#cbd5e1",
            highlightthickness=0, troughcolor="#0f172a", font=("Segoe UI", 7),
            command=lambda v: setattr(self, "follow_dist", float(v))
        )
        dist_scale.set(self.follow_dist)
        dist_scale.pack(fill=tk.X)

        spd_scale = tk.Scale(
            f_sec, from_=0.10, to=0.45, resolution=0.02, orient=tk.HORIZONTAL,
            label="Walk Speed (m/s)", bg="#1e293b", fg="#cbd5e1",
            highlightthickness=0, troughcolor="#0f172a", font=("Segoe UI", 7),
            command=lambda v: setattr(self, "char_speed", float(v))
        )
        spd_scale.set(self.char_speed)
        spd_scale.pack(fill=tk.X)

        # Manual drive + speed
        d_sec = section(drive_tab, "MANUAL DRIVE (HOLD) & OBSTACLES")
        pad = tk.Frame(d_sec, bg="#1e293b")
        pad.pack(pady=(2, 3))

        def hold_btn(text, r, c, key, bg="#334155"):
            b = tk.Button(pad, text=text, width=7, bg=bg, fg="white", relief=tk.FLAT, font=("Segoe UI", 8, "bold"))
            b.grid(row=r, column=c, padx=2, pady=1)
            b.bind("<ButtonPress-1>", lambda _e: self._start_manual_key(key))
            b.bind("<ButtonRelease-1>", lambda _e: self.held_keys.discard(key))

        hold_btn("▲ Fwd", 0, 1, "fwd")
        hold_btn("◀ Left", 1, 0, "left")
        tk.Button(
            pad, text="■ Stop", width=7, bg="#991b1b", fg="white", relief=tk.FLAT,
            font=("Segoe UI", 8, "bold"), command=self.stop_all
        ).grid(row=1, column=1, padx=2, pady=1)
        hold_btn("Right ▶", 1, 2, "right")
        hold_btn("▼ Back", 2, 1, "back")

        obs_row = tk.Frame(d_sec, bg="#1e293b")
        obs_row.pack(fill=tk.X, pady=(2, 0))
        tk.Button(
            obs_row, text="Drop Obstacle", bg="#be123c", fg="white", relief=tk.FLAT,
            font=("Segoe UI", 8, "bold"), command=self.drop_obstacle_ahead
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(0, 2), ipady=2)
        tk.Button(
            obs_row, text="Clear Obs", bg="#475569", fg="white", relief=tk.FLAT,
            font=("Segoe UI", 8, "bold"), command=self.clear_obstacles
        ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=(2, 0), ipady=2)

        # Camera modes
        c_sec = section(drive_tab, "CAMERA VIEW")
        cam_row = tk.Frame(c_sec, bg="#1e293b")
        cam_row.pack(fill=tk.X, pady=(3, 0))
        for label, cm in [("Orbit", "orbit"), ("Follow Cam", "follow"), ("Top View", "top")]:
            tk.Button(
                cam_row, text=label, bg="#334155", fg="#e2e8f0", relief=tk.FLAT,
                font=("Segoe UI", 8, "bold"), command=lambda m=cm: self.set_camera_mode(m)
            ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=1, ipady=2)

        # Live Telemetry
        t_sec = section(drive_tab, "TELEMETRY")
        self.telem_lbl = tk.Label(
            t_sec, text="", bg="#0f172a", fg="#e2e8f0",
            font=("Consolas", 8), justify="left", anchor="w", padx=6, pady=4
        )
        self.telem_lbl.pack(fill=tk.X, pady=(2, 0))

        # ----- TAB 2: MAP / SLAM -----
        mm_sec = section(map_tab, "CLICK MAP TO PLACE FLAGS / WALK")
        mode_row = tk.Frame(mm_sec, bg="#1e293b")
        mode_row.pack(fill=tk.X, pady=(3, 2))
        self.map_mode_btns = {}
        for label, key, active_bg in [
            ("Set Start", "start", "#059669"),
            ("Set Finish", "finish", "#d97706"),
            ("Walk Person", "walk", "#7c3aed"),
        ]:
            b = tk.Button(
                mode_row, text=label, bg=(active_bg if self.map_click_mode == key else "#334155"),
                fg="white", relief=tk.FLAT, font=("Segoe UI", 8, "bold"),
                command=lambda k=key: self.set_map_click_mode(k),
            )
            b.pack(side=tk.LEFT, fill=tk.X, expand=True, padx=1, ipady=2)
            self.map_mode_btns[key] = (b, active_bg)

        self.map_canvas = tk.Canvas(mm_sec, width=260, height=260, bg="#020617", highlightthickness=1, highlightbackground="#334155")
        self.map_canvas.pack(pady=(3, 3))
        self.map_canvas.bind("<Button-1>", self._on_map_click)

        ov_sec = section(map_tab, "3D OVERLAYS & LIDAR RATE")
        row_v = tk.Frame(ov_sec, bg="#1e293b")
        row_v.pack(fill=tk.X)
        self.rays_var = tk.BooleanVar(value=True)
        self.lidar_var = tk.BooleanVar(value=True)
        self.path_var = tk.BooleanVar(value=True)
        tk.Checkbutton(
            row_v, text="Rays", variable=self.rays_var, bg="#1e293b", fg="#e2e8f0",
            selectcolor="#0f172a", activebackground="#1e293b",
            command=lambda: setattr(self, "show_rays", self.rays_var.get())
        ).pack(side=tk.LEFT)
        tk.Checkbutton(
            row_v, text="Dots", variable=self.lidar_var, bg="#1e293b", fg="#e2e8f0",
            selectcolor="#0f172a", activebackground="#1e293b",
            command=lambda: setattr(self, "show_lidar", self.lidar_var.get())
        ).pack(side=tk.LEFT, padx=4)
        tk.Checkbutton(
            row_v, text="Path", variable=self.path_var, bg="#1e293b", fg="#e2e8f0",
            selectcolor="#0f172a", activebackground="#1e293b",
            command=lambda: setattr(self, "show_path", self.path_var.get())
        ).pack(side=tk.LEFT)

        hz_row = tk.Frame(ov_sec, bg="#1e293b")
        hz_row.pack(fill=tk.X, pady=(4, 2))
        for hz in (10, 20, 30):
            tk.Button(
                hz_row, text=f"{hz} Hz", bg="#334155", fg="#e2e8f0", relief=tk.FLAT,
                font=("Segoe UI", 8, "bold"), command=lambda h=hz: self.set_scan_rate(h)
            ).pack(side=tk.LEFT, fill=tk.X, expand=True, padx=1, ipady=2)

        tk.Button(
            ov_sec, text="Export ROS 2 Map (.pgm + .yaml)", bg="#0284c7", fg="white",
            relief=tk.FLAT, font=("Segoe UI", 8, "bold"), command=self.export_map
        ).pack(fill=tk.X, pady=(4, 0), ipady=3)

        sec_box = section(map_tab, "6-SECTOR CLEARANCE")
        self.sector_lbl = tk.Label(
            sec_box, text="", bg="#0f172a", fg="#e2e8f0",
            font=("Consolas", 8), justify="left", anchor="w", padx=6, pady=4
        )
        self.sector_lbl.pack(fill=tk.X, pady=(2, 0))

        # ----- TAB 3: PID / SAFETY -----
        p_sec = section(pid_tab, "WHEEL RPM (TARGET vs ACTUAL)")
        self.pid_canvas = tk.Canvas(p_sec, width=260, height=130, bg="#020617", highlightthickness=1, highlightbackground="#334155")
        self.pid_canvas.pack(pady=(4, 4))
        self.pid_lbl = tk.Label(
            p_sec, text="", bg="#0f172a", fg="#e2e8f0",
            font=("Consolas", 8), justify="left", anchor="w", padx=6, pady=4
        )
        self.pid_lbl.pack(fill=tk.X)

        sp_sec = section(pid_tab, "SPEED & SAFETY WATCHDOG")
        max_spd_scale = tk.Scale(
            sp_sec, from_=0.12, to=0.42, resolution=0.02, orient=tk.HORIZONTAL,
            label="Max Auto Speed (m/s)", bg="#1e293b", fg="#cbd5e1",
            highlightthickness=0, troughcolor="#0f172a", font=("Segoe UI", 7),
            command=lambda v: setattr(self, "max_speed", float(v))
        )
        max_spd_scale.set(self.max_speed)
        max_spd_scale.pack(fill=tk.X, pady=(2, 6))

        self.wd_btn = tk.Button(
            sp_sec, text="Kill /cmd_vel (Test Watchdog)", bg="#9f1239", fg="white",
            relief=tk.FLAT, font=("Segoe UI", 8, "bold"), command=self.toggle_watchdog
        )
        self.wd_btn.pack(fill=tk.X, ipady=4)
        self.wd_lbl = tk.Label(
            sp_sec, text="Watchdog: OK (500ms timeout)", bg="#1e293b", fg="#34d399",
            font=("Segoe UI", 8, "bold")
        )
        self.wd_lbl.pack(anchor="w", pady=(4, 0))

    def _bind_keys(self) -> None:
        keymap = {
            "w": "fwd", "W": "fwd", "Up": "fwd",
            "s": "back", "S": "back", "Down": "back",
            "a": "left", "A": "left", "Left": "left",
            "d": "right", "D": "right", "Right": "right",
        }
        for sym, key in keymap.items():
            self.root.bind(f"<KeyPress-{sym}>", lambda _e, k=key: self._start_manual_key(k))
            self.root.bind(f"<KeyRelease-{sym}>", lambda _e, k=key: self.held_keys.discard(k))
        self.root.bind("<space>", lambda _e: self.stop_all())
        self.root.bind("<F11>", lambda _e: self.toggle_fullscreen())
        self.root.bind("<Escape>", lambda _e: self.set_fullscreen(False))

    def toggle_fullscreen(self) -> None:
        self.set_fullscreen(not self.fullscreen)

    def set_fullscreen(self, enabled: bool) -> None:
        self.fullscreen = enabled
        self.root.attributes("-fullscreen", enabled)
        self.fs_btn.config(text="Exit Full" if enabled else "Fullscreen")

    def _on_canvas_resize(self, evt) -> None:
        w = max(320, min(MAX_OFF_W, (int(evt.width) // 2) * 2))
        h = max(240, min(MAX_OFF_H, (int(evt.height) // 2) * 2))
        self.view_canvas.coords(self._img_item, evt.width // 2, evt.height // 2)
        if abs(w - self._render_w) < 12 and abs(h - self._render_h) < 12:
            return
        self._pending_size = (w, h)
        if self._resize_job is not None:
            self.root.after_cancel(self._resize_job)
        self._resize_job = self.root.after(180, self._apply_resize)

    def _apply_resize(self) -> None:
        self._resize_job = None
        if not self._pending_size or self.model is None:
            return
        w, h = self._pending_size
        self._pending_size = None
        if self.renderer is not None:
            try:
                self.renderer.close()
            except Exception:
                pass
        self._render_w = w
        self._render_h = h
        self.renderer = self.mujoco.Renderer(self.model, height=h, width=w)

    def _start_manual_key(self, key: str) -> None:
        self.paused = False
        self.pause_btn.config(text="Pause")
        self.mode = "manual"
        self.goal = None
        self.path = []
        self.held_keys.add(key)

    def _on_drag_start(self, evt) -> None:
        self._drag_xy = (evt.x, evt.y)

    def _on_drag_move(self, evt) -> None:
        if self._drag_xy is None:
            return
        dx = evt.x - self._drag_xy[0]
        dy = evt.y - self._drag_xy[1]
        self._drag_xy = (evt.x, evt.y)
        self.cam_mode = "orbit"
        self.cam.azimuth -= dx * 0.35
        self.cam.elevation = max(-89.0, min(-5.0, self.cam.elevation - dy * 0.30))

    def _on_wheel(self, evt) -> None:
        self._zoom(-0.6 if evt.delta > 0 else 0.6)

    def _zoom(self, delta: float) -> None:
        self.cam.distance = max(1.6, min(24.0, self.cam.distance + delta))

    def set_camera_mode(self, cam_mode: str) -> None:
        self.cam_mode = cam_mode
        if cam_mode == "top":
            self.cam.lookat[:] = [0.0, 0.0, 0.0]
            self.cam.elevation = -88.0
            self.cam.distance = max(6.0, self.world.extent * 1.08)
        elif cam_mode == "orbit":
            self.cam.elevation = -38.0
            self.cam.azimuth = 135.0
            self.cam.distance = max(5.2, self.world.extent * 0.90)

    def set_scan_rate(self, hz: int) -> None:
        self.scan_rate_hz = float(hz)
        self.status_text = f"Lidar scan rate set to {hz} Hz"

    def toggle_watchdog(self) -> None:
        self.watchdog_test = not self.watchdog_test
        self.wd_btn.config(
            text="Resume from Watchdog" if self.watchdog_test else "Kill /cmd_vel (Test Watchdog)"
        )
        if not self.watchdog_test:
            self.last_cmd_time = self.data.time
            self.watchdog_tripped = False

    def export_map(self) -> None:
        out_dir = os.path.join(_THIS_DIR, "maps")
        os.makedirs(out_dir, exist_ok=True)
        pgm = os.path.join(out_dir, f"{self.world_id}_map.pgm")
        yml = os.path.join(out_dir, f"{self.world_id}_map.yaml")
        self.grid.export_pgm_yaml(pgm, yml)
        self.status_text = f"Exported map -> python/maps/{self.world_id}_map.pgm + .yaml"

    def set_map_click_mode(self, mode: str) -> None:
        self.map_click_mode = mode
        for key, (btn, active_bg) in self.map_mode_btns.items():
            btn.config(bg=active_bg if key == mode else "#334155")
        labels = {
            "start": "Click map to move the 3D Start pad",
            "finish": "Click map to move the 3D Finish gate",
            "walk": "Click map to walk the 3D character there",
        }
        self.status_text = labels.get(mode, "")

    def _rebuild_model(self, keep_pose: bool = False, show_gates: Optional[bool] = None) -> None:
        saved_pose = self.get_pose() if (keep_pose and self.data is not None) else None
        saved_time = float(self.data.time) if (keep_pose and self.data is not None) else 0.0
        if self.renderer is not None:
            try:
                self.renderer.close()
            except Exception:
                pass
            self.renderer = None

        gates_visible = (not self.show_char or self.mode == "auto") if show_gates is None else show_gates
        xml = build_mjcf_xml(
            self.world,
            self.start_point,
            self.finish_point,
            self.start_yaw,
            include_character=self.show_char,
            char_xy=(self.char.x, self.char.y),
            show_gates=gates_visible,
            dynamic_obstacles=self.dynamic_obstacles,
        )
        self.model = self.mujoco.MjModel.from_xml_string(xml)
        self.data = self.mujoco.MjData(self.model)
        self.base_id = self.mujoco.mj_name2id(self.model, self.mujoco.mjtObj.mjOBJ_BODY, "atlas_base")
        self.left_act = self.mujoco.mj_name2id(self.model, self.mujoco.mjtObj.mjOBJ_ACTUATOR, "left_motor")
        self.right_act = self.mujoco.mj_name2id(self.model, self.mujoco.mjtObj.mjOBJ_ACTUATOR, "right_motor")
        left_j = self.mujoco.mj_name2id(self.model, self.mujoco.mjtObj.mjOBJ_JOINT, "left_wheel_j")
        right_j = self.mujoco.mj_name2id(self.model, self.mujoco.mjtObj.mjOBJ_JOINT, "right_wheel_j")
        self.left_dof = int(self.model.jnt_dofadr[left_j])
        self.right_dof = int(self.model.jnt_dofadr[right_j])
        char_body_id = self.mujoco.mj_name2id(self.model, self.mujoco.mjtObj.mjOBJ_BODY, "character")
        self.char_mocap_id = int(self.model.body_mocapid[char_body_id]) if char_body_id >= 0 else -1
        free_jnt = self.mujoco.mj_name2id(self.model, self.mujoco.mjtObj.mjOBJ_JOINT, "atlas_free")
        self.free_qpos = int(self.model.jnt_qposadr[free_jnt])
        self.free_dof = int(self.model.jnt_dofadr[free_jnt])

        if saved_pose is not None:
            rx, ry, ryaw = saved_pose
            qw, qx, qy, qz = _yaw_to_quat(ryaw)
            self.data.qpos[self.free_qpos : self.free_qpos + 7] = [
                rx, ry, WHEEL_RADIUS + 0.0005, qw, qx, qy, qz
            ]
            self.data.time = saved_time
            self.last_cmd_time = saved_time

        self.mujoco.mj_forward(self.model, self.data)
        self.renderer = self.mujoco.Renderer(self.model, height=self._render_h, width=self._render_w)

    def _grid_cell_size(self, world: WorldDef) -> float:
        return 0.10 if world.extent <= 9.5 else 0.12

    def load_world(self, world_id: str, start_mode: str = "idle") -> None:
        if world_id not in WORLDS:
            return
        self.world_id = world_id
        self.world_var.set(world_id)
        self.world = WORLDS[world_id]
        self.start_point = self.world.start
        self.finish_point = self.world.finish
        self.dynamic_obstacles = []
        self.show_char = self.world.world_id == "follow_room" or start_mode == "follow"
        self.char = CharacterState.for_world(self.world, speed=self.char_speed)
        self.char.pattern = self.pattern if (not self.show_char or self.pattern != "idle") else "patrol"
        if start_mode == "follow" and self.show_char:
            self.start_yaw = math.atan2(
                self.char.y - self.start_point[1],
                self.char.x - self.start_point[0],
            )
            self.set_map_click_mode("walk")
        else:
            self.start_yaw = math.atan2(
                self.finish_point[1] - self.start_point[1],
                self.finish_point[0] - self.start_point[0],
            )
            if self.map_click_mode == "walk" and not self.show_char:
                self.set_map_click_mode("finish")
        self.mode = "idle"
        self.watchdog_test = False
        self.watchdog_tripped = False
        self.wd_btn.config(text="Kill /cmd_vel (Test Watchdog)")
        self.box_bounds = build_box_bounds(self.world)
        self.grid = OccupancyGrid(self.world.extent, cell_size=self._grid_cell_size(self.world))
        self.goal = None
        self.path = []
        self.hits = []
        self.trail = []
        self.rpm_hist.clear()
        self.left_ticks = 0.0
        self.right_ticks = 0.0
        self.sectors = {
            k: float("inf") for k in ("front", "front_left", "left", "rear", "right", "front_right")
        }
        self.last_scan = -1.0
        self.scan_count = 0
        self.last_cmd_time = 0.0
        self.held_keys.clear()
        self.total_dist = 0.0
        self.run_start = 0.0
        self._last_xy = self.start_point
        self._progress_xy = self.start_point
        self._progress_t = 0.0
        self._blocked_t = 0.0
        self._reset_search_state()
        self._map_dirty = True

        self._rebuild_model(keep_pose=False, show_gates=(not self.show_char or start_mode == "auto"))
        self.set_camera_mode("orbit")
        self.cam.lookat[:] = [0.0, 0.0, 0.2]

        rx, ry, ryaw = self.get_pose()
        self.do_scan(rx, ry, ryaw)
        self.status_text = f"Loaded {self.world.name}"

        if start_mode == "auto":
            self.start_auto()
        elif start_mode == "explore":
            self.start_explore()
        elif start_mode == "follow":
            self.start_follow()

    def get_pose(self) -> Tuple[float, float, float]:
        pos = self.data.xpos[self.base_id]
        quat = self.data.xquat[self.base_id]
        return (
            float(pos[0]),
            float(pos[1]),
            _quat_to_yaw(float(quat[0]), float(quat[1]), float(quat[2]), float(quat[3])),
        )

    def get_extras(self) -> List[CylinderDef]:
        extras = list(self.dynamic_obstacles)
        if self.show_char:
            extras.append(CylinderDef("character", self.char.x, self.char.y, CHARACTER_RADIUS, 1.5, "#7c3aed", True))
        return extras

    def drop_obstacle_ahead(self) -> None:
        rx, ry, ryaw = self.get_pose()
        ox = rx + math.cos(ryaw) * 0.90
        oy = ry + math.sin(ryaw) * 0.90
        self.dynamic_obstacles.append(
            CylinderDef(f"dyn_{len(self.dynamic_obstacles)}", ox, oy, 0.22, 0.50, "#e11d48", True)
        )
        self._rebuild_model(keep_pose=True)
        self.do_scan(rx, ry, ryaw)
        if self.goal and self.mode in ("auto", "explore"):
            replanned = astar_plan((rx, ry), self.goal, self.world, self.get_extras())
            if replanned:
                self.path = replanned
                self.status_text = "Obstacle dropped — replanned around it"
            else:
                self.status_text = "Obstacle blocks corridor"
        else:
            self.status_text = f"Dropped obstacle at ({ox:.2f}, {oy:.2f})"

    def clear_obstacles(self) -> None:
        if not self.dynamic_obstacles:
            return
        self.dynamic_obstacles.clear()
        self._rebuild_model(keep_pose=True)
        rx, ry, ryaw = self.get_pose()
        self.do_scan(rx, ry, ryaw)
        self.status_text = "Dynamic obstacles cleared"

    def do_scan(self, rx: float, ry: float, ryaw: float) -> None:
        hits, rays, sectors, scan_ms = lidar_scan(rx, ry, ryaw, self.box_bounds, self.world.cylinders, self.get_extras())
        self.hits = hits
        self.sectors = sectors
        self.last_scan_ms = scan_ms
        self.last_scan = self.data.time
        self.scan_count += 1
        self.grid.integrate_scan(rx, ry, rays)
        self._map_dirty = True
        if self.scan_count % 8 == 0:
            self.grid.detect_frontiers(rx, ry)

    def toggle_pause(self) -> None:
        self.paused = not self.paused
        self.pause_btn.config(text="Resume" if self.paused else "Pause")

    def reset_robot(self) -> None:
        self.start_yaw = math.atan2(
            self.finish_point[1] - self.start_point[1],
            self.finish_point[0] - self.start_point[0],
        )
        qw, qx, qy, qz = _yaw_to_quat(self.start_yaw)
        self.data.qpos[self.free_qpos : self.free_qpos + 7] = [
            self.start_point[0],
            self.start_point[1],
            WHEEL_RADIUS + 0.0005,
            qw,
            qx,
            qy,
            qz,
        ]
        self.data.qvel[:] = 0.0
        self.data.ctrl[:] = 0.0
        self.mujoco.mj_forward(self.model, self.data)
        self.mode = "idle"
        self.watchdog_test = False
        self.watchdog_tripped = False
        self.wd_btn.config(text="Kill /cmd_vel (Test Watchdog)")
        self.last_cmd_time = self.data.time
        self.goal = None
        self.path = []
        self.trail = []
        self.rpm_hist.clear()
        self.left_ticks = 0.0
        self.right_ticks = 0.0
        self.held_keys.clear()
        self.total_dist = 0.0
        self._last_xy = self.start_point
        self._progress_xy = self.start_point
        self._progress_t = self.data.time
        self._blocked_t = 0.0
        self._reset_search_state()
        self.grid.reset(self.world.extent)
        self._map_dirty = True
        rx, ry, ryaw = self.get_pose()
        self.do_scan(rx, ry, ryaw)
        self.status_text = "Reset upright at Start pad"

    def _reset_search_state(self) -> None:
        self.auto_searching = False
        self._wander_until = 0.0
        self._last_replan_t = 0.0
        self._search_frontier = None
        self._follow_detour = []
        self._follow_blocked_t = 0.0
        self._follow_detour_t = 0.0

    def _try_plan_to(
        self, rx: float, ry: float, target: Tuple[float, float]
    ) -> Optional[List[Tuple[float, float]]]:
        """Try standard safe A* clearance first, then a tighter safe margin."""
        extras = self.get_extras()
        path = astar_plan((rx, ry), target, self.world, extras, inflation=0.28)
        if path:
            return path
        return astar_plan((rx, ry), target, self.world, extras, inflation=0.21)

    def _pick_wander_heading(self, rx: float, ry: float, ryaw: float) -> float:
        """Choose an open random heading biased slightly toward the clearest lidar side."""
        fl = self.sectors.get("front_left", 1.0)
        fr = self.sectors.get("front_right", 1.0)
        left = self.sectors.get("left", 1.0)
        right = self.sectors.get("right", 1.0)
        open_bias = 0.55 if (fl + left) >= (fr + right) else -0.55
        jitter = self._rng.uniform(-1.35, 1.35)
        return ryaw + open_bias * self._rng.uniform(0.3, 1.0) + jitter

    def _enter_auto_search(self, rx: float, ry: float, ryaw: float) -> None:
        self.mode = "auto"
        self.auto_searching = True
        self.goal = self.finish_point
        self.path = []
        self._search_frontier = None
        self._wander_angle = self._pick_wander_heading(rx, ry, ryaw)
        self._wander_until = self.data.time + self._rng.uniform(2.0, 3.6)
        self._last_replan_t = self.data.time
        self._progress_xy = (rx, ry)
        self._progress_t = self.data.time
        self._blocked_t = 0.0
        # If there is an unexplored reachable frontier right now, steer toward it first
        self.grid.detect_frontiers(rx, ry)
        f_goal, f_path = pick_best_frontier(rx, ry, self.grid.frontiers, self.world, self.get_extras(), inflation=0.24)
        if f_path:
            self._search_frontier = f_goal
            self.path = f_path
        self.status_text = "No direct path yet — exploring safely to find Finish"

    def start_auto(self) -> None:
        self.paused = False
        self.pause_btn.config(text="Pause")
        self.mode = "auto"
        self.start_yaw = math.atan2(
            self.finish_point[1] - self.start_point[1],
            self.finish_point[0] - self.start_point[0],
        )
        # Rebuild 3D gates so both custom Start & Finish flags are visible in their exact spots
        if self.show_char:
            self._rebuild_model(keep_pose=False, show_gates=True)
        self.reset_robot()
        rx, ry, ryaw = self.get_pose()
        self.run_start = self.data.time
        path = self._try_plan_to(rx, ry, self.finish_point)
        if path:
            self.mode = "auto"
            self.auto_searching = False
            self.goal = self.finish_point
            self.path = path
            self._progress_xy = (rx, ry)
            self._progress_t = self.data.time
            self._blocked_t = 0.0
            self.status_text = f"Auto Run: Start → Finish ({len(path)} waypoints)"
        else:
            self._enter_auto_search(rx, ry, ryaw)

    def start_explore(self) -> None:
        self.paused = False
        self.pause_btn.config(text="Pause")
        self.watchdog_test = False
        self.wd_btn.config(text="Kill /cmd_vel (Test Watchdog)")
        self._reset_search_state()
        rx, ry, ryaw = self.get_pose()
        self.do_scan(rx, ry, ryaw)
        self.grid.detect_frontiers(rx, ry)
        goal, path = pick_best_frontier(rx, ry, self.grid.frontiers, self.world, self.get_extras())
        if path:
            self.mode = "explore"
            self.goal = goal
            self.path = path
            self.run_start = self.data.time
            self._progress_xy = (rx, ry)
            self._progress_t = self.data.time
            self._blocked_t = 0.0
            self.status_text = f"Exploring field ({len(self.grid.frontiers)} frontiers left)"
        else:
            self.status_text = f"Field already mapped ({self.grid.explored_ratio() * 100:.0f}%)"

    def start_follow(self) -> None:
        self.paused = False
        self.pause_btn.config(text="Pause")
        self.watchdog_test = False
        self.wd_btn.config(text="Kill /cmd_vel (Test Watchdog)")
        self._reset_search_state()
        if not self.show_char or self.world_id != "follow_room":
            self.load_world("follow_room", start_mode="follow")
            return
        self.mode = "follow"
        self.goal = None
        self.path = []
        self.char.pattern = self.pattern if self.pattern != "idle" else "patrol"
        self.set_map_click_mode("walk")
        # Aim ATLAS directly at the character on start for instant lock-on
        rx, ry, _ = self.get_pose()
        aim = math.atan2(self.char.y - ry, self.char.x - rx)
        qw, qx, qy, qz = _yaw_to_quat(aim)
        self.data.qpos[self.free_qpos : self.free_qpos + 7] = [
            rx, ry, WHEEL_RADIUS + 0.0005, qw, qx, qy, qz
        ]
        self.data.qvel[:] = 0.0
        self.mujoco.mj_forward(self.model, self.data)
        self.status_text = f"Following character ({self.char.pattern})"

    def stop_all(self) -> None:
        self.mode = "idle"
        self.goal = None
        self.path = []
        self._reset_search_state()
        self.held_keys.clear()
        self.data.ctrl[:] = 0.0
        self.last_cmd_time = self.data.time
        self.status_text = "Stopped"

    def set_pattern(self, pattern: str) -> None:
        self.pattern = pattern
        self.char.pattern = pattern
        if pattern == "click":
            self.set_map_click_mode("walk")
        else:
            self.status_text = f"Character pattern: {pattern}"

    def _on_map_click(self, evt) -> None:
        size = 260
        half = self.world.extent * 0.5
        n = self.grid.size
        zoom = max(1, size // max(1, n))
        img_px = n * zoom
        off = (size - img_px) * 0.5
        wx = -half + ((evt.x - off) / max(1.0, img_px)) * self.world.extent
        wy = half - ((evt.y - off) / max(1.0, img_px)) * self.world.extent

        if self.map_click_mode == "walk" or (self.mode == "follow" and self.map_click_mode != "start" and self.map_click_mode != "finish"):
            self.char.pattern = "click"
            self.char.target_x = wx
            self.char.target_y = wy
            self.pattern = "click"
            self.status_text = f"Walking character to ({wx:.2f}, {wy:.2f})"
            return

        if min_obstacle_clearance(wx, wy, self.world, self.dynamic_obstacles) < 0.20:
            self.status_text = "Inside a wall/obstacle — click an open floor spot"
            return

        if self.map_click_mode == "start":
            self.start_point = (wx, wy)
            self.start_yaw = math.atan2(
                self.finish_point[1] - self.start_point[1],
                self.finish_point[0] - self.start_point[0],
            )
            self._rebuild_model(keep_pose=False, show_gates=True)
            self.reset_robot()
            self.status_text = f"3D Start flag moved to ({wx:.2f}, {wy:.2f})"
            return

        # Default: move the 3D Finish flag AND immediately navigate (or explore safely to find a path)
        self.finish_point = (wx, wy)
        self.start_yaw = math.atan2(
            self.finish_point[1] - self.start_point[1],
            self.finish_point[0] - self.start_point[0],
        )
        self._rebuild_model(keep_pose=True, show_gates=True)
        rx, ry, ryaw = self.get_pose()
        self.run_start = self.data.time
        path = self._try_plan_to(rx, ry, self.finish_point)
        if not path:
            self._enter_auto_search(rx, ry, ryaw)
            self.status_text = f"Finish at ({wx:.2f}, {wy:.2f}) — exploring safely to find path"
            return
        self.mode = "auto"
        self.auto_searching = False
        self.goal = self.finish_point
        self.path = path
        self._progress_xy = (rx, ry)
        self._progress_t = self.data.time
        self._blocked_t = 0.0
        self.status_text = f"3D Finish flag moved to ({wx:.2f}, {wy:.2f}) — driving!"

    def _step_physics(self) -> None:
        dt_step = self.model.opt.timestep
        scan_interval = 1.0 / max(5.0, self.scan_rate_hz)
        half_sep = WHEEL_SEPARATION * 0.5

        for _ in range(PHYSICS_SUBSTEPS):
            if self.show_char:
                self.char.speed = self.char_speed
                self.char.step(dt_step, self.world)
                if self.char_mocap_id >= 0:
                    self.data.mocap_pos[self.char_mocap_id] = [self.char.x, self.char.y, 0.0]
                    self.data.mocap_quat[self.char_mocap_id] = _yaw_to_quat(self.char.yaw)

            rx, ry, ryaw = self.get_pose()
            if self._last_xy is not None:
                self.total_dist += math.hypot(rx - self._last_xy[0], ry - self._last_xy[1])
            self._last_xy = (rx, ry)

            if self.data.time - self.last_scan >= scan_interval:
                self.do_scan(rx, ry, ryaw)

            vx, wz = 0.0, 0.0
            if not self.watchdog_test:
                if self.mode == "manual" and self.held_keys:
                    if "fwd" in self.held_keys:
                        vx += min(0.32, self.max_speed)
                    if "back" in self.held_keys:
                        vx -= min(0.24, self.max_speed * 0.85)
                    if "left" in self.held_keys:
                        wz += 1.0
                    if "right" in self.held_keys:
                        wz -= 1.0
                    self.last_cmd_time = self.data.time
                elif self.mode == "follow" and self.show_char:
                    follow_speed = min(0.56, max(0.44, self.char_speed * 1.75))
                    vx, wz, gap, status = compute_follow_command(
                        rx,
                        ry,
                        ryaw,
                        self.char.x,
                        self.char.y,
                        self.follow_dist,
                        follow_speed,
                        self.sectors,
                        target_vx=self.char.vx,
                        target_vy=self.char.vy,
                    )
                    # Smart obstacle detour: if a pillar/wall blocks line-of-sight, plan around it via A*
                    if status == "avoiding":
                        self._follow_blocked_t += dt_step
                    else:
                        self._follow_blocked_t = max(0.0, self._follow_blocked_t - dt_step * 0.5)

                    if self._follow_detour:
                        self.path = self._follow_detour
                        dist_end = math.hypot(self._follow_detour[-1][0] - rx, self._follow_detour[-1][1] - ry)
                        if (
                            dist_end < 0.28
                            or gap <= self.follow_dist + 0.35
                            or (self.data.time - self._follow_detour_t) > 3.0
                        ):
                            self._follow_detour = []
                            self.path = []
                        else:
                            vx, wz, _blk = compute_nav_command(rx, ry, ryaw, self._follow_detour, follow_speed, self.sectors)
                            status = "detour"
                    elif self._follow_blocked_t > 0.45 and gap > self.follow_dist + 0.20:
                        detour_extras = list(self.dynamic_obstacles)
                        detour = astar_plan((rx, ry), (self.char.x, self.char.y), self.world, detour_extras, inflation=0.25)
                        if detour and len(detour) > 2:
                            self._follow_detour = detour
                            self._follow_detour_t = self.data.time
                            self._follow_blocked_t = 0.0
                            self.path = detour
                            vx, wz, _blk = compute_nav_command(rx, ry, ryaw, detour, follow_speed, self.sectors)
                            status = "detour"

                    self.follow_gap = gap
                    self.follow_status = status
                    self.last_cmd_time = self.data.time
                elif self.mode == "auto" and self.auto_searching and self.goal:
                    gx, gy = self.goal
                    goal_clr = min_obstacle_clearance(gx, gy, self.world, self.get_extras())
                    arrive_r = 0.46 if goal_clr < 0.26 else 0.32
                    if math.hypot(gx - rx, gy - ry) <= arrive_r:
                        dur = self.data.time - self.run_start
                        prev = self.best_times.get(self.world_id)
                        if prev is None or dur < prev:
                            self.best_times[self.world_id] = dur
                        self.status_text = f"Reached Finish after searching ({dur:.1f}s)!"
                        self.mode = "idle"
                        self.auto_searching = False
                        self.goal = None
                        self.path = []
                        self._search_frontier = None
                        self.last_cmd_time = self.data.time
                    else:
                        # Retry A* periodically while exploring to grab a valid path the instant one opens
                        if (self.data.time - self._last_replan_t) >= 1.2:
                            self._last_replan_t = self.data.time
                            found = self._try_plan_to(rx, ry, self.goal)
                            if found:
                                self.auto_searching = False
                                self._search_frontier = None
                                self.path = found
                                self._progress_xy = (rx, ry)
                                self._progress_t = self.data.time
                                self._blocked_t = 0.0
                                self.status_text = f"Path found! Driving to Finish ({len(found)} waypoints)"
                        if self.auto_searching:
                            # If steering to an unexplored frontier, follow it safely until reached/blocked
                            if self._search_frontier and self.path:
                                fx, fy = self._search_frontier
                                if math.hypot(fx - rx, fy - ry) <= 0.30:
                                    self._search_frontier = None
                                    self.path = []
                                else:
                                    vx, wz, blocked = compute_nav_command(rx, ry, ryaw, self.path, self.max_speed, self.sectors)
                                    if blocked:
                                        self._blocked_t += dt_step
                                    else:
                                        self._blocked_t = 0.0
                                    if self._blocked_t > 0.9:
                                        self._search_frontier = None
                                        self.path = []
                                        self._blocked_t = 0.0
                                        self._wander_angle = self._pick_wander_heading(rx, ry, ryaw)
                                        self._wander_until = self.data.time + self._rng.uniform(1.8, 3.2)
                            if not self.path:
                                # Random safe collision-free exploration steps across the room
                                if self.data.time >= self._wander_until:
                                    self._wander_angle = self._pick_wander_heading(rx, ry, ryaw)
                                    self._wander_until = self.data.time + self._rng.uniform(2.0, 3.8)
                                vx, wz, blocked = compute_search_step_command(
                                    rx, ry, ryaw, gx, gy, self.sectors, self._wander_angle, self.max_speed
                                )
                                if blocked:
                                    self._blocked_t += dt_step
                                    if self._blocked_t > 0.85:
                                        self._blocked_t = 0.0
                                        self._wander_angle = self._pick_wander_heading(rx, ry, ryaw)
                                        self._wander_until = self.data.time + self._rng.uniform(1.8, 3.2)
                                else:
                                    self._blocked_t = 0.0
                                if self._progress_xy is None or math.hypot(rx - self._progress_xy[0], ry - self._progress_xy[1]) >= 0.14:
                                    self._progress_xy = (rx, ry)
                                    self._progress_t = self.data.time
                                elif (self.data.time - self._progress_t) > 2.2:
                                    self._progress_t = self.data.time
                                    self._wander_angle = self._pick_wander_heading(rx, ry, ryaw)
                                    self._wander_until = self.data.time + self._rng.uniform(2.0, 3.4)
                                    self.grid.detect_frontiers(rx, ry)
                                    f_goal, f_path = pick_best_frontier(
                                        rx, ry, self.grid.frontiers, self.world, self.get_extras(), inflation=0.24
                                    )
                                    if f_path:
                                        self._search_frontier = f_goal
                                        self.path = f_path
                        self.last_cmd_time = self.data.time
                elif self.mode in ("auto", "explore") and self.goal and self.path:
                    gx, gy = self.goal
                    if math.hypot(gx - rx, gy - ry) <= 0.25:
                        if self.mode == "explore":
                            self.grid.detect_frontiers(rx, ry)
                            nxt_g, nxt_p = pick_best_frontier(
                                rx, ry, self.grid.frontiers, self.world, self.get_extras()
                            )
                            if nxt_p:
                                self.goal, self.path = nxt_g, nxt_p
                                self._progress_xy = (rx, ry)
                                self._progress_t = self.data.time
                                self.status_text = (
                                    f"Scanning ({self.grid.explored_ratio() * 100:.0f}%) — "
                                    f"{len(self.grid.frontiers)} frontiers left"
                                )
                            else:
                                self.status_text = f"Field scan complete: {self.grid.explored_ratio() * 100:.0f}%"
                                self.mode = "idle"
                                self.goal = None
                                self.path = []
                        else:
                            dur = self.data.time - self.run_start
                            prev = self.best_times.get(self.world_id)
                            if prev is None or dur < prev:
                                self.best_times[self.world_id] = dur
                            self.status_text = f"Finished cleanly in {dur:.1f}s!"
                            self.mode = "idle"
                            self.goal = None
                            self.path = []
                        self.last_cmd_time = self.data.time
                    else:
                        vx, wz, blocked = compute_nav_command(rx, ry, ryaw, self.path, self.max_speed, self.sectors)
                        self.last_cmd_time = self.data.time
                        if blocked:
                            self._blocked_t += dt_step
                        else:
                            self._blocked_t = 0.0
                        if self._progress_xy is None or math.hypot(rx - self._progress_xy[0], ry - self._progress_xy[1]) >= 0.12:
                            self._progress_xy = (rx, ry)
                            self._progress_t = self.data.time
                        # Auto-replan if blocked or stalled; if no A* path exists yet, explore safely!
                        if self._blocked_t > 1.2 or (self.data.time - self._progress_t) > 2.2:
                            self._blocked_t = 0.0
                            self._progress_t = self.data.time
                            replanned = self._try_plan_to(rx, ry, self.goal)
                            if replanned:
                                self.path = replanned
                            elif self.mode == "auto":
                                self._enter_auto_search(rx, ry, ryaw)
                else:
                    # Zero-velocity heartbeat while intentionally idle so watchdog stays OK
                    self.last_cmd_time = self.data.time

            since_cmd = WATCHDOG_SEC + 0.2 if self.watchdog_test else (self.data.time - self.last_cmd_time)
            self.watchdog_tripped = since_cmd > WATCHDOG_SEC

            if self.watchdog_tripped:
                w_left, w_right = 0.0, 0.0
            else:
                w_left = max(-MAX_WHEEL_RAD, min(MAX_WHEEL_RAD, (vx - wz * half_sep) / WHEEL_RADIUS))
                w_right = max(-MAX_WHEEL_RAD, min(MAX_WHEEL_RAD, (vx + wz * half_sep) / WHEEL_RADIUS))

            self.data.ctrl[self.left_act] = w_left
            self.data.ctrl[self.right_act] = w_right
            self.mujoco.mj_step(self.model, self.data)

            act_l = float(self.data.qvel[self.left_dof])
            act_r = float(self.data.qvel[self.right_dof])
            self.left_ticks += (act_l * dt_step / (2.0 * math.pi)) * ENCODER_TICKS_PER_REV
            self.right_ticks += (act_r * dt_step / (2.0 * math.pi)) * ENCODER_TICKS_PER_REV

        rx, ry, _ = self.get_pose()
        if not self.trail or math.hypot(rx - self.trail[-1][0], ry - self.trail[-1][1]) >= 0.06:
            self.trail.append((rx, ry))
            if len(self.trail) > 250:
                self.trail.pop(0)

        # Record wheel RPM telemetry sample
        scale = 60.0 / (2.0 * math.pi)
        self.rpm_hist.append((
            float(self.data.ctrl[self.left_act]) * scale,
            float(self.data.qvel[self.left_dof]) * scale,
            float(self.data.ctrl[self.right_act]) * scale,
            float(self.data.qvel[self.right_dof]) * scale,
        ))

    def _render_frame(self) -> None:
        rx, ry, _ = self.get_pose()
        if self.cam_mode == "follow":
            self.cam.lookat[0] += (rx - self.cam.lookat[0]) * 0.14
            self.cam.lookat[1] += (ry - self.cam.lookat[1]) * 0.14
            self.cam.lookat[2] = 0.2

        self.renderer.update_scene(self.data, camera=self.cam)
        try:
            _append_overlays(
                self.mujoco,
                self.np,
                self.renderer.scene,
                self.hits,
                self.path,
                (rx, ry),
                (self.char.x, self.char.y) if (self.show_char and self.mode == "follow") else None,
                self.show_lidar,
                self.show_rays,
                self.show_path,
            )
        except Exception:
            pass
        pixels = self.renderer.render()
        ppm = f"P6\n{self._render_w} {self._render_h}\n255\n".encode("ascii") + pixels.tobytes()
        self._photo = self.tk.PhotoImage(data=ppm)
        self.view_canvas.itemconfig(self._img_item, image=self._photo)

    def _draw_minimap(self) -> None:
        c = self.map_canvas
        c.delete("all")
        size = 260
        half = self.world.extent * 0.5
        n = self.grid.size
        zoom = max(1, size // max(1, n))
        img_px = n * zoom
        off = (size - img_px) * 0.5

        def to_px(wx: float, wy: float) -> Tuple[float, float]:
            return (
                off + ((wx + half) / self.world.extent) * img_px,
                off + ((half - wy) / self.world.extent) * img_px,
            )

        # Fast cached PPM raster for occupancy cells
        if self._map_dirty or self._map_photo is None:
            self._map_dirty = False
            cells = self.grid.cells
            rgb = bytearray(n * n * 3)
            idx = 0
            for gy in range(n - 1, -1, -1):
                row_off = gy * n
                for gx in range(n):
                    v = cells[row_off + gx]
                    if v == 1:
                        rgb[idx], rgb[idx + 1], rgb[idx + 2] = 248, 250, 252
                    elif v == 0:
                        rgb[idx], rgb[idx + 1], rgb[idx + 2] = 30, 58, 95
                    else:
                        rgb[idx], rgb[idx + 1], rgb[idx + 2] = 15, 23, 42
                    idx += 3
            ppm = f"P6\n{n} {n}\n255\n".encode("ascii") + bytes(rgb)
            raw_img = self.tk.PhotoImage(data=ppm)
            self._map_photo = raw_img.zoom(zoom, zoom)

        c.create_image(size // 2, size // 2, image=self._map_photo)

        # Frontiers
        for fx, fy, _sz, _sc in self.grid.frontiers[:10]:
            px, py = to_px(fx, fy)
            c.create_oval(px - 3, py - 3, px + 3, py + 3, fill="#22d3ee", outline="")

        # Trail & planned path
        if len(self.trail) >= 2:
            pts = [coord for wx, wy in self.trail for coord in to_px(wx, wy)]
            c.create_line(*pts, fill="#38bdf8", width=1)
        if len(self.path) >= 2:
            pts = [coord for wx, wy in self.path for coord in to_px(wx, wy)]
            c.create_line(*pts, fill="#10b981", width=2)

        # Start & Finish markers (always match custom 3D flags!)
        sx, sy = to_px(*self.start_point)
        c.create_oval(sx - 6, sy - 6, sx + 6, sy + 6, fill="#059669", outline="white")
        c.create_text(sx, sy, text="S", fill="white", font=("Segoe UI", 7, "bold"))
        fx, fy = to_px(*self.finish_point)
        c.create_oval(fx - 6, fy - 6, fx + 6, fy + 6, fill="#d97706", outline="white")
        c.create_text(fx, fy, text="F", fill="white", font=("Segoe UI", 7, "bold"))

        # Character marker & tether
        rx, ry, ryaw = self.get_pose()
        rpx, rpy = to_px(rx, ry)
        if self.show_char:
            cx, cy = to_px(self.char.x, self.char.y)
            if self.mode == "follow":
                c.create_line(rpx, rpy, cx, cy, fill="#a78bfa", dash=(3, 2))
            c.create_oval(cx - 6, cy - 6, cx + 6, cy + 6, fill="#7c3aed", outline="white")
            c.create_text(cx, cy, text="P", fill="white", font=("Segoe UI", 7, "bold"))

        # Robot arrow
        ax = rpx + math.cos(ryaw) * 10
        ay = rpy - math.sin(ryaw) * 10
        c.create_oval(rpx - 5, rpy - 5, rpx + 5, rpy + 5, fill="#2563eb", outline="white")
        c.create_line(rpx, rpy, ax, ay, fill="#22d3ee", width=2)

    def _draw_pid_chart(self) -> None:
        c = self.pid_canvas
        c.delete("all")
        w, h = 260, 130
        c.create_line(0, h / 2, w, h / 2, fill="#1e293b")
        if len(self.rpm_hist) < 2:
            return
        max_rpm = 160.0

        def plot(col: int, color: str, width: int = 1):
            pts = []
            n = len(self.rpm_hist)
            for i, row in enumerate(self.rpm_hist):
                x = (i / max(1, n - 1)) * w
                y = h * 0.5 - (max(-max_rpm, min(max_rpm, row[col])) / max_rpm) * (h * 0.44)
                pts.extend((x, y))
            c.create_line(*pts, fill=color, width=width)

        plot(0, "#38bdf8", 1)  # Left target
        plot(1, "#0ea5e9", 2)  # Left actual
        plot(2, "#fcd34d", 1)  # Right target
        plot(3, "#f59e0b", 2)  # Right actual

        t_l, a_l, t_r, a_r = self.rpm_hist[-1]
        self.pid_lbl.config(
            text=(
                f"L RPM : {a_l:+6.1f} (tgt {t_l:+6.1f})\n"
                f"R RPM : {a_r:+6.1f} (tgt {t_r:+6.1f})\n"
                f"Ticks : L={int(self.left_ticks)}  R={int(self.right_ticks)}"
            )
        )

    def _tick(self) -> None:
        if not self.paused:
            self._step_physics()
        self._render_frame()

        now = time.perf_counter()
        if now - self._last_ui >= 0.12:
            self._last_ui = now
            rx, ry, ryaw = self.get_pose()
            front = self.sectors.get("front", float("inf"))
            front_str = f"{front:.2f}m" if front < 99 else "clear"
            cov = self.grid.explored_ratio() * 100.0
            best = self.best_times.get(self.world_id)
            best_str = f"{best:.1f}s" if best is not None else "—"
            extra = (
                f"\nFollow : {self.follow_status} ({self.follow_gap:.2f}m)"
                if self.mode == "follow"
                else ""
            )
            self.status_lbl.config(text=self.status_text)
            self.telem_lbl.config(
                text=(
                    f"Mode   : {self.mode.upper()}  Best: {best_str}\n"
                    f"Time   : {self.data.time:.1f}s   Dist: {self.total_dist:.2f}m\n"
                    f"Pose   : ({rx:+.2f}, {ry:+.2f})  {math.degrees(ryaw):+.0f}°\n"
                    f"Front  : {front_str}   Map: {cov:.0f}%{extra}"
                )
            )

            def fmt(v: float) -> str:
                return f"{v:4.2f}" if v < 99 else " clr"

            self.sector_lbl.config(
                text=(
                    f"F:{fmt(self.sectors['front'])}  FL:{fmt(self.sectors['front_left'])}  FR:{fmt(self.sectors['front_right'])}\n"
                    f"L:{fmt(self.sectors['left'])}   R:{fmt(self.sectors['right'])}   B:{fmt(self.sectors['rear'])}\n"
                    f"Scan: {self.last_scan_ms:.2f}ms  Frontiers: {len(self.grid.frontiers)}"
                )
            )
            self.wd_lbl.config(
                text=("Watchdog: TRIPPED (motors cut!)" if self.watchdog_tripped else "Watchdog: OK (500ms timeout)"),
                fg=("#fb7185" if self.watchdog_tripped else "#34d399"),
            )
            self._draw_minimap()
            self._draw_pid_chart()

        self.root.after(20, self._tick)

    def on_close(self) -> None:
        if self.renderer is not None:
            try:
                self.renderer.close()
            except Exception:
                pass
            self.renderer = None
        self.root.destroy()


def run_headless(world_id: str, mode: str) -> None:
    world = WORLDS[world_id]
    xml = build_mjcf_xml(
        world,
        world.start,
        world.finish,
        math.atan2(world.finish[1] - world.start[1], world.finish[0] - world.start[0]),
        include_character=(world_id == "follow_room" or mode == "follow"),
        dynamic_obstacles=[CylinderDef("dyn_0", 0.0, 0.5, 0.22, 0.50, "#e11d48", True)],
    )
    print(f"MJCF XML validated for {world_id} ({len(xml)} bytes).")


def main() -> None:
    parser = argparse.ArgumentParser(description="ATLAS Single-Window 3D Desktop Simulator (MuJoCo)")
    parser.add_argument("--world", choices=list(WORLDS.keys()), default="atlas_world")
    parser.add_argument("--mode", choices=["auto", "explore", "follow", "idle"], default="idle")
    parser.add_argument("--pattern", choices=["patrol", "figure8", "circle", "click", "idle"], default="patrol")
    parser.add_argument("--follow-dist", type=float, default=0.95)
    parser.add_argument("--scan-rate", type=float, default=20.0)
    parser.add_argument("--export-xml", type=str, default="", help="Write MuJoCo MJCF XML to file and exit")
    parser.add_argument("--headless", action="store_true", help="Validate MJCF XML without opening a window")
    args = parser.parse_args()

    if args.mode == "follow" and args.world != "follow_room":
        args.world = "follow_room"

    if args.export_xml:
        world = WORLDS[args.world]
        yaw = math.atan2(world.finish[1] - world.start[1], world.finish[0] - world.start[0])
        show_char = world.world_id == "follow_room" or args.mode == "follow"
        xml = build_mjcf_xml(
            world,
            world.start,
            world.finish,
            yaw,
            include_character=show_char,
            show_gates=not show_char or args.mode == "auto",
        )
        with open(args.export_xml, "w", encoding="utf-8") as f:
            f.write(xml)
        print(f"Exported MuJoCo XML ({args.world}) -> {args.export_xml}")
        return

    if args.headless:
        run_headless(args.world, args.mode)
        return

    Atlas3DApp(
        world_id=args.world,
        start_mode=args.mode,
        pattern=args.pattern,
        follow_dist=args.follow_dist,
        scan_rate_hz=args.scan_rate,
    )


if __name__ == "__main__":
    main()
