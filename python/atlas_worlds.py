"""
ATLAS Simulation Worlds — Shared by the native desktop app and CLI simulator.
Includes 5 rooms: Test Room, Clean Follow Room, Warehouse, Hospital Corridor, and Campus Courtyard.
"""
from dataclasses import dataclass, field
from typing import Dict, List, Tuple


@dataclass(frozen=True)
class BoxDef:
    box_id: str
    x: float
    y: float
    sx: float
    sy: float
    sz: float = 0.5
    kind: str = "obstacle"  # "wall" or "obstacle"
    color: str = "#d97706"


@dataclass(frozen=True)
class CylinderDef:
    cyl_id: str
    x: float
    y: float
    radius: float
    length: float = 0.5
    color: str = "#0d9488"
    dynamic: bool = False


@dataclass(frozen=True)
class WorldDef:
    world_id: str
    name: str
    subtitle: str
    extent: float
    start: Tuple[float, float]
    finish: Tuple[float, float]
    spawn_yaw: float
    boxes: List[BoxDef] = field(default_factory=list)
    cylinders: List[CylinderDef] = field(default_factory=list)
    clean_style: bool = False
    sample_goals: List[Tuple[str, float, float]] = field(default_factory=list)


WORLDS: Dict[str, WorldDef] = {
    "atlas_world": WorldDef(
        world_id="atlas_world",
        name="Test Room",
        subtitle="atlas_world.sdf (6×6 m)",
        extent=7.0,
        start=(-2.0, -2.0),
        finish=(2.0, 1.9),
        spawn_yaw=0.78,
        boxes=[
            BoxDef("wall_n", 0.0, 3.0, 6.1, 0.1, 0.5, "wall", "#475569"),
            BoxDef("wall_s", 0.0, -3.0, 6.1, 0.1, 0.5, "wall", "#475569"),
            BoxDef("wall_e", 3.0, 0.0, 0.1, 6.1, 0.5, "wall", "#475569"),
            BoxDef("wall_w", -3.0, 0.0, 0.1, 6.1, 0.5, "wall", "#475569"),
            BoxDef("obs_box", 1.2, 0.8, 0.5, 0.5, 0.5, "obstacle", "#d97706"),
        ],
        cylinders=[
            CylinderDef("obs_cyl", -1.0, -1.0, 0.25, 0.5, "#0d9488"),
        ],
        sample_goals=[
            ("NE Corner", 2.0, 1.8),
            ("NW Corner", -2.0, 1.8),
            ("SW Corner", -2.0, -1.8),
            ("SE Corner", 2.0, -1.8),
        ],
    ),
    "follow_room": WorldDef(
        world_id="follow_room",
        name="Follow Room",
        subtitle="Clean open studio for character following (8×8 m)",
        extent=9.0,
        start=(-1.8, -1.2),
        finish=(2.4, 2.2),
        spawn_yaw=0.35,
        clean_style=True,
        boxes=[
            BoxDef("fr_n", 0.0, 4.0, 8.14, 0.14, 0.56, "wall", "#cbd5e1"),
            BoxDef("fr_s", 0.0, -4.0, 8.14, 0.14, 0.56, "wall", "#cbd5e1"),
            BoxDef("fr_e", 4.0, 0.0, 0.14, 8.14, 0.56, "wall", "#cbd5e1"),
            BoxDef("fr_w", -4.0, 0.0, 0.14, 8.14, 0.56, "wall", "#cbd5e1"),
        ],
        cylinders=[],
        sample_goals=[
            ("NE Open", 2.4, 2.2),
            ("NW Open", -2.4, 2.2),
            ("SW Open", -2.4, -2.2),
            ("SE Open", 2.4, -2.2),
        ],
    ),
    "warehouse": WorldDef(
        world_id="warehouse",
        name="Warehouse",
        subtitle="Pallet racks & aisles (10×8 m)",
        extent=11.2,
        start=(-4.0, -3.0),
        finish=(4.1, 3.1),
        spawn_yaw=0.4,
        boxes=[
            BoxDef("w_n", 0.0, 4.0, 10.1, 0.14, 0.7, "wall", "#475569"),
            BoxDef("w_s", 0.0, -4.0, 10.1, 0.14, 0.7, "wall", "#475569"),
            BoxDef("w_e", 5.0, 0.0, 0.14, 8.1, 0.7, "wall", "#475569"),
            BoxDef("w_w", -5.0, 0.0, 0.14, 8.1, 0.7, "wall", "#475569"),
            BoxDef("rack_1", -2.0, 2.0, 2.8, 0.65, 0.9, "obstacle", "#b45309"),
            BoxDef("rack_2", 2.0, 2.0, 2.8, 0.65, 0.9, "obstacle", "#b45309"),
            BoxDef("rack_3", -2.0, -2.0, 2.8, 0.65, 0.9, "obstacle", "#b45309"),
            BoxDef("rack_4", 2.0, -2.0, 2.8, 0.65, 0.9, "obstacle", "#b45309"),
            BoxDef("crate_1", 3.4, 0.2, 0.65, 0.65, 0.56, "obstacle", "#d97706"),
            BoxDef("crate_2", -3.6, -0.3, 0.55, 0.55, 0.56, "obstacle", "#ca8a04"),
        ],
        cylinders=[
            CylinderDef("drum_1", -0.2, 3.1, 0.26, 0.56, "#0369a1"),
            CylinderDef("drum_2", 0.5, -3.1, 0.26, 0.56, "#0369a1"),
            CylinderDef("pillar_1", -4.2, 3.2, 0.25, 0.8, "#475569"),
        ],
        sample_goals=[
            ("NE Bay", 4.1, 3.1),
            ("NW Bay", -4.0, 3.1),
            ("North Aisle", 0.0, 2.2),
            ("South Aisle", 0.0, -2.2),
        ],
    ),
    "hospital": WorldDef(
        world_id="hospital",
        name="Hospital Corridor",
        subtitle="Hallway & patient rooms (11×7 m)",
        extent=12.2,
        start=(-4.5, 0.0),
        finish=(4.6, 0.0),
        spawn_yaw=0.0,
        boxes=[
            BoxDef("h_n", 0.0, 3.5, 11.1, 0.14, 0.7, "wall", "#475569"),
            BoxDef("h_s", 0.0, -3.5, 11.1, 0.14, 0.7, "wall", "#475569"),
            BoxDef("h_e", 5.5, 0.0, 0.14, 7.1, 0.7, "wall", "#475569"),
            BoxDef("h_w", -5.5, 0.0, 0.14, 7.1, 0.7, "wall", "#475569"),
            BoxDef("h_un1", -3.5, 1.25, 2.8, 0.12, 0.7, "wall", "#475569"),
            BoxDef("h_un2", 0.4, 1.25, 2.4, 0.12, 0.7, "wall", "#475569"),
            BoxDef("h_un3", 4.0, 1.25, 2.0, 0.12, 0.7, "wall", "#475569"),
            BoxDef("h_ln1", -3.5, -1.25, 2.8, 0.12, 0.7, "wall", "#475569"),
            BoxDef("h_ln2", 0.4, -1.25, 2.4, 0.12, 0.7, "wall", "#475569"),
            BoxDef("h_ln3", 4.0, -1.25, 2.0, 0.12, 0.7, "wall", "#475569"),
            BoxDef("h_div1", -1.4, 2.35, 0.12, 2.2, 0.7, "wall", "#475569"),
            BoxDef("h_div2", 2.2, 2.35, 0.12, 2.2, 0.7, "wall", "#475569"),
            BoxDef("h_div3", -1.4, -2.35, 0.12, 2.2, 0.7, "wall", "#475569"),
            BoxDef("h_div4", 2.2, -2.35, 0.12, 2.2, 0.7, "wall", "#475569"),
            BoxDef("bed_1", -3.6, 2.55, 1.4, 0.75, 0.5, "obstacle", "#0284c7"),
            BoxDef("bed_2", 0.4, 2.55, 1.4, 0.75, 0.5, "obstacle", "#0284c7"),
            BoxDef("cart_1", 1.8, 0.55, 0.55, 0.42, 0.56, "obstacle", "#64748b"),
            BoxDef("bed_3", -3.6, -2.55, 1.4, 0.75, 0.5, "obstacle", "#0284c7"),
            BoxDef("bed_4", 3.9, -2.55, 1.4, 0.75, 0.5, "obstacle", "#0284c7"),
        ],
        cylinders=[
            CylinderDef("stand_1", -2.6, 0.5, 0.18, 0.56, "#0d9488"),
            CylinderDef("stand_2", 4.4, 2.4, 0.22, 0.56, "#0d9488"),
        ],
        sample_goals=[
            ("East Hall", 4.5, 0.0),
            ("Room A", -3.4, 1.9),
            ("Room B", 0.4, 1.9),
            ("Room D", 3.9, -1.9),
        ],
    ),
    "campus": WorldDef(
        world_id="campus",
        name="Campus Courtyard",
        subtitle="Pillars, planters & kiosk (12×10 m)",
        extent=13.2,
        start=(-4.5, 0.0),
        finish=(4.5, 0.0),
        spawn_yaw=0.0,
        boxes=[
            BoxDef("c_n", 0.0, 5.0, 12.1, 0.16, 0.6, "wall", "#475569"),
            BoxDef("c_s", 0.0, -5.0, 12.1, 0.16, 0.6, "wall", "#475569"),
            BoxDef("c_e", 6.0, 0.0, 0.16, 10.1, 0.6, "wall", "#475569"),
            BoxDef("c_w", -6.0, 0.0, 0.16, 10.1, 0.6, "wall", "#475569"),
            BoxDef("bench_1", -2.5, 2.2, 1.6, 0.5, 0.44, "obstacle", "#15803d"),
            BoxDef("bench_2", 2.5, 2.2, 1.6, 0.5, 0.44, "obstacle", "#15803d"),
            BoxDef("bench_3", -2.5, -2.2, 1.6, 0.5, 0.44, "obstacle", "#15803d"),
            BoxDef("bench_4", 2.5, -2.2, 1.6, 0.5, 0.44, "obstacle", "#15803d"),
            BoxDef("kiosk", 4.3, 3.4, 1.6, 1.4, 0.9, "obstacle", "#475569"),
        ],
        cylinders=[
            CylinderDef("fountain", 0.0, 0.0, 0.9, 0.6, "#0ea5e9"),
            CylinderDef("tree_1", -4.2, 3.5, 0.28, 0.9, "#78350f"),
            CylinderDef("tree_2", -4.2, -3.5, 0.28, 0.9, "#78350f"),
            CylinderDef("tree_3", 4.2, -3.5, 0.28, 0.9, "#78350f"),
        ],
        sample_goals=[
            ("East Plaza", 4.5, 0.0),
            ("North Walk", 0.0, 3.7),
            ("South Walk", 0.0, -3.7),
            ("West Entry", -4.2, 1.8),
        ],
    ),
}

WORLD_LIST: List[WorldDef] = [
    WORLDS["atlas_world"],
    WORLDS["follow_room"],
    WORLDS["warehouse"],
    WORLDS["hospital"],
    WORLDS["campus"],
]
