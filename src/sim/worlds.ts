export type WorldId =
  | 'atlas_world'
  | 'follow_room'
  | 'warehouse'
  | 'hospital'
  | 'campus';

export interface BoxObstacle {
  id: string;
  x: number;
  y: number;
  z: number;
  sx: number;
  sy: number;
  sz: number;
  kind: 'wall' | 'obstacle';
  color?: number;
}

export interface CylinderObstacle {
  id: string;
  x: number;
  y: number;
  z: number;
  radius: number;
  length: number;
  color?: number;
  dynamic?: boolean;
}

export interface WorldDefinition {
  id: WorldId;
  name: string;
  subtitle: string;
  groundSize: number;
  mapExtent: number;
  spawnX: number;
  spawnY: number;
  spawnYaw: number;
  defaultStart: { x: number; y: number; yaw: number };
  defaultFinish: { x: number; y: number };
  boxes: BoxObstacle[];
  cylinders: CylinderObstacle[];
  sampleGoals: Array<{ x: number; y: number; label: string }>;
}

const ATLAS_ROOM_BOXES: BoxObstacle[] = [
  { id: 'wall_n', x: 0, y: 3, z: 0.25, sx: 6.1, sy: 0.1, sz: 0.5, kind: 'wall' },
  { id: 'wall_s', x: 0, y: -3, z: 0.25, sx: 6.1, sy: 0.1, sz: 0.5, kind: 'wall' },
  { id: 'wall_e', x: 3, y: 0, z: 0.25, sx: 0.1, sy: 6.1, sz: 0.5, kind: 'wall' },
  { id: 'wall_w', x: -3, y: 0, z: 0.25, sx: 0.1, sy: 6.1, sz: 0.5, kind: 'wall' },
  { id: 'obs_box', x: 1.2, y: 0.8, z: 0.25, sx: 0.5, sy: 0.5, sz: 0.5, kind: 'obstacle', color: 0xd97706 },
];

// Clean 8x8 m open room dedicated to character following (no interior clutter)
const FOLLOW_ROOM_BOXES: BoxObstacle[] = [
  { id: 'fr_n', x: 0, y: 4.0, z: 0.28, sx: 8.14, sy: 0.14, sz: 0.56, kind: 'wall' },
  { id: 'fr_s', x: 0, y: -4.0, z: 0.28, sx: 8.14, sy: 0.14, sz: 0.56, kind: 'wall' },
  { id: 'fr_e', x: 4.0, y: 0, z: 0.28, sx: 0.14, sy: 8.14, sz: 0.56, kind: 'wall' },
  { id: 'fr_w', x: -4.0, y: 0, z: 0.28, sx: 0.14, sy: 8.14, sz: 0.56, kind: 'wall' },
];

const WAREHOUSE_BOXES: BoxObstacle[] = [
  // Outer walls 10x8 m
  { id: 'w_n', x: 0, y: 4.0, z: 0.35, sx: 10.1, sy: 0.14, sz: 0.7, kind: 'wall' },
  { id: 'w_s', x: 0, y: -4.0, z: 0.35, sx: 10.1, sy: 0.14, sz: 0.7, kind: 'wall' },
  { id: 'w_e', x: 5.0, y: 0, z: 0.35, sx: 0.14, sy: 8.1, sz: 0.7, kind: 'wall' },
  { id: 'w_w', x: -5.0, y: 0, z: 0.35, sx: 0.14, sy: 8.1, sz: 0.7, kind: 'wall' },
  // Pallet racks (two rows with cross aisles)
  { id: 'rack_1', x: -2.0, y: 2.0, z: 0.45, sx: 2.8, sy: 0.65, sz: 0.9, kind: 'obstacle', color: 0xb45309 },
  { id: 'rack_2', x: 2.0, y: 2.0, z: 0.45, sx: 2.8, sy: 0.65, sz: 0.9, kind: 'obstacle', color: 0xb45309 },
  { id: 'rack_3', x: -2.0, y: -2.0, z: 0.45, sx: 2.8, sy: 0.65, sz: 0.9, kind: 'obstacle', color: 0xb45309 },
  { id: 'rack_4', x: 2.0, y: -2.0, z: 0.45, sx: 2.8, sy: 0.65, sz: 0.9, kind: 'obstacle', color: 0xb45309 },
  // Loading crate
  { id: 'crate_1', x: 3.4, y: 0.2, z: 0.28, sx: 0.65, sy: 0.65, sz: 0.56, kind: 'obstacle', color: 0xd97706 },
  { id: 'crate_2', x: -3.6, y: -0.3, z: 0.28, sx: 0.55, sy: 0.55, sz: 0.56, kind: 'obstacle', color: 0xca8a04 },
];

const HOSPITAL_BOXES: BoxObstacle[] = [
  // Outer building 11x7 m
  { id: 'h_n', x: 0, y: 3.5, z: 0.35, sx: 11.1, sy: 0.14, sz: 0.7, kind: 'wall' },
  { id: 'h_s', x: 0, y: -3.5, z: 0.35, sx: 11.1, sy: 0.14, sz: 0.7, kind: 'wall' },
  { id: 'h_e', x: 5.5, y: 0, z: 0.35, sx: 0.14, sy: 7.1, sz: 0.7, kind: 'wall' },
  { id: 'h_w', x: -5.5, y: 0, z: 0.35, sx: 0.14, sy: 7.1, sz: 0.7, kind: 'wall' },
  // Upper corridor walls with doorways
  { id: 'h_un1', x: -3.5, y: 1.25, z: 0.35, sx: 2.8, sy: 0.12, sz: 0.7, kind: 'wall' },
  { id: 'h_un2', x: 0.4, y: 1.25, z: 0.35, sx: 2.4, sy: 0.12, sz: 0.7, kind: 'wall' },
  { id: 'h_un3', x: 4.0, y: 1.25, z: 0.35, sx: 2.0, sy: 0.12, sz: 0.7, kind: 'wall' },
  // Lower corridor walls with doorways
  { id: 'h_ln1', x: -3.5, y: -1.25, z: 0.35, sx: 2.8, sy: 0.12, sz: 0.7, kind: 'wall' },
  { id: 'h_ln2', x: 0.4, y: -1.25, z: 0.35, sx: 2.4, sy: 0.12, sz: 0.7, kind: 'wall' },
  { id: 'h_ln3', x: 4.0, y: -1.25, z: 0.35, sx: 2.0, sy: 0.12, sz: 0.7, kind: 'wall' },
  // Room dividers
  { id: 'h_div1', x: -1.4, y: 2.35, z: 0.35, sx: 0.12, sy: 2.2, sz: 0.7, kind: 'wall' },
  { id: 'h_div2', x: 2.2, y: 2.35, z: 0.35, sx: 0.12, sy: 2.2, sz: 0.7, kind: 'wall' },
  { id: 'h_div3', x: -1.4, y: -2.35, z: 0.35, sx: 0.12, sy: 2.2, sz: 0.7, kind: 'wall' },
  { id: 'h_div4', x: 2.2, y: -2.35, z: 0.35, sx: 0.12, sy: 2.2, sz: 0.7, kind: 'wall' },
  // Hospital beds / carts
  { id: 'bed_1', x: -3.6, y: 2.55, z: 0.25, sx: 1.4, sy: 0.75, sz: 0.5, kind: 'obstacle', color: 0x0284c7 },
  { id: 'bed_2', x: 0.4, y: 2.55, z: 0.25, sx: 1.4, sy: 0.75, sz: 0.5, kind: 'obstacle', color: 0x0284c7 },
  { id: 'cart_1', x: 1.8, y: 0.55, z: 0.28, sx: 0.55, sy: 0.42, sz: 0.56, kind: 'obstacle', color: 0x64748b },
  { id: 'bed_3', x: -3.6, y: -2.55, z: 0.25, sx: 1.4, sy: 0.75, sz: 0.5, kind: 'obstacle', color: 0x0284c7 },
  { id: 'bed_4', x: 3.9, y: -2.55, z: 0.25, sx: 1.4, sy: 0.75, sz: 0.5, kind: 'obstacle', color: 0x0284c7 },
];

const CAMPUS_BOXES: BoxObstacle[] = [
  // Courtyard perimeter 12x10 m
  { id: 'c_n', x: 0, y: 5.0, z: 0.3, sx: 12.1, sy: 0.16, sz: 0.6, kind: 'wall' },
  { id: 'c_s', x: 0, y: -5.0, z: 0.3, sx: 12.1, sy: 0.16, sz: 0.6, kind: 'wall' },
  { id: 'c_e', x: 6.0, y: 0, z: 0.3, sx: 0.16, sy: 10.1, sz: 0.6, kind: 'wall' },
  { id: 'c_w', x: -6.0, y: 0, z: 0.3, sx: 0.16, sy: 10.1, sz: 0.6, kind: 'wall' },
  // Benches / planters
  { id: 'bench_1', x: -2.5, y: 2.2, z: 0.22, sx: 1.6, sy: 0.5, sz: 0.44, kind: 'obstacle', color: 0x15803d },
  { id: 'bench_2', x: 2.5, y: 2.2, z: 0.22, sx: 1.6, sy: 0.5, sz: 0.44, kind: 'obstacle', color: 0x15803d },
  { id: 'bench_3', x: -2.5, y: -2.2, z: 0.22, sx: 1.6, sy: 0.5, sz: 0.44, kind: 'obstacle', color: 0x15803d },
  { id: 'bench_4', x: 2.5, y: -2.2, z: 0.22, sx: 1.6, sy: 0.5, sz: 0.44, kind: 'obstacle', color: 0x15803d },
  // Kiosk / building corner
  { id: 'kiosk', x: 4.3, y: 3.4, z: 0.45, sx: 1.6, sy: 1.4, sz: 0.9, kind: 'obstacle', color: 0x475569 },
];

export const WORLDS: Record<WorldId, WorldDefinition> = {
  atlas_world: {
    id: 'atlas_world',
    name: 'Test Room',
    subtitle: 'atlas_world.sdf (6×6 m)',
    groundSize: 20,
    mapExtent: 7.0,
    spawnX: -2.0,
    spawnY: -2.0,
    spawnYaw: 0.78,
    defaultStart: { x: -2.0, y: -2.0, yaw: 0.78 },
    defaultFinish: { x: 2.0, y: 1.9 },
    boxes: ATLAS_ROOM_BOXES,
    cylinders: [
      { id: 'obs_cyl', x: -1.0, y: -1.0, z: 0.25, radius: 0.25, length: 0.5, color: 0x0d9488 },
    ],
    sampleGoals: [
      { x: 2.0, y: 1.8, label: 'NE Corner' },
      { x: -2.0, y: 1.8, label: 'NW Corner' },
      { x: -2.0, y: -1.8, label: 'SW Corner' },
      { x: 2.0, y: -1.8, label: 'SE Corner' },
    ],
  },
  follow_room: {
    id: 'follow_room',
    name: 'Follow Room',
    subtitle: 'Clean open studio for character following (8×8 m)',
    groundSize: 22,
    mapExtent: 9.0,
    spawnX: -1.8,
    spawnY: -1.2,
    spawnYaw: 0.35,
    defaultStart: { x: -1.8, y: -1.2, yaw: 0.35 },
    defaultFinish: { x: 2.4, y: 2.2 },
    boxes: FOLLOW_ROOM_BOXES,
    cylinders: [],
    sampleGoals: [
      { x: 2.4, y: 2.2, label: 'NE Open' },
      { x: -2.4, y: 2.2, label: 'NW Open' },
      { x: -2.4, y: -2.2, label: 'SW Open' },
      { x: 2.4, y: -2.2, label: 'SE Open' },
    ],
  },
  warehouse: {
    id: 'warehouse',
    name: 'Warehouse',
    subtitle: 'Pallet racks & aisles (10×8 m)',
    groundSize: 24,
    mapExtent: 11.2,
    spawnX: -4.0,
    spawnY: -3.0,
    spawnYaw: 0.4,
    defaultStart: { x: -4.0, y: -3.0, yaw: 0.4 },
    defaultFinish: { x: 4.1, y: 3.1 },
    boxes: WAREHOUSE_BOXES,
    cylinders: [
      { id: 'drum_1', x: -0.2, y: 3.1, z: 0.28, radius: 0.26, length: 0.56, color: 0x0369a1 },
      { id: 'drum_2', x: 0.5, y: -3.1, z: 0.28, radius: 0.26, length: 0.56, color: 0x0369a1 },
      { id: 'pillar_1', x: -4.2, y: 3.2, z: 0.4, radius: 0.25, length: 0.8, color: 0x475569 },
    ],
    sampleGoals: [
      { x: 4.1, y: 3.1, label: 'NE Bay' },
      { x: -4.0, y: 3.1, label: 'NW Bay' },
      { x: 0.0, y: 2.2, label: 'North Aisle' },
      { x: 0.0, y: -2.2, label: 'South Aisle' },
    ],
  },
  hospital: {
    id: 'hospital',
    name: 'Hospital Corridor',
    subtitle: 'Hallway & patient rooms (11×7 m)',
    groundSize: 24,
    mapExtent: 12.2,
    spawnX: -4.5,
    spawnY: 0,
    spawnYaw: 0,
    defaultStart: { x: -4.5, y: 0, yaw: 0 },
    defaultFinish: { x: 4.6, y: 0.0 },
    boxes: HOSPITAL_BOXES,
    cylinders: [
      { id: 'stand_1', x: -2.6, y: 0.5, z: 0.28, radius: 0.18, length: 0.56, color: 0x0d9488 },
      { id: 'stand_2', x: 4.4, y: 2.4, z: 0.28, radius: 0.22, length: 0.56, color: 0x0d9488 },
    ],
    sampleGoals: [
      { x: 4.5, y: 0.0, label: 'East Hall' },
      { x: -3.4, y: 1.9, label: 'Room A' },
      { x: 0.4, y: 1.9, label: 'Room B' },
      { x: 3.9, y: -1.9, label: 'Room D' },
    ],
  },
  campus: {
    id: 'campus',
    name: 'Campus Courtyard',
    subtitle: 'Pillars, planters & kiosk (12×10 m)',
    groundSize: 26,
    mapExtent: 13.2,
    spawnX: -4.5,
    spawnY: 0,
    spawnYaw: 0,
    defaultStart: { x: -4.5, y: 0, yaw: 0 },
    defaultFinish: { x: 4.5, y: 0.0 },
    boxes: CAMPUS_BOXES,
    cylinders: [
      { id: 'fountain', x: 0, y: 0, z: 0.3, radius: 0.9, length: 0.6, color: 0x0ea5e9 },
      { id: 'tree_1', x: -4.2, y: 3.5, z: 0.45, radius: 0.28, length: 0.9, color: 0x78350f },
      { id: 'tree_2', x: -4.2, y: -3.5, z: 0.45, radius: 0.28, length: 0.9, color: 0x78350f },
      { id: 'tree_3', x: 4.2, y: -3.5, z: 0.45, radius: 0.28, length: 0.9, color: 0x78350f },
    ],
    sampleGoals: [
      { x: 4.5, y: 0.0, label: 'East Plaza' },
      { x: 0.0, y: 3.7, label: 'North Walk' },
      { x: 0.0, y: -3.7, label: 'South Walk' },
      { x: -4.2, y: 1.8, label: 'West Entry' },
    ],
  },
};

export const WORLD_LIST: WorldDefinition[] = [
  WORLDS.atlas_world,
  WORLDS.follow_room,
  WORLDS.warehouse,
  WORLDS.hospital,
  WORLDS.campus,
];
